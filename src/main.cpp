#include <Arduino.h>
#include "Wire.h" 
#include "I2Cdev.h"
#include "MPU6050.h"
#include <FreeRTOSConfig.h>
#include <Wire.h>
#include "MAX30105.h"
#include "gps.h"
#include "heartRate.h"
#include "hrv.h"
#include <HardwareSerial.h>
#include <WiFiManager.h>
#include <HTTPClient.h>
#include "edge-impulse-sdk/classifier/ei_run_classifier.h"
#include <PubSubClient.h>

#define led_sos          2
#define LED_PULSE       18
#define SDA_PIN         21
#define SCL_PIN         22
#define VIBRATOR_PIN    19
#define OVERRIDE_BTN    23
#define microSleepurl "http://192.168.18.20:9090/microsleep/log" 
#define brokerIP "192.168.18.20"
#define mqttTopic "user/emergency"
#define port "1883"
#define GPS_SERIAL_RX_PIN 16
#define GPS_SERIAL_TX_PIN 17
#define GPS_BAUD_RATE     9600
#define Serial_Number     2
#define uuid "1a2b3c4d5e"
//-----------------------------------ML Define Section----------------------------------------------------------------
#define EI_CLASSIFIER_SLIDE_WINDOW_SIZE 200
#define EI_CLASSIFIER_SLIDE_WINDOW_PERCENT 5
static float features[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE];
static size_t feature_ix = 0; 
static unsigned long last_read_ms = 0;
const unsigned long SENSOR_READ_INTERVAL_MS = EI_CLASSIFIER_INTERVAL_MS;
static unsigned long last_infer_ms = 0;
const unsigned long INFERENCE_INTERVAL_MS = EI_CLASSIFIER_INTERVAL_MS * EI_CLASSIFIER_RAW_SAMPLE_COUNT / (100 - EI_CLASSIFIER_SLIDE_WINDOW_PERCENT); 
//-----------------------------------ML Define Section ----------------------------------------------------------------

Gps gps(GPS_SERIAL_RX_PIN,GPS_SERIAL_TX_PIN,GPS_BAUD_RATE, Serial_Number);
WiFiClient espClient;
PubSubClient client(espClient);
MPU6050 mpu; 
MAX30105 particleSensor;
WiFiManager wm;
RRWindow rr;
SemaphoreHandle_t rrMutex, mqttMutex;
TaskHandle_t wakeuptaskhandle;
TaskHandle_t alertcrashtaskhandle;
TaskHandle_t gforceTaskHandle = NULL;
QueueHandle_t queue1;
volatile bool isOveride = false;
volatile unsigned long lastInterruptTime = 0;
const unsigned long debounceDelay = 300;
bool isCrashDetected = false; 
bool isAlerting = false;     
bool isSleep = false;
bool lastButtonState = false;


const byte RATE_SIZE = 4;
byte rates[RATE_SIZE];
byte rateSpot = 0;
long lastBeat = 0;
float beatsPerMinute;
int beatAvg;
double sdnn, rmssd, pnn50;
const float CONVERT_G_TO_MS2 = 9.80665f;
int sosCount = 0;

int raw_feature_get_data(size_t offset, size_t length, float *out_ptr);
void ei_printf(const char *format, ...);
void sendMessagehttp(String payload, String url);
void mqttReconnect(char* topic,int timeout);
void callback(char* topic, byte* payload, unsigned int length);
void alert(int iteration, int delay, int pin);
String formatTimeUTC(String timeNMEA);
String formatDateUTC(String dateNMEA);
void IRAM_ATTR handleOverrideInterrupt();


void Heartbeat(void *pvParameters) {
  while (1) {
    long irValue = particleSensor.getIR();

    if (checkForBeat(irValue)) {
      digitalWrite(LED_PULSE, HIGH);
      double delta = millis() - lastBeat;
      lastBeat = millis();
        if (xSemaphoreTake(rrMutex, portMAX_DELAY)) {
              rrwindow_push(&rr, delta);
              xSemaphoreGive(rrMutex);
        }
      beatsPerMinute = 60 / (delta / 1000.0);
    } else {
      digitalWrite(LED_PULSE, LOW);
    }

   if ((millis() - lastBeat) > 5000) {
    beatsPerMinute = 0;
    Serial.println("No Pulse Detected (Timeout)");
}
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void microsleepMonitor(void *pvParameters) { 
  while (1) {

     if (rr.count >= 10) {
        if (rrMutex != NULL&&xSemaphoreTake(rrMutex, portMAX_DELAY)) {
            compute_hrv(&rr, &sdnn, &rmssd, &pnn50);
            xSemaphoreGive(rrMutex);
         }
        Serial.print("SDNN: "); Serial.print(sdnn);
        Serial.print(" | RMSSD: "); Serial.print(rmssd);
        Serial.print(" | pNN50: "); Serial.println(pnn50);
      }
       
       if (microsleep_detected(sdnn, rmssd, pnn50)) {
          Serial.println("Microsleep detected");
          xTaskNotifyGive(wakeuptaskhandle);
        }

    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

void Wakeup(void *pvParameters) {
  while (1) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
              if(beatsPerMinute>0){
                      Serial.println("Vibrating and flashing LED for microsleep alert");
                      alert(5, 200, VIBRATOR_PIN);
                      String timeUTC = gps.getTimeUTC(); 
                      String dateUTC = gps.getDateUTC(); 
                      String formattedTime = formatTimeUTC(timeUTC);
                      String formattedDate = formatDateUTC(dateUTC);
                      String payload = "{\"uuid\": \"" + String(uuid) + "\"" + 
                       ",\"bpm\": " + String(beatsPerMinute) +
                       ", \"message\": \"Microsleep detected\"" +
                       ", \"sdnn\": " + String(sdnn, 2) +    
                       ", \"rmssd\": " + String(rmssd, 2) +
                       ", \"pnn50\": " + String(pnn50, 2) + 
                       ", \"time\": \"" + formattedTime + "\"" +
                       ", \"date\": \"" + formattedDate + "\"" +
                       "}";

                      Serial.println(payload);
                      sendMessagehttp(payload, microSleepurl);
              }
   
  }
}

void getGforce(void *pvParameters) {
  while (1) {
     if (millis() - last_read_ms >= SENSOR_READ_INTERVAL_MS) {
        last_read_ms = millis();
        int16_t ax, ay, az, gx, gy, gz;
        mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
       const float ACCEL_SCALE_FACTOR =
                                         mpu.getFullScaleAccelRange() == MPU6050_ACCEL_FS_2 ? 16384.0f :
                                         mpu.getFullScaleAccelRange() == MPU6050_ACCEL_FS_4 ? 8192.0f :
                                         mpu.getFullScaleAccelRange() == MPU6050_ACCEL_FS_8 ? 4096.0f : 2048.0f;

        const float GYRO_SCALE_FACTOR = 
                                        mpu.getFullScaleGyroRange() == MPU6050_GYRO_FS_250 ? 131.0f :
                                        mpu.getFullScaleGyroRange() == MPU6050_GYRO_FS_500 ? 65.5f :
                                        mpu.getFullScaleGyroRange() == MPU6050_GYRO_FS_1000 ? 32.8f : 16.4f;
//-----------------------------------ML Process-------------------------------------------------------------------------------------------
        features[feature_ix++] = (float)ax / ACCEL_SCALE_FACTOR * CONVERT_G_TO_MS2;
        features[feature_ix++] = (float)ay / ACCEL_SCALE_FACTOR * CONVERT_G_TO_MS2;
        features[feature_ix++] = (float)az / ACCEL_SCALE_FACTOR * CONVERT_G_TO_MS2;
        features[feature_ix++] = (float)gx / GYRO_SCALE_FACTOR;
        features[feature_ix++] = (float)gy / GYRO_SCALE_FACTOR;
        features[feature_ix++] = (float)gz / GYRO_SCALE_FACTOR;
         if (feature_ix == EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE) {
                      
                        ei_impulse_result_t result = { 0 };
                        signal_t features_signal;
                        features_signal.total_length = EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE; 
                        features_signal.get_data = &raw_feature_get_data;

                    
                        EI_IMPULSE_ERROR res = run_classifier(&features_signal, &result, false);
                        if (res != EI_IMPULSE_OK) {
                            ei_printf("ERROR: run_classifier returned %d\n", res);
                            return;
                        }

                        ei_printf("Inferensi Selesai (DSP: %d ms, Klasifikasi: %d ms, Anomali: %d ms):\n",
                                  result.timing.dsp, result.timing.classification, result.timing.anomaly);

                        
                        for (size_t ix = 0; ix < EI_CLASSIFIER_LABEL_COUNT; ix++) {
                            ei_printf("  %s: %.5f\n", result.classification[ix].label, result.classification[ix].value);
                            
                            if (strcmp(result.classification[ix].label, "crash") == 0 && result.classification[ix].value > 0.8) {
                                
                                ei_printf("Crash Detected (%.2f)!\n", result.classification[ix].value);
                                xTaskNotifyGive(alertcrashtaskhandle);
                            }
                        }
                        #if EI_CLASSIFIER_HAS_ANOMALY == 1
                        ei_printf("Skor Anomali: %.3f\n", result.anomaly);
                        #endif
                        
                        //sliding 
                        // if (EI_CLASSIFIER_RAW_SAMPLE_COUNT >= EI_CLASSIFIER_SLIDE_WINDOW_SIZE) {
                        //     size_t samples_to_copy = EI_CLASSIFIER_RAW_SAMPLE_COUNT - EI_CLASSIFIER_SLIDE_WINDOW_SIZE;
                        //     memmove(features,
                        //             features + EI_CLASSIFIER_SLIDE_WINDOW_SIZE * EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME,
                        //             samples_to_copy * EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME * sizeof(float));
                        //     feature_ix = samples_to_copy * EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME;
                        // } else {
                      
                        //     feature_ix = 0;
                        // }

                        //non sliding 
                        feature_ix = 0; 
                        Serial.println("interference done");
//-----------------------------------ML Process----------------------------------------------------------------------------------------
      }
    vTaskDelay(pdMS_TO_TICKS(16));
  }
  
}
}

void alertSend(void *pvParameters) {
  while (1) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY); 

    if (gforceTaskHandle != NULL) {
      vTaskSuspend(gforceTaskHandle);
      Serial.println("GForce task suspended to save resource.");
    }

    unsigned long crashStartTime = millis();
    bool overrideWindowEnded = false;
    unsigned long lastSendTime = 0;
    const unsigned long sendInterval = 2000;

    Serial.println("Crash detected! Waiting for override...");

    while (!isOveride) {
      unsigned long currentTime = millis();

      if (!overrideWindowEnded && (currentTime - crashStartTime >= 10000)) {
        Serial.println("Intial override period timeout. Starting emergency mqtt data cast");
        overrideWindowEnded = true;
        lastSendTime = currentTime;
      }

      if (overrideWindowEnded && (currentTime - lastSendTime >= sendInterval)) {
        lastSendTime = currentTime;
        sosCount++;

        Serial.print("Crash alert attempt number: ");
        Serial.println(sosCount);
        String payload;
        double latd = -6.314980326664835; 
        double lngd = 106.90671862858012;

if (gps.init() == 0) {
  float lat = gps.getLatitude();
  float lng = gps.getLongitude();
  String timeUTC = gps.getTimeUTC(); 
  String dateUTC = gps.getDateUTC(); 
  String formattedTime = formatTimeUTC(timeUTC);
  String formattedDate = formatDateUTC(dateUTC);

  payload = "{\"uuid\": " + String(uuid) +
            ",\"bpm\": " + String(beatsPerMinute) +
            ", \"message\": \"Crash! Alert Attempt no." + String(sosCount) + "\"" +
            ", \"lat\": " + String(lat, 6) +
            ", \"lng\": " + String(lng, 6) +
            ", \"time\": \"" + formattedTime + "\"" + 
            ", \"date\": \"" + formattedDate + "\"" + 
            "}";
} else {
  Serial.println("GPS not updated, using default coordinates.");

  String defaultTime = "N/A"; 
  String defaultDate = "N/A"; 

  payload = "{\"uuid\": " + String(uuid) +
            ",\"bpm\": " + String(beatsPerMinute) +
            ", \"message\": \"Crash! Alert Attempt no." + String(sosCount) + "\"" +
            ", \"lat\": " + String(latd, 6) +
            ", \"lng\": " + String(lngd, 6) +
            ", \"time\": \"" + defaultTime + "\"" + 
            ", \"date\": \"" + defaultDate + "\"" + 
            "}";
}
        Serial.println("Sending payload: " + payload);

        xSemaphoreTake(mqttMutex, portMAX_DELAY);
        client.publish(mqttTopic, payload.c_str());
        xSemaphoreGive(mqttMutex);

        digitalWrite(led_sos, HIGH); 
      }

      
      if (!overrideWindowEnded) {
        digitalWrite(led_sos, millis() / 500 % 2);
      }

      vTaskDelay(pdMS_TO_TICKS(100));
    }

   
    Serial.println("User override crash alert detected");
    digitalWrite(led_sos, LOW);

    if (gforceTaskHandle != NULL) {
      vTaskResume(gforceTaskHandle);
      Serial.println("GForce task resumed.");
    }

    isOveride = false; 

    Serial.println("Crash alerting stopped.");
    vTaskDelay(pdMS_TO_TICKS(200));
  }
}


void TaskMQTT(void *parameter) {
  while (true) {
    if (!client.connected()) {
      mqttReconnect(mqttTopic,5000);
    }
    client.loop();

    vTaskDelay(50 / portTICK_PERIOD_MS); 
  }
}


void setup() {
  Serial.begin(115200);
  pinMode(OVERRIDE_BTN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(OVERRIDE_BTN), handleOverrideInterrupt, FALLING);
  pinMode(VIBRATOR_PIN, OUTPUT);  
  pinMode(LED_PULSE, OUTPUT);
  pinMode(led_sos,OUTPUT);
  
  digitalWrite(VIBRATOR_PIN, LOW);
  digitalWrite(LED_PULSE, LOW);
  wm.setConfigPortalTimeout(180);
  String ssid = "A.I Smart Helmet Setup ID:" + String(uuid);
  if (!wm.autoConnect(ssid.c_str())) {
    Serial.println("Failed to connect, running without WiFi");
  } else {
    Serial.println("WiFi connected!");
  }

  client.setServer(brokerIP, 1883);
  client.setCallback(callback);
  Wire.begin(SDA_PIN, SCL_PIN, 400000);

  if (!particleSensor.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println("MAX30105 not found.");
    while (1);
  } Serial.println("Pulse Sensor Connecnted!");

  particleSensor.setup();
  particleSensor.setPulseAmplitudeRed(0xff);
  particleSensor.setPulseAmplitudeGreen(0);

  
  mpu.initialize();
  Serial.println(mpu.testConnection() ? F("MPU6050 connection successful") : F("MPU6050 connection failed"));
  mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_2000);
  mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_16);
  Serial.println("MPU6050 ok");
  delay(500);
  
  if(gps.init()==1){
    Serial.println("GPS connection failed");
  } 
        float lat = gps.getLatitude();
        float lng = gps.getLongitude();
        Serial.printf("Latitude: %.6f\n", lat);
        Serial.printf("Longitude: %.6f\n", lng); 
        delay(2000);
  
  queue1 = xQueueCreate(1, sizeof(float));
  if (queue1 == NULL) {
    Serial.println("Queue create failed!");
    while (1);
  
  }

  rrMutex = xSemaphoreCreateMutex();
  if (rrMutex == NULL) {
    Serial.println("Mutex create failed!");
    while(1);
  }
  
    mqttMutex = xSemaphoreCreateMutex();
  if (mqttMutex == NULL) {
    Serial.println("Mutex create failed!");
    while(1);
  }

  rrwindow_init(&rr);

  digitalWrite(VIBRATOR_PIN,HIGH);
  delay(500);
  digitalWrite(VIBRATOR_PIN,LOW);
  delay(500);
  digitalWrite(LED_PULSE,HIGH);
  delay(500);
  digitalWrite(LED_PULSE,LOW);
  delay(500);
  digitalWrite(led_sos,HIGH);
  delay(500);
  digitalWrite(led_sos,LOW);
  delay(500);
  //-----------------------------------ML Process ----------------------------------------------------
  ei_printf("Expected Buffer Size: %lu sampel (%lu fitur)\n",
               EI_CLASSIFIER_RAW_SAMPLE_COUNT, EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE);
  ei_printf("Sampling Interval: %lu ms\n", SENSOR_READ_INTERVAL_MS);
  //-----------------------------------ML Process ----------------------------------------------------
  Serial.println("Setup finished");
  delay(2000);
  xTaskCreatePinnedToCore(Heartbeat,"heartbeat",2048, NULL, 1, NULL,1);
  xTaskCreatePinnedToCore(microsleepMonitor,"monitor",2048, NULL, 1, NULL,1);
  xTaskCreatePinnedToCore(getGforce, "mpu",16000, NULL,1 ,&gforceTaskHandle,1);
  xTaskCreatePinnedToCore(alertSend,"crash", 4096, NULL, 1, &alertcrashtaskhandle, 1); 
  xTaskCreatePinnedToCore(Wakeup, "wakeup",2048, NULL, 2, &wakeuptaskhandle,    0);
  xTaskCreatePinnedToCore(TaskMQTT, "taskmqtt", 2048, NULL, 2, &wakeuptaskhandle,    0);
}

void loop() {
  
}

//-----------------------------------ML Process Function ----------------------------------------------------------------
int raw_feature_get_data(size_t offset, size_t length, float *out_ptr) {
    memcpy(out_ptr, features + offset, length * sizeof(float));
    return 0;
}
//-----------------------------------ML Process Function  ----------------------------------------------------------------



void sendMessagehttp(String payload, String url) {
  if (WiFi.status() == WL_CONNECTED) {
    HTTPClient http;
    http.begin(url);
    http.addHeader("Content-Type", "application/json");

    int httpResponseCode = http.POST(payload);

    if (httpResponseCode > 0) {
      String response = http.getString();
      Serial.println("Server response: " + response);
    } else {
      Serial.println("Error sending data");
    }
    http.end();
  } else {
    Serial.println("No internet, skipping data send");
  }
}

void callback(char* topic, byte* payload, unsigned int length) {
  Serial.print("message received from: ");
  Serial.println(topic);
  Serial.print("message: ");
  for (int i = 0; i < length; i++) {
    Serial.print((char)payload[i]);
  }
  Serial.println();
}

void mqttReconnect(char* topic,int timeout) {
  while (!client.connected()) {
    Serial.print("Connecting MQTT...");
    if (client.connect("esp32Client")) {
      Serial.println("Connected!");
      client.subscribe(topic);
    } else {
      Serial.print("Failed, rc=");
      Serial.print(client.state());
      Serial.println("trying again in "+timeout);
      delay(timeout);
    }
  }
}

void alert(int iteration, int delay, int pin){
                        for (int i = 0; i < iteration; i++) {
                            digitalWrite(pin,HIGH);
                            vTaskDelay(pdMS_TO_TICKS(delay)); 
                            digitalWrite(pin,HIGH);
                            vTaskDelay(pdMS_TO_TICKS(delay));
                         } 
}

void IRAM_ATTR handleOverrideInterrupt() {
  unsigned long currentTime = millis();
  if (currentTime - lastInterruptTime > debounceDelay) {
    isOveride = true;
    lastInterruptTime = currentTime;
  }
}

String formatTimeUTC(String timeNMEA) {
  if (timeNMEA.length() >= 6) {
    return timeNMEA.substring(0, 2) + ":" +
           timeNMEA.substring(2, 4) + ":" +
           timeNMEA.substring(4, 6);
  }
  return timeNMEA; 
}

String formatDateUTC(String dateNMEA) {
  if (dateNMEA.length() == 6) {
    return dateNMEA.substring(0, 2) + "-" +
           dateNMEA.substring(2, 4) + "-" + 
           "20" + dateNMEA.substring(4, 6); 
  }
  return dateNMEA;
}

