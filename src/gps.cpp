#include <Arduino.h>
#include <HardwareSerial.h> 
#include "gps.h"


Gps::Gps(int rxPin, int txPin, long baudRate, int serialNumber) {
        _serialGPS = new HardwareSerial(serialNumber); 
        _serialGPS->begin(baudRate, SERIAL_8N1, rxPin, txPin);
        _gpsSentence = "";
        _newData = false;
        _latitude = 0.0;
        _longitude = 0.0;
        _timeUTC = "";
        _dateUTC = "";
    }
  int Gps::init() {
       Serial.println("Initializing GPS module and checking for initial response...");
    
    unsigned long startTime = millis();
    const unsigned long timeout = 3000;

    while ((millis() - startTime) < timeout) {
        if (_serialGPS->available()) {
            Serial.println("GPS module responsive!");
           
            while (_serialGPS->available()) {
                _serialGPS->read();
            }
            return 0;
        }
    }
    
    Serial.println("ERROR: timeout.");
    return 1; 
}
    
Gps::~Gps() {
     delete _serialGPS;
    }

double Gps::convertToDecimalDegrees(String nmeaValue, char hemisphere) {
        double degrees = nmeaValue.substring(0, nmeaValue.indexOf('.')).toDouble();
        double minutes = nmeaValue.substring(nmeaValue.indexOf('.') - 2).toDouble();
        double decimalDegrees = (double)((int)degrees / 100);
        decimalDegrees += (minutes / 60.0);

        if (hemisphere == 'S' || hemisphere == 'W') {
            decimalDegrees *= -1;
        }
        return decimalDegrees;
    }
 
  

    int Gps::readData() {
        while (_serialGPS->available()) {
            char incomingChar = _serialGPS->read();
            _gpsSentence += incomingChar;
            if (incomingChar == '\n') {
                _newData = true;
                break;
            }
        }

        if (_newData) {
            _gpsSentence.trim();
            if (_gpsSentence.startsWith("$GPRMC")) {
                Serial.print("Received GPRMC: ");
                Serial.println(_gpsSentence);

               
                int fieldIndex = 0;
                String fields[15]; 
                int prevComma = 0;
                for (int i = 0; i < _gpsSentence.length(); i++) {
                    if (_gpsSentence.charAt(i) == ',') {
                        fields[fieldIndex] = _gpsSentence.substring(prevComma + 1, i);
                        prevComma = i;
                        fieldIndex++;
                    }
                }
                fields[fieldIndex] = _gpsSentence.substring(prevComma + 1);
                String timeNMEA = fields[1];
                String status = fields[2];
                String latitudeNMEA = fields[3];
                char latHemisphere = fields[4].charAt(0);
                String longitudeNMEA = fields[5];
                char lonHemisphere = fields[6].charAt(0);
                 String dateNMEA = fields[9];

                if (status == "A") {
                    _timeUTC = timeNMEA;
                    _dateUTC = dateNMEA;
                    _latitude = convertToDecimalDegrees(latitudeNMEA, latHemisphere);
                    _longitude = convertToDecimalDegrees(longitudeNMEA, lonHemisphere);
                    _gpsSentence = ""; 
                    _newData = false;
                    return 0; 
                } else {
                    Serial.println("--- GPS Data ---");
                    Serial.print("Status: ");
                    Serial.println("Void (No Fix)");
                    Serial.println("Latitude: N/A");
                    Serial.println("Longitude: N/A");
                    Serial.println("----------------");
                    _gpsSentence = "";
                    _newData = false;
                    return 1; 
                }
            }
            _gpsSentence = ""; 
            _newData = false;
        }
        return -1; 
    }

   
double Gps::getLatitude() {
        return _latitude;
    }

double Gps::getLongitude() {
        return _longitude;
    }

String Gps::getTimeUTC() {
    return _timeUTC;
}

String Gps::getDateUTC() {
    return _dateUTC;
}