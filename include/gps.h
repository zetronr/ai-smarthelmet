#ifndef GPS_H
#define GPS_H

#include <Arduino.h>
#include <HardwareSerial.h> 

#define GPS_SERIAL_RX_PIN 16
#define GPS_SERIAL_TX_PIN 17
#define GPS_BAUD_RATE 9600

class Gps {

       private:
       HardwareSerial* _serialGPS;
       String _gpsSentence;
       bool _newData;
       double _latitude;
       double _longitude;
       double convertToDecimalDegrees(String nmeaValue, char hemisphere);
       int readData();
       int serialNumber;
       String _timeUTC;
       String _dateUTC;
       public:
       int init();
       Gps(int rxPin, int txPin, long baudRate, int serialNumber);
       ~Gps();
       double getLatitude();
       double getLongitude();
       String getTimeUTC();
       String getDateUTC();

};

#endif 