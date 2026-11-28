#include <Arduino.h>

#define GPS_RX 10   // ESP32 RX <- GPS TX
#define GPS_TX 11   // ESP32 TX -> GPS RX

HardwareSerial GPSserial(1);

void setup() {
  Serial.begin(115200);
  delay(1000);

  GPSserial.begin(
    9600,
    SERIAL_8N1,
    GPS_RX,
    GPS_TX
  );

  Serial.println("RAW GPS NMEA OUTPUT");
  Serial.println("-------------------");
}

void loop() {
  while (GPSserial.available() > 0) {
    char c = GPSserial.read();
    Serial.write(c);
  }
}