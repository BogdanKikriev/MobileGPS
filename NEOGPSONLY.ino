#include <TinyGPSPlus.h>

// GPS UART pins
#define GPS_RX 10
#define GPS_TX 11

HardwareSerial GPSserial(1);
TinyGPSPlus gps;

unsigned long lastPrint = 0;

void setup() {
  Serial.begin(115200);
  delay(1000);

  GPSserial.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);

  Serial.println("GPS diagnostic started");
  Serial.println();
}

void loop() {
  // Continuously feed GPS data into TinyGPS++
  while (GPSserial.available() > 0) {
    char c = GPSserial.read();
    gps.encode(c);
  }

  // Print once per second
  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();

    Serial.println("================================");

    Serial.print("Chars processed: ");
    Serial.println(gps.charsProcessed());

    Serial.print("Sentences with fix: ");
    Serial.println(gps.sentencesWithFix());

    Serial.print("Failed checksum: ");
    Serial.println(gps.failedChecksum());

    Serial.print("Location valid: ");
    Serial.println(gps.location.isValid() ? "YES" : "NO");

    Serial.print("Latitude: ");
    if (gps.location.isValid()) {
      Serial.println(gps.location.lat(), 6);
    } else {
      Serial.println("NO DATA");
    }

    Serial.print("Longitude: ");
    if (gps.location.isValid()) {
      Serial.println(gps.location.lng(), 6);
    } else {
      Serial.println("NO DATA");
    }

    Serial.print("Satellites: ");
    if (gps.satellites.isValid()) {
      Serial.println(gps.satellites.value());
    } else {
      Serial.println("NO DATA");
    }

    Serial.print("HDOP: ");
    if (gps.hdop.isValid()) {
      Serial.println(gps.hdop.hdop(), 2);
    } else {
      Serial.println("NO DATA");
    }

    Serial.print("Altitude: ");
    if (gps.altitude.isValid()) {
      Serial.print(gps.altitude.meters(), 1);
      Serial.println(" m");
    } else {
      Serial.println("NO DATA");
    }

    Serial.print("Speed: ");
    if (gps.speed.isValid()) {
      Serial.print(gps.speed.kmph(), 2);
      Serial.println(" km/h");
    } else {
      Serial.println("NO DATA");
    }

    Serial.print("Date: ");
    if (gps.date.isValid()) {
      Serial.print(gps.date.day());
      Serial.print("/");
      Serial.print(gps.date.month());
      Serial.print("/");
      Serial.println(gps.date.year());
    } else {
      Serial.println("NO DATA");
    }

    Serial.print("UTC Time: ");
    if (gps.time.isValid()) {
      if (gps.time.hour() < 10) Serial.print("0");
      Serial.print(gps.time.hour());
      Serial.print(":");

      if (gps.time.minute() < 10) Serial.print("0");
      Serial.print(gps.time.minute());
      Serial.print(":");

      if (gps.time.second() < 10) Serial.print("0");
      Serial.println(gps.time.second());
    } else {
      Serial.println("NO DATA");
    }

    Serial.println();
  }
}