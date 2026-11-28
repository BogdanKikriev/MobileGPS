#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>

#define TFT_MOSI 13
#define TFT_SCLK 14
#define TFT_DC   12
#define TFT_RST  15
#define TFT_CS   -1

Adafruit_ST7789 tft(
  TFT_CS,
  TFT_DC,
  TFT_SCLK,
  TFT_MOSI,
  TFT_RST
);

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("Starting ST7789 test...");

  tft.init(240, 240);
  tft.setRotation(0);
  tft.invertDisplay(true);

  Serial.println("Display initialized");

  tft.fillScreen(ST77XX_RED);
  delay(1000);

  tft.fillScreen(ST77XX_GREEN);
  delay(1000);

  tft.fillScreen(ST77XX_BLUE);
  delay(1000);

  tft.fillScreen(ST77XX_WHITE);
  delay(1000);

  tft.fillScreen(ST77XX_BLACK);

  tft.setTextWrap(false);

  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(2);
  tft.setCursor(20, 20);
  tft.println("ST7789 TEST");

  tft.setTextColor(ST77XX_GREEN);
  tft.setTextSize(3);
  tft.setCursor(20, 70);
  tft.println("HELLO");

  tft.setTextColor(ST77XX_CYAN);
  tft.setTextSize(2);
  tft.setCursor(20, 120);
  tft.println("ESP32-S3");

  tft.drawRect(
    10,
    160,
    220,
    60,
    ST77XX_YELLOW
  );

  tft.setTextColor(ST77XX_YELLOW);
  tft.setTextSize(1);
  tft.setCursor(35, 185);
  tft.println("DISPLAY WORKING");

  Serial.println("Test complete");
}

void loop() {
  tft.fillCircle(
    215,
    20,
    8,
    ST77XX_RED
  );

  delay(500);

  tft.fillCircle(
    215,
    20,
    8,
    ST77XX_GREEN
  );

  delay(500);
}