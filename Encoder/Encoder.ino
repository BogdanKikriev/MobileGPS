#include <TFT_eSPI.h> // Graphics and font library for ILI9341 driver chip
#include <SPI.h>

#define ENCODER_CLK 6
#define ENCODER_DT  7
#define ENCODER_SW  8

TFT_eSPI tft = TFT_eSPI();

int lastCLK;
int lastSW;

long encoderPosition = 0;

unsigned long lastDisplayUpdate = 0;
const unsigned long DISPLAY_INTERVAL = 50;

void setup() {
  Serial.begin(115200);
  tft.init();
  tft.setRotation(0);
  tft.fillScreen(TFT_BLACK);


  pinMode(ENCODER_CLK, INPUT_PULLUP);
  pinMode(ENCODER_DT, INPUT_PULLUP);
  pinMode(ENCODER_SW, INPUT_PULLUP);

  lastCLK = digitalRead(ENCODER_CLK);
  lastSW  = digitalRead(ENCODER_SW);

  drawEncoderStatus();
}

void loop() {
  // =========================================================
  // ENCODER ROTATION
  // =========================================================

  int currentCLK = digitalRead(ENCODER_CLK);

  if (currentCLK != lastCLK) {

    // Count only one edge
    if (currentCLK == LOW) {

      int currentDT = digitalRead(ENCODER_DT);

      if (currentDT != currentCLK) {
        encoderPosition++;
      }
      else {
        encoderPosition--;
      }

      Serial.print("POSITION: ");
      Serial.print(encoderPosition);
      Serial.print("SWITCH: ");

      if (digitalRead(ENCODER_SW) == LOW) {
        Serial.println("PRESSED");
      }
      else {
        Serial.println("RELEASE");
      }
    }
    lastCLK = currentCLK;
  }


  // =========================================================
  // SWITCH
  // =========================================================

  int currentSW = digitalRead(ENCODER_SW);

  if (currentSW != lastSW) {

    delay(20); // debounce

    currentSW = digitalRead(ENCODER_SW);

    if (currentSW != lastSW) {

      lastSW = currentSW;

      Serial.print("POSITION: ");
      Serial.print(encoderPosition);
      Serial.print("SWITCH: ");

      if (currentSW == LOW) {
        Serial.println("PRESSED");
      }
      else {
        Serial.println("RELEASE");
      }
    }
  }
  if (millis() - lastDisplayUpdate >= DISPLAY_INTERVAL)
  {
    lastDisplayUpdate = millis();

    drawEncoderStatus(); 
  }
}

void drawEncoderStatus(){
  tft.fillRect(0, 0, 240, 100, TFT_BLACK);
  tft.setCursor(0,0,2);
  tft.setTextColor(TFT_WHITE); tft.setTextSize(2);

  tft.print("POSITION: ");
  tft.println(encoderPosition);
  tft.setCursor(10,50,2);
  tft.print("SWITCH: ");
  if (digitalRead(ENCODER_SW) == LOW) {
        tft.println("PRESSED");
    }
    else {
      tft.setTextColor(TFT_RED, TFT_BLACK);
      tft.println("RELEASE");
    }
}