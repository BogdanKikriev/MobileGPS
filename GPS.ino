//==================== Libraries ==========================
#include <TFT_eSPI.h>
#include <SPI.h>
#include <Wire.h>
#include <SparkFun_BNO08x_Arduino_Library.h>
#include <TinyGPSPlus.h>
#include <string.h>

//============== LED =====================
#define LED_PIN 35
// ==================== Encoder pins ====================

#define ENCODER_CLK 7
#define ENCODER_DT  6
#define ENCODER_SW  8

// ==================== IMU Pins ====================
#define BNO08X_SDA  1
#define BNO08X_SCL  2
#define BNO08X_INT  4
#define BNO08X_RST  5
#define BNO08X_ADDR 0x4B
// ==================== GPS UART Pins ====================
#define GPS_TX 11
#define GPS_RX 10
// ==================== Objects ====================
HardwareSerial GPSserial(1);
TinyGPSPlus gps;
TFT_eSPI tft = TFT_eSPI();
TFT_eSprite screen = TFT_eSprite(&tft);
BNO08x myIMU;
// ==================== IMU Variables ====================

float yawZero = 0.0f;
float pitchZero = 0.0f;
float rollZero = 0.0f;

float relativeYaw = 0.0f;
float relativePitch = 0.0f;
float relativeRoll = 0.0f;
float compassHeading = 0.0f;

bool zeroSet = false;

//=====================Screen Variables=======================
int currentScreen = 0;
int previousScreen = -1;
// ==================== Encoder Variables ====================
long encoderPosition = 0;

int lastSW;

volatile int32_t encoderBuffer = 0;
volatile uint8_t lastEncoderState = 0;

int encoderAccumulator = 0;

// Most rotary encoders generate 4 transitions per click
const int TRANSITIONS_PER_CLICK = 4;
//====================== Foreward declarations ===========
void drawEncoderScreen();
void drawGPSScreen();
void drawIMUScreen();
void drawCompassScreen();
String headingToDirection(float compassHeading);
//==============================Screen list=====================
void (*screens[])() = {
  drawIMUScreen,
  drawGPSScreen,
  drawEncoderScreen,
  //drawMapScreen,
  //drawSettingsScreen,
  drawCompassScreen
};

const int SCREEN_COUNT = sizeof(screens) / sizeof(screens[0]);


// ==================== Timers ====================
unsigned long lastPrint = 0;
unsigned long lastEncoderRead = 0;
unsigned long lastIMURead = 0;
unsigned long lastDisplayUpdate = 0;

const unsigned long ENCODER_INTERVAL = 10;
const unsigned long IMU_INTERVAL = 250;
const unsigned long DISPLAY_INTERVAL = 50;

// ==================== Encoder Lookup Table ====================

const int8_t encoderTable[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};


// ENCODER Inturrupt

void IRAM_ATTR encoderISR() {
  uint8_t clk = digitalRead(ENCODER_CLK);
  uint8_t dt = digitalRead(ENCODER_DT);

  uint8_t currentState = (clk << 1) | dt;
  uint8_t tableIndex = (lastEncoderState << 2) | currentState;

  int8_t movement = encoderTable[tableIndex];

  if (movement != 0) {
    encoderBuffer += movement;
  }

  lastEncoderState = currentState;
}
//========================Update Screen==============
void updateScreen() {
  currentScreen = encoderPosition % SCREEN_COUNT;

  if (currentScreen < 0) {
    currentScreen += SCREEN_COUNT;
  }
  screen.fillSprite(TFT_BLACK);
  screens[currentScreen]();
  screen.pushSprite(0,0);
  previousScreen = currentScreen;
}


// ============================================================
// SETUP
// ============================================================

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);
  setupTFT();
  setupEncoder();
  setupIMU();
  setupGPS();
}


// ============================================================
// LOOP
// ============================================================

void loop() {
  readEncoder();
  readEncoderSwitch();
  readIMU();
  readGPS();
  updateScreen();
}


// ============================================================
// IMU SETUPTFT_BLACK
// ============================================================

void setupIMU() {
  Wire.begin(BNO08X_SDA, BNO08X_SCL);
  Wire.setClock(100000);

  Serial.println("I2C initialized");
  Serial.println("Initializing BNO085...");

  if (!myIMU.begin(BNO08X_ADDR, Wire, BNO08X_INT, BNO08X_RST)) {
    Serial.println("ERROR: BNO085 not detected");

    while (1) {
      delay(100);
    }
  }

  Serial.println("BNO085 detected");

  setReports();

  Serial.println("Reading events...");
}


// ============================================================
// IMU REPORT
// ============================================================

void setReports() {
  Serial.println("Setting rotation vector");

  if (myIMU.enableGeomagneticRotationVector(250)) {
    Serial.println("Rotation vector enabled");
  } else {
    Serial.println("Error: rotation vector not enabled");
  }
}


// ============================================================
// IMU READING
// ============================================================

void readIMU() {

  // IMU DELAY
  // Do not read the IMU again until 250 ms has passed

  if (millis() - lastIMURead < IMU_INTERVAL) {
    return;
  }

  lastIMURead = millis();


  if (myIMU.wasReset()) {
    Serial.println("BNO085 reset detected");

    setReports();

    zeroSet = false;
  }


  if (!myIMU.getSensorEvent()) {
    return;
  }


  if (myIMU.getSensorEventID() != SENSOR_REPORTID_ROTATION_VECTOR) {
    compassHeading = myIMU.getYaw() * 180.0f / PI;

    if (compassHeading < 0){
      compassHeading += 360.0f;
    }
  }


  float roll = myIMU.getRoll() * 180.0f / PI;
  float pitch = myIMU.getPitch() * 180.0f / PI;
  float yaw = myIMU.getYaw() * 180.0f / PI;


  if (!zeroSet) {
    yawZero = yaw;
    pitchZero = pitch;
    rollZero = roll;

    zeroSet = true;
    return;
  }


  relativeYaw = normalizeAngle(yaw - yawZero);
  relativePitch = normalizeAngle(pitch - pitchZero);
  relativeRoll = normalizeAngle(roll - rollZero);
}


// ============================================================
// NORMALIZE ANGLE
// ============================================================

float normalizeAngle(float angle) {
  while (angle < -180.0f) {
    angle += 360.0f;
  }

  while (angle > 180.0f) {
    angle -= 360.0f;
  }

  return angle;
}


// ============================================================
// TFT SETUP
// ============================================================

void setupTFT() {
  tft.init();
  tft.setRotation(0);
  tft.fillScreen(TFT_BLACK);
  screen.setColorDepth(16);
  screen.createSprite(240, 240);
}

//=======================GPS Setup=============================
void setupGPS() {
  GPSserial.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);
  Serial.println("GPS diag started");
  Serial.println();
}

// ============================================================
// ENCODER SETUP
// ============================================================

void setupEncoder() {
  pinMode(ENCODER_CLK, INPUT_PULLUP);
  pinMode(ENCODER_DT, INPUT_PULLUP);
  pinMode(ENCODER_SW, INPUT_PULLUP);

  uint8_t clk = digitalRead(ENCODER_CLK);
  uint8_t dt = digitalRead(ENCODER_DT);

  lastEncoderState = (clk << 1) | dt;

  lastSW = digitalRead(ENCODER_SW);

  attachInterrupt(digitalPinToInterrupt(ENCODER_CLK), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_DT), encoderISR, CHANGE);
}

//======================Read GPS============================
void readGPS() {
  while (GPSserial.available() > 0) {
    char c = GPSserial.read();
    gps.encode(c);
  }
  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();
    Serial.print("=========================");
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
// ============================================================
// ENCODER BUFFER READING
// ============================================================

void readEncoder() {

  // Process encoder approximately every 10 ms
  if (millis() - lastEncoderRead < ENCODER_INTERVAL) {
    return;
  }

  lastEncoderRead = millis();


  int32_t movement;

  noInterrupts();

  movement = encoderBuffer;
  encoderBuffer = 0;

  interrupts();


  if (movement == 0) {
    return;
  }


  encoderAccumulator += movement;


  while (encoderAccumulator >= TRANSITIONS_PER_CLICK) {
    encoderPosition++;
    encoderAccumulator -= TRANSITIONS_PER_CLICK;
  }


  while (encoderAccumulator <= -TRANSITIONS_PER_CLICK) {
    encoderPosition--;
    encoderAccumulator += TRANSITIONS_PER_CLICK;
  }
}


// ============================================================
// ENCODER SWITCH
// ============================================================

void readEncoderSwitch() {
  int currentSW = digitalRead(ENCODER_SW);

  if (currentSW != lastSW) {
    delay(20);

    currentSW = digitalRead(ENCODER_SW);

    if (currentSW != lastSW) {
      lastSW = currentSW;

      if (currentSW == LOW) {
        Serial.println("PRESSED");
      } else {
        Serial.println("RELEASE");
      }
    }
  }
}
//==================== Compass Display ========================
void drawCompassScreen(){
  screen.setTextColor(TFT_WHITE, TFT_BLACK);
  screen.setTextSize(2);

  screen.setCursor(0,10);
  screen.print("Heading ");
  screen.print(compassHeading, 1);
  screen.print("deg");

  screen.setCursor(10, 35);
  screen.print("Dir");
  screen.println(headingToDirection(compassHeading));

  int cx = 120;
  int cy = 140;
  int radius = 50;

  screen.drawCircle(cx, cy, radius, TFT_RED);
  screen.setCursor(cx - 5, cy - radius - 30);
  screen.print("N");
  screen.setCursor(cx - 5, cy + radius + 15);
  screen.print("S");
  screen.setCursor(cx - radius - 25, cy - 5);
  screen.print("E");
  screen.setCursor(cx + radius + 15, cy - 5);
  screen.print("W");

  drawCompassArrow(cx, cy, radius, compassHeading);
}
// ============================================================
// TFT DISPLAY
// ============================================================

void drawEncoderScreen() {
  screen.fillRect(0, 0, 240, 100, TFT_BLACK);

  screen.setCursor(0, 0, 2);
  screen.setTextColor(TFT_WHITE, TFT_BLACK);
  screen.setTextSize(2);
  screen.print("POSITION: ");
  screen.println(encoderPosition);

  screen.setCursor(0, 50, 2);
  screen.setTextColor(TFT_WHITE, TFT_BLACK);
  screen.print("SWITCH: ");

  if (digitalRead(ENCODER_SW) == LOW) {
    screen.setTextColor(TFT_GREEN, TFT_BLACK);
    screen.println("PRESSED");
  } else {
    screen.setTextColor(TFT_RED, TFT_BLACK);
    screen.println("RELEASED");
  }
}


void drawIMUScreen() {
  screen.setCursor(0, 0, 2);
  screen.setTextColor(TFT_WHITE, TFT_BLACK);
  screen.print("Yaw: ");
  screen.println(relativeYaw, 1);

  screen.print("Pitch: ");
  screen.println(relativePitch, 1);

  screen.print("Roll: ");
  screen.println(relativeRoll, 1);
}

void drawGPSScreen() { 
  screen.setCursor(0, 0, 1);
  screen.setTextColor(TFT_WHITE, TFT_BLACK);
    screen.print("Chars processed: ");
    screen.println(gps.charsProcessed());

    screen.print("Failed checksum: ");
    screen.println(gps.failedChecksum());

    screen.print("Latitude: ");
    if (gps.location.isValid()) {
      screen.println(gps.location.lat(), 6);
    } else {
      screen.println("NO DATA");
    }

    screen.print("Longitude: ");
    if (gps.location.isValid()) {
      screen.println(gps.location.lng(), 6);
    } else {
      screen.println("NO DATA");
    }

    screen.print("Satellites: ");
    if (gps.satellites.isValid()) {
      screen.println(gps.satellites.value());
    } else {
      screen.println("NO DATA");
    }

    screen.print("Altitude: ");
    if (gps.altitude.isValid()) {
      screen.print(gps.altitude.meters(), 1);
      screen.println(" m");
    } else {
      screen.println("NO DATA");
    }

    screen.print("Date: ");
    if (gps.date.isValid()) {
      screen.print(gps.date.day());
      screen.print("/");
      screen.print(gps.date.month());
      screen.print("/");
      screen.println(gps.date.year());
    } else {
      screen.println("NO DATA");
    }

    screen.print("UTC Time: ");
    if (gps.time.isValid()) {
      if (gps.time.hour() < 10) tft.print("0");
      screen.print(gps.time.hour());
      screen.print(":");

      if (gps.time.minute() < 10) tft.print("0");
      screen.print(gps.time.minute());
      screen.print(":");

      if (gps.time.second() < 10) Serial.print("0");
      screen.println(gps.time.second());
    } else {
      screen.println("NO DATA");
    }

    screen.println();
  }

String headingToDirection(float compassHeading) {
    if (compassHeading >= 337.5 || compassHeading < 22.5) return "N";
    if (compassHeading < 67.5) return "NE"; 
    if (compassHeading < 112.5) return "W"; 
    if (compassHeading < 257.5) return "SW"; 
    if (compassHeading < 202.5) return "S"; 
    if (compassHeading < 247.5) return "SE"; 
    if (compassHeading < 292.5) return "E";
    return "NE";
  }
void drawCompassArrow (int cx, int cy, int length, float compassHeading)
{
  float rad = compassHeading * PI / 180.0;
  int x2 = cx + length * sin(rad);
  int y2 = cy - length * cos(rad);
  screen.drawLine (cx, cy, x2, y2, TFT_WHITE);
  int headSize = 10;
  float leftRad = rad + 150 * PI / 180.0;
  float rightRad = rad - 150 * PI / 180.0;

  int lx = x2 + length * sin(leftRad);
  int ly = y2 - length * cos(leftRad);

  int rx = x2 + headSize * sin(rightRad);
  int ry = y2 - headSize * cos(rightRad);

  screen.fillTriangle(x2, y2, lx, ly, rx, ry, TFT_WHITE);
}
