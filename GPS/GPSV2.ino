//==================== Libraries ==========================
#include <TFT_eSPI.h>
#include <SPI.h>
#include <Wire.h>
#include <SparkFun_BNO08x_Arduino_Library.h>
#include <TinyGPSPlus.h>
#include <FS.h>
#include <SD_MMC.h>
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
bool imuReady = false;
bool spriteReady = false;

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
//void drawEncoderScreen();
void drawGPSScreen();
//void drawIMUScreen();
void drawCompassScreen();
void drawMapScreen();
void beginMapScan();
void processMapScan();
void endMapScan();
String headingToDirection(float compassHeading);
//==============================Screen list=====================
void (*screens[])() = {
  //drawIMUScreen,
  drawGPSScreen,
  //drawEncoderScreen,
  drawMapScreen,
  //drawSettingsScreen,
  drawCompassScreen
};

const int SCREEN_COUNT = sizeof(screens) / sizeof(screens[0]);
const int MAP_SCREEN_INDEX = 3;

// ==================== Offline map on integrated microSD ====================
// File created by convert_map.py, stored on SD card as /maps/map.bin
// MAP1 + uint32 roadCount + (uint16 pointCount + float lat/lon pairs) per road
const char *MAP_FILE_PATH = "/maps/map.bin";
const float MAP_START_LAT = 35.00946f;   // Display fallback until GPS fixes
const float MAP_START_LON = 135.71542f;
const float MAP_RADIUS_METERS = 650.0f;  // Center to screen edge

struct MapPoint { float lat; float lon; };
fs::File kansai_map;
bool mapAvailable = false;
bool mapScanDone = false;
uint32_t mapRoadCount = 0, mapRoadsRead = 0, mapSegmentsDrawn = 0;
uint16_t mapPointsRemaining = 0;
MapPoint mapPrevious;
float mapCenterLat = MAP_START_LAT, mapCenterLon = MAP_START_LON;
float mapLonMetersPerDegree = 0.0f;
unsigned long lastMapRefresh = 0;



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
  if (currentScreen < 0) currentScreen += SCREEN_COUNT;

  // Map is drawn progressively into the EXISTING sprite. Do not clear it
  // every frame, otherwise every road drawn would disappear on the next loop.
  if (currentScreen == MAP_SCREEN_INDEX) {
    if (previousScreen != MAP_SCREEN_INDEX) beginMapScan();

    // Use new GPS fix to re-center once, or re-center after moving ~200 m.
    if (gps.location.isValid() && gps.location.age() < 5000) {
      float dx = (gps.location.lng() - mapCenterLon) * mapLonMetersPerDegree;
      float dy = (gps.location.lat() - mapCenterLat) * 111320.0f;
      if (sqrtf(dx * dx + dy * dy) > 200.0f) beginMapScan();
    }

    processMapScan();
    if (millis() - lastMapRefresh >= 120 || previousScreen != MAP_SCREEN_INDEX) {
      screen.pushSprite(0, 0);
      drawMapScreen(); // marker and status drawn on physical TFT, not map sprite
      lastMapRefresh = millis();
    }
  } else {
    if (previousScreen == MAP_SCREEN_INDEX) endMapScan();
    if (currentScreen != previousScreen || millis() - lastDisplayUpdate >= DISPLAY_INTERVAL) {
      screen.fillSprite(TFT_BLACK);
      screens[currentScreen]();
      screen.pushSprite(0, 0);
      lastDisplayUpdate = millis();
    }
  }
  previousScreen = currentScreen;
}

// ============================================================
// SETUP
// ============================================================

void setup() {
  Serial.begin(115200);
  delay(400);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);

  setupTFT();
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextSize(2);
  tft.drawString("BOOTING...", 15, 80);
  Serial.println("TFT initialized");

  setupEncoder();
  setupGPS();

  tft.drawString("SD INIT...", 15, 110);
  // Integrated microSD: CLK=39 CMD=38 D0=40
  SD_MMC.setPins(39, 38, 40);
  if (SD_MMC.begin("/sdcard", true)) {
    Serial.println("SD_MMC initialized");
    fs::File f = SD_MMC.open(MAP_FILE_PATH, FILE_READ);
    if (f) {
      Serial.printf("Map present (%lu bytes)\n", (unsigned long)f.size());
      f.close();
    } else {
      Serial.println("ERROR: /maps/map.bin missing");
    }
  } else {
    Serial.println("ERROR: SD_MMC initialization failed");
  }

  tft.drawString("IMU INIT...", 15, 140);
  setupIMU();
  // Open on the map screen, instead of the IMU screen.
  encoderPosition = MAP_SCREEN_INDEX;
  previousScreen = -1;
  lastDisplayUpdate = 0;
  if (!spriteReady) {
    tft.fillScreen(TFT_RED);
    tft.setTextColor(TFT_WHITE, TFT_RED);
    tft.drawString("SPRITE FAILED", 5, 100);
    Serial.println("ERROR: sprite allocation failed");
  } else {
    screen.fillSprite(TFT_BLACK);
    screen.pushSprite(0, 0);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString("MAP STARTING", 15, 100);
  }
}

void loop() {
  readEncoder();
  readEncoderSwitch();
  if (imuReady) readIMU();
  readGPS();
  if (spriteReady) updateScreen();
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

    // Keep GPS, map, and encoder operational without the IMU.
    imuReady = false;
    return;
  }

  imuReady = true;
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
  // An 8-bit framebuffer uses ~58 KB instead of ~115 KB.
  screen.setColorDepth(8);
  spriteReady = (screen.createSprite(240, 240) != nullptr);
  Serial.println(spriteReady ? "TFT sprite ready" : "TFT sprite allocation failed");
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

// void drawEncoderScreen() {
//   screen.fillRect(0, 0, 240, 100, TFT_BLACK);

//   screen.setCursor(0, 0, 2);
//   screen.setTextColor(TFT_WHITE, TFT_BLACK);
//   screen.setTextSize(2);
//   screen.print("POSITION: ");
//   screen.println(encoderPosition);

//   screen.setCursor(0, 50, 2);
//   screen.setTextColor(TFT_WHITE, TFT_BLACK);
//   screen.print("SWITCH: ");

//   if (digitalRead(ENCODER_SW) == LOW) {
//     screen.setTextColor(TFT_GREEN, TFT_BLACK);
//     screen.println("PRESSED");
//   } else {
//     screen.setTextColor(TFT_RED, TFT_BLACK);
//     screen.println("RELEASED");
//   }
// }


// void drawIMUScreen() {
//   screen.setCursor(0, 0, 2);
//   screen.setTextColor(TFT_WHITE, TFT_BLACK);
//   screen.print("Yaw: ");
//   screen.println(relativeYaw, 1);

//   screen.print("Pitch: ");
//   screen.println(relativePitch, 1);

//   screen.print("Roll: ");
//   screen.println(relativeRoll, 1);
// }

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
    if (compassHeading < 292.5) return "W"; 
    if (compassHeading < 257.5) return "SW"; 
    if (compassHeading < 202.5) return "S"; 
    if (compassHeading < 157.5) return "SE"; 
    if (compassHeading < 112.5) return "E";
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


// ==================== MAP FILE READER ====================
void endMapScan() {
  if (kansai_map) kansai_map.close();
  mapAvailable = false;
}

void beginMapScan() {
  endMapScan();
  mapCenterLat = MAP_START_LAT;
  mapCenterLon = MAP_START_LON;
  if (gps.location.isValid() && gps.location.age() < 5000) {
    mapCenterLat = gps.location.lat();
    mapCenterLon = gps.location.lng();
  }
  mapLonMetersPerDegree = 111320.0f * cosf(mapCenterLat * PI / 180.0f);
  mapRoadCount = mapRoadsRead = mapSegmentsDrawn = 0;
  mapPointsRemaining = 0;
  mapScanDone = false;
  screen.fillSprite(TFT_BLACK);

  kansai_map = SD_MMC.open(MAP_FILE_PATH, FILE_READ);
  if (!kansai_map) {
    Serial.println("ERROR: /maps/map.bin not found or SD unavailable");
    mapScanDone = true;
    return;
  }
  char magic[4];
  if (kansai_map.read((uint8_t *)magic, 4) != 4 ||
      memcmp(magic, "MAP1", 4) != 0 ||
      kansai_map.read((uint8_t *)&mapRoadCount, 4) != 4) {
    Serial.println("ERROR: map.bin has invalid header");
    endMapScan();
    mapScanDone = true;
    return;
  }
  mapAvailable = true;
  Serial.printf("Reading %lu roads at %.6f, %.6f\n",
                (unsigned long)mapRoadCount, mapCenterLat, mapCenterLon);
}

void processMapScan() {
  if (!mapAvailable || mapScanDone) return;

  // Small time budget keeps GPS and rotary encoder responsive while reading
  // a large sequential MAP1 file. One scan can still take some time.
  unsigned long start = millis();
  int segmentsThisPass = 0;
  const float metersPerDegLat = 111320.0f;

  while (mapRoadsRead < mapRoadCount &&
         segmentsThisPass < 1200 && millis() - start < 7) {
    if (mapPointsRemaining == 0) {
      uint16_t count = 0;
      if (kansai_map.read((uint8_t *)&count, 2) != 2) break;
      mapRoadsRead++;
      if (count == 0) continue;
      if (kansai_map.read((uint8_t *)&mapPrevious, 8) != 8) break;
      mapPointsRemaining = count - 1;
      continue;
    }

    MapPoint current;
    if (kansai_map.read((uint8_t *)&current, 8) != 8) break;
    mapPointsRemaining--;
    segmentsThisPass++;

    // Skip irrelevant distant line segments before projecting to the TFT.
    float x1m = (mapPrevious.lon - mapCenterLon) * mapLonMetersPerDegree;
    float y1m = (mapPrevious.lat - mapCenterLat) * metersPerDegLat;
    float x2m = (current.lon - mapCenterLon) * mapLonMetersPerDegree;
    float y2m = (current.lat - mapCenterLat) * metersPerDegLat;
    mapPrevious = current;

    if (max(x1m, x2m) < -MAP_RADIUS_METERS ||
        min(x1m, x2m) > MAP_RADIUS_METERS ||
        max(y1m, y2m) < -MAP_RADIUS_METERS ||
        min(y1m, y2m) > MAP_RADIUS_METERS) continue;

    // Clip line in meter-space to avoid drawing very distant coordinates.
    float dx = x2m - x1m, dy = y2m - y1m;
    float t0 = 0.0f, t1 = 1.0f;
    float p[4] = {-dx, dx, -dy, dy};
    float q[4] = {x1m + MAP_RADIUS_METERS, MAP_RADIUS_METERS - x1m,
                  y1m + MAP_RADIUS_METERS, MAP_RADIUS_METERS - y1m};
    bool visible = true;
    for (int k = 0; k < 4; ++k) {
      if (fabsf(p[k]) < 0.00001f) {
        if (q[k] < 0) { visible = false; break; }
      } else {
        float r = q[k] / p[k];
        if (p[k] < 0) t0 = max(t0, r);
        else t1 = min(t1, r);
        if (t0 > t1) { visible = false; break; }
      }
    }
    if (!visible) continue;
    float ax = x1m + t0 * dx, ay = y1m + t0 * dy;
    float bx = x1m + t1 * dx, by = y1m + t1 * dy;
    int x1 = constrain((int)roundf(120 + ax * 119 / MAP_RADIUS_METERS), 0, 239);
    int y1 = constrain((int)roundf(120 - ay * 119 / MAP_RADIUS_METERS), 0, 239);
    int x2 = constrain((int)roundf(120 + bx * 119 / MAP_RADIUS_METERS), 0, 239);
    int y2 = constrain((int)roundf(120 - by * 119 / MAP_RADIUS_METERS), 0, 239);
    screen.drawLine(x1, y1, x2, y2, TFT_LIGHTGREY);
    mapSegmentsDrawn++;
  }

  if (mapRoadsRead >= mapRoadCount && mapPointsRemaining == 0) {
    mapScanDone = true;
    kansai_map.close();
    Serial.printf("Map ready: %lu segments rendered\n", (unsigned long)mapSegmentsDrawn);
  } else if (!kansai_map.available() && mapRoadsRead < mapRoadCount) {
    Serial.println("ERROR: truncated map.bin");
    mapScanDone = true;
    kansai_map.close();
  }
}

void drawMapScreen() {
  // Overlay marker/status directly on TFT, preserving the map in screen sprite.
  bool fix = gps.location.isValid() && gps.location.age() < 5000;
  float dxm = fix ? (gps.location.lng() - mapCenterLon) * mapLonMetersPerDegree : 0;
  float dym = fix ? (gps.location.lat() - mapCenterLat) * 111320.0f : 0;
  int cx = constrain((int)roundf(120 + dxm * 119 / MAP_RADIUS_METERS), 0, 239);
  int cy = constrain((int)roundf(120 - dym * 119 / MAP_RADIUS_METERS), 0, 239);
  uint16_t marker = fix ? TFT_RED : TFT_YELLOW;
  tft.fillCircle(cx, cy, 4, marker);
  tft.drawCircle(cx, cy, 7, marker);

  // Status bar
  tft.fillRect(0, 0, 240, 24, TFT_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setCursor(3, 3);
  tft.print(fix ? "GPS FIX  " : "GPS WAIT ");
  if (!mapAvailable && mapScanDone) {
    tft.print("MAP ERROR");
  } else if (mapScanDone) {
    tft.print("ROADS READY");
  } else {
    tft.printf("MAP %lu%%", mapRoadCount ?
      (unsigned long)((uint64_t)mapRoadsRead * 100 / mapRoadCount) : 0UL);
  }
  tft.setCursor(3, 14);
  tft.printf("%.5f %.5f", fix ? gps.location.lat() : mapCenterLat,
                             fix ? gps.location.lng() : mapCenterLon);
}
