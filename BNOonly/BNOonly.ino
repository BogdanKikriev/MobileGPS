#include <Wire.h>
#include <SparkFun_BNO08x_Arduino_Library.h>

// ============================================================
// BNO085 PINS
// ============================================================

#define BNO08X_SDA   1
#define BNO08X_SCL   2
#define BNO08X_INT   4
#define BNO08X_RST   5

#define BNO08X_ADDR  0x4B


// ============================================================
// SENSOR OBJECT
// ============================================================

BNO08x myIMU;
  

// ============================================================
// ZERO OFFSETS
// ============================================================

float yawZero   = 0.0f;
float pitchZero = 0.0f;
float rollZero  = 0.0f;

bool zeroSet = false;


// ============================================================
// ANGLE NORMALIZATION
// ============================================================

float normalizeAngle(float angle)
{
  while (angle > 180.0f)
  {
    angle -= 360.0f;
  }

  while (angle < -180.0f)
  {
    angle += 360.0f;
  }

  return angle;
}


// ============================================================
// ENABLE ROTATION VECTOR
// ============================================================

void setReports() {
  Serial.println("Setting rotation vector...");

  delay(200);

  if (myIMU.enableRotationVector(10)) {
    Serial.println("Rotation vector enabled");
  } else {
    Serial.println("ERROR: Could not enable rotation vector");
  }

  delay(100);
}


// ============================================================
// SETUP
// ============================================================

void setup()
{
  Serial.begin(115200);

  delay(1500);

  Serial.println();
  Serial.println("==============================");
  Serial.println("ESP32-S3 + BNO085");
  Serial.println("==============================");
  delay(200);


  // ----------------------------------------------------------
  // I2C
  // ----------------------------------------------------------

  Wire.begin(
    BNO08X_SDA,
    BNO08X_SCL
  );

  Wire.setClock(100000);

  Serial.println("I2C initialized");

// ============================================================
// SENSOR INITIALIZATION
// ============================================================

Serial.println("Initializing BNO085...");

// Enable debugging BEFORE initialization
myIMU.enableDebugging(Serial);

if (!myIMU.begin(BNO08X_ADDR, Wire, BNO08X_INT, BNO08X_RST)) {
  Serial.println("ERROR: BNO085 not detected");

  while (1) {
    delay(100);
  }
}

Serial.println("BNO085 detected");

// Enable rotation vector
setReports();

Serial.println("Reading events...");

Serial.println("BNO085 detected");


  // ----------------------------------------------------------
  // REPORTS
  // ----------------------------------------------------------

  setReports();

  Serial.println("Reading events...");
}


// ============================================================
// LOOP
// ============================================================

void loop()
{
  delay(10);


  // ----------------------------------------------------------
  // SENSOR RESET
  // ----------------------------------------------------------

  if (myIMU.wasReset())
  {
    Serial.println("BNO085 reset detected");

    setReports();

    zeroSet = false;
  }


  // ----------------------------------------------------------
  // GET SENSOR EVENT
  // ----------------------------------------------------------

  if (myIMU.getSensorEvent())
  {
    if (
      myIMU.getSensorEventID() ==
      SENSOR_REPORTID_ROTATION_VECTOR
    )
    {
      // ------------------------------------------------------
      // GET EULER ANGLES
      // ------------------------------------------------------

      float roll =
        myIMU.getRoll() *
        180.0f /
        PI;

      float pitch =
        myIMU.getPitch() *
        180.0f /
        PI;

      float yaw =
        myIMU.getYaw() *
        180.0f /
        PI;


      // ------------------------------------------------------
      // INITIAL ZERO
      // ------------------------------------------------------

      if (!zeroSet)
      {
        yawZero   = yaw;
        pitchZero = pitch;
        rollZero  = roll;

        zeroSet = true;

        Serial.println();
        Serial.println("Zero position recorded");

        Serial.print("Yaw zero: ");
        Serial.println(yawZero, 2);

        Serial.print("Pitch zero: ");
        Serial.println(pitchZero, 2);

        Serial.print("Roll zero: ");
        Serial.println(rollZero, 2);

        Serial.println();

        return;
      }


      // ------------------------------------------------------
      // RELATIVE ANGLES
      // ------------------------------------------------------

      float relativeYaw =
        normalizeAngle(
          yaw - yawZero
        );

      float relativePitch =
        normalizeAngle(
          pitch - pitchZero
        );

      float relativeRoll =
        normalizeAngle(
          roll - rollZero
        );


      // ------------------------------------------------------
      // SERIAL OUTPUT
      // ------------------------------------------------------

      Serial.print("Yaw: ");
      Serial.print(relativeYaw, 2);

      Serial.print("   Pitch: ");
      Serial.print(relativePitch, 2);

      Serial.print("   Roll: ");
      Serial.println(relativeRoll, 2);
    }
  }
}