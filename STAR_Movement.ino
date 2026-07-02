#include "Wire.h"
#include "Vector2D.h"
#include "STAR_Leg.h"
#include "HCPCA9685.h"

// I2C address for PCA9685 Board
#define I2C_BOARD_1 0x43

// Heltec V3 I2C pins
#define SDA_PIN 41
#define SCL_PIN 42

// Set up servo control board in memory
HCPCA9685 pwmBoard1(I2C_BOARD_1);

// Edit these to reflect changes in motor channels and/or chassis joint lengths
int jointNumbers[4] = { 3, 7, 11, 15 };
float jointLengths[4] = { 1.875, 3.75, 4.875, 7.25 };

STAR_Leg* leg = nullptr;

void setup() {
  Serial.begin(115200);

  // Begin I2C communication
  Wire.begin(SDA_PIN, SCL_PIN);

  // Start servo control board
  pwmBoard1.Init(SERVO_MODE);
  pwmBoard1.Sleep(false);

  // Create leg in memory using PCA board and leg info
  leg = new STAR_Leg(&pwmBoard1, jointNumbers, jointLengths);
}

void loop() {
  // Begin reading serial monitor, if availbable
  if (Serial.available() > 0) {
    int code = Serial.parseInt();

    // Code 0 is used to directly assign motor values to the following 4 floating point value, in radians
    if (code == 0) {
      Serial.printf("Recieved code 0, attempting direct angle assignment");

      float t1 = Serial.parseFloat();
      float t2 = Serial.parseFloat();
      float t3 = Serial.parseFloat();
      float t4 = Serial.parseFloat();

      if (Serial.read() == '\n') {
        Serial.printf("Parsed Values | T1: %.3f, T2: %.3f, T3: %.3f, T3: %.3f\n", t1, t2, t3, t4);
        leg->theta1 = t1;
        leg->theta2 = t2;
        leg->theta3 = t3;
        leg->theta4 = t4;

        leg->applyRotations();
      }
    }

    // Code 1 is used to assign the leg a pole and target position using inverse kinematics
    if (code == 1) {
      Serial.printf("Recieved code 1, attempting inverse kinematics resolution");

      float t1 = Serial.parseFloat();
      float t2 = Serial.parseFloat();
      float t3 = Serial.parseFloat();
      float p1 = Serial.parseFloat();
      float p2 = Serial.parseFloat();
      float p3 = Serial.parseFloat();

      if (Serial.read() == '\n') {
        Serial.printf("Parsed Values | Target: (%.3f, %.3f, %.3f), Pole: (%.3f, %.3f, %.3f)\n", t1, t2, t3, p1, p2, p3);

        leg->pole = Vector3D(p1, p2, p3);
        leg->targetLeg(Vector3D(t1, t2, t3));
      }
    }
  }
}
