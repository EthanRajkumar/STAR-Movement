#include "HCPCA9685.h"
#include "STAR_Motor.h"
#include "STAR_Leg_Tween.h"

// Handles inverse kinematics and sending PWM commands to each motor in a leg
class STAR_Leg {
  // Pre-computed constant used in angleToDigital()
  const float RANGE_FACTOR = 100;  // 410 / PI;

  // PCA9685 controller used to move the joints' servo motors
  HCPCA9685* controller;

  // The channel indices of each joint in the PCA9685 controller
  int joint1_index, joint2_index, joint3_index, joint4_index;

  // The lengths and offsets of each joint's linkage
  // (d1: shoulder yaw, l2: shoulder roll, l3: shoulder pitch, l4: knee pitch)
  float d1, l2, l3, l4;

  // Motor instances for calibration / initial orientation
  STAR_Motor* m1;
  STAR_Motor* m2;
  STAR_Motor* m3;
  STAR_Motor* m4;

public:
  // The angles each motor is rotated to
  float theta1, theta2, theta3, theta4 = 1.507;

  // The 3D coordinates of the IK pole target relative to the base
  Vector3D pole;

  // Constructor requires a PCA controller, joint-to-PCA channel mappings, and the lengths of all 4 joints
  STAR_Leg(HCPCA9685* controller_ptr, int joint_indices[], float joint_lengths[]) {
    joint1_index = joint_indices[0];
    joint2_index = joint_indices[1];
    joint3_index = joint_indices[2];
    joint4_index = joint_indices[3];

    d1 = joint_lengths[0];
    l2 = joint_lengths[1];
    l3 = joint_lengths[2];
    l4 = joint_lengths[3];

    controller = controller_ptr;

    m1 = new STAR_Motor(0, false);
    m2 = new STAR_Motor(-1.57, false);
    m3 = new STAR_Motor(-1.57, false);
    m4 = new STAR_Motor(-1.57, false);
  }

  // Uses the current pole and the supplied target position to calculate the joints' global angles
  // Positions that are too far away will result in an outreached leg pointing towards the target
  void calcRotations(Vector3D pos) {
    // Step 1: Shoulder roll and yaw calculation
    theta1 = atan2f(pos.y, pos.x);

    Vector3D projectedPlane = Vector3D(pos.x, pos.y, 0).normalize();
    Vector3D up = Vector3D(0, 0, 1);
    Vector3D projectedX = up.cross(projectedPlane);

    Vector2D poleProjection = pole.project(projectedX, up);

    theta2 = atan2f(poleProjection.y, poleProjection.x);

    // Step 2: Shoulder pitch and knee pitch calculation
    Vector3D currentPosition = Vector3D(l2, 0, d1).rotate(up, theta1);

    Vector3D chainPlaneY = up.rotate(projectedPlane, (theta2 - (PI / 2.0f)));
    Vector3D chainPlaneX = projectedPlane;

    Vector2D currentPos2D = currentPosition.project(chainPlaneX, chainPlaneY);

    Vector2D pos2D = pos.project(chainPlaneX, chainPlaneY);

    pos2D = pos2D.subtract(currentPos2D);

    if (pos2D.magnitude() > (l3 + l4)) {
      theta3 = atan2(pos2D.y, pos2D.x);
      theta4 = 0;

      return;
    }

    float d = ((pos2D.x * pos2D.x) + (pos2D.y * pos2D.y) - (l3 * l3) - (l4 * l4)) / (2.0f * l3 * l4);

    d = std::clamp(d, (float)-1, (float)1);

    theta4 = atan2f(sqrtf(1.0f - (d * d)), d);

    theta3 = atan2f(pos2D.y, pos2D.x) - atan2f(l4 * sqrtf(1.0f - (d * d)), l3 + (l4 * d));
  }

  // Converts an angle (in radians) to a digital angle value for the PCA9685 controller
  // Angles are limited to between 0 and PI radians (0 - 180 degrees)
  int angleToDigital(float angle) {
    float theta = std::clamp(angle, (float)0, (float)3.14159);

    return (int)((theta * RANGE_FACTOR) + 84);
  }

  // Sends the current joint rotations to the PCA9685 controller
  void applyRotations() {
    Serial.printf("Setting motor angles...\n");
    m1->setAngle(theta1);
    m2->setAngle(theta2);
    m3->setAngle(theta3);
    m4->setAngle(theta4);

    Serial.printf("Sending signals...\n");
    controller->Servo(joint1_index, angleToDigital(m1->currentAngle));
    controller->Servo(joint2_index, angleToDigital(m2->currentAngle));
    controller->Servo(joint3_index, angleToDigital(m3->currentAngle));
    controller->Servo(joint4_index, angleToDigital(m4->currentAngle));
  }

  // Commands the leg to position its end at the specified target position
  void targetLeg(Vector3D target) {
    calcRotations(target);
    Serial.printf("Calculated Angles | T1: %.3f, T2: %.3f, T3: %.3f, T4: %.3f\n", theta1, theta2, theta3, theta4);

    applyRotations();
    Serial.printf("Adjusted Angles | T1: %.3f, T2: %.3f, T3: %.3f, T4: %.3f\n", m1->currentAngle, m2->currentAngle, m3->currentAngle, m4->currentAngle);
  }

  ~STAR_Leg() {
    delete m1;
    delete m2;
    delete m3;
    delete m4;
  }
};