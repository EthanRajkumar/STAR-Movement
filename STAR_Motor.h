// Handles the calibration per each motor, mapping from global angle to local angle
class STAR_Motor {
public:
  float offset;
  bool isReversed;
  float currentAngle = 0;

  STAR_Motor(float in_offset = 0, bool in_isReversed = false) {
    offset = in_offset;
    isReversed = in_isReversed;
  }

  // Convert from global to local angle using calibration
  void setAngle(float theta) {
    float target = theta;

    if (isReversed)
      target = 3.14159f - target;

    target -= offset;

    currentAngle = target;
  }
};