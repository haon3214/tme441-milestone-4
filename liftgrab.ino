
/*
 * Lift, grab, and ultrasonic sensing routines.
 */

// Approach the target using the ultrasonic sensor.
void driveUltrasonic() {
  Serial.println("Measuring ultrasonic distance");
  float distance = rangeToFind();

  Serial.print("Filtered ultrasonic distance (cm): ");
  Serial.println(distance);

  if (distance <= 0.0f) {
    Serial.println("Starting 30 cm fallback");
    driveDistance(30.0f);
    Serial.println("Done with 30 cm fallback");
  } else if (distance > 6.0f) {
    Serial.print("Ultrasonic drive command (cm): ");
    Serial.println(distance - 6.0f);
    driveDistance(distance - 6.0f);
    Serial.println("Done driving with ultrasonic");
  } else {
    Serial.println("Already within 12 cm");
  }

  delay(400);
}
// Negative rotations close the jaws; positive rotations open them.
void stepperMove(float rotations) {
  int steps = round(rotations * 2048);

  stm.setSpeed(12);
  stm.step(steps);

  delay(100);
}

// Move the lift servo gradually to the target angle.
void servoLift(int targetAngle) {
  int currentAngle = svm.read();

  while (currentAngle != targetAngle) {
    if (currentAngle < targetAngle) {
      currentAngle++;
    } else {
      currentAngle--;
    }

    svm.write(currentAngle);
    delay(50);
  }

  delay(100);
}

/**
 * Take multiple ultrasonic measurements and return the average valid range.
 *
 * @return Average distance in centimeters, or 0 if no valid reading is obtained
 */
float rangeToFind() {
  float sum = 0.0f;
  int validCount = 0;

  for (int i = 0; i < 10; i++) {
    float distance = rangeToTarget();
    Serial.println(distance);

    if (distance > 0.0f && distance <= 40.0f) {
      sum += distance;
      validCount++;
    }

    delay(50);
  }

  Serial.print("Accepted ultrasonic readings: ");
  Serial.println(validCount);

  return validCount > 0 ? sum / validCount : 0.0f;
}

/**
 * Rotate a stepper until its limit switch triggers, then release the switch.
 *
 * @param s1 Stepper motor to home
 * @param SWITCH_PIN Limit-switch pin
 */
void findStepperHome(Stepper s1, int SWITCH_PIN) {
  s1.setSpeed(10);

  pinMode(SWITCH_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(SWITCH_PIN), toggleSwitch, FALLING);

  while (!swPressed) {
    s1.step(5);
  }

  s1.step(-10);
  detachInterrupt(digitalPinToInterrupt(SWITCH_PIN));
}

// Set the limit-switch state when the interrupt occurs.
void toggleSwitch() {
  swPressed = true;
}

/**
 * Measure range to the target with the ultrasonic sensor.
 *
 * @return Range in centimeters
 */
float rangeToTarget() {
  const int TRIG = 47;
  const int ECHO = 45;

  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  digitalWrite(TRIG, HIGH);
  delayMicroseconds(15);
  digitalWrite(TRIG, LOW);

  long dt = pulseIn(ECHO, HIGH);

  return dt / 58;
}