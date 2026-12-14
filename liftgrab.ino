

//Drive function that navigates the robot using ultrasonic sensor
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
//Negative values close the jaws
//Positive values open the jaws
void stepperMove(float rotations) {
  int steps = round(rotations * 2048);

  stm.setSpeed(12);
  stm.step(steps);

  delay(100);
}


//Lifts the jaws using the servo motor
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
 * Take 10 range measurements and return the average without the lowest and highest values.
 * @return Average distance in centimeters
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

  // A zero result triggers the 30 cm fallback in driveUltrasonic().
  return validCount > 0 ? sum / validCount : 0.0f;
}


/*******************************************************************************
 * Helper functions
 *******************************************************************************/
/**
 * Home a stepper motor by rotating until the limit switch is triggered,
 * then backing off slightly to release the switch and establish a known start position.
 * 
 * @param s1 The stepper motor object to home
 * @param SWITCH_PIN The pin number connected to the limit switch
 */
void findStepperHome(Stepper s1, int SWITCH_PIN) {

  s1.setSpeed(10);  // Set speed to 10 RPM

  // Initialize the limit switch
  pinMode(SWITCH_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(SWITCH_PIN), toggleSwitch, FALLING);

  while (!swPressed) {
    s1.step(5);  // Rotate by a small increment
  }

  s1.step(-10);  // Reverse a small amount to unpress the switch

  // Detach the interrupt to prevent further triggering
  detachInterrupt(digitalPinToInterrupt(SWITCH_PIN));
}

// Interrupt to toggle limit switch
void toggleSwitch() {
  swPressed = true;
}

/**
 * Measure range to target with ultrasonic sensor
 * @return Range to target in centimeters
 */
float rangeToTarget() { //changed to float
  const int TRIG = 47;  // Purple Wire Pin connected to the ultrasonic sensor TRIG
  const int ECHO = 45;  // Pin connected to the ultrasonic sensor ECHO

  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  // Send trigger pulse
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(15);
  digitalWrite(TRIG, LOW);

  // Measure echo pulse
  long dt = pulseIn(ECHO, HIGH);

  return dt / 58;  // Estimate range to target
}