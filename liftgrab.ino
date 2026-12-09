// //Drive function that navigates the robot 
// // void driveFunction() {
// //   Serial.println("Measuring distance");

// //   float distance = rangeToFind();

// //   Serial.println(distance);

// //   driveDistance(distance);

// //   Serial.println("Drive complete");

// //   delay(1000);
// // }
// // //Negative values close the jaws
// // //Positive values open the jaws
// int detectObject() {
//   float distance = rangeToFind();

//   if (distance < 10) {
//     Serial.println("Object detected");
//     return true;

//   } else {
//     Serial.println("No object detected");
//     return false;
//   }
// }

// void stepperMove(float rotations) {
//   int steps = round(rotations * 2048);

//   stm.setSpeed(16);
//   stm.step(steps);

//   delay(1000);
// }

// //Lifts the jaws using the servo motor
// void servoLift(int targetAngle) {
//   int currentAngle = svm.read();

//   while (currentAngle != targetAngle) {
//     if (currentAngle < targetAngle) {
//       currentAngle++;
//     } else {
//       currentAngle--;
//     }

//     svm.write(currentAngle);
//     delay(50);
//   }

//   delay(1000);
// }

// /**
//  * Take 10 range measurements and return the average without the lowest and highest values.
//  * @return Average distance in centimeters
//  */
// float rangeToFind() {
//   float distances[10]; //changed from int to float for accuracy

//   for (int i = 0; i < 10; i++) {
//     distances[i] = rangeToTarget();
//     delay(50);
//   }

//   // Sort the measurements from smallest to largest
//   for (int i = 0; i < 10 - 1; i++) {
//     for (int j = i + 1; j < 10; j++) {
//       if (distances[j] < distances[i]) {
//         float temp = distances[i];
//         distances[i] = distances[j];
//         distances[j] = temp;
//       }
//     }
//   }

//   // Exclude the minimum and maximum values, then average the remaining 8
//   float sum = 0;
//   for (int i = 1; i < 9; i++) {
//     sum += distances[i];
//   }
//   return sum / 8.0;
// }

// /*******************************************************************************
//  * Helper functions
//  *******************************************************************************/
// /**
//  * Home a stepper motor by rotating until the limit switch is triggered,
//  * then backing off slightly to release the switch and establish a known start position.
//  * 
//  * @param s1 The stepper motor object to home
//  * @param SWITCH_PIN The pin number connected to the limit switch
//  */
// void findStepperHome(Stepper s1, int SWITCH_PIN) {

//   s1.setSpeed(10);  // Set speed to 10 RPM

//   // Initialize the limit switch
//   pinMode(SWITCH_PIN, INPUT_PULLUP);
//   attachInterrupt(digitalPinToInterrupt(SWITCH_PIN), toggleSwitch, FALLING);

//   while (!swPressed) {
//     s1.step(5);  // Rotate by a small increment
//   }

//   s1.step(-10);  // Reverse a small amount to unpress the switch

//   // Detach the interrupt to prevent further triggering
//   detachInterrupt(digitalPinToInterrupt(SWITCH_PIN));
// }

// // Interrupt to toggle limit switch
// void toggleSwitch() {
//   swPressed = true;
// }

// /**
//  * Measure range to target with ultrasonic sensor
//  * @return Range to target in centimeters
//  */
// float rangeToTarget() { //changed to float
//   const int TRIG = 47;  // Purple Wire Pin connected to the ultrasonic sensor TRIG
//   const int ECHO = 45;  // Pin connected to the ultrasonic sensor ECHO

//   pinMode(TRIG, OUTPUT);
//   pinMode(ECHO, INPUT);

//   // Send trigger pulse
//   digitalWrite(TRIG, HIGH);
//   delayMicroseconds(15);
//   digitalWrite(TRIG, LOW);

//   // Measure echo pulse
//   long dt = pulseIn(ECHO, HIGH);

//   return dt / 58;  // Estimate range to target
// }

/* liftgrab.ino
 *  Grabbing, lifting and releasing blocks for Milestone 4.
 *
 *  How to use it from the approach code:
 *    while driving toward the block:
 *      if (blockInJaws()) { stop the motors; grabBlock(); }
 *    at the drop-off:
 *      releaseBlock();
 *
 *  Jaw convention (stepper): negative = close, positive = open.
 *  Assumes the jaws start OPEN and the lift starts DOWN.
 */
 
// ---- Tune on the real robot ----
const float GRAB_DIST_CM = 6.0;  // Ultrasonic reading with a block sitting in the open jaws
const int   HITS_NEEDED  = 3;    // Consecutive close readings before saying "ready"
 
int closeHits = 0;  // Running count for blockInJaws()
 
/* Call this repeatedly while approaching.
 * Returns true once the block has been within GRAB_DIST_CM
 * for HITS_NEEDED readings in a row (filters out noise).
 */
bool blockInJaws() {
  float d = rangeToTarget();
 
  if (d > 0 && d <= GRAB_DIST_CM) {
    closeHits++;
  } else {
    closeHits = 0;
  }
 
  if (closeHits >= HITS_NEEDED) {
    closeHits = 0;  // Reset for the next block
    return true;
  }
  return false;
}
 
// Close the jaws, then lift (block flips by gravity)
void grabBlock() {
  stepperMove(-rotations);  // Clamp
  delay(300);
  servoLift(liftAngle);     // Lift
}
 
// Lower the lift and open the jaws
void releaseBlock() {
  servoLift(restAngle);
  stepperMove(rotations);   // Open
}
 
void stepperMove(float rotations) {
  int steps = round(rotations * 2048);
 
  stm.setSpeed(16);
  stm.step(steps);
 
  delay(500);
}
 
// Move the servo slowly to the target angle
void servoLift(int targetAngle) {
  int currentAngle = svm.read();
 
  while (currentAngle != targetAngle) {
    if (currentAngle < targetAngle) {
      currentAngle++;
    } else {
      currentAngle--;
    }
 
    svm.write(currentAngle);
    delay(20);
  }
 
  delay(300);
}
 
/* Single ultrasonic reading.
 *
 * @return range in cm, or -1 if no echo
 */
float rangeToTarget() {
  const int TRIG = 47;
  const int ECHO = 45;
 
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);
 
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
 
  // 25 ms timeout. Without it pulseIn blocks for 1 s on a miss
  // and returns 0, which looked like "block at 0 cm".
  long dt = pulseIn(ECHO, HIGH, 25000);
 
  if (dt == 0) {
    return -1;
  }
  return dt / 58.0;
}
 
/* Average of 10 readings without the min and max.
 * Use this once to measure GRAB_DIST_CM with a block in the jaws.
 */
float rangeToFind() {
  float distances[10];
 
  for (int i = 0; i < 10; i++) {
    distances[i] = rangeToTarget();
    delay(50);
  }
 
  for (int i = 0; i < 9; i++) {
    for (int j = i + 1; j < 10; j++) {
      if (distances[j] < distances[i]) {
        float temp = distances[i];
        distances[i] = distances[j];
        distances[j] = temp;
      }
    }
  }
 
  float sum = 0;
  for (int i = 1; i < 9; i++) {
    sum += distances[i];
  }
  return sum / 8.0;
}
 
/*******************************************************************************
 * Helper functions
 *******************************************************************************/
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
 
void toggleSwitch() {
  swPressed = true;
}
 void openClawsMax() {
  stepperMove(rotations);   // Open 
 }