/* TME 441
 * Milestone 4 - Play pen tidying
 *
 * This template includes example code to test your stepper and servo motors.
 * Once you are done testing, you should create your own Arduino sketch and
 * import the rest of your reusable code (motor_control.h and other *.ino files).
 *
 * @author Matthew Ford
 * @version 2026
 */

#include <Stepper.h>
#include <Servo.h>
#include <Encoder.h>
#include <Wire.h>
#include "motor_control.h"
#include "HUSKYLENS.h"

HUSKYLENS cam;

const int restAngle = 125;   // Bigger numbers lower the lift
const int liftAngle = 35;    // Smaller numbers raise the lift
const float rotations = 2.35;

volatile bool swPressed = false;

Stepper stm(2048, 22, 26, 24, 28);
Servo svm;
Servo svm2;

int main() {
  init();
  initMotors();
  Serial.begin(115200);
  delay(2000);

  if (!initCamera()) {
    Serial.println("HuskyLens initialization failed.");
  } else {
    Serial.println("HuskyLens initialized in tag recognition mode.");
    printDetectedTags();
  }

  svm.attach(52, 500, 2500);
  // svm2.attach(53, 500, 2500);

  driveFunction();          // Drive to the block
  servoLift(restAngle);
  stepperMove(-rotations);  // Clamp the block
  delay(500);
  servoLift(liftAngle);     // Lift the block
  delay(500);
  driveDistance(20);        // Drive to the drop-off location
  stepperMove(rotations);   // Release the block
  servoLift(restAngle);     // Lower the lift
}