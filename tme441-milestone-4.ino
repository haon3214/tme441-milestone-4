/* TME 441
 * Milestone 4
 *
 * This template includes example code to test your stepper and servo motors.
 * Once you are done testing, you should create your own Arduino sketch and
 * import the rest of your reusable code (motor_control.h and other *.ino files).
 *
 * @author Noah, Sarah and Nick
 * @version 2026
 */

#include <Stepper.h>
#include <Servo.h>
#include <Encoder.h>
#include "motor_control.h"
#include "HUSKYLENS.h"

HUSKYLENS cam;

const int restAngle = 125;   // Bigger numbers lower the lift
const int liftAngle = 35;    // Smaller numbers raise the lift
const float rotations = 2.35;

volatile bool swPressed = false;

Stepper stm(2048, 22, 26, 24, 28);
Servo svm;


int main() {
  init();
  initMotors();
  Serial.begin(115200);
  delay(2000);
  svm.attach(52, 500, 2500);
 delay(500);
initOdometry(); // Initilize current POS at (0,0)

const int tags[] = {5, 6, 7, 8, 9, 10, 11, 12 };
const int num_tags = sizeof(tags) / sizeof(tags[0]);

//Drive to tag calls point to tag which spinns robot 
  for (int i = 0; i < num_tags; i++) {
    int result = 0;
    while (result != 1) {  // Retry a tag until it is reached
      delay(1000);


      Serial.print("Navigating to tag: ");
      Serial.println(tags[i]);


      result = driveToTag(tags[i]);
    }
  }

//   driveFunction();          // Drive to the block
//   servoLift(restAngle);
//   stepperMove(-rotations);  // Clamp the block
//   delay(500);
//   servoLift(liftAngle);     // Lift the block
//   delay(500);
//   driveDistance(20);        // Drive to the drop-off location
//   stepperMove(rotations);   // Release the block
//   servoLift(restAngle);     // Lower the lift
}