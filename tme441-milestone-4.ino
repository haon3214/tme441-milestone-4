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
const int liftAngle = 25;    // Smaller numbers raise the lift
const float rotations = 3.3; //3

volatile bool swPressed = false;
extern int numRemoved;  // Defined in blocks.ino (count of blocks removed)

Stepper stm(2048, 22, 26, 24, 28);
Servo svm;


int main() {
  init();
  initMotors();
  Serial.begin(115200);
  Serial3.begin(9600);  // HuskyLens
  delay(2000);
    Serial3.begin(9600);
  delay(2000);

  if (!cam.begin(Serial3)) {
    Serial.println("HuskyLens connection failed");
    while (true) {}
  }

  Serial.println("HuskyLens connected");
  cam.writeAlgorithm(ALGORITHM_TAG_RECOGNITION);
  delay(1000);

  svm.attach(52, 500, 2500);
  delay(500);
  cam.writeAlgorithm(ALGORITHM_TAG_RECOGNITION);
  delay(1000);

initOdometry();

int waypoint = 0; // starts at (0,0)

//AI Gen code that drives corner to corner
bool visitedBottomRight = false;
bool visitedTopLeft = false;

while (true) {
  // Block identify: grab any block we haven't removed yet (blocks.ino)
  int id = newTagInView();
  if (id > 0) {
    collectBlock(id);  // drive to it, pick up, drop off, remember it
    if (numRemoved >= 4) break;  // Max 4 blocks, so we're done
    continue;          // look again before moving on
  }

  if (waypoint < 115) {
    waypoint = min(waypoint + 15, 115);
    driveToXY(waypoint, waypoint);  // Diagonal to (115, 115)
  } else if (!visitedBottomRight) {
    driveToXY(135, 0);
    visitedBottomRight = true;
  } else if (!visitedTopLeft) {
    driveToXY(0, 115);
    visitedTopLeft = true;
  } else {
    break;  // Whole route done with no new blocks: pen is clear
  }

  delay(500);
}

returnHome();  // Back to (0, 0) facing the start heading (blocks.ino)
while (true) {}
}  // end of main

//function to lift and grab a block using the stepper and servo motors
void pickupBlock() {
  servoLift(restAngle);
  stepperMove(-rotations);  // Clamp the block
  delay(500);
  servoLift(liftAngle);     // Lift the block
  delay(500);
}
void dropBlock() {
  stepperMove(rotations);   // Release the block
  delay(500);
  servoLift(restAngle);     // Lower the lift
}