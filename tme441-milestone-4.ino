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
const float rotations = 3.5; //

volatile bool swPressed = false;
extern int numRemoved;  // Defined in blocks.ino (count of blocks removed)

Stepper stm(2048, 22, 26, 24, 28);
Servo svm;

int driveDistance(float distanceCm, bool scanForTags = false);
int driveToXY(float x, float y, bool scanForTags = false);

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

//AI Gen code that sweep the area in search of blocks and collects them until 4 blocks are collected
int pendingTag = -1;  // ID of a tag we are currently trying to collect, or -1 if none
int waypoint = 0;
const int sweep[][2] = {
  {30, 25},    // Start of left lane
  {30, 125},   // Drive up the left lane
  {75, 125},   // Cross to the middle lane
  {75, 25},    // Drive down the middle lane
  {120, 25},   // Cross to the right lane
  {120, 125}   // Drive up the right lane
};
const int sweepCount = sizeof(sweep) / sizeof(sweep[0]);


while (true) {
  // Block identify: grab any block we haven't removed yet (blocks.ino)
  const bool foundWhileDriving = pendingTag > 0;
  int id = foundWhileDriving ? pendingTag : newTagInView();
  pendingTag = -1;
  if (id > 0) {
    Serial.println("Block Found");
    if (!foundWhileDriving) {
    delay(500);
  }
    int removedBefore = numRemoved; //handles if block is lost
    collectBlock(id);

if (numRemoved == removedBefore) {
  Serial.println("Retrying same tag");
  delay(150);
  collectBlock(id);
}

    if (numRemoved >= 4) break;
    //if (numRemoved > removedBefore) continue; Uncomment for milestone 4 extra credit
}

  pendingTag = driveToXY(sweep[waypoint][0], sweep[waypoint][1], true);

  if (pendingTag <= 0) {
    waypoint++;
if (waypoint >= sweepCount) {
  Serial.println("Sweep complete. Returning home.");
  break;
}
  }
}
returnHome();

while (true) {}
  
  delay(500);
}// end of main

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