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

//AI Gen code that drives corner to corner
int waypoint = 0;
int searchLeg = 0;


while (true) {
  // Block identify: grab any block we haven't removed yet (blocks.ino)
  int id = newTagInView();
  if (id > 0) {
    Serial.println("Block Found");
    delay(500);

    int removedBefore = numRemoved; //handles if block is lost
    collectBlock(id);

if (numRemoved == removedBefore) {
  Serial.println("Retrying same tag");
  delay(150);
  collectBlock(id);
}

    if (numRemoved >= 4) break;
    if (numRemoved > removedBefore) continue;
}

  // Go up the left lane, down the middle, then up the right.
    // Each lane has six waypoints spaced 20 cm apart.
    int lane = waypoint / 6;
    int step = waypoint % 6;

    int x = 30 + 45 * lane;
    int y = (lane == 1) ? 125 - 20 * step : 25 + 20 * step;

    driveToXY(x, y);
    waypoint = (waypoint + 1) % 18;
    delay(500);
  }

returnHome();  // Back to (0, 0) facing the start heading (blocks.ino)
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