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

//Drives to middle while looking for a tagged cube of any number
int tagID = 9; //initilize to 0 then assing later
int waypoint = 0; // starts at (0,0)


//AI Gen code that drives corner to corner
bool visitedBottomRight = false;
bool visitedTopLeft = false;

while (true) {
  if (!cam.request()) {
    delay(100);
    continue;  // Retry if the camera request fails
  }

  if (cam.available()) {
    break;
  }

  if (waypoint < 115) {
    waypoint = min(waypoint + 15, 115);
    driveToXY(waypoint, waypoint);  // Diagonal to (115, 115)
  } else if (!visitedBottomRight) {
    driveToXY(115, 25);
    visitedBottomRight = true;
  } else if (!visitedTopLeft) {
    driveToXY(25, 115);
    visitedTopLeft = true;
  } else {
    driveToXY(0, 0);
    waypoint = 0;
    visitedBottomRight = false;
    visitedTopLeft = false;
  }

  delay(500);
}
 //drive using husky lens to stop 40 cm from block in navigation.ino
if (driveToTag(tagID) == 1) {
  Serial.println("Tag found, driving to block");
  delay(500);
  Serial.println("Driving to block using ultrasonic");
  driveUltrasonic(); //drive to block using ultrasonic in liftgrab.ino
  delay(500);
  Serial.println("ultra done");
}
pickupBlock(); //pickup block using liftgrab.ino
driveToXY(75, 5); //drive back to start using odometry in driving.ino
dropBlock(); //drop block using liftgrab.ino
}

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