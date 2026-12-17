/*
 * TME 441 - Milestone 4
 * Autonomous block collection robot.
 *
 * Authors: Noah, Sarah, and Nick
 * Version: 2026
 */

#include <Stepper.h>
#include <Servo.h>
#include <Encoder.h>
#include "motor_control.h"
#include "HUSKYLENS.h"

HUSKYLENS cam;

const int restAngle = 125;
const int liftAngle = 25;
const float rotations = 3.5;

volatile bool swPressed = false;
extern int numRemoved;

Stepper stm(2048, 22, 26, 24, 28);
Servo svm;

int driveDistance(float distanceCm, bool scanForTags = false);
int driveToXY(float x, float y, bool scanForTags = false);

int main() {
  init();
  initMotors();
  Serial.begin(115200);
  Serial3.begin(9600);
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

  int pendingTag = -1;
  int waypoint = 0;
  const int sweep[][2] = {
    {30, 25},
    {30, 125},
    {75, 125},
    {75, 25},
    {120, 25},
    {120, 125}
  };
  const int sweepCount = sizeof(sweep) / sizeof(sweep[0]);

  while (true) {
    const bool foundWhileDriving = pendingTag > 0;
    int id = foundWhileDriving ? pendingTag : newTagInView();
    pendingTag = -1;

    if (id > 0) {
      Serial.println("Block Found");

      if (!foundWhileDriving) {
        delay(500);
      }

      int removedBefore = numRemoved;
      collectBlock(id);

      if (numRemoved == removedBefore) {
        Serial.println("Retrying same tag");
        delay(150);
        collectBlock(id);
      }

      if (numRemoved >= 4) {
        break;
      }
    }

    pendingTag = driveToXY(
      sweep[waypoint][0],
      sweep[waypoint][1],
      true
    );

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
}

/**
 * Clamp and raise a detected block.
 */
void pickupBlock() {
  servoLift(restAngle);
  stepperMove(-rotations);
  delay(500);
  servoLift(liftAngle);
  delay(500);
}

/**
 * Release a block and lower the lift.
 */
void dropBlock() {
  stepperMove(rotations);
  delay(500);
  servoLift(restAngle);
}