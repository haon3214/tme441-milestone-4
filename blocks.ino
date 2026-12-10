/* blocks.ino
 *  Remembers which tag IDs are already removed so the robot never goes back
 *  for a block it already cleared.
 */

// Drop-off spot (must be inside 0-150 for driveToXY)
const float RETURN_X = 75.0;
const float RETURN_Y = 5.0;

int removedIds[10];  // Tag IDs already removed
int numRemoved = 0;

bool isRemoved(int id) {
  for (int i = 0; i < numRemoved; i++) {
    if (removedIds[i] == id) return true;
  }
  return false;
}

// Look at one camera frame. Returns the ID of a tag we haven't removed yet,
// or -1 if there isn't one in view.
int newTagInView() {
  if (!cam.request()) return -1;
  while (cam.available()) {
    HUSKYLENSResult r = cam.read();
    if (r.ID > 0 && !isRemoved(r.ID)) return r.ID;
  }
  return -1;
}

// Drive to the block, pick it up, drop it off, and remember it's done
void collectBlock(int id) {
  if (driveToTag(id) == 1) {
    driveUltrasonic();
    pickupBlock();
    dropOff();
    removedIds[numRemoved++] = id;
  }
}

// Carry the block to the drop-off spot and set it down
void dropOff() {
  driveToXY(RETURN_X, RETURN_Y);
  dropBlock();
  driveDistance(-20);  // Back away so the jaws clear the block
}

// Return to start position and heading
void returnHome() {
  driveToXY(0, 0);
  float turn = atan2(-sin(robot_pose.theta), cos(robot_pose.theta));  // Shortest way back to 0
  rotateCCW(round(degrees(turn)));
}
