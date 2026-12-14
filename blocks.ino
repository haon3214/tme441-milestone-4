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

// AI Gen code: Drive to the block, pick it up, drop it off, and remember it's done
void collectBlock(int id) {
  if (driveToTag(id) == 1) {
    driveUltrasonic();
    pickupBlock();
    dropOff();
    removedIds[numRemoved++] = id;
  }
}

void dropOff() {
  const float arenaSize = 150.0f;
  const float outsideCm = 0.0f;

  updateOdometry();
  float x = robot_pose.x;
  float y = robot_pose.y;

  float edgeDistance = x;  // Left edge
  float exitHeading = PI;

  if (arenaSize - x < edgeDistance) {  // Right edge
    edgeDistance = arenaSize - x;
    exitHeading = 0.0f;
  }

  if (y < edgeDistance) {  // Bottom edge
    edgeDistance = y;
    exitHeading = -PI / 2.0f;
  }

  if (arenaSize - y < edgeDistance) {  // Top edge
    edgeDistance = arenaSize - y;
    exitHeading = PI / 2.0f;
  }

  float turn = exitHeading - robot_pose.theta;
  turn = atan2(sin(turn), cos(turn));
  rotateCCW(round(degrees(turn)));

  float travel = max(0.0f, edgeDistance) + outsideCm;
  driveDistance(travel);
  dropBlock();
  driveDistance(-travel);
}

// Carry the block to the drop-off spot and set it down extra milestone
// void dropOff() {
//   driveToXY(RETURN_X, RETURN_Y);
//   dropBlock();
//   driveDistance(-15);  // Back away so the jaws clear the block
// }

// Return to start position and heading
void returnHome() {
  driveToXY(0, 0);
  float turn = atan2(-sin(robot_pose.theta), cos(robot_pose.theta));  // Shortest way back to 0
  rotateCCW(round(degrees(turn)));
}
