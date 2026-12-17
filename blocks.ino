/*
 * Block tracking and collection routines.
 *
 * This file stores removed April-tag IDs, locates uncollected blocks,
 * transports collected blocks to the nearest arena edge, and returns
 * the robot to the starting position.
 */

int removedIds[10];
int numRemoved = 0;

/**
 * Check whether a tag ID has already been removed.
 *
 * @param id April-tag ID to check
 * @return true if the tag is in the removed-ID list
 */
bool isRemoved(int id) {
  for (int i = 0; i < numRemoved; i++) {
    if (removedIds[i] == id) {
      return true;
    }
  }

  return false;
}

/**
 * Look at one HuskyLens frame for an uncollected April tag.
 *
 * @return The first unremoved tag ID, or -1 if no matching tag is visible
 */
int newTagInView() {
  if (!cam.request()) {
    return -1;
  }

  while (cam.available()) {
    HUSKYLENSResult r = cam.read();

    if (r.ID > 0 && !isRemoved(r.ID)) {
      return r.ID;
    }
  }

  return -1;
}

/**
 * Drive to a tag, collect the block, and record the successful removal.
 *
 * @param id April-tag ID for the block
 */
void collectBlock(int id) {
  if (driveToTag(id) == 1) {
    driveUltrasonic();
    pickupBlock();
    dropOff();
    removedIds[numRemoved++] = id;
  }
}

/**
 * Deliver the carried block to the nearest arena edge.
 *
 * The robot determines the closest edge from odometry, turns toward it,
 * exits the arena, releases the block, and backs away from the drop-off.
 */
void dropOff() {
  const float arenaSize = 150.0f;
  const float outsideCm = 0.0f;

  updateOdometry();

  float x = robot_pose.x;
  float y = robot_pose.y;

  float edgeDistance = x;
  float exitHeading = PI;

  if (arenaSize - x < edgeDistance) {
    edgeDistance = arenaSize - x;
    exitHeading = 0.0f;
  }

  if (y < edgeDistance) {
    edgeDistance = y;
    exitHeading = -PI / 2.0f;
  }

  if (arenaSize - y < edgeDistance) {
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

/**
 * Return to the origin and align with the starting heading.
 */
void returnHome() {
  driveToXY(0, 0);

  float turn = atan2(-sin(robot_pose.theta), cos(robot_pose.theta));
  rotateCCW(round(degrees(turn)));
}
