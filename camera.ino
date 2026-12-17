/*
 * HuskyLens communication and April-tag measurements.
 * Author: Matthew Ford
 */

struct TagPose {
  int status;
  int range;
  int heading;
};

TagPose rangeAndHeadingToTag(int tag_id);

// Print a HuskyLens result.
void printResult(HUSKYLENSResult result) {
  if (result.command == COMMAND_RETURN_BLOCK) {
    Serial.println(String() + F("Block:xCenter=") + result.xCenter + F(",yCenter=") + result.yCenter + F(",width=") + result.width + F(",height=") + result.height + F(",ID=") + result.ID);
  } else if (result.command == COMMAND_RETURN_ARROW) {
    Serial.println(String() + F("Arrow:xOrigin=") + result.xOrigin + F(",yOrigin=") + result.yOrigin + F(",xTarget=") + result.xTarget + F(",yTarget=") + result.yTarget + F(",ID=") + result.ID);
  } else {
    Serial.println("Object unknown!");
  }
}

/**
 * Get the X coordinate of an object in the HuskyLens view.
 *
 * @param obj_id Target object ID
 * @return X coordinate from 0 to 360, -1 if not found, or -2 on camera error
 */
int getObjCenterX(int obj_id) {
  HUSKYLENSResult result;

  if (!cam.request()) {
    return -2;
  }

  while (cam.available()) {
    result = cam.read();
    if (result.ID == obj_id) {
      return result.xCenter;
    }
  }

  return -1;
}

/**
 * Estimate range to a tag from the tag's apparent height.
 *
 * @param tag_id Target tag ID
 * @return Range in centimeters, -1 if not found, or -2 on camera error
 */
int rangeToTag(int tag_id) {
  TagPose pose = rangeAndHeadingToTag(tag_id);

  if (pose.status != 1) {
    return pose.status;
  }

  return pose.range;
}

/**
 * Get a tag's range and heading from a HuskyLens result.
 *
 * @param tag_id Target tag ID
 * @return Tag position, status, and camera error information
 */
TagPose rangeAndHeadingToTag(int tag_id) {
  TagPose pose = { -1, 0, 0 };

  if (!cam.request()) {
    pose.status = -2;
    return pose;
  }
  while (cam.available()) {
    HUSKYLENSResult result = cam.read();

    if (result.ID == tag_id && result.height > 0) {
      pose.status = 1;
      pose.range = (1615 / result.height) - 5.39;
      pose.heading = (160 - result.xCenter) * 0.136;
      Serial.print("Range: ");
      Serial.print(pose.range);
      Serial.print(" cm, Heading: ");
      Serial.println(pose.heading);
      return pose;
    }
  }

  return pose;
}