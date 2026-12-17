/*
 * Camera-guided navigation to April tags.
 * Author: Matthew Ford, 
 */

/**
 * Align with and approach a specified April tag.
 *
 * @param tag_id Target tag ID
 * @return 1 on success, -1 if the tag is lost, or -2 on camera error
 */
int driveToTag(int tag_id) {
  int status;
  int range;

  status = pointToTag(tag_id);
  if (status == -2) {
    return -2;
  }
  if (status == -1) {
    return -1;
  }

  range = rangeToTag(tag_id);
  Serial.print("range is ");
  Serial.println(range);

  if (range < 0) {
    return range;
  }

  if (range > 40) {
    Serial.print("Camera drive command (cm): ");
    Serial.println(range - 30);
    driveDistance(range - 30);
    Serial.println("DONE driving with camera");
  } else {
    Serial.println("Camera drive skipped: range is 40 cm or less");
  }

  delay(400);
  return 1;
}

/**
 * Rotate the robot until it faces a specified April tag.
 *
 * @param tag_id Target tag ID
 * @return 1 on success, -1 if the tag is lost, or -2 on camera error
 */
int pointToTag(int tag_id) {
  unsigned long start_time = millis();

  const long searchSpeed = 220;
  const long minTurnSpeed = 120;
  const float turnK = 15;

  resetPID();
  int missedFrames = 0;

  while (millis() - start_time < 30000) {
    updateOdometry();

    TagPose pose = rangeAndHeadingToTag(tag_id);

    if (pose.status == -2) {
      motorHalt(LMOTOR);
      motorHalt(RMOTOR);
      resetPID();
      return -2;
    }

    if (pose.status != 1) {
      motorHalt(LMOTOR);
      motorHalt(RMOTOR);
      resetPID();

      if (++missedFrames > 40) {
        Serial.println("Tag lost");
        return -1;
      }

      delay(50);
      continue;
    }

    missedFrames = 0;

    if (abs(pose.heading) <= 2) {
      motorHalt(LMOTOR);
      motorHalt(RMOTOR);
      resetPID();

      Serial.println("Tag centered!");
      return 1;
    }

    long turnSpeed = constrain(
      abs(pose.heading) * turnK,
      minTurnSpeed,
      searchSpeed);

    if (pose.heading < 0) {
      turnSpeed = -turnSpeed;
    }

    updatePID(-turnSpeed, turnSpeed, false);
  }

  motorHalt(LMOTOR);
  motorHalt(RMOTOR);
  resetPID();

  return -1;
}
