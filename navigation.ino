/* navigation.ino
*  Functions for navigating the robot to April tags using the HuskyLens camera
*
*  @author Matthew Ford
*/


/* Find and approach the specified April tag
*
*  @param tag_id ID number of the desired tag
*  @return 
*     1 = Success
*    -1 = Searched unsuccessfully for a tag for 20 sec
*    -2 = Other error, or lost connection with HuskyLens
*/
int driveToTag(int tag_id) {

  int status;
  int range;

  status = pointToTag(tag_id);  // First search
  if (status == -2) { return -2; }
  if (status == -1) { return -1; }

  // Check range to tag
  range = rangeToTag(tag_id);
  Serial.print("range is ");
  Serial.println(range);
  // AI generated Code to drive to a tag using the range from the camera, handles distance issues
  if (range < 0) {
  return range;  // Pass the camera error back to main()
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

  // driveWithCorrection(tag_id);  //AI function listed at bottom
  return 1; //tag found
}

/* Rotate robot to point to the specified April tag
*
*  @param tag_id ID number of the desired tag
*  @return
*     1 = Success
*    -1 = Search unsuccessfully for 20 sec
*    -2 = Other error, or lost connection with HuskyLens
*/

//Replaced pointToTag with version that is compatable with rangeAndHeadingToTag
//This version should move smoothely
int pointToTag(int tag_id) {

  unsigned long start_time = millis();

  const long searchSpeed = 220; //lowered to reduce whiplash
  const long minTurnSpeed = 120; //Increased to assist heading
  const float turnK = 15;  //reduced from 35 to reduce whiplash

  resetPID();
  int missedFrames = 0;
  while (millis() - start_time < 30000) {
    updateOdometry();  // Keep (x, y, theta) current

    TagPose pose = rangeAndHeadingToTag(tag_id);

    if (pose.status == -2) {
      motorHalt(LMOTOR);
      motorHalt(RMOTOR);
      resetPID();
      return -2;
    }

    // Tag not found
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
   

    // Tag centered within 2 degrees
    if (abs(pose.heading) <= 2) {
      motorHalt(LMOTOR);
      motorHalt(RMOTOR);
      resetPID();

      Serial.println("Tag centered!");
      return 1;
    }

    // Gradually reduce rotation speed near center
    long turnSpeed = constrain(
      abs(pose.heading) * turnK,
      minTurnSpeed,
      searchSpeed);

    // Positive heading = counterclockwise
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
