


int driveDistance(float distanceCm, bool scanForTags) {
  long target = lround(distanceCm * TICKS_PER_CM);

  if (target == 0) {
    return -1;
  }

  long targetTicks = abs(target);
  long sumStart = enc_l.read() + enc_r.read();

  // Desired speeds in encoder ticks per second
  const long minSpeed = 500;
  const long maxSpeed = 1250;

  // Each ramp covers 20% of the total distance
  long rampTicks = targetTicks / 5;

  // Prevent a zero-width ramp
  if (rampTicks < 1) {
    rampTicks = 1;
  }
  // Variables for recording speed and time
  unsigned long startTime = millis();
  unsigned long lastPrint = startTime;

  long previousL = enc_l.read();
  long previousR = enc_r.read();

  // Serial.println("time_ms,target_speed,actual_left,actual_right");

  resetPID();

  int foundTag = -1;
  unsigned long lastTagCheck = millis();

  while (true) {
    // Average encoder movement from the starting position
    long moved = abs(
      ((enc_l.read() + enc_r.read()) - sumStart) / 2);


    // Stop the loop when the target is reached
    if (moved >= targetTicks) {
      break;
    }


    long speed;


    // PHASE 1: ACCELERATE
    if (moved < rampTicks) {
      speed = map(
        moved,
        0,
        rampTicks,
        minSpeed,
        maxSpeed);
    }


    // PHASE 2: CRUISE
    else if (moved < targetTicks - rampTicks) {
      speed = maxSpeed;
    }


    // PHASE 3: DECELERATE
    else {
      long remaining = targetTicks - moved;


      speed = map(
        remaining,
        0,
        rampTicks,
        minSpeed,
        maxSpeed);
    }


    speed = constrain(speed, minSpeed, maxSpeed);


    // Reverse both motors for a negative distance
    if (target < 0) {
      speed = -speed;
    }


    updatePID(speed, speed, false);
      if (scanForTags && millis() - lastTagCheck >= 100) {
      lastTagCheck = millis();
      foundTag = newTagInView();
      //AI gen code to gracfully stop robot
      if (foundTag > 0) {
  const long brakeMs = 120;
  const unsigned long brakeStart = millis();

  for (long elapsed = 0; elapsed < brakeMs;
       elapsed = millis() - brakeStart) {
    long brakeSpeed = speed * (brakeMs - elapsed) / brakeMs;
    updatePID(brakeSpeed, brakeSpeed, false);
  }

  break;
}
}


    // Record data approximately every 100 milliseconds
    unsigned long now = millis();
    unsigned long dt = now - lastPrint;


    if (dt >= 100) {
      long currentL = enc_l.read();
      long currentR = enc_r.read();


      // Actual speed in encoder ticks per second
      float actualL = (currentL - previousL) * 1000.0 / dt;
      float actualR = (currentR - previousR) * 1000.0 / dt;


      // Serial.print(now - startTime);
      // Serial.print(",");
      // Serial.print(speed);
      // Serial.print(",");
      // Serial.print(actualL);
      // Serial.print(",");
      // Serial.println(actualR);


      previousL = currentL;
      previousR = currentR;
      lastPrint = now;
    }
  }


  motorHalt(LMOTOR);
  motorHalt(RMOTOR);
  resetPID();

  return foundTag;
}

/* Rotate the robot by a specified angle.
 *
 * Positive angle = counterclockwise
 * Negative angle = clockwise
 *
 * @param angle_deg Angle in degrees.
 */
void rotateCCW(int angle_deg) {
  long target = lround(
    abs(radians(angle_deg)) * (TRACK_WIDTH_CM / 2.0) * TICKS_PER_CM);


  if (target == 0) {
    return;
  }


  long startL = enc_l.read();
  long startR = enc_r.read();


  // Desired speeds in encoder ticks per second
  const long minSpeed = 200;
  const long maxSpeed = 1000;


  // Each ramp covers 20% of the total turn
  long rampTicks = target / 5;


  // Prevent a zero-width ramp
  if (rampTicks < 1) {
    rampTicks = 1;
  }


  resetPID();


  while (true) {
    // Average distance traveled by the two wheels
    long moved = (abs(enc_l.read() - startL) + abs(enc_r.read() - startR)) / 2;


    // Stop the loop when the target is reached
    if (moved >= target) {
      break;
    }


    long speed;


    // PHASE 1: ACCELERATE
    if (moved < rampTicks) {
      speed = map(
        moved,
        0,
        rampTicks,
        minSpeed,
        maxSpeed);
    }


    // PHASE 2: CRUISE
    else if (moved < target - rampTicks) {
      speed = maxSpeed;
    }


    // PHASE 3: DECELERATE
    else {
      long remaining = target - moved;


      speed = map(
        remaining,
        0,
        rampTicks,
        minSpeed,
        maxSpeed);
    }


    speed = constrain(speed, minSpeed, maxSpeed);


    // Reverse the turn direction for a negative angle
    if (angle_deg < 0) {
      speed = -speed;
    }


    // Wheels move in opposite directions to turn
    updatePID(-speed, speed, false);
  }


  motorHalt(LMOTOR);
  motorHalt(RMOTOR);
  resetPID();
}

//Constant driving mode for comparision
void driveConstant(float distanceCm) {
  long target = lround(distanceCm * TICKS_PER_CM);


  if (target == 0) {
    return;
  }


  long targetTicks = abs(target);
  long sumStart = enc_l.read() + enc_r.read();


  long speed = 1500;


  if (target < 0) {
    speed = -speed;
  }


  unsigned long startTime = millis();
  unsigned long lastPrint = startTime;


  long previousL = enc_l.read();
  long previousR = enc_r.read();


  // Serial.println("time_ms,target_speed,actual_left,actual_right");


  resetPID();


  while (true) {
    long moved = abs(
      ((enc_l.read() + enc_r.read()) - sumStart) / 2);


    if (moved >= targetTicks) {
      break;
    }


    updatePID(speed, speed, false);


    // Record data approximately every 100 milliseconds
    unsigned long now = millis();
    unsigned long dt = now - lastPrint;


    if (dt >= 100) {
      long currentL = enc_l.read();
      long currentR = enc_r.read();


      float actualL = (currentL - previousL) * 1000.0 / dt;
      float actualR = (currentR - previousR) * 1000.0 / dt;


      // Serial.print(now - startTime);
      // Serial.print(",");
      // Serial.print(speed);
      // Serial.print(",");
      // Serial.print(actualL);
      // Serial.print(",");
      // Serial.println(actualR);


      previousL = currentL;
      previousR = currentR;
      lastPrint = now;
    }
  }


  motorHalt(LMOTOR);
  motorHalt(RMOTOR);
  resetPID();
}

// AI Generated function to drive to a given (x,y) position using odometry

int driveToXY(float x, float y, bool scanForTags) {

  if (x < 0 || x > 150 || y < 0 || y > 150) {
    Serial.println("Waypoint outside the 150 x 150 cm square");
    return -1;
  }
printPose();
updateOdometry(); // prevents twitching motion
  float dx = x - robot_pose.x;
  float dy = y - robot_pose.y;
  float distance = sqrt(dx * dx + dy * dy);

  if (distance < 1.0f) {
    return;
  }

  float turn = atan2(dy, dx) - robot_pose.theta;
  while (turn > PI) turn -= TWO_PI;
  while (turn < -PI) turn += TWO_PI;
printPose();
  Serial.print("Rotating ");
  Serial.print(degrees(turn));
  Serial.println(" degrees");
  float turnDegrees = degrees(turn);

  // Skip tiny heading corrections on short search moves.
  if (distance > 25.0f || abs(turnDegrees) > 3.0f) {
    rotateCCW(round(turnDegrees));
  }

  int foundTag = driveDistance(distance, scanForTags);
if (foundTag > 0) return foundTag;
if (!scanForTags){
  delay(500);
}
printPose();
return -1;
}

// Print current pose to the serial monitor
void printPose() {
  Serial.print("x: ");
  Serial.print(robot_pose.x);
  Serial.print(", y: ");
  Serial.print(robot_pose.y);
  Serial.print(", theta: ");
  Serial.println(degrees(robot_pose.theta));
}