
/*
 * Encoder-based distance, turning, and waypoint motion routines.
 */

/**
 * Drive a specified distance, optionally stopping when a tag is detected.
 *
 * @param distanceCm Distance in centimeters
 * @param scanForTags true to stop when a new tag is detected
 * @return Detected tag ID, or -1 when no tag is detected
 */
int driveDistance(float distanceCm, bool scanForTags) {
  long target = lround(distanceCm * TICKS_PER_CM);

  if (target == 0) {
    return -1;
  }

  long targetTicks = abs(target);
  long sumStart = enc_l.read() + enc_r.read();

  const long minSpeed = 500;
  const long maxSpeed = 1250;

  long rampTicks = targetTicks / 5;

  if (rampTicks < 1) {
    rampTicks = 1;
  }

  unsigned long startTime = millis();
  unsigned long lastPrint = startTime;

  long previousL = enc_l.read();
  long previousR = enc_r.read();

  resetPID();

  int foundTag = -1;
  unsigned long lastTagCheck = millis();

  while (true) {
    long moved = abs(
      ((enc_l.read() + enc_r.read()) - sumStart) / 2
    );

    if (moved >= targetTicks) {
      break;
    }

    long speed;

    if (moved < rampTicks) {
      speed = map(
        moved,
        0,
        rampTicks,
        minSpeed,
        maxSpeed
      );
    } else if (moved < targetTicks - rampTicks) {
      speed = maxSpeed;
    } else {
      long remaining = targetTicks - moved;

      speed = map(
        remaining,
        0,
        rampTicks,
        minSpeed,
        maxSpeed
      );
    }

    speed = constrain(speed, minSpeed, maxSpeed);

    if (target < 0) {
      speed = -speed;
    }

    updatePID(speed, speed, false);

    if (scanForTags && millis() - lastTagCheck >= 100) {
      lastTagCheck = millis();
      foundTag = newTagInView();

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

    unsigned long now = millis();
    unsigned long dt = now - lastPrint;

    if (dt >= 100) {
      long currentL = enc_l.read();
      long currentR = enc_r.read();

      float actualL = (currentL - previousL) * 1000.0 / dt;
      float actualR = (currentR - previousR) * 1000.0 / dt;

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

/**
 * Rotate the robot by a specified angle.
 *
 * Positive angles rotate counterclockwise; negative angles rotate clockwise.
 *
 * @param angle_deg Angle in degrees
 */
void rotateCCW(int angle_deg) {
  long target = lround(
    abs(radians(angle_deg)) * (TRACK_WIDTH_CM / 2.0) * TICKS_PER_CM);

  if (target == 0) {
    return;
  }

  long startL = enc_l.read();
  long startR = enc_r.read();

  const long minSpeed = 200;
  const long maxSpeed = 1000;

  long rampTicks = target / 5;

  if (rampTicks < 1) {
    rampTicks = 1;
  }

  resetPID();

  while (true) {
    long moved =
      (abs(enc_l.read() - startL) + abs(enc_r.read() - startR)) / 2;

    if (moved >= target) {
      break;
    }

    long speed;

    if (moved < rampTicks) {
      speed = map(
        moved,
        0,
        rampTicks,
        minSpeed,
        maxSpeed
      );
    } else if (moved < target - rampTicks) {
      speed = maxSpeed;
    } else {
      long remaining = target - moved;

      speed = map(
        remaining,
        0,
        rampTicks,
        minSpeed,
        maxSpeed
      );
    }

    speed = constrain(speed, minSpeed, maxSpeed);

    if (angle_deg < 0) {
      speed = -speed;
    }

    updatePID(-speed, speed, false);
  }

  motorHalt(LMOTOR);
  motorHalt(RMOTOR);
  resetPID();
}

// Drive a fixed distance at a constant speed.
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

  resetPID();

  while (true) {
    long moved = abs(
      ((enc_l.read() + enc_r.read()) - sumStart) / 2
    );

    if (moved >= targetTicks) {
      break;
    }

    updatePID(speed, speed, false);

    unsigned long now = millis();
    unsigned long dt = now - lastPrint;

    if (dt >= 100) {
      long currentL = enc_l.read();
      long currentR = enc_r.read();

      float actualL = (currentL - previousL) * 1000.0 / dt;
      float actualR = (currentR - previousR) * 1000.0 / dt;

      previousL = currentL;
      previousR = currentR;
      lastPrint = now;
    }
  }

  motorHalt(LMOTOR);
  motorHalt(RMOTOR);
  resetPID();
}

/**
 * Drive to an (x, y) waypoint using odometry.
 *
 * @param x Target X position in centimeters
 * @param y Target Y position in centimeters
 * @param scanForTags true to stop if a tag is detected while driving
 * @return Detected tag ID, or -1 if the waypoint is reached without detection
 */
int driveToXY(float x, float y, bool scanForTags) {
  if (x < 0 || x > 150 || y < 0 || y > 150) {
    Serial.println("Waypoint outside the 150 x 150 cm square");
    return -1;
  }

  printPose();
  updateOdometry();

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

  if (distance > 25.0f || abs(turnDegrees) > 3.0f) {
    rotateCCW(round(turnDegrees));
  }

  int foundTag = driveDistance(distance, scanForTags);

  if (foundTag > 0) {
    return foundTag;
  }

  if (!scanForTags) {
    delay(500);
  }

  printPose();
  return -1;
}

// Print the current odometry pose to the serial monitor.
void printPose() {
  Serial.print("x: ");
  Serial.print(robot_pose.x);
  Serial.print(", y: ");
  Serial.print(robot_pose.y);
  Serial.print(", theta: ");
  Serial.println(degrees(robot_pose.theta));
}