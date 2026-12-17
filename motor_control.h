#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <Arduino.h>
#include <Encoder.h>

/*
 * Motor configuration, PID control, and odometry helpers.
 */

struct RobotPose {
  float x;
  float y;
  float theta;
  float s;
};

RobotPose robot_pose = {0, 0, 0, 0};

const float TRACK_WIDTH_CM = 16.9;
const float WHEEL_DIAMETER_CM = 8.0;
const float MOTOR_CPR = 48.0;
const float GEAR_RATIO = 34.01;
const float TICKS_PER_CM =
    (MOTOR_CPR * GEAR_RATIO) / (PI * WHEEL_DIAMETER_CM);

#define RMOTOR 0
#define RMOTOR_DIR_A 11
#define RMOTOR_DIR_B 12
#define RMOTOR_SPD 10

#define LMOTOR 1
#define LMOTOR_DIR_A 7
#define LMOTOR_DIR_B 8
#define LMOTOR_SPD 9

const unsigned long PID_INT = 20;
const unsigned long PID_REP_INT = 250;

const float K_P = 0.2;
const float K_I = 0.005;
const float K_D = 0.0;
const long max_err_i = 255 / K_I;

// Left and right wheel encoders.
Encoder enc_l(2, 3);
Encoder enc_r(18, 19);

long last_enc_l = 0;
long last_enc_r = 0;
unsigned long last_pid_time = 0;
unsigned long last_pid_rep_time = 0;
long err_int_l = 0;
long err_int_r = 0;
long last_speed_l = 0;
long last_speed_r = 0;

// Encoder baselines maintained separately from PID speed baselines.
long odo_last_l = 0;
long odo_last_r = 0;

// Configure the motor controller pins.
void initMotors() {
  pinMode(LMOTOR_DIR_A, OUTPUT);
  pinMode(LMOTOR_DIR_B, OUTPUT);
  pinMode(LMOTOR_SPD, OUTPUT);

  pinMode(RMOTOR_DIR_A, OUTPUT);
  pinMode(RMOTOR_DIR_B, OUTPUT);
  pinMode(RMOTOR_SPD, OUTPUT);
}

// Set motor direction and PWM output.
void motorOn(int motor, int speed) {
  if (motor == LMOTOR) {
    digitalWrite(LMOTOR_DIR_A, speed > 0);
    digitalWrite(LMOTOR_DIR_B, speed <= 0);
    analogWrite(LMOTOR_SPD, abs(speed));
  } else if (motor == RMOTOR) {
    digitalWrite(RMOTOR_DIR_A, speed > 0);
    digitalWrite(RMOTOR_DIR_B, speed <= 0);
    analogWrite(RMOTOR_SPD, abs(speed));
  }
}

// Release a motor's output.
void motorHalt(int motor) {
  if (motor == LMOTOR) {
    digitalWrite(LMOTOR_DIR_A, LOW);
    digitalWrite(LMOTOR_DIR_B, LOW);
    digitalWrite(LMOTOR_SPD, HIGH);
  } else if (motor == RMOTOR) {
    digitalWrite(RMOTOR_DIR_A, LOW);
    digitalWrite(RMOTOR_DIR_B, LOW);
    digitalWrite(RMOTOR_SPD, HIGH);
  }
}

// Reset PID integrators and encoder speed baselines.
void resetPID() {
  last_speed_l = 0;
  last_speed_r = 0;
  err_int_l = 0;
  err_int_r = 0;
  last_enc_l = enc_l.read();
  last_enc_r = enc_r.read();
  last_pid_time = millis();
}

// Reset robot position and odometry baselines.
void initOdometry() {
  robot_pose = {0, 0, 0, 0};
  odo_last_l = enc_l.read();
  odo_last_r = enc_r.read();
  resetPID();
}

// Update pose using encoder counts for both wheels.
void updateOdometry(long current_l, long current_r) {
  float left_cm = (current_l - odo_last_l) / TICKS_PER_CM;
  float right_cm = (current_r - odo_last_r) / TICKS_PER_CM;
  odo_last_l = current_l;
  odo_last_r = current_r;

  float distance_cm = (left_cm + right_cm) / 2.0f;
  float delta_theta = (right_cm - left_cm) / TRACK_WIDTH_CM;
  float midpoint_theta = robot_pose.theta + delta_theta / 2.0f;

  robot_pose.x += distance_cm * cos(midpoint_theta);
  robot_pose.y += distance_cm * sin(midpoint_theta);
  robot_pose.theta += delta_theta;
  robot_pose.s += distance_cm;
}

// Update pose using the latest encoder readings.
void updateOdometry() {
  updateOdometry(enc_l.read(), enc_r.read());
}

// Run one PID update and optionally report speed and position data.
void updatePID(long speed_l, long speed_r, bool report) {
  unsigned long now = millis();
  unsigned long elapsed_ms = now - last_pid_time;
  if (elapsed_ms < PID_INT) {
    return;
  }

  long dt = elapsed_ms;
  long current_l = enc_l.read();
  long current_r = enc_r.read();

  long measured_l = (1000L * (current_l - last_enc_l)) / dt;
  long measured_r = (1000L * (current_r - last_enc_r)) / dt;
  long error_l = speed_l - measured_l;
  long error_r = speed_r - measured_r;

  err_int_l = constrain(err_int_l + error_l * dt, -max_err_i, max_err_i);
  err_int_r = constrain(err_int_r + error_r * dt, -max_err_i, max_err_i);

  float output_l = K_P * error_l + K_I * err_int_l
                 + K_D * (measured_l - last_speed_l) / dt;
  float output_r = K_P * error_r + K_I * err_int_r
                 + K_D * (measured_r - last_speed_r) / dt;

  int pwm_l = constrain(output_l, -255.0f, 255.0f);
  int pwm_r = constrain(output_r, -255.0f, 255.0f);

  updateOdometry(current_l, current_r);

  last_enc_l = current_l;
  last_enc_r = current_r;
  last_pid_time = now;
  last_speed_l = measured_l;
  last_speed_r = measured_r;

  motorOn(LMOTOR, pwm_l);
  motorOn(RMOTOR, pwm_r);

  if (report && now - last_pid_rep_time >= PID_REP_INT) {
    Serial.print("time:");
    Serial.print(now);
    Serial.print(", v_meas_l:");
    Serial.print(measured_l);
    Serial.print(", v_meas_r:");
    Serial.print(measured_r);
    Serial.print(", voltage_l:");
    Serial.print(pwm_l);
    Serial.print(", voltage_r:");
    Serial.println(pwm_r);
    Serial.print(", position: x=");
    Serial.print(robot_pose.x);
    Serial.print(", y=");
    Serial.print(robot_pose.y);
    Serial.print(", theta=");
    Serial.println(robot_pose.theta);
    last_pid_rep_time = now;
  }
}

#endif