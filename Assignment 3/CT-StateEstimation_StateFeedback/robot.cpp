/*
 * STATE ESTIMATION AND STATE FEEDBACK CONTROL TEMPLATE
 *
 * This is a template to get you started with the implementation of the state estimation and state feedback control
 * on your own cart.
 * TODO: measure wheel radius and fill in the correct value in robot.h
 */

#include "robot.h"

bool Robot::init() {
  MECOtron::init();
  desired_velocity.Fill(0);
  _xhat(0) = -0.15f;   // 15 cm from wall (startup guess)
  return true;
}

void Robot::control() {
  float volt_A = 0.0f;
  float volt_B = 0.0f;
  desired_velocity.Fill(0);

  // --- State estimation: correction step ---
  if (StateEstimationEnabled()) {
    Matrix<1> distance_measurement;
    distance_measurement(0) = getFrontDistance();
    CorrectionUpdate(distance_measurement, _xhat, _nu);
  }
  writeValue(8, _xhat(0));
  writeValue(9, _nu(0));

  if (controlEnabled()) {

    // --- Position controller (state feedback) ---
    float desired_position = readValue(0);       // QRC input: positive distance
    if (desired_position < 0.05f || desired_position > 0.3f) { // safeguard: limit desired position to [5cm, 30cm]
      desired_position = 0.15f;
    }
    xref(0) = -desired_position;                 // internal state x is negative
    K(0)    = 2.0f;                              // [1/s]
    desired_velocity = K * (xref - _xhat);       // output in [m/s]

    // --- Velocity controller (PI per wheel) ---
    float ref_vel_rad = desired_velocity(0) / WHEEL_RADIUS;  // [rad/s]
    float speed_A = getSpeedMotorA();            // [rad/s]
    float speed_B = getSpeedMotorB();            // [rad/s]

    // Motor A
    float error_A = ref_vel_rad - speed_A;
    integral_error_A += error_A * TS;
    volt_A = KP_A * error_A + (KP_A / TI_A) * integral_error_A;
    if (volt_A > MAX_VOLTAGE) {
      volt_A = MAX_VOLTAGE;
      integral_error_A -= error_A * TS;
    } else if (volt_A < -MAX_VOLTAGE) {
      volt_A = -MAX_VOLTAGE;
      integral_error_A -= error_A * TS;
    }

    // Motor B
    float error_B = ref_vel_rad - speed_B;
    integral_error_B += error_B * TS;
    volt_B = KP_B * error_B + (KP_B / TI_B) * integral_error_B;
    if (volt_B > MAX_VOLTAGE) {
      volt_B = MAX_VOLTAGE;
      integral_error_B -= error_B * TS;
    } else if (volt_B < -MAX_VOLTAGE) {
      volt_B = -MAX_VOLTAGE;
      integral_error_B -= error_B * TS;
    }

    setVoltageMotorA(volt_A);
    setVoltageMotorB(volt_B);

  } else {
    desired_velocity(0) = 0.0f;
    integral_error_A = 0.0f;
    integral_error_B = 0.0f;
    setVoltageMotorA(0.0f);
    setVoltageMotorB(0.0f);
  }

  // --- State estimation: prediction step ---
  if (StateEstimationEnabled()) {
    PredictionUpdate(desired_velocity, _xhat);
  }

  // --- Send outputs to QRC ---
  writeValue(0, volt_A);
  writeValue(1, volt_B);
  writeValue(2, desired_velocity(0));
  writeValue(3, getPositionMotorA());
  writeValue(4, getPositionMotorB());
  writeValue(5, getSpeedMotorA());
  writeValue(6, getSpeedMotorB());
  writeValue(7, getFrontDistance());
}

void Robot::resetController() {
  integral_error_A = 0.0f;
  integral_error_B = 0.0f;
}

void Robot::resetStateEstimator() {
  _xhat(0) = -0.15f;   // Initial guess: 15 cm from wall
}

bool Robot::controlEnabled() {
  return _button_states[0];
}

bool Robot::StateEstimationEnabled() {
  return _button_states[1];
}

void Robot::button0callback() {
  if (toggleButton(0)) {
    resetController();
    message("Controller reset and enabled.");
  } else {
    message("Control disabled.");
  }
}

void Robot::button1callback() {
  if (toggleButton(1)) {
    resetStateEstimator();
    message("State estimator reset and enabled.");
  } else {
    message("State estimator disabled.");
  }
}

void Robot::button2callback() {
  init();
  resetController();
  _button_states[0] = 0;
  resetStateEstimator();
  _button_states[1] = 0;
  message("MECOtron reinitialized.");
}