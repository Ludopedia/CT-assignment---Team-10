/*
 * STATE ESTIMATION AND STATE FEEDBACK CONTROL TEMPLATE
 *
 * This is a template to get you started with the implementation of the state estimation and state feedback control
 * on your own cart.
 * 
 * button0: enable/disable control
 * button1: enable/disable state estimation
 * button2: reinitialize the cart (reset controller and state estimator)
 * button3: simultaneous start (reset and enable both state estimator and controller)
 * 
 * ValueIn0: desired position (m)
 * ValueIn1: state feedback gain K (default 5.0)
 * ValueIn2: estimator gain L (default -0.10)
 * 
 * ValueOut0: voltage motor A (V)
 * ValueOut1: voltage motor B (V)
 * ValueOut2: desired velocity (m/s)
 * ValueOut3: position motor A (rad)
 * ValueOut4: position motor B (rad)
 * ValueOut5: speed motor A (rad/s)
 * ValueOut6: speed motor B (rad/s)
 * ValueOut7: front distance (m)
 * 
 * 3.2a: only pressing button1, wrong position estimation 
 * 3.2b: only pressing button0, postion different from target + comment out [3.2c] part
 * 3.2c: pressing button3 for simultaneous start of estimator and controller (using _xhat) + comment out [3.2b] part
 * 
 */

#include "robot.h"

bool Robot::init() {
  MECOtron::init();
  desired_velocity.Fill(0);
  _xhat(0) = XHAT_INIT;   // Initial guess (startup guess)
  return true;
}

void Robot::control() {
  float volt_A = 0.0f;
  float volt_B = 0.0f;
  desired_velocity.Fill(0);
  float L_val = readValue(2); // Read L from QRC (ValueIn2). Default to -0.10 if empty/invalid.
  if (L_val < -2.5f || L_val >= 0.0f) {
    L_val = -0.10f; 
  }

  // --- State estimation: correction step ---
  if (StateEstimationEnabled()) {
    Matrix<1> distance_measurement;
    distance_measurement(0) = getFrontDistance();
    CorrectionUpdate(distance_measurement, _xhat, _nu, L_val);
  }
  writeValue(8, _xhat(0));
  writeValue(9, _nu(0));

  if (controlEnabled()) {
    float desired_position = readValue(0);       
    if (desired_position < 0.05f || desired_position > 0.3f) { 
      desired_position = 0.15f;
    }
    xref(0) = -desired_position;                 

    // Read K from QRC (ValueIn1). Default to 5.0 if empty/invalid.
    float K_val = readValue(1);
    if (K_val < 0.1f || K_val > 190.0f) {
      K_val = 5.0f; 
    }
    K(0) = K_val;

    // [3.2b - commented out] Direct measurement feedback: x_measured is negative
    // float x_measured = -getFrontDistance(); 
    // desired_velocity(0) = K(0) * (xref(0) - x_measured);

    // [3.2c] State estimate feedback: use estimated position _xhat(0)
    desired_velocity(0) = K(0) * (xref(0) - _xhat(0));

    // --- Velocity controller (PI per wheel) ---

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
  _xhat(0) = XHAT_INIT;   // Initial guess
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

void Robot::button3callback() {
  if (toggleButton(3)) {
    _button_states[1] = 1;
    _button_states[0] = 1;
    resetStateEstimator();
    resetController();
    message("Simultaneous start: estimator and controller reset and enabled.");
  } else {
    _button_states[0] = 0;
    _button_states[1] = 0;
    resetController();
    message("Simultaneous stop: estimator and controller disabled.");
  }
}
