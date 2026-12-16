/*
 * LINEAR KALMAN FILTER TEMPLATE
 *
 * This is a template to get you started with the implementation of the Kalman filter
 * on your own cart.
 *
 */

#include "robot.h"

namespace {
  // Pas deze wielradius [m] en PI-parameters aan op basis van jullie Assignment 2/3 code
  const float WHEEL_RADIUS = 0.0325f;

  // Discrete PI-coëfficiënten uit Assignment 2 (Tustin, Ts = 0.01 s)
  const float KP_A = 0.7605f;
  const float TI_A = 0.0870f;
  const float KP_B = 0.7886f;
  const float TI_B = 0.0914f;

  const float TS = 0.01f;
  const float MAX_VOLTAGE = 12.0f;

  float integral_error_A = 0.0f;
  float integral_error_B = 0.0f;

  // Zet op false voor Question 3(d) "zonder wielencoder"
  const bool USE_WHEEL_ENCODER = true;  

  // [SAT-TEST] Tijdelijke variabelen om saturatie te meten (verwijder of commenteer na test)
  float sat_test_volt_A = 0.0f;
  float sat_test_flag = 0.0f;
}

bool Robot::init() {
  MECOtron::init(); // Initialize the MECOtron

  desiredVelocityCart(0) = 0.0f;
  return true;
}

void Robot::control() {

  float volt_A = 0.0f;
  float volt_B = 0.0f;
  float desiredVelocityMotorA = 0.0f;
  float desiredVelocityMotorB = 0.0f;
  Matrix<1> desiredVelocityCart;  // control signal
  desiredVelocityCart.Fill(0.0f); //Initialize matrix with zeros
  Matrix<2> measurements;
  measurements.Fill(0.0f); //zelf toegevoegd

  // Kalman filtering - Correction step (Button 1)
  if(KalmanFilterEnabled()) { // only do this if Kalman Filter is enabled (triggered by pushing 'Button 1' in QRoboticsCenter)
    // Correction step
    float x_enc = WHEEL_RADIUS * 0.5f * (getPositionMotorA() + getPositionMotorB());
    measurements(0) = USE_WHEEL_ENCODER ? x_enc : 0.0f; //transform encoders measurement (getPositionMotorA() and getPositionMotorB()) to cart position measurement
    measurements(1) = - getPendulumAngle();
    CorrectionUpdate(measurements, _xhat, _Phat, _nu, _S);     // do the correction step -> update _xhat, _Phat, _nu, _S
  }

  if(controlEnabled()) {  // (Button 0) // only do this if controller is enabled (triggered by pushing 'Button 0' in QRoboticsCenter)

     //  --- EXPERIMENT 2 (Question 4): Position LQR + Feedforward ---
     // step reference in the desired pendulum mass position
     Matrix<1> ref;
     ref.Fill(0.0f);
     ref(0)= readValue(0);         // r [m] - use channel 0 to provide the step reference

     // --- Runtime-tunable LQR gains, read live from QRC channels 1..3 ---
     // Change these three values in QRC while the controller runs; they take
     // effect on the very next control() tick, no recompile needed.
     // NOTE: Kff = Kfb(0) = K1, so channel 1 drives both the feedback and
     //       the feedforward gain.
     float K1 = readValue(1);
     float K2 = readValue(2);
     float K3 = readValue(3);

     // State feedback controller
     float arrayKfb[1][3] = { { K1, K2, K3 } };

     // Compute feedback signal ufb = -Kfb*x
     Matrix<1, 3> Kfb = arrayKfb;
     Matrix<1> ufb = -Kfb * _xhat;

     // Feedforward controller
     float arrayKff[1][1] = { { K1 } };
     Matrix<1, 1> Kff = arrayKff;
     Matrix<1> uff = Kff*ref;

     // Compute the control action u = uff + ufb
     desiredVelocityCart(0) = uff(0) + ufb(0);  // desired forward velocity of the cart from the feedforward and state feedback controller

    desiredVelocityMotorA = desiredVelocityCart(0) / WHEEL_RADIUS;        // calculate the angular velocity of the motor A using desiredVelocityCart
    desiredVelocityMotorB = desiredVelocityCart(0) / WHEEL_RADIUS;       // calculate the angular velocity of the motor B using desiredVelocityCart


    // VELOCITY CONTROLLER
    float speed_A = getSpeedMotorA();
    float speed_B = getSpeedMotorB();

    float error_A = desiredVelocityMotorA - speed_A;
    integral_error_A += error_A * TS;
    volt_A = KP_A * error_A + (KP_A / TI_A) * integral_error_A;
    if (volt_A > MAX_VOLTAGE) {
      volt_A = MAX_VOLTAGE;
      integral_error_A -= error_A * TS;
    } else if (volt_A < -MAX_VOLTAGE) {
      volt_A = -MAX_VOLTAGE;
      integral_error_A -= error_A * TS;
    }

    float error_B = desiredVelocityMotorB - speed_B;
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

    // [SAT-TEST START] ---
    sat_test_volt_A = volt_A;
    bool sat_A = (volt_A >= MAX_VOLTAGE - 1e-4f) || (volt_A <= -MAX_VOLTAGE + 1e-4f);
    bool sat_B = (volt_B >= MAX_VOLTAGE - 1e-4f) || (volt_B <= -MAX_VOLTAGE + 1e-4f);
    sat_test_flag = (sat_A || sat_B) ? 1.0f : 0.0f;
    // [SAT-TEST END] -----
  }
  else {
    desiredVelocityCart(0) = 0.0f;
    integral_error_A = 0.0f;
    integral_error_B = 0.0f;
    setVoltageMotorA(0.0f);
    setVoltageMotorB(0.0f);
  }


  // Kalman filtering - Prediction step (Button 1)
  if(KalmanFilterEnabled()) { // only do this if Kalman Filter is enabled (triggered by pushing 'Button 1' in QRoboticsCenter)
    // Prediction step
    PredictionUpdate(desiredVelocityCart, _xhat, _Phat);                    // do the prediction step -> update _xhat and _Phat
  }


  // Outputs naar QRC (unieke kanalen)
  writeValue(0,  desiredVelocityCart(0));
  writeValue(1,  sat_test_volt_A); // [SAT-TEST] origineel: _Phat(0,0);
  writeValue(2,  sat_test_flag);   // [SAT-TEST] origineel: _Phat(0,1);
  writeValue(3,  _Phat(0,2));
  writeValue(4,  _Phat(1,1));
  writeValue(5,  _Phat(1,2));
  writeValue(6,  _Phat(2,2));
  writeValue(7,  _xhat(0));
  writeValue(8,  _xhat(1));
  writeValue(9,  _xhat(2));
  writeValue(10, measurements(0));
  writeValue(11, measurements(1));

  //triggers the trajectory to return the next values during the next cycle
  trajectory.update();
}

void Robot::resetController(){
  // Set all errors and control signals in the memory back to 0
  integral_error_A = 0.0f;
  integral_error_B = 0.0f;
}

void Robot::resetKalmanFilter() {
  // Initialize state covariance matrix
  _Phat.Fill(0);
  _Phat(0,0) = 1e-4f;
  _Phat(1,1) = 1e-4f;
  _Phat(2,2) = 1e-4f;

  // Initialize state estimate
  _xhat(0) = 0.0f;
  _xhat(1) = 0.0f;
  _xhat(2) = 0.0f;

  // Reset innovation and its covariance matrix
  _S.Fill(0.0f);
  _nu.Fill(0.0f);
}

bool Robot::controlEnabled() {
  return _button_states[0];
}

bool Robot::KalmanFilterEnabled() {
  return _button_states[1];
}

void Robot::button0callback() {
  if(toggleButton(0)) {
    resetController();
    message("Controller reset and enabled.");
  }
  else {
    message("Control disabled.");
  }
}

void Robot::button1callback() {
  if(toggleButton(1)){
      resetKalmanFilter();
      message("Kalman filter reset and enabled.");
  }
  else
  {
    message("Kalman filter disabled.");
  }
}

void Robot::button2callback() {
  if(toggleButton(2)) {
    trajectory.start();
    message("Trajectory started/resumed.");
  } else {
    trajectory.stop();
    message("Trajectory stopped.");
  }
}

void Robot::button3callback() {
     _button_states[2] = 0;
    trajectory.reset();
    message("Trajectory reset.");
}