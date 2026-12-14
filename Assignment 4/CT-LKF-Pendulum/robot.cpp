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
  const bool USE_WHEEL_ENCODER = false;  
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
    measurements(1) = getPendulumAngle();
    CorrectionUpdate(measurements, _xhat, _Phat, _nu, _S);     // do the correction step -> update _xhat, _Phat, _nu, _S

    // // Useful outputs to QRC for assignment questions
    // writeValue(1, _xhat(0));
    // writeValue(2, _xhat(1));
    // writeValue(3, _xhat(2));
    // writeValue(3, _Phat(0,0));
    // writeValue(4, _Phat(1,0));
    // writeValue(4, _Phat(1,0));
    // writeValue(6, _Phat(1,1));
    // writeValue(7, _Phat(2,0));
    // writeValue(7, _Phat(2,1));
    // writeValue(9, _Phat(2,2));
    // writeValue(10, measurements(0));
    // writeValue(11, measurements(1));
  }

  if(controlEnabled()) {  // (Button 0) // only do this if controller is enabled (triggered by pushing 'Button 0' in QRoboticsCenter)

    // --- EXPERIMENT 1 (Question 3): Feedforward traject ---
    // Zet hier // voor zodra je Experiment 2 (Question 4: LQR) start    
    // Compute the feedforward input of the cart
    // The feedforward is here returned by the built-in trajectory: trajectory.v()
    desiredVelocityCart(0) = trajectory.v();  //desired forward velocity of the cart (in m/s)
    // The trajectory must be started by pushing 'Button 2' in QRoboticsCenter, otherwise will return zeros
    // after any experiment the trajectory must be reset pushing 'Button 3' in QRoboticsCenter
    //
    // apply the static transformation between velocity of the cart and velocity of the motors
    desiredVelocityMotorA = desiredVelocityCart(0) / WHEEL_RADIUS;        // calculate the angular velocity of the motor A using desiredVelocityCart
    desiredVelocityMotorB = desiredVelocityCart(0) / WHEEL_RADIUS;       // calculate the angular velocity of the motor B using desiredVelocityCart


    // //  --- EXPERIMENT 2 (Question 4): Position LQR + Feedforward ---
    // // Haal // weg bij deze regels (en zet // bij desiredVelocityCart(0) = trajectory.v();)
    // // step reference in the desired pendulum mass position
    // Matrix<1> ref;
    // ref.Fill(0.0f);
    // ref(0)= readValue(0);         // r [m] - use channel 0 to provide the step reference
    //
    // // State feedback controller
    // float arrayKfb[1][3] = { { 0.0f, 0.0f, 0.0f } }; // <-- Vul [K1, K2, K3] uit MATLAB dlqr in    
    //
    // // Compute feedback signal ufb = -Kfb*x
    // Matrix<1, 3> Kfb = arrayKfb;
    // Matrix<1> ufb = -Kfb * _xhat;
    //
    // // Feedforward controller
    // float arrayKff[1][1] = { { 0.0f } };           // <-- Vul K1 uit MATLAB dlqr in    
    // Matrix<1, 1> Kff = arrayKff;
    // Matrix<1> uff = Kff*ref;
    //
    // // Compute the control action u = uff + ufb
    // desiredVelocityCart = uff(0) + ufb(0);  // desired forward velocity of the cart from the feedforward and state feedback controller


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
  // Geef in QRC labels P11, P12, P13, P22, P23, P33, x1, x2, x3, y1, y2 aan kanalen 1..11
  // zodat KalmanExperiment.createfromQRC45() ze direct kan inlezen.
  writeValue(0,  desiredVelocityCart(0));
  writeValue(1,  _Phat(0,0));
  writeValue(2,  _Phat(0,1));
  writeValue(3,  _Phat(0,2));
  writeValue(4,  _Phat(1,1));
  writeValue(5,  _Phat(1,2));
  writeValue(6,  _Phat(2,2));
  writeValue(7,  _xhat(0));
  writeValue(8,  _xhat(1));
  writeValue(9,  _xhat(2));
  writeValue(10, measurements(0));
  writeValue(11, measurements(1));

  // // Send useful outputs to QRC
  // // to check functioning of trajectory and feedforward
  // writeValue(0, trajectory.v());
  // writeValue(1, trajectory.X());
  // writeValue(2, trajectory.hasMeasurements());
  // writeValue(3, getSpeedMotorA());
  // writeValue(4, getSpeedMotorB());
  // writeValue(5, volt_A);
  // writeValue(6, volt_B);

  // // Useful outputs to QRC for assignment questions
  // writeValue(1, _xhat(0));
  // writeValue(2, _xhat(1));
  // writeValue(3, _xhat(2));
  // writeValue(3, _Phat(0,0));
  // writeValue(4, _Phat(1,0));
  // writeValue(4, _Phat(1,0));
  // writeValue(6, _Phat(1,1));
  // writeValue(7, _Phat(2,0));
  // writeValue(7, _Phat(2,1));
  // writeValue(9, _Phat(2,2));
  // writeValue(10, measurements(0));
  // writeValue(11, measurements(1));

  //triggers the trajectory to return the next values during the next cycle
  trajectory.update();
}

void Robot::resetController(){
  // Set all errors and control signals in the memory back to 0
  integral_error_A = 0.0f;
  integral_error_B = 0.0f;
}

void Robot::resetKalmanFilter() {
  // UNCOMMENT AND MODIFY LINES BELOW TO IMPLEMENT THE RESET OF THE KALMAN FILTER
  // Initialize state covariance matrix
  _Phat.Fill(0);       // Initialize the covariance matrix
  _Phat(0,0) = 1e-4f;      // Fill the initial covariance matrix, you can change this according to your experiments
  _Phat(1,1) = 1e-4f;
  _Phat(2,2) = 1e-4f;

  // Initialize state estimate
  _xhat(0) = 0.0f;       // Change this according to your experiments
  _xhat(1) = 0.0f;
  _xhat(2) = 0.0f;

  // Reset innovation and its covariance matrix
  _S.Fill(0.0f);
  _nu.Fill(0.0f);
}

bool Robot::controlEnabled() {
  return _button_states[0];       // The control is enabled if the state of button 0 is true
}

bool Robot::KalmanFilterEnabled() {
  return _button_states[1];
}

void Robot::button0callback() {
  if(toggleButton(0)) {           // Switches the state of button 0 and checks if the new state is true
    resetController();
    message("Controller reset and enabled.");    // Display a message in the status bar of QRoboticsCenter
  }
  else {
    message("Control disabled.");
  }
}

void Robot::button1callback() {
  if(toggleButton(1)){
      resetKalmanFilter();            // Reset the Kalman filter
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
