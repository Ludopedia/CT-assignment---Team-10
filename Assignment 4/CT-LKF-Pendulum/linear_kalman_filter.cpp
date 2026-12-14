#include "linear_kalman_filter.h"
#include <math.h>

void PredictionUpdate(const Matrix<1> &u, Matrix<3> &xhat, Matrix<3,3> &Phat) {
  // UNCOMMENT AND COMPLETE LINES BELOW TO IMPLEMENT PredictionUpdate OF THE LINEAR KALMAN FILTER
  // Define useful constant
  const float L = 0.135f;      //Pendulum length [m]
  // const float c = ?;      //Damping coefficient [Nm/s]
  const float Ts = 0.01f;
  const float g = 9.81f;   //Gravitational acceleration [m/s^2]

  const float wn = sqrtf(g / L);
  const float c_term = cosf(wn * Ts);
  const float s_term = sinf(wn * Ts);

  // Tuning parameter (Q (procesruis covariantie))
  float arrayQ[3][3]{ { 1e-6f,  0,  0},    //Provide here the element values of weight Q
                      { 0,  1e-6f,  0},
                      { 0,  0,  1e-5f}};

  Matrix<3, 3> Q = arrayQ;

  // Compute Jacobian (wrt to states) of system dynamics (A_d,ZOH)
  float arrayJf[3][3]{ { 1.0f, 0.0f, 0.0f },    //Provide here the element values of the Jacobian 
                       { 0.0f, c_term, s_term / (L * wn) },
                       { 0.0f, -L * wn * s_term,   c_term } };
  Matrix<3, 3> Ad = arrayJf;

  // Computer Jacobian (wrt to inputs) of system dynamcs (B_d,ZOH)
  float arrayf[3][1]{{ Ts }, //Provide here the element values of the Jacobian
                     { -s_term /(L*wn) },
                     { 1.0f - c_term }};
  Matrix<3, 1> Bd = arrayf;
  //xhat = arrayf;    //state prediction is equal to the nonlinear dynamics calculated in arrayf
  xhat = Ad*xhat + Bd*u;    // state prediction is equal to the evaluation of the linearized system dynamics

  // Update state covariance: P = APAt + Q, with A equal to the Jacobian of system dynamics
  Phat = Ad * Phat * Ad.Transpose() + Q;
}

void CorrectionUpdate(const Matrix<2> &y, Matrix<3> &xhat, Matrix<3,3> &Phat, Matrix<2> &nu, Matrix<2,2> &S) {
  // UNCOMMENT AND COMPLETE LINES BELOW TO IMPLEMENT CorrectionUpdate OF THE LINEAR KALMAN FILTER
  // Tuning parameter (R (meetruis covariantie voor [x_meting, theta_meting]))
   float arrayR[2][2]{{1e-6f, 0},    //Provide here the element values of weight R
                     {0, 1e-5f}};
  //   float arrayR[2][2] = { {1e9f, 0.0f}, //ZONDER WIELENCODER
     //                  {0.0f, 1e-5f} };
  Matrix<2, 2> R = arrayR;

  // System C-matrix - Compute Jacobian of measurement equation
   float arrayJh[2][3]{{1.0f, 0.0f, 0.0f}, //Provide here the element values of the Jacobian of measurement equation
                      {0.0f, 1.0f, 0.0f}};
  //   float arrayJh[2][3] = { {0.0f, 0.0f, 0.0f}, //ZONDER WIELENCODER
  //                      {0.0f, 1.0f, 0.0f} };
  Matrix<2,3> Cd = arrayJh;

  // Evaluate measurement equation
  Matrix<2> h = Cd*xhat;

  // Compute innovation
  nu = y - h;

  // Compute innovation covariance
  S = Cd * Phat * Cd.Transpose() + R;

  // Compute optimal Kalman filter gain
  Matrix<3,2> L = Phat * Cd.Transpose() * S.Inverse();

  // Compute corrected system state estimate
  xhat += L * nu;

  // Compute corrected state estimate covariance
  Phat -= L * Cd * Phat;
}