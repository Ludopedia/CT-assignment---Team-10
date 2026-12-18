#include "state_estimator.h"

void PredictionUpdate(const Matrix<1> &u, Matrix<1> &xhat) {
  Matrix<1,1> A;
  A(0, 0) = 1.0f;
  Matrix<1,1> B;
  B(0, 0) = 0.01f;

  // Evaluate discrete-time system dynamics
  xhat = A*xhat + B*u;
}

void CorrectionUpdate(const Matrix<1> &y, Matrix<1> &xhat, Matrix<1> &nu, float L_val) {
  Matrix<1,1> C;
  C(0, 0) = -1.0f;

  // Compute innovation
  nu = y - C*xhat;

  // Set estimator gain
  Matrix<1,1> L;
  L(0, 0) = L_val;

  // Compute corrected system state estimate
  xhat += L * nu;
}