#ifndef SE_SF_H
#define SE_SF_H

#include <BasicLinearAlgebra.h>
using namespace BLA;
#include "mecotron.h"

// Add 'float L_val' to the end of the argument list
void PredictionUpdate(const Matrix<1> &u, Matrix<1> &xhat);
void CorrectionUpdate(const Matrix<1> &y, Matrix<1> &xhat, Matrix<1> &nu, float L_val);

#endif // SE_SF_H