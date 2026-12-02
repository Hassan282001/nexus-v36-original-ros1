//
// File: sign.cpp
//
// MATLAB Coder version            : 4.0
// C/C++ source code generated on  : 04-Nov-2021 10:52:05
//

// Include Files
#include "common.h"

// Function Definitions

//
// Arguments    : double *x
// Return Type  : void
//
void b_sign(double *x)
{
  if (*x < 0.0) {
    *x = -1.0;
  } else if (*x > 0.0) {
    *x = 1.0;
  } else {
    if (*x == 0.0) {
      *x = 0.0;
    }
  }
}

//
// File trailer for sign.cpp
//
// [EOF]
//
