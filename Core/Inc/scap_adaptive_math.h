#ifndef SCAP_ADAPTIVE_MATH_H
#define SCAP_ADAPTIVE_MATH_H

#include <stdbool.h>

/* Fixed-size numerical kernels for the future slow-task learner. No HAL,
 * allocation, GPIO, calibration publication or NVM access. */
typedef struct
{
  float information[4][4];
  float rhs[4];
} scap_adaptive_information_t;

bool ScapAdaptiveMath_Accumulate(scap_adaptive_information_t *state, const float phi[4], float y,
                                 float weight);
bool ScapAdaptiveMath_Solve(const float matrix[4][4], const float rhs[4], float solution[4]);
bool ScapAdaptiveMath_Inverse(float a0, float b0, float gain, float offset, float *a, float *b);

#endif /* SCAP_ADAPTIVE_MATH_H */
