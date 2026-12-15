#include "scap_adaptive_math.h"

#include <math.h>
#include <string.h>

bool ScapAdaptiveMath_Accumulate(scap_adaptive_information_t *state, const float phi[4], float y,
                                 float weight)
{
  if (!isfinite(y) || !isfinite(weight) || weight <= 0.0f)
  {
    return false;
  }
  /* Validate the entire update before mutating retained information. */
  for (unsigned i = 0u; i < 4u; ++i)
  {
    if (!isfinite(phi[i]) || !isfinite(state->rhs[i] + weight * phi[i] * y))
    {
      return false;
    }
    for (unsigned j = 0u; j < 4u; ++j)
    {
      if (!isfinite(phi[j]) || !isfinite(state->information[i][j] + weight * phi[i] * phi[j]))
      {
        return false;
      }
    }
  }
  for (unsigned i = 0u; i < 4u; ++i)
  {
    state->rhs[i] += weight * phi[i] * y;
    for (unsigned j = 0u; j < 4u; ++j)
    {
      state->information[i][j] += weight * phi[i] * phi[j];
    }
  }
  return true;
}

bool ScapAdaptiveMath_Solve(const float matrix[4][4], const float rhs[4], float solution[4])
{
  float lower[4][4] = {{0.0f}};
  float candidate[4];
  float scale = 0.0f;
  for (unsigned i = 0u; i < 4u; ++i)
  {
    if (!isfinite(rhs[i]))
      return false;
    scale = fmaxf(scale, matrix[i][i]);
    for (unsigned j = 0u; j < 4u; ++j)
    {
      if (!isfinite(matrix[i][j]) ||
          fabsf(matrix[i][j] - matrix[j][i]) > 1e-5f * fmaxf(1.0f, fabsf(matrix[i][j])))
        return false;
    }
  }
  if (!(scale > 0.0f))
    return false;
  /* Cholesky for the regularized positive-definite information matrix.
   * A weak/nonpositive pivot rejects the candidate; output remains untouched. */
  for (unsigned i = 0u; i < 4u; ++i)
  {
    for (unsigned j = 0u; j <= i; ++j)
    {
      float sum = matrix[i][j];
      for (unsigned k = 0u; k < j; ++k)
        sum -= lower[i][k] * lower[j][k];
      if (!isfinite(sum))
        return false;
      if (i == j)
      {
        if (sum <= scale * 1e-7f)
          return false;
        lower[i][j] = sqrtf(sum);
      }
      else
        lower[i][j] = sum / lower[j][j];
    }
    float value = rhs[i];
    for (unsigned k = 0u; k < i; ++k)
      value -= lower[i][k] * candidate[k];
    candidate[i] = value / lower[i][i];
  }
  for (int i = 3; i >= 0; --i)
  {
    float value = candidate[i];
    for (unsigned k = (unsigned)i + 1u; k < 4u; ++k)
      value -= lower[k][i] * candidate[k];
    candidate[i] = value / lower[i][i];
    if (!isfinite(candidate[i]))
      return false;
  }
  memcpy(solution, candidate, sizeof(candidate));
  return true;
}

bool ScapAdaptiveMath_Inverse(float a0, float b0, float gain, float offset, float *a, float *b)
{
  if (!isfinite(a0) || !isfinite(b0) || b0 == 0.0f || !isfinite(gain) || gain < 0.8f ||
      gain > 1.2f || !isfinite(offset) || fabsf(offset) > 1.5f)
    return false;
  const float next_b = b0 / gain;
  const float next_a = a0 - next_b * offset;
  if (!isfinite(next_a) || !isfinite(next_b))
    return false;
  *a = next_a;
  *b = next_b;
  return true;
}
