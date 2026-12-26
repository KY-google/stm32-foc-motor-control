#include "foc_math.h"
#include <math.h>

#define INV_SQRT3 0.5773502691896258f
#define TWO_PI    6.283185307179586f
#define PI_F      3.141592653589793f

float clampf(float value, float low, float high)
{
    if (value < low)  return low;
    if (value > high) return high;
    return value;
}

alpha_beta_t clarke_transform(float ia, float ib)
{
    alpha_beta_t out;
    out.alpha = ia;
    out.beta  = (ia + 2.0f * ib) * INV_SQRT3;
    return out;
}

dq_t park_transform(alpha_beta_t ab, float sin_theta, float cos_theta)
{
    dq_t out;
    out.d =  ab.alpha * cos_theta + ab.beta * sin_theta;
    out.q = -ab.alpha * sin_theta + ab.beta * cos_theta;
    return out;
}

alpha_beta_t inverse_park_transform(dq_t dq, float sin_theta,
                                    float cos_theta)
{
    alpha_beta_t out;
    out.alpha = dq.d * cos_theta - dq.q * sin_theta;
    out.beta  = dq.d * sin_theta + dq.q * cos_theta;
    return out;
}

float wrap_angle(float angle)
{
    while (angle > PI_F)  angle -= TWO_PI;
    while (angle < -PI_F) angle += TWO_PI;
    return angle;
}
