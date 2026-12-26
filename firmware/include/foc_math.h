/**
 * @file foc_math.h
 * @brief Coordinate transforms for field-oriented control.
 *
 * Conventions (amplitude-invariant Clarke transform):
 *   ialpha = ia
 *   ibeta  = (ia + 2*ib) / sqrt(3)          (ic = -ia - ib)
 *   id     =  ialpha*cos(theta) + ibeta*sin(theta)
 *   iq     = -ialpha*sin(theta) + ibeta*cos(theta)
 * where theta is the electrical rotor angle.  All angles in radians.
 */
#ifndef FOC_MATH_H
#define FOC_MATH_H

typedef struct { float alpha; float beta; } alpha_beta_t;
typedef struct { float d; float q; } dq_t;
typedef struct { float a; float b; float c; } abc_t;

/** Clarke transform from two measured phase currents (ic derived). */
alpha_beta_t clarke_transform(float ia, float ib);

/** Park transform: stationary alpha-beta -> rotating d-q frame. */
dq_t park_transform(alpha_beta_t ab, float sin_theta, float cos_theta);

/** Inverse Park transform: d-q -> alpha-beta. */
alpha_beta_t inverse_park_transform(dq_t dq, float sin_theta,
                                    float cos_theta);

/** Wrap an angle to [-pi, pi]. */
float wrap_angle(float angle);

/** Clamp helper shared by the control modules. */
float clampf(float value, float low, float high);

#endif /* FOC_MATH_H */
