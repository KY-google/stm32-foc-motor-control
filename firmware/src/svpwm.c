#include "svpwm.h"
#include <math.h>

#define SQRT3     1.7320508075688772f
#define INV_SQRT3 0.5773502691896258f

int svpwm_sector(float v_alpha, float v_beta)
{
    /* Sector from the signs of the three phase projections. */
    float va = v_beta;
    float vb = ( SQRT3 * v_alpha - v_beta) * 0.5f;
    float vc = (-SQRT3 * v_alpha - v_beta) * 0.5f;
    int n = (va > 0.0f ? 1 : 0) + (vb > 0.0f ? 2 : 0)
          + (vc > 0.0f ? 4 : 0);
    /* Map sign pattern -> sector (standard SVPWM table). */
    static const int table[8] = { 2, 2, 6, 1, 4, 3, 5, 2 };
    return table[n & 7];
}

svpwm_output_t svpwm_compute(float v_alpha, float v_beta, float vdc)
{
    svpwm_output_t out;
    float limit = vdc * INV_SQRT3;
    float magnitude = sqrtf(v_alpha * v_alpha + v_beta * v_beta);

    out.saturated = 0;
    if (magnitude > limit && magnitude > 0.0f) {
        float scale = limit / magnitude;
        v_alpha *= scale;
        v_beta  *= scale;
        out.saturated = 1;
    }
    out.sector = svpwm_sector(v_alpha, v_beta);

    /* Equivalent min-max injection form of SVPWM: phase voltages
       plus a common-mode offset that centres the three duties.
       This produces identical line voltages to the sector dwell-time
       formulation and guarantees duties inside [0, 1] within the
       linear modulation range. */
    float va = v_alpha;
    float vb = -0.5f * v_alpha + 0.5f * SQRT3 * v_beta;
    float vc = -0.5f * v_alpha - 0.5f * SQRT3 * v_beta;

    float v_max = fmaxf(va, fmaxf(vb, vc));
    float v_min = fminf(va, fminf(vb, vc));
    float offset = -0.5f * (v_max + v_min);

    out.duty_a = clampf(0.5f + (va + offset) / vdc, 0.0f, 1.0f);
    out.duty_b = clampf(0.5f + (vb + offset) / vdc, 0.0f, 1.0f);
    out.duty_c = clampf(0.5f + (vc + offset) / vdc, 0.0f, 1.0f);
    return out;
}
