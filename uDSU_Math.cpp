#include "uDSU_Math.h"

// Pre-computed CORDIC Angles (Mapping full circle: 65536 steps = 360 deg)
// 8192 = 45 deg, 4836 = 26.56 deg, etc.
static const int16_t cordic_angles[14] = {
  8192,  4836,  2555,  1297,
   651,   326,   163,    81,
    41,    20,    10,     5,
     3,     1
};

// CORDIC Gain K ~ 0.6072529 in Q14 (0.6072529 * 16384 = 9949)
#define CORDIC_K_Q14 9949

void uDSU_Math::begin() {
    dsu_init(DSU_MM_FAST);
}

// 32-bit Integer Square Root
uint16_t uDSU_Math::sqrt32(uint32_t x) {
    uint32_t res = 0;
    uint32_t bit = 1UL << 30;

    while (bit > x) {
        bit >>= 2;
    }

    while (bit != 0) {
        if (x >= res + bit) {
            x -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return (uint16_t)res;
}

// Q14 Polynomial Sine (Angle: 8192 = 90 deg, 16384 = 180 deg)
int16_t uDSU_Math::sin_q14(int16_t angle) {
    // Quadrant folding to [-90 deg, +90 deg] -> [-8192, 8192]
    if (angle > 8192) {
        angle = 16384 - angle;
    } else if (angle < -8192) {
        angle = -16384 - angle;
    }

    // Normalize angle to Q14 (-1.0 to +1.0 for -90 to +90 deg)
    int16_t x = angle << 1; 

    // Compute x^2 in Q14 using uDSU hardware square
    int32_t x2_32 = dsu_ssqx1(x);
    int16_t x2 = (int16_t)dsu_ashr3(x2_32, 14);

    // Polynomial approximation: sin(x) ~ x * (1.5708 - 0.6460 * x^2)
    // Q14 constants: A = 25736 (1.5708), B = 10584 (0.6460)
    int32_t term = dsu_smscss1((int32_t)25736 << 14, 10584, x2);
    int16_t poly = (int16_t)dsu_ashr3(term, 14);

    int32_t result = dsu_xmulss(x, poly);
    return (int16_t)dsu_ashr3(result, 14);
}

// Q14 Polynomial Cosine
int16_t uDSU_Math::cos_q14(int16_t angle) {
    return sin_q14(angle + 8192);
}

// CORDIC Sin & Cos (Angle input: 8192 = 90 deg, 16384 = 180 deg)
void uDSU_Math::sincos_cordic(int16_t angle, int16_t *sin_out, int16_t *cos_out) {
    int16_t x = CORDIC_K_Q14;
    int16_t y = 0;
    int16_t z = angle;

    if (z > 8192) {
        z -= 16384;
        x = -x;
    } else if (z < -8192) {
        z += 16384;
        x = -x;
    }

    for (uint8_t i = 0; i < 14; i++) {
        int16_t x_shift = x >> i;
        int16_t y_shift = y >> i;

        if (z >= 0) {
            x = dsu_xsbs(x, y_shift);
            y = dsu_xads(y, x_shift);
            z -= cordic_angles[i];
        } else {
            x = dsu_xads(x, y_shift);
            y = dsu_xsbs(y, x_shift);
            z += cordic_angles[i];
        }
    }

    if (cos_out) *cos_out = x;
    if (sin_out) *sin_out = y;
}

// CORDIC atan2 (Returns angle where 8192 = 90 deg, 16384 = 180 deg)
int16_t uDSU_Math::atan2_cordic(int16_t y, int16_t x) {
    if (x == 0 && y == 0) return 0;

    // Scale inputs down to prevent overflow during additions
    int16_t x_val = x >> 1;
    int16_t y_val = y >> 1;
    int16_t z = 0;

    if (x_val < 0) {
        x_val = -x_val;
        y_val = -y_val;
        z = (y >= 0) ? 16384 : -16384;
    }

    for (uint8_t i = 0; i < 14; i++) {
        int16_t x_shift = x_val >> i;
        int16_t y_shift = y_val >> i;

        if (y_val < 0) {
            x_val = dsu_xsbs(x_val, y_shift);
            y_val = dsu_xads(y_val, x_shift);
            z -= cordic_angles[i];
        } else {
            x_val = dsu_xads(x_val, y_shift);
            y_val = dsu_xsbs(y_val, x_shift);
            z += cordic_angles[i];
        }
    }

    return z;
}

// CORDIC Hypotenuse (Returns Q14 magnitude)
// CORDIC Hypotenuse / Magnitude sqrt(x^2 + y^2)
uint16_t uDSU_Math::hypot_cordic(int16_t y, int16_t x) {
    if (x == 0 && y == 0) return 0;

    // Prescale down by 1 bit to prevent 16-bit signed overflow during CORDIC gain growth
    int16_t x_val = abs(x) >> 1;
    int16_t y_val = abs(y) >> 1;

    for (uint8_t i = 0; i < 14; i++) {
        int16_t x_shift = x_val >> i;
        int16_t y_shift = y_val >> i;

        if (y_val < 0) {
            x_val = dsu_xsbs(x_val, y_shift);
            y_val = dsu_xads(y_val, x_shift);
        } else {
            x_val = dsu_xads(x_val, y_shift);
            y_val = dsu_xsbs(y_val, x_shift);
        }
    }

    // Multiply rotated vector by CORDIC K factor
    int32_t mag = dsu_xmulss(x_val, CORDIC_K_Q14);
    int16_t scaled_mag = (int16_t)dsu_ashr3(mag, 14);

    // Restore prescaled bit
    return (uint16_t)(scaled_mag << 1);
}
