#ifndef __UDSU_MATH_H__
#define __UDSU_MATH_H__

#include <Arduino.h>
#include "udsu.h"

// Angle representations: [-32768, 32767] maps to [-PI, PI)
// Trigonometric outputs: Q14 fixed-point [-16384, 16384] mapping [-1.0, 1.0)

class uDSU_Math {
  public:
    // Initialize uDSU hardware
    static void begin();

    // Fixed-point 32-bit Integer Square Root
    static uint16_t sqrt32(uint32_t x);

    // Q14 Polynomial Sine and Cosine (1.0 = 16384)
    // Matches uDSU_Biquad native Q14 scaling
    static int16_t sin_q14(int16_t angle);
    static int16_t cos_q14(int16_t angle);

    // CORDIC Simultaneous Sin & Cos (Outputs Q14)
    static void sincos_cordic(int16_t angle, int16_t *sin_out, int16_t *cos_out);

    // CORDIC Arc Tangent (atan2)
    // Returns angle in range [-32768, 32767] mapping [-PI, PI)
    static int16_t atan2_cordic(int16_t y, int16_t x);

    // CORDIC Hypotenuse / Magnitude sqrt(x^2 + y^2)
    static uint16_t hypot_cordic(int16_t y, int16_t x);
};

#endif
