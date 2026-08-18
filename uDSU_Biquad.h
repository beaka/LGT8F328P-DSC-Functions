//=====================================================================
//  uDSU_Biquad - hardware-accelerated biquad (2nd order IIR) filter
//                for the LGT8F328P uDSU
//=====================================================================
#ifndef __UDSU_BIQUAD_H__
#define __UDSU_BIQUAD_H__

#include <Arduino.h>
#include "udsu.h"

class uDSU_Biquad {
  public:
    uDSU_Biquad(int16_t b0, int16_t b1, int16_t b2,
                int16_t a1, int16_t a2, uint8_t shift = 14);

    void begin(bool initDSU = true);
    void reset();
    int16_t update(int16_t x0);

  private:
    int16_t _b0, _b1, _b2, _a1, _a2;
    uint8_t _shift;
    int16_t _x1, _x2;  
    int16_t _y1, _y2;  
};

class uDSU_BiquadCascade {
  public:
    uDSU_BiquadCascade(uDSU_Biquad *sections, uint8_t numSections);

    void begin(bool initDSU = true);
    void reset();
    int16_t update(int16_t x0);

  private:
    uDSU_Biquad *_sections;
    uint8_t _numSections;
};

#endif
