#include <Arduino.h>
#include "udsu.h"
#include "uDSU_Math.h"
#include "uDSU_Biquad.h"

// Helper function to print Q14 fixed-point values as floating point numbers
void printQ14(const char* label, int16_t q14_val) {
  float float_val = (float)q14_val / 16384.0f;
  Serial.print(label);
  Serial.print(": Raw = ");
  Serial.print(q14_val);
  Serial.print(" | Float = ");
  Serial.println(float_val, 4);
}

// Helper function to print angle values (-32768 to 32767 mapping to -180 to +180 deg)
void printAngle(const char* label, int16_t angle_q15) {
  float degrees = ((float)angle_q15 / 32768.0f) * 180.0f;
  Serial.print(label);
  Serial.print(": Raw = ");
  Serial.print(angle_q15);
  Serial.print(" | Deg = ");
  Serial.println(degrees, 2);
}

int16_t sin_out, cos_out;

void setup() {
  Serial.begin(115200);
  while (!Serial)
    ;
  dsu_init(DSU_MM_FAST);
  pinMode(13, OUTPUT);
  DDRB |= (1 << DDB4);
  Serial.println(F("\n=========================================="));
  Serial.println(F("    uDSU DSP Math Library Verification    "));
  Serial.println(F("==========================================\n"));

  // 1. Initialize uDSU Hardware
  uDSU_Math::begin();

  // --------------------------------------------------
  // TEST 1: Fixed-Point Sine & Cosine (Q14 Format)
  // --------------------------------------------------
  Serial.println(F("--- Test 1: Q14 Sin / Cos Polynomial ---"));

  // Angle = 0 deg
  printQ14("sin(0 deg)   ", uDSU_Math::sin_q14(0));
  printQ14("cos(0 deg)   ", uDSU_Math::cos_q14(0));

  // Angle = 45 deg (8192 in full-scale angle units)
  printQ14("sin(45 deg)  ", uDSU_Math::sin_q14(8192));
  printQ14("cos(45 deg)  ", uDSU_Math::cos_q14(8192));

  // Angle = 90 deg (16384 in full-scale angle units)
  printQ14("sin(90 deg)  ", uDSU_Math::sin_q14(16384));
  printQ14("cos(90 deg)  ", uDSU_Math::cos_q14(16384));
  Serial.println();

  // --------------------------------------------------
  // TEST 2: CORDIC Simultaneous Sin & Cos
  // --------------------------------------------------
  Serial.println(F("--- Test 2: CORDIC Sin/Cos ---"));
  //int16_t sin_out, cos_out;

  // Compute CORDIC for 30 degrees (~5461 in angle units)
  uDSU_Math::sincos_cordic(5461, &sin_out, &cos_out);
  printQ14("CORDIC sin(30 deg)", sin_out);
  printQ14("CORDIC cos(30 deg)", cos_out);
  Serial.println();

  // --------------------------------------------------
  // TEST 3: CORDIC atan2 & Hypotenuse / Magnitude
  // --------------------------------------------------
  Serial.println(F("--- Test 3: CORDIC atan2 & Hypot ---"));

  // Test vector: x = 1.0 (16384 in Q14), y = 1.0 (16384 in Q14)
  int16_t x = 16384;
  int16_t y = 16384;

  int16_t angle_res = uDSU_Math::atan2_cordic(y, x);
  uint16_t mag_res = uDSU_Math::hypot_cordic(y, x);

  printAngle("atan2(1.0, 1.0) expected 45 deg ", angle_res);
  printQ14("hypot(1.0, 1.0) expected 1.414  ", mag_res);
  Serial.println();

  // --------------------------------------------------
  // TEST 4: 32-bit Integer Square Root
  // --------------------------------------------------
  Serial.println(F("--- Test 4: Hardware-Accelerated sqrt32 ---"));
  uint32_t val1 = 65536UL;       // sqrt(65536) = 256
  uint32_t val2 = 2000000000UL;  // sqrt(2000000000) = 44721

  Serial.print("sqrt32(65536)      = ");
  Serial.println(uDSU_Math::sqrt32(val1));

  Serial.print("sqrt32(2000000000) = ");
  Serial.println(uDSU_Math::sqrt32(val2));
  Serial.println();

  // --------------------------------------------------
  // TEST 5: Direct Integration with uDSU_Biquad
  // --------------------------------------------------
  Serial.println(F("--- Test 5: Integrated Math -> Biquad ---"));

  // Simple pass-through unity filter: b0 = 16384 (1.0 in Q14)
  uDSU_Biquad filter(16384, 0, 0, 0, 0, 14);
  filter.begin(false);  // Hardware initialized already[cite: 3]

  // Generate 45 deg Q14 sine wave sample and update filter
  int16_t sin_sample = uDSU_Math::sin_q14(8192);
  int16_t filtered_output = filter.update(sin_sample);

  printQ14("Generated Sin input ", sin_sample);
  printQ14("Biquad Filter output", filtered_output);

  Serial.println(F("\n=========================================="));
  Serial.println(F("            Tests Completed               "));
  Serial.println(F("=========================================="));
}

int16_t result, resultsin, resultcos;
void loop() {
  // Empty loop
  //PINB |= (1 << PB4);
  
  //digitalWrite(13, 1);
  //delay(10);
  //digitalWrite(13, 0);
  //delay(10);
while(1){
  for (int16_t i = 1; i < 100; i++) {
    //
    //digitalWrite(13, 1);
    PINB |= (1 << PB5);
    
    //uDSU_Math::sincos_cordic(i, &resultsin, &resultcos);
     resultsin = uDSU_Math::sin_q14(i);
     resultcos = uDSU_Math::cos_q14(i);
//digitalWrite(13, 0);

    result = resultsin + resultcos;
    PINB |= (1 << PB5);
    //
    
  }
  result = 0;
}
  //delay(100);
  //Serial.println(result);

  //PINB |= (1 << PB4);
}