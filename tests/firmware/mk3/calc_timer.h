// The arithmetic of speed_lookuptable.h, which is written in assembler and with 16-bit addresses there.
#pragma once
extern const uint16_t speed_lookuptable_fast[256][2], speed_lookuptable_slow[256][2];
static inline uint16_t MUL8x16R8(uint8_t x, uint16_t y) { return (uint32_t(x) * y + 128) >> 8; }
static inline uint16_t MUL24x24R24(uint32_t x, uint32_t y) {
  const uint32_t a1 = x & 255, b1 = x >> 8 & 255, c1 = x >> 16 & 255, a2 = y & 255, b2 = y >> 8 & 255, c2 = y >> 16 & 255;
  const uint32_t sum = (a1 * b2 >> 8) + a1 * c2 + b1 * b2 + c1 * a2 + (b1 * a2 >> 8) + ((b1 * c2 + c1 * b2) << 8) + ((c1 * c2 & 255) << 16);
  return (sum + 128) >> 8;
}
static inline uint16_t calc_timer(uint16_t step_rate, uint8_t &step_loops) {
  uint16_t timer;
  if (step_rate > MAX_STEP_FREQUENCY) step_rate = MAX_STEP_FREQUENCY;
  if (step_rate > 20000) { step_rate = (step_rate >> 2) & 0x3fff; step_loops = 4; }
  else if (step_rate > 10000) { step_rate = (step_rate >> 1) & 0x7fff; step_loops = 2; }
  else step_loops = 1;
  if (step_rate < (F_CPU / 500000)) step_rate = (F_CPU / 500000);
  step_rate -= (F_CPU / 500000);
  if (step_rate >= (8 * 256)) { const uint16_t *t = speed_lookuptable_fast[uint8_t(step_rate >> 8)]; timer = t[0] - MUL8x16R8(step_rate & 255, t[1]); }
  else { const uint16_t *t = speed_lookuptable_slow[step_rate >> 3]; timer = t[0]; timer -= uint16_t(t[1] * uint8_t(step_rate & 7)) >> 3; }
  if (timer < 100) timer = 100;
  return timer;
}
