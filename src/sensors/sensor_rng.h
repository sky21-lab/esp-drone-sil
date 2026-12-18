#pragma once

#include <math.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint64_t state;
  bool hasSpare;
  float spare;
} sensorRng_t;

static inline void sensorRngSeed(sensorRng_t *rng, uint64_t seed) {
  rng->state = (seed != 0) ? seed : 0x9E3779B97F4A7C15ULL;
  rng->hasSpare = false;
  rng->spare = 0.0f;
}

static inline uint64_t sensorRngNextU64(sensorRng_t *rng) {
  uint64_t x = rng->state;
  x ^= x >> 12;
  x ^= x << 25;
  x ^= x >> 27;
  rng->state = x;
  return x * 0x2545F4914F6CDD1DULL;
}

static inline float sensorRngUniform01(sensorRng_t *rng) {
  uint64_t u = sensorRngNextU64(rng) >> 11;
  return (float)((double)u * (1.0 / 9007199254740992.0));
}

static inline float sensorRngNormal(sensorRng_t *rng) {
  if (rng->hasSpare) {
    rng->hasSpare = false;
    return rng->spare;
  }
  float u1 = sensorRngUniform01(rng);
  float u2 = sensorRngUniform01(rng);
  if (u1 < 1e-7f) u1 = 1e-7f;
  float mag = sqrtf(-2.0f * logf(u1));
  float z0 = mag * cosf(6.28318530718f * u2);
  float z1 = mag * sinf(6.28318530718f * u2);
  rng->spare = z1;
  rng->hasSpare = true;
  return z0;
}

#ifdef __cplusplus
}
#endif
