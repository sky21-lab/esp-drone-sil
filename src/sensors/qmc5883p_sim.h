#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "sensor_rng.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  QMC5883P_RANGE_2G  = 0,  // 15000 LSB/Gauss
  QMC5883P_RANGE_8G  = 1,  // 3750  LSB/Gauss
  QMC5883P_RANGE_12G = 2,  // 2500  LSB/Gauss
  QMC5883P_RANGE_30G = 3   // 1000  LSB/Gauss
} qmc5883pRange_t;

typedef struct {
  qmc5883pRange_t range;
  float odrHz;                // 10, 50, 100, 200 Hz
  float earthFieldNedGauss[3]; // Local geomagnetic field in NED (Gauss)
  float hardIronGauss[3];     // Hard-iron offset in sensor frame (Gauss)
  float softIronMat[3][3];    // Soft-iron 3x3 matrix (identity by default)
  float noiseStdGauss;        // Gaussian measurement noise (Gauss)
  uint64_t seed;
} qmc5883pSimConfig_t;

typedef struct {
  int16_t rawMag[3];
  float magGauss[3];          // Gauss in sensor frame
  bool dataReady;
} qmc5883pSimOutput_t;

typedef struct {
  qmc5883pSimConfig_t cfg;
  sensorRng_t rng;
  float lsbPerGauss;
  double accumTimeSec;
  qmc5883pSimOutput_t lastOutput;
} qmc5883pSim_t;

void qmc5883pSimGetDefaultConfig(qmc5883pSimConfig_t *cfg);
void qmc5883pSimInit(qmc5883pSim_t *dev, const qmc5883pSimConfig_t *cfg);

/**
 * Step QMC5883P magnetometer model.
 * @param q_b2n Quaternion [w, x, y, z] rotating Body FRD -> World NED
 * @param dt    Timestep (s)
 */
void qmc5883pSimStep(qmc5883pSim_t *dev,
                     const float q_b2n[4],
                     float dt,
                     qmc5883pSimOutput_t *out);

#ifdef __cplusplus
}
#endif
