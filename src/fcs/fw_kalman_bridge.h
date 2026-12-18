#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "kalman_core.h"
#include "kalman_supervisor.h"
#include "sensors_sim.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  kalmanCoreConfig_t coreCfg;
  float estimatorRateHz;       // e.g. 500 Hz
  float gpsPosStdHorizM;       // e.g. 1.5 m
  float gpsPosStdVertM;        // e.g. 2.5 m
  float gpsVelStdHorizMps;     // e.g. 0.15 m/s
  float gpsVelStdVertMps;      // e.g. 0.25 m/s
  float magYawStdRad;          // e.g. 0.08 rad (~4.6 deg)
  float accelGravStdMps2;      // base stdDev for centrifugal-compensated gravity update
  bool enableGpsPosFusion;
  bool enableGpsVelFusion;
  bool enableMagYawFusion;
  bool enableAccelGravFusion;
  float maxPosBoundM;          // supervisor bound
  float maxVelBoundMps;        // supervisor bound
} fwKalmanConfig_t;

typedef struct {
  // Estimated state in NED / FRD (aerospace fixed-wing convention)
  float pn;
  float pe;
  float pd;
  float vn;
  float ve;
  float vd;
  float rollRad;     // + right wing down
  float pitchRad;    // + nose up
  float yawRad;      // + CW from North [-pi, pi]
  float groundSpeedMps;

  // Estimator health & diagnostics
  uint32_t predictCount;
  uint32_t gpsUpdateCount;
  uint32_t magUpdateCount;
  uint32_t gravUpdateCount;
  uint32_t supervisorResetCount;
  float posStdDiag[3];   // sqrt(P_xx, P_yy, P_zz) in ENU
  float attStdDiag[3];   // sqrt(P_d0, P_d1, P_d2)
} fwKalmanOutput_t;

typedef struct {
  fwKalmanConfig_t cfg;
  kalmanCoreData_t core;
  state_t cfState;           // esp-drone externalized state (ENU/FLU)
  fwKalmanOutput_t out;

  Axis3f accAccumG;
  Axis3f gyroAccumDeg;
  uint32_t imuAccumCount;
  double accumTimeSec;
  uint32_t tick;
  bool gpsFirstFixReceived;
} fwKalmanBridge_t;

void fwKalmanGetDefaultConfig(fwKalmanConfig_t *cfg);
void fwKalmanInit(fwKalmanBridge_t *bridge, const fwKalmanConfig_t *cfg);

/**
 * Step the Kalman bridge given current sensor suite outputs and timestep dt.
 */
void fwKalmanStep(fwKalmanBridge_t *bridge, const sensorsSimSuite_t *sensors, float dt);

#ifdef __cplusplus
}
#endif
