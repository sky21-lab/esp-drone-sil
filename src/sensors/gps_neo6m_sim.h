#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "sensor_rng.h"

#ifdef __cplusplus
extern "C" {
#endif

#define GPS_NEO6M_MAX_DELAY_SAMPLES 256

typedef struct {
  float updateRateHz;       // 1.0 to 5.0 Hz (NEO-6M max 5 Hz)
  float latencySec;         // Navigation/UART transport delay (e.g. 0.10 s)
  float posNoiseStdHorizM;  // Horizontal 1-sigma white noise (m)
  float posNoiseStdVertM;   // Vertical 1-sigma white noise (m)
  float velNoiseStdMps;     // Velocity 1-sigma noise (m/s)
  float walkSigmaM;         // Slowly drifting multipath bias std dev (m)
  float walkTauSec;         // Gauss-Markov correlation time constant (s)
  double homeLatDeg;        // Reference origin latitude (deg)
  double homeLonDeg;        // Reference origin longitude (deg)
  float homeAltM;           // Reference origin altitude MSL (m)
  uint8_t numSat;           // Simulated satellite count (e.g. 9)
  bool dropoutActive;       // If true, simulate GPS loss of fix
  uint64_t seed;
} gpsNeo6mSimConfig_t;

typedef struct {
  double latDeg;
  double lonDeg;
  float altMslM;
  float posNed[3];          // Local NED (m) derived from lat/lon/alt
  float velNed[3];          // Local NED velocity (m/s)
  float groundSpeedMps;
  float courseRad;          // Course over ground CW from North (rad)
  float hdop;
  float vdop;
  uint8_t fixType;          // 0 = NO_FIX, 3 = 3D_FIX
  uint8_t numSat;
  bool dataReady;
  double fixTimestampSec;
} gpsNeo6mSimOutput_t;

typedef struct {
  double timeSec;
  float posNed[3];
  float velNed[3];
} gpsHistorySample_t;

typedef struct {
  gpsNeo6mSimConfig_t cfg;
  sensorRng_t rng;
  double simTimeSec;
  double accumTimeSec;
  float driftNed[3];
  gpsHistorySample_t history[GPS_NEO6M_MAX_DELAY_SAMPLES];
  uint32_t histHead;
  uint32_t histCount;
  gpsNeo6mSimOutput_t lastOutput;
} gpsNeo6mSim_t;

void gpsNeo6mSimGetDefaultConfig(gpsNeo6mSimConfig_t *cfg);
void gpsNeo6mSimInit(gpsNeo6mSim_t *dev, const gpsNeo6mSimConfig_t *cfg);

/**
 * Step GPS6MV2 (NEO-6M) receiver model.
 */
void gpsNeo6mSimStep(gpsNeo6mSim_t *dev,
                     const float truePosNed[3],
                     const float trueVelNed[3],
                     float dt,
                     gpsNeo6mSimOutput_t *out);

/**
 * Convert WGS-84 geodetic coordinates to local NED relative to home origin.
 */
void gpsGeoToNed(double latDeg, double lonDeg, float altM,
                 double homeLatDeg, double homeLonDeg, float homeAltM,
                 float outNed[3]);

#ifdef __cplusplus
}
#endif
