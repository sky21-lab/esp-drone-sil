#include "gps_neo6m_sim.h"

#include <math.h>
#include <string.h>

#define EARTH_RADIUS_M 6378137.0
#define GPS_DEG_TO_RAD (3.14159265358979323846 / 180.0)
#define GPS_RAD_TO_DEG (180.0 / 3.14159265358979323846)

void gpsGeoToNed(double latDeg, double lonDeg, float altM,
                 double homeLatDeg, double homeLonDeg, float homeAltM,
                 float outNed[3]) {
  const double dLat = (latDeg - homeLatDeg) * GPS_DEG_TO_RAD;
  const double dLon = (lonDeg - homeLonDeg) * GPS_DEG_TO_RAD;
  const double cosLat = cos(homeLatDeg * GPS_DEG_TO_RAD);
  outNed[0] = (float)(dLat * EARTH_RADIUS_M);
  outNed[1] = (float)(dLon * EARTH_RADIUS_M * cosLat);
  outNed[2] = -(altM - homeAltM);
}

static void nedToGeo(const float ned[3],
                     double homeLatDeg, double homeLonDeg, float homeAltM,
                     double *latDeg, double *lonDeg, float *altM) {
  const double cosLat = fmax(cos(homeLatDeg * GPS_DEG_TO_RAD), 1e-4);
  *latDeg = homeLatDeg + ((double)ned[0] / EARTH_RADIUS_M) * GPS_RAD_TO_DEG;
  *lonDeg = homeLonDeg + ((double)ned[1] / (EARTH_RADIUS_M * cosLat)) * GPS_RAD_TO_DEG;
  *altM = homeAltM - ned[2];
}

void gpsNeo6mSimGetDefaultConfig(gpsNeo6mSimConfig_t *cfg) {
  if (!cfg) return;
  memset(cfg, 0, sizeof(*cfg));
  cfg->updateRateHz = 5.0f;         // NEO-6M up to 5 Hz
  cfg->latencySec = 0.10f;          // 100 ms solution + UART lag
  cfg->posNoiseStdHorizM = 1.2f;    // horizontal noise 1-sigma
  cfg->posNoiseStdVertM = 2.0f;     // vertical noise 1-sigma
  cfg->velNoiseStdMps = 0.08f;      // Doppler velocity noise
  cfg->walkSigmaM = 0.6f;           // slow multipath wander
  cfg->walkTauSec = 30.0f;
  cfg->homeLatDeg = 17.385044;      // Arbitrary WGS-84 origin
  cfg->homeLonDeg = 78.486671;
  cfg->homeAltM = 500.0f;
  cfg->numSat = 9;
  cfg->dropoutActive = false;
  cfg->seed = 303ULL;
}

void gpsNeo6mSimInit(gpsNeo6mSim_t *dev, const gpsNeo6mSimConfig_t *cfg) {
  if (!dev) return;
  memset(dev, 0, sizeof(*dev));
  if (cfg) {
    dev->cfg = *cfg;
  } else {
    gpsNeo6mSimGetDefaultConfig(&dev->cfg);
  }
  sensorRngSeed(&dev->rng, dev->cfg.seed);
  // Allow immediate first fix
  dev->accumTimeSec = (dev->cfg.updateRateHz > 0.0f) ? (1.0 / (double)dev->cfg.updateRateHz) : 0.0;
}

static void pushHistory(gpsNeo6mSim_t *dev, double t, const float pos[3], const float vel[3]) {
  uint32_t idx = dev->histHead;
  dev->history[idx].timeSec = t;
  memcpy(dev->history[idx].posNed, pos, sizeof(float) * 3);
  memcpy(dev->history[idx].velNed, vel, sizeof(float) * 3);
  dev->histHead = (idx + 1U) % GPS_NEO6M_MAX_DELAY_SAMPLES;
  if (dev->histCount < GPS_NEO6M_MAX_DELAY_SAMPLES) {
    dev->histCount++;
  }
}

static void lookupDelayed(const gpsNeo6mSim_t *dev, double targetTime,
                          float outPos[3], float outVel[3]) {
  if (dev->histCount == 0) {
    memset(outPos, 0, sizeof(float) * 3);
    memset(outVel, 0, sizeof(float) * 3);
    return;
  }

  // Walk backward from newest sample
  uint32_t newestIdx = (dev->histHead + GPS_NEO6M_MAX_DELAY_SAMPLES - 1U) % GPS_NEO6M_MAX_DELAY_SAMPLES;
  uint32_t bestIdx = newestIdx;
  for (uint32_t k = 0; k < dev->histCount; k++) {
    uint32_t idx = (newestIdx + GPS_NEO6M_MAX_DELAY_SAMPLES - k) % GPS_NEO6M_MAX_DELAY_SAMPLES;
    bestIdx = idx;
    if (dev->history[idx].timeSec <= targetTime) {
      break;
    }
  }
  memcpy(outPos, dev->history[bestIdx].posNed, sizeof(float) * 3);
  memcpy(outVel, dev->history[bestIdx].velNed, sizeof(float) * 3);
}

void gpsNeo6mSimStep(gpsNeo6mSim_t *dev,
                     const float truePosNed[3],
                     const float trueVelNed[3],
                     float dt,
                     gpsNeo6mSimOutput_t *out) {
  if (!dev || !truePosNed || !trueVelNed || dt <= 0.0f) return;

  dev->simTimeSec += (double)dt;
  dev->accumTimeSec += (double)dt;

  // Update slowly varying Gauss-Markov position wander
  if (dev->cfg.walkTauSec > 0.01f && dev->cfg.walkSigmaM > 0.0f) {
    const float phi = expf(-dt / dev->cfg.walkTauSec);
    const float q = dev->cfg.walkSigmaM * sqrtf(fmaxf(1.0f - phi * phi, 0.0f));
    for (int i = 0; i < 3; i++) {
      const float scale = (i == 2) ? 1.5f : 1.0f;
      dev->driftNed[i] = phi * dev->driftNed[i] + scale * q * sensorRngNormal(&dev->rng);
    }
  }

  // Record snapshot for latency emulation (downsample storage if dt < 2ms -> still fits 256ms at 1kHz!)
  pushHistory(dev, dev->simTimeSec, truePosNed, trueVelNed);

  const float period = (dev->cfg.updateRateHz > 0.0f) ? (1.0f / dev->cfg.updateRateHz) : 0.2f;
  bool ready = false;
  if (dev->accumTimeSec + 1e-9 >= (double)period) {
    while (dev->accumTimeSec + 1e-9 >= (double)period) {
      dev->accumTimeSec -= (double)period;
    }
    ready = true;

    if (dev->cfg.dropoutActive) {
      dev->lastOutput.fixType = 0;
      dev->lastOutput.numSat = 0;
      dev->lastOutput.hdop = 99.9f;
      dev->lastOutput.vdop = 99.9f;
    } else {
      float delayedPos[3], delayedVel[3];
      const double targetTime = dev->simTimeSec - (double)dev->cfg.latencySec;
      lookupDelayed(dev, targetTime, delayedPos, delayedVel);

      float measNed[3];
      measNed[0] = delayedPos[0] + dev->driftNed[0] + dev->cfg.posNoiseStdHorizM * sensorRngNormal(&dev->rng);
      measNed[1] = delayedPos[1] + dev->driftNed[1] + dev->cfg.posNoiseStdHorizM * sensorRngNormal(&dev->rng);
      measNed[2] = delayedPos[2] + dev->driftNed[2] + dev->cfg.posNoiseStdVertM * sensorRngNormal(&dev->rng);

      float measVel[3];
      for (int i = 0; i < 3; i++) {
        measVel[i] = delayedVel[i] + dev->cfg.velNoiseStdMps * sensorRngNormal(&dev->rng);
      }

      double latDeg = 0.0, lonDeg = 0.0;
      float altM = 0.0f;
      nedToGeo(measNed, dev->cfg.homeLatDeg, dev->cfg.homeLonDeg, dev->cfg.homeAltM,
               &latDeg, &lonDeg, &altM);

      dev->lastOutput.latDeg = latDeg;
      dev->lastOutput.lonDeg = lonDeg;
      dev->lastOutput.altMslM = altM;
      gpsGeoToNed(latDeg, lonDeg, altM,
                  dev->cfg.homeLatDeg, dev->cfg.homeLonDeg, dev->cfg.homeAltM,
                  dev->lastOutput.posNed);
      memcpy(dev->lastOutput.velNed, measVel, sizeof(measVel));
      dev->lastOutput.groundSpeedMps = sqrtf(measVel[0]*measVel[0] + measVel[1]*measVel[1]);
      dev->lastOutput.courseRad = atan2f(measVel[1], measVel[0]);
      dev->lastOutput.hdop = 1.1f;
      dev->lastOutput.vdop = 1.6f;
      dev->lastOutput.fixType = 3;
      dev->lastOutput.numSat = dev->cfg.numSat;
      dev->lastOutput.fixTimestampSec = dev->simTimeSec;
    }
  }
  dev->lastOutput.dataReady = ready;

  if (out) {
    *out = dev->lastOutput;
  }
}
