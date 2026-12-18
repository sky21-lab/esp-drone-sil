#include "qmc5883p_sim.h"

#include <math.h>
#include <string.h>

static float getQmcLsb(qmc5883pRange_t r) {
  switch (r) {
    case QMC5883P_RANGE_2G:  return 15000.0f;
    case QMC5883P_RANGE_8G:  return 3750.0f;
    case QMC5883P_RANGE_12G: return 2500.0f;
    case QMC5883P_RANGE_30G:
    default:                 return 1000.0f;
  }
}

static int16_t quantizeI16(float val) {
  if (val > 32767.0f) return 32767;
  if (val < -32768.0f) return -32768;
  return (int16_t)lrintf(val);
}

void qmc5883pSimGetDefaultConfig(qmc5883pSimConfig_t *cfg) {
  if (!cfg) return;
  memset(cfg, 0, sizeof(*cfg));
  cfg->range = QMC5883P_RANGE_8G;
  cfg->odrHz = 100.0f;
  // ~0.48 Gauss typical mid-latitude geomagnetic field (North, East, Down)
  cfg->earthFieldNedGauss[0] = 0.24f;
  cfg->earthFieldNedGauss[1] = 0.0f;
  cfg->earthFieldNedGauss[2] = 0.42f;
  cfg->softIronMat[0][0] = 1.0f;
  cfg->softIronMat[1][1] = 1.0f;
  cfg->softIronMat[2][2] = 1.0f;
  cfg->noiseStdGauss = 0.002f;
  cfg->seed = 202ULL;
}

void qmc5883pSimInit(qmc5883pSim_t *dev, const qmc5883pSimConfig_t *cfg) {
  if (!dev) return;
  memset(dev, 0, sizeof(*dev));
  if (cfg) {
    dev->cfg = *cfg;
  } else {
    qmc5883pSimGetDefaultConfig(&dev->cfg);
  }
  sensorRngSeed(&dev->rng, dev->cfg.seed);
  dev->lsbPerGauss = getQmcLsb(dev->cfg.range);
  // Trigger first reading immediately on first step
  dev->accumTimeSec = (dev->cfg.odrHz > 0.0f) ? (1.0 / (double)dev->cfg.odrHz) : 0.0;
}

void qmc5883pSimStep(qmc5883pSim_t *dev,
                     const float q_b2n[4],
                     float dt,
                     qmc5883pSimOutput_t *out) {
  if (!dev || !q_b2n || dt <= 0.0f) return;

  const float samplePeriod = (dev->cfg.odrHz > 0.0f) ? (1.0f / dev->cfg.odrHz) : dt;
  dev->accumTimeSec += (double)dt;

  bool ready = false;
  if (dev->accumTimeSec + 1e-9 >= (double)samplePeriod) {
    while (dev->accumTimeSec + 1e-9 >= (double)samplePeriod) {
      dev->accumTimeSec -= (double)samplePeriod;
    }
    ready = true;

    // Rotation matrix Body FRD -> World NED; we need R_n2b = R_b2n^T
    const float w = q_b2n[0], x = q_b2n[1], y = q_b2n[2], z = q_b2n[3];
    float R[3][3];
    R[0][0] = w*w + x*x - y*y - z*z;
    R[0][1] = 2.0f * (x*y - w*z);
    R[0][2] = 2.0f * (x*z + w*y);
    R[1][0] = 2.0f * (x*y + w*z);
    R[1][1] = w*w - x*x + y*y - z*z;
    R[1][2] = 2.0f * (y*z - w*x);
    R[2][0] = 2.0f * (x*z - w*y);
    R[2][1] = 2.0f * (y*z + w*x);
    R[2][2] = w*w - x*x - y*y + z*z;

    const float *mN = dev->cfg.earthFieldNedGauss;
    float mb[3];
    mb[0] = R[0][0]*mN[0] + R[1][0]*mN[1] + R[2][0]*mN[2];
    mb[1] = R[0][1]*mN[0] + R[1][1]*mN[1] + R[2][1]*mN[2];
    mb[2] = R[0][2]*mN[0] + R[1][2]*mN[1] + R[2][2]*mN[2];

    for (int i = 0; i < 3; i++) {
      float distorted = dev->cfg.softIronMat[i][0]*mb[0] +
                        dev->cfg.softIronMat[i][1]*mb[1] +
                        dev->cfg.softIronMat[i][2]*mb[2] +
                        dev->cfg.hardIronGauss[i] +
                        dev->cfg.noiseStdGauss * sensorRngNormal(&dev->rng);
      int16_t raw = quantizeI16(distorted * dev->lsbPerGauss);
      dev->lastOutput.rawMag[i] = raw;
      dev->lastOutput.magGauss[i] = (float)raw / dev->lsbPerGauss;
    }
  }
  dev->lastOutput.dataReady = ready;

  if (out) {
    *out = dev->lastOutput;
  }
}
