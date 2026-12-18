#include "mpu6050_sim.h"

#include <math.h>
#include <string.h>

#define MPU_GRAVITY 9.81f
#define MPU_RAD_TO_DEG (180.0f / 3.14159265358979323846f)

static float getAccLsb(mpu6050SimAccRange_t r) {
  switch (r) {
    case MPU6050_SIM_ACC_2G:  return 16384.0f;
    case MPU6050_SIM_ACC_4G:  return 8192.0f;
    case MPU6050_SIM_ACC_8G:  return 4096.0f;
    case MPU6050_SIM_ACC_16G:
    default:                  return 2048.0f;
  }
}

static float getGyroLsb(mpu6050SimGyroRange_t r) {
  switch (r) {
    case MPU6050_SIM_GYRO_250DPS:  return 131.0f;
    case MPU6050_SIM_GYRO_500DPS:  return 65.5f;
    case MPU6050_SIM_GYRO_1000DPS: return 32.8f;
    case MPU6050_SIM_GYRO_2000DPS:
    default:                       return 16.4f;
  }
}

static int16_t quantizeInt16(float val) {
  if (val > 32767.0f) return 32767;
  if (val < -32768.0f) return -32768;
  return (int16_t)lrintf(val);
}

void mpu6050SimGetDefaultConfig(mpu6050SimConfig_t *cfg) {
  if (!cfg) return;
  memset(cfg, 0, sizeof(*cfg));
  cfg->accRange = MPU6050_SIM_ACC_16G;
  cfg->gyroRange = MPU6050_SIM_GYRO_2000DPS;
  cfg->sampleRateHz = 1000.0f;
  cfg->dlpfCutoffHz = 98.0f;
  cfg->accNoiseStdG = 0.008f;      // ~8 mg RMS
  cfg->gyroNoiseStdDeg = 0.12f;    // ~0.12 deg/s RMS
  cfg->gyroBiasWalkDeg = 0.005f;   // slow drift
  cfg->seed = 101ULL;
}

void mpu6050SimInit(mpu6050Sim_t *dev, const mpu6050SimConfig_t *cfg) {
  if (!dev) return;
  memset(dev, 0, sizeof(*dev));
  if (cfg) {
    dev->cfg = *cfg;
  } else {
    mpu6050SimGetDefaultConfig(&dev->cfg);
  }
  sensorRngSeed(&dev->rng, dev->cfg.seed);
  dev->accLsbPerG = getAccLsb(dev->cfg.accRange);
  dev->gyroLsbPerDeg = getGyroLsb(dev->cfg.gyroRange);
}

void mpu6050SimStep(mpu6050Sim_t *dev,
                    const float trueSpecForceMps2[3],
                    const float trueGyroRad[3],
                    float dt,
                    mpu6050SimOutput_t *out) {
  if (!dev || !trueSpecForceMps2 || !trueGyroRad || dt <= 0.0f) return;

  const float samplePeriod = (dev->cfg.sampleRateHz > 0.0f) ? (1.0f / dev->cfg.sampleRateHz) : dt;
  dev->accumTimeSec += (double)dt;

  // Update random-walk gyro bias continuously
  if (dev->cfg.gyroBiasWalkDeg > 0.0f) {
    const float walkSigma = dev->cfg.gyroBiasWalkDeg * sqrtf(dt);
    for (int i = 0; i < 3; i++) {
      dev->dynamicGyroBiasDeg[i] += walkSigma * sensorRngNormal(&dev->rng);
    }
  }

  // First-order continuous-equivalent DLPF on truth before sampling
  float accG_in[3];
  float gyroDeg_in[3];
  for (int i = 0; i < 3; i++) {
    accG_in[i] = (trueSpecForceMps2[i] / MPU_GRAVITY) * (1.0f + dev->cfg.accScaleErr[i]);
    gyroDeg_in[i] = (trueGyroRad[i] * MPU_RAD_TO_DEG) * (1.0f + dev->cfg.gyroScaleErr[i]);
  }

  if (!dev->filtInit) {
    for (int i = 0; i < 3; i++) {
      dev->accFiltG[i] = accG_in[i];
      dev->gyroFiltDeg[i] = gyroDeg_in[i];
    }
    dev->filtInit = true;
  } else if (dev->cfg.dlpfCutoffHz > 0.0f) {
    const float tau = 1.0f / (6.28318530718f * dev->cfg.dlpfCutoffHz);
    const float alpha = dt / (tau + dt);
    for (int i = 0; i < 3; i++) {
      dev->accFiltG[i] += alpha * (accG_in[i] - dev->accFiltG[i]);
      dev->gyroFiltDeg[i] += alpha * (gyroDeg_in[i] - dev->gyroFiltDeg[i]);
    }
  } else {
    for (int i = 0; i < 3; i++) {
      dev->accFiltG[i] = accG_in[i];
      dev->gyroFiltDeg[i] = gyroDeg_in[i];
    }
  }

  bool ready = false;
  if (dev->accumTimeSec + 1e-9 >= (double)samplePeriod) {
    while (dev->accumTimeSec + 1e-9 >= (double)samplePeriod) {
      dev->accumTimeSec -= (double)samplePeriod;
    }
    ready = true;

    for (int i = 0; i < 3; i++) {
      float accSample = dev->accFiltG[i] + dev->cfg.accBiasG[i] +
                        dev->cfg.accNoiseStdG * sensorRngNormal(&dev->rng);
      float gyroSample = dev->gyroFiltDeg[i] + dev->cfg.gyroBiasDeg[i] +
                         dev->dynamicGyroBiasDeg[i] +
                         dev->cfg.gyroNoiseStdDeg * sensorRngNormal(&dev->rng);

      int16_t ra = quantizeInt16(accSample * dev->accLsbPerG);
      int16_t rg = quantizeInt16(gyroSample * dev->gyroLsbPerDeg);

      dev->lastOutput.rawAcc[i] = ra;
      dev->lastOutput.rawGyro[i] = rg;
      dev->lastOutput.accG[i] = (float)ra / dev->accLsbPerG;
      dev->lastOutput.gyroDeg[i] = (float)rg / dev->gyroLsbPerDeg;
    }
  }
  dev->lastOutput.dataReady = ready;

  if (out) {
    *out = dev->lastOutput;
  }
}
