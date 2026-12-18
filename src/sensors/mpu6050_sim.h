#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "sensor_rng.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  MPU6050_SIM_ACC_2G  = 0,
  MPU6050_SIM_ACC_4G  = 1,
  MPU6050_SIM_ACC_8G  = 2,
  MPU6050_SIM_ACC_16G = 3
} mpu6050SimAccRange_t;

typedef enum {
  MPU6050_SIM_GYRO_250DPS  = 0,
  MPU6050_SIM_GYRO_500DPS  = 1,
  MPU6050_SIM_GYRO_1000DPS = 2,
  MPU6050_SIM_GYRO_2000DPS = 3
} mpu6050SimGyroRange_t;

typedef struct {
  mpu6050SimAccRange_t accRange;
  mpu6050SimGyroRange_t gyroRange;
  float sampleRateHz;       // e.g. 500 or 1000 Hz
  float dlpfCutoffHz;       // 0 = disabled, else e.g. 42 or 98 Hz

  float accBiasG[3];        // constant bias in Gs
  float gyroBiasDeg[3];     // constant bias in deg/s
  float accNoiseStdG;       // white noise std dev in Gs
  float gyroNoiseStdDeg;    // white noise std dev in deg/s
  float gyroBiasWalkDeg;    // random walk std dev (deg/s / sqrt(s))
  float accScaleErr[3];     // multiplicative error around 1.0 (0 = ideal)
  float gyroScaleErr[3];    // multiplicative error around 1.0 (0 = ideal)
  uint64_t seed;
} mpu6050SimConfig_t;

typedef struct {
  int16_t rawAcc[3];
  int16_t rawGyro[3];
  float accG[3];            // Gs (quantized & scaled)
  float gyroDeg[3];         // deg/s (quantized & scaled)
  bool dataReady;
} mpu6050SimOutput_t;

typedef struct {
  mpu6050SimConfig_t cfg;
  sensorRng_t rng;
  float accLsbPerG;
  float gyroLsbPerDeg;
  float dynamicGyroBiasDeg[3];
  float accFiltG[3];
  float gyroFiltDeg[3];
  bool filtInit;
  double accumTimeSec;
  mpu6050SimOutput_t lastOutput;
} mpu6050Sim_t;

void mpu6050SimGetDefaultConfig(mpu6050SimConfig_t *cfg);
void mpu6050SimInit(mpu6050Sim_t *dev, const mpu6050SimConfig_t *cfg);

/**
 * Step MPU6050 sensor model.
 * @param trueSpecForceMps2 Specific force in sensor frame (m/s^2)
 * @param trueGyroRad       Angular velocity in sensor frame (rad/s)
 * @param dt                Simulation timestep (s)
 */
void mpu6050SimStep(mpu6050Sim_t *dev,
                    const float trueSpecForceMps2[3],
                    const float trueGyroRad[3],
                    float dt,
                    mpu6050SimOutput_t *out);

#ifdef __cplusplus
}
#endif
