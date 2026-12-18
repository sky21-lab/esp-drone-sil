#include "sensors_sim.h"
#include <string.h>

void sensorsSimGetDefaultConfig(sensorsSimConfig_t *cfg) {
  if (!cfg) return;
  mpu6050SimGetDefaultConfig(&cfg->mpu);
  qmc5883pSimGetDefaultConfig(&cfg->qmc);
  gpsNeo6mSimGetDefaultConfig(&cfg->gps);
}

void sensorsSimInit(sensorsSimSuite_t *suite, const sensorsSimConfig_t *cfg) {
  if (!suite) return;
  memset(suite, 0, sizeof(*suite));
  sensorsSimConfig_t def;
  if (!cfg) {
    sensorsSimGetDefaultConfig(&def);
    cfg = &def;
  }
  mpu6050SimInit(&suite->mpu, &cfg->mpu);
  qmc5883pSimInit(&suite->qmc, &cfg->qmc);
  gpsNeo6mSimInit(&suite->gps, &cfg->gps);
}

void sensorsSimStep(sensorsSimSuite_t *suite, const fw6dofState_t *plantState, float dt) {
  if (!suite || !plantState || dt <= 0.0f) return;

  // Sensor inputs in Body FRD
  const float sfFrd[3] = {
    plantState->specForceX,
    plantState->specForceY,
    plantState->specForceZ
  };
  const float gyroFrd[3] = {
    plantState->p,
    plantState->q_rate,
    plantState->r
  };
  const float posNed[3] = {
    plantState->pn,
    plantState->pe,
    plantState->pd
  };
  const float velNed[3] = {
    plantState->vn,
    plantState->ve,
    plantState->vd
  };

  mpu6050SimStep(&suite->mpu, sfFrd, gyroFrd, dt, &suite->mpuOut);
  qmc5883pSimStep(&suite->qmc, plantState->q, dt, &suite->qmcOut);
  gpsNeo6mSimStep(&suite->gps, posNed, velNed, dt, &suite->gpsOut);

  // Populate esp-drone sensorData_t in Body FLU (x_flu = x_frd, y_flu = -y_frd, z_flu = -z_frd)
  suite->crazyflieSensorData.acc.x = suite->mpuOut.accG[0];
  suite->crazyflieSensorData.acc.y = -suite->mpuOut.accG[1];
  suite->crazyflieSensorData.acc.z = -suite->mpuOut.accG[2];

  suite->crazyflieSensorData.gyro.x = suite->mpuOut.gyroDeg[0];
  suite->crazyflieSensorData.gyro.y = -suite->mpuOut.gyroDeg[1];
  suite->crazyflieSensorData.gyro.z = -suite->mpuOut.gyroDeg[2];

  suite->crazyflieSensorData.mag.x = suite->qmcOut.magGauss[0];
  suite->crazyflieSensorData.mag.y = -suite->qmcOut.magGauss[1];
  suite->crazyflieSensorData.mag.z = -suite->qmcOut.magGauss[2];

  // Baro ASL placeholder from true altitude if needed (meters)
  suite->crazyflieSensorData.baro.asl = -plantState->pd;
  suite->crazyflieSensorData.baro.temperature = 25.0f;
  suite->crazyflieSensorData.baro.pressure = 1013.25f;
  suite->crazyflieSensorData.interruptTimestamp = (uint64_t)(plantState->simTimeSec * 1e6);
}
