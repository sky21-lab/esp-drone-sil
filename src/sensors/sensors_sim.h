#pragma once

#include "fw_6dof.h"
#include "mpu6050_sim.h"
#include "qmc5883p_sim.h"
#include "gps_neo6m_sim.h"
#include "stabilizer_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  mpu6050SimConfig_t mpu;
  qmc5883pSimConfig_t qmc;
  gpsNeo6mSimConfig_t gps;
} sensorsSimConfig_t;

typedef struct {
  mpu6050Sim_t mpu;
  qmc5883pSim_t qmc;
  gpsNeo6mSim_t gps;
  mpu6050SimOutput_t mpuOut;
  qmc5883pSimOutput_t qmcOut;
  gpsNeo6mSimOutput_t gpsOut;
  sensorData_t crazyflieSensorData; // Converted to esp-drone FLU body frame
} sensorsSimSuite_t;

void sensorsSimGetDefaultConfig(sensorsSimConfig_t *cfg);
void sensorsSimInit(sensorsSimSuite_t *suite, const sensorsSimConfig_t *cfg);
void sensorsSimStep(sensorsSimSuite_t *suite, const fw6dofState_t *plantState, float dt);

#ifdef __cplusplus
}
#endif
