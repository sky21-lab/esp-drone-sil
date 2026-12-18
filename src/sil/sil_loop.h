#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "fw_6dof.h"
#include "sensors_sim.h"
#include "fw_kalman_bridge.h"
#include "fw_stabilizer.h"
#include "fw_waypoint_nav.h"
#include "sensfusion6.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  SIL_FEEDBACK_KALMAN = 0,
  SIL_FEEDBACK_TRUTH = 1
} silFeedbackSource_t;

typedef struct {
  float simDtSec;                 // e.g. 0.001f (1000 Hz)
  silFeedbackSource_t feedbackSource;
  bool runSensfusion6Compare;
  fw6dofParams_t plantParams;
  sensorsSimConfig_t sensorCfg;
  fwKalmanConfig_t kalmanCfg;
  fwStabilizerConfig_t stabCfg;
  fwWaypointNavConfig_t navCfg;
} silConfig_t;

typedef struct {
  double timeSec;
  uint64_t stepCount;

  // 6-DOF Truth
  float truePn, truePe, truePd;
  float trueVn, trueVe, trueVd;
  float trueRollDeg, truePitchDeg, trueYawDeg;
  float trueP, trueQ, trueR;          // rad/s
  float trueAirspeedMps;
  float trueAlphaDeg, trueBetaDeg;

  // Sensors
  int16_t mpuRawAcc[3];
  int16_t mpuRawGyro[3];
  float mpuAccG[3];
  float mpuGyroDeg[3];
  int16_t qmcRawMag[3];
  float qmcMagGauss[3];
  bool qmcDataReady;
  double gpsLatDeg, gpsLonDeg;
  float gpsAltM;
  float gpsPosNed[3];
  float gpsVelNed[3];
  uint8_t gpsFixType;
  bool gpsDataReady;

  // Kalman Estimator outputs
  float estPn, estPe, estPd;
  float estVn, estVe, estVd;
  float estRollDeg, estPitchDeg, estYawDeg;
  uint32_t kalmanPredictCount;
  uint32_t kalmanGpsCount;
  uint32_t kalmanMagCount;
  float kalmanPosStd[3];
  float kalmanAttStd[3];

  // Sensfusion6 comparison (if enabled)
  float sf6RollDeg, sf6PitchDeg, sf6YawDeg;

  // Setpoint & Actuators
  float cmdRollDeg, cmdPitchDeg, cmdAirspeedMps;
  float actAileron, actElevator, actRudder, actThrottle;

  // Waypoint nav status
  uint32_t navActiveWp;
  uint32_t navWpReached;
  float navDistToTargetM;
  float navCrossTrackErrM;
  float navAltErrM;
  bool navMissionComplete;
  bool navLoitering;
} silTelemetry_t;

typedef struct silContext_s silContext_t;

typedef void (*silHookCallback_t)(silContext_t *ctx, void *userData);

struct silContext_s {
  silConfig_t cfg;
  fw6dofModel_t plant;
  sensorsSimSuite_t sensors;
  fwKalmanBridge_t kalman;
  fwStabilizer_t stabilizer;
  fwWaypointNav_t nav;

  fwStabilizerSetpoint_t setpoint;
  fwActuators_t actuators;
  silTelemetry_t telemetry;
  uint64_t stepCount;
  bool sf6Initialized;

  // Optional closed-loop lifecycle hooks
  silHookCallback_t prePlantHook;
  silHookCallback_t postSensorHook;
  silHookCallback_t postEstimatorHook;
  silHookCallback_t postControlHook;
  void *hookUserData;
};

void silGetDefaultConfig(silConfig_t *cfg);
void silInit(silContext_t *ctx, const silConfig_t *cfg);
void silTrimAndSyncEstimator(silContext_t *ctx, float targetAirspeed, float altitudeM, float headingDeg);
void silInitFlightPath(silContext_t *ctx, float speed, float altitude, float headingDeg, float pathDeg);
void silStep(silContext_t *ctx);

#ifdef __cplusplus
}
#endif
