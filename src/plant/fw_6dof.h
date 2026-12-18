#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Fixed-wing aircraft physical & aerodynamic parameters.
 * Frame convention:
 *   World: NED (North, East, Down), altitude = -pd
 *   Body:  FRD (Forward, Right, Down)
 * Control inputs (normalized):
 *   aileron  in [-1, 1] : + produces right-wing-down roll moment (+p)
 *   elevator in [-1, 1] : + produces nose-up pitch moment (+q)
 *   rudder   in [-1, 1] : + produces nose-right yaw moment (+r)
 *   throttle in [ 0, 1] : + produces forward thrust along +X_body
 */
typedef struct {
  float mass;         // kg
  float Jx;           // kg*m^2
  float Jy;           // kg*m^2
  float Jz;           // kg*m^2
  float Jxz;          // kg*m^2
  float gravity;      // m/s^2
  float rho;          // air density kg/m^3

  // Geometry
  float wingArea;     // S (m^2)
  float wingSpan;     // b (m)
  float chord;        // c_bar (m)

  // Actuator physical deflection limits (rad)
  float maxAileronRad;
  float maxElevatorRad;
  float maxRudderRad;

  // Propulsion (Beard & McLain propeller model)
  float propArea;     // S_prop (m^2)
  float propCoeff;    // C_prop
  float kMotor;       // motor speed constant (m/s at full throttle)
  float kTp;          // motor torque constant (N*m / throttle^2)
  float kOmega;       // prop RPM scaling

  // Longitudinal aerodynamic coefficients
  float CL0;
  float CL_alpha;
  float CL_q;
  float CL_de;
  float CDp;          // parasitic drag
  float oswaldE;      // Oswald span efficiency
  float CD_de;
  float alphaStall;   // rad
  float stallBlend;   // sigmoid sharpness M
  float Cm0;
  float Cm_alpha;
  float Cm_q;
  float Cm_de;

  // Lateral-directional aerodynamic coefficients
  float CY0;
  float CY_beta;
  float CY_p;
  float CY_r;
  float CY_da;
  float CY_dr;

  float Cl0;
  float Cl_beta;
  float Cl_p;
  float Cl_r;
  float Cl_da;
  float Cl_dr;

  float Cn0;
  float Cn_beta;
  float Cn_p;
  float Cn_r;
  float Cn_da;
  float Cn_dr;

  // Actuator first-order lag time constant (s), 0 = instant
  float actuatorTau;
  // Ground clamp (if true, altitude >= 0)
  bool enableGroundClamp;
} fw6dofParams_t;

typedef struct {
  float aileron;   // [-1, 1], + right wing down
  float elevator;  // [-1, 1], + nose up
  float rudder;    // [-1, 1], + nose right
  float throttle;  // [ 0, 1]
} fwActuators_t;

typedef struct {
  float windN;     // m/s North
  float windE;     // m/s East
  float windD;     // m/s Down
} fwWind_t;

typedef struct {
  // Position in NED (m)
  float pn;
  float pe;
  float pd;

  // Body velocity in FRD (m/s)
  float u;
  float v;
  float w;

  // Attitude quaternion [w, x, y, z] mapping Body FRD -> World NED
  float q[4];

  // Body angular rates in FRD (rad/s)
  float p;
  float q_rate;
  float r;

  // Derived outputs (updated every step)
  float roll;      // rad (+ right wing down)
  float pitch;     // rad (+ nose up)
  float yaw;       // rad (+ clockwise from North, [-pi, pi])
  float vn;        // NED velocity North (m/s)
  float ve;        // NED velocity East (m/s)
  float vd;        // NED velocity Down (m/s)
  float airspeed;  // Va (m/s)
  float alpha;     // angle of attack (rad)
  float beta;      // sideslip angle (rad)

  // Specific force in Body FRD (m/s^2) = (F_aero + F_thrust) / m (what ideal accel measures)
  float specForceX;
  float specForceY;
  float specForceZ;

  // Inertial acceleration in Body FRD (m/s^2)
  float accBodyX;
  float accBodyY;
  float accBodyZ;

  // Filtered actuator state
  fwActuators_t actualActuators;
  double simTimeSec;
} fw6dofState_t;

typedef enum {
  FW_RUNWAY_OFF, FW_RUNWAY_ROLL, FW_RUNWAY_ROTATE, FW_RUNWAY_BRAKE
} fwRunwayMode_t;

typedef struct {
  fw6dofParams_t params;
  fw6dofState_t state;
  fwWind_t wind;
  fwRunwayMode_t runwayMode;
  float brakeDecel;
} fw6dofModel_t;

void fw6dofGetDefaultParams(fw6dofParams_t *params);
void fw6dofInit(fw6dofModel_t *model, const fw6dofParams_t *params);
void fw6dofSetPoseEuler(fw6dofModel_t *model,
                        float pn, float pe, float pd,
                        float rollRad, float pitchRad, float yawRad,
                        float u, float v, float w,
                        float p, float q, float r);

/**
 * Compute straight-and-level cruise trim (airspeed Va, altitude altMeters)
 * and optionally apply it to the model.
 */
void fw6dofComputeLevelTrim(fw6dofModel_t *model,
                            float targetAirspeed,
                            float altitudeMeters,
                            float headingRad,
                            fwActuators_t *trimActuatorsOut,
                            bool applyToModel);

// Steady climb (+) or descent (-) in still air, path angle in radians.
void fw6dofComputePathTrim(fw6dofModel_t *model, float targetAirspeed,
                          float altitudeMeters, float headingRad, float pathRad,
                          fwActuators_t *trimActuatorsOut, bool applyToModel);

/**
 * Advance the 6-DOF plant by dt seconds using RK4 integration.
 */
void fw6dofStep(fw6dofModel_t *model, const fwActuators_t *cmd, float dt);

#ifdef __cplusplus
}
#endif
