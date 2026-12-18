#include "fw_6dof.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static float clampf(float x, float lo, float hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

static void quatToRotMat(const float q[4], float R[3][3]) {
  const float w = q[0], x = q[1], y = q[2], z = q[3];
  R[0][0] = w*w + x*x - y*y - z*z;
  R[0][1] = 2.0f * (x*y - w*z);
  R[0][2] = 2.0f * (x*z + w*y);

  R[1][0] = 2.0f * (x*y + w*z);
  R[1][1] = w*w - x*x + y*y - z*z;
  R[1][2] = 2.0f * (y*z - w*x);

  R[2][0] = 2.0f * (x*z - w*y);
  R[2][1] = 2.0f * (y*z + w*x);
  R[2][2] = w*w - x*x - y*y + z*z;
}

static void eulerToQuat(float roll, float pitch, float yaw, float q[4]) {
  const float cr = cosf(roll * 0.5f);
  const float sr = sinf(roll * 0.5f);
  const float cp = cosf(pitch * 0.5f);
  const float sp = sinf(pitch * 0.5f);
  const float cy = cosf(yaw * 0.5f);
  const float sy = sinf(yaw * 0.5f);

  q[0] = cr * cp * cy + sr * sp * sy;
  q[1] = sr * cp * cy - cr * sp * sy;
  q[2] = cr * sp * cy + sr * cp * sy;
  q[3] = cr * cp * sy - sr * sp * cy;
}

static void quatToEuler(const float q[4], float *roll, float *pitch, float *yaw) {
  const float w = q[0], x = q[1], y = q[2], z = q[3];
  *roll = atan2f(2.0f * (w*x + y*z), w*w - x*x - y*y + z*z);
  float sinp = clampf(-2.0f * (x*z - w*y), -1.0f, 1.0f);
  *pitch = asinf(sinp);
  *yaw = atan2f(2.0f * (x*y + w*z), w*w + x*x - y*y - z*z);
}

static void normalizeQuat(float q[4]) {
  float n = sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
  if (n > 1e-9f) {
    q[0] /= n; q[1] /= n; q[2] /= n; q[3] /= n;
  } else {
    q[0] = 1.0f; q[1] = 0.0f; q[2] = 0.0f; q[3] = 0.0f;
  }
}

void fw6dofGetDefaultParams(fw6dofParams_t *params) {
  if (!params) return;
  memset(params, 0, sizeof(*params));

  // Realistic 2.0 kg, 1.5 m wingspan fixed-wing UAV (Bixler/Skywalker class)
  params->mass = 2.0f;
  params->Jx = 0.085f;
  params->Jy = 0.115f;
  params->Jz = 0.185f;
  params->Jxz = 0.010f;
  params->gravity = 9.81f;
  params->rho = 1.225f;

  params->wingArea = 0.36f;
  params->wingSpan = 1.50f;
  params->chord = 0.24f;

  params->maxAileronRad = 25.0f * (float)M_PI / 180.0f;
  params->maxElevatorRad = 25.0f * (float)M_PI / 180.0f;
  params->maxRudderRad = 25.0f * (float)M_PI / 180.0f;

  // Propulsion parameters (produces ~11 N static thrust, ~4 N at 16 m/s cruise)
  params->propArea = 0.045f;
  params->propCoeff = 1.0f;
  params->kMotor = 36.0f;
  params->kTp = 0.0f;
  params->kOmega = 0.0f;

  // Longitudinal aero
  params->CL0 = 0.28f;
  params->CL_alpha = 4.6f;
  params->CL_q = 3.2f;
  params->CL_de = -0.35f;   // +elevator = nose up -> tail pushes down -> slightly reduces CL
  params->CDp = 0.032f;
  params->oswaldE = 0.85f;
  params->CD_de = 0.04f;
  params->alphaStall = 0.38f;
  params->stallBlend = 20.0f;
  params->Cm0 = 0.03f;
  params->Cm_alpha = -0.65f;
  params->Cm_q = -9.0f;
  params->Cm_de = 0.90f;    // +elevator = nose up (+pitch moment)

  // Lateral-directional aero
  params->CY0 = 0.0f;
  params->CY_beta = -0.55f;
  params->CY_p = 0.0f;
  params->CY_r = 0.22f;
  params->CY_da = 0.0f;
  params->CY_dr = -0.18f;   // +rudder = nose right -> tail pushes left (-Y)

  params->Cl0 = 0.0f;
  params->Cl_beta = -0.10f; // dihedral stability
  params->Cl_p = -0.50f;    // roll damping
  params->Cl_r = 0.12f;
  params->Cl_da = 0.22f;    // +aileron = right wing down (+roll moment)
  params->Cl_dr = 0.02f;

  params->Cn0 = 0.0f;
  params->Cn_beta = 0.20f;  // weathercock stability
  params->Cn_p = -0.04f;
  params->Cn_r = -0.28f;    // yaw damping
  params->Cn_da = -0.02f;
  params->Cn_dr = 0.14f;    // +rudder = nose right (+yaw moment)

  params->actuatorTau = 0.025f; // 25 ms servo lag
  params->enableGroundClamp = true;
}

typedef struct {
  float pn, pe, pd;
  float u, v, w;
  float q[4];
  float p, q_rate, r;
} rkState_t;

static void computeForcesAndMoments(const fw6dofParams_t *prm,
                                    const rkState_t *s,
                                    const fwWind_t *wind,
                                    const fwActuators_t *act,
                                    float *fxOut, float *fyOut, float *fzOut,
                                    float *lOut, float *mOut, float *nOut,
                                    float *vaOut, float *alphaOut, float *betaOut,
                                    float *specFxOut, float *specFyOut, float *specFzOut) {
  float R[3][3];
  float qn[4] = { s->q[0], s->q[1], s->q[2], s->q[3] };
  normalizeQuat(qn);
  quatToRotMat(qn, R);

  // Wind rotated from NED to Body FRD: v_wind_b = R^T * wind_ned
  const float wx_b = R[0][0]*wind->windN + R[1][0]*wind->windE + R[2][0]*wind->windD;
  const float wy_b = R[0][1]*wind->windN + R[1][1]*wind->windE + R[2][1]*wind->windD;
  const float wz_b = R[0][2]*wind->windN + R[1][2]*wind->windE + R[2][2]*wind->windD;

  const float ur = s->u - wx_b;
  const float vr = s->v - wy_b;
  const float wr = s->w - wz_b;

  const float Va2 = ur*ur + vr*vr + wr*wr;
  const float Va = sqrtf(Va2);
  const float VaSafe = (Va > 0.5f) ? Va : 0.5f;

  const float alpha = atan2f(wr, (fabsf(ur) > 1e-3f) ? ur : ((ur >= 0.0f) ? 1e-3f : -1e-3f));
  const float beta = asinf(clampf(vr / VaSafe, -0.999f, 0.999f));

  const float da = clampf(act->aileron, -1.0f, 1.0f) * prm->maxAileronRad;
  const float de = clampf(act->elevator, -1.0f, 1.0f) * prm->maxElevatorRad;
  const float dr = clampf(act->rudder, -1.0f, 1.0f) * prm->maxRudderRad;
  const float dt = clampf(act->throttle, 0.0f, 1.0f);

  const float qbar = 0.5f * prm->rho * Va2;
  const float S = prm->wingArea;
  const float b = prm->wingSpan;
  const float c = prm->chord;
  const float AR = (b * b) / S;

  // Nonlinear CL with smooth stall blending
  const float e_minus = expf(-prm->stallBlend * (alpha - prm->alphaStall));
  const float e_plus  = expf( prm->stallBlend * (alpha + prm->alphaStall));
  const float sigma = (1.0f + e_minus + e_plus) / ((1.0f + e_minus) * (1.0f + e_plus));
  const float cl_lin = prm->CL0 + prm->CL_alpha * alpha;
  const float cl_flat = 2.0f * (alpha >= 0.0f ? 1.0f : -1.0f) * sinf(alpha) * sinf(alpha) * cosf(alpha);
  const float CL_static = (1.0f - sigma) * cl_lin + sigma * cl_flat;

  const float p_hat = (b / (2.0f * VaSafe)) * s->p;
  const float q_hat = (c / (2.0f * VaSafe)) * s->q_rate;
  const float r_hat = (b / (2.0f * VaSafe)) * s->r;

  const float CL = CL_static + prm->CL_q * q_hat + prm->CL_de * de;
  const float CD = prm->CDp + (CL_static * CL_static) / ((float)M_PI * prm->oswaldE * AR) + prm->CD_de * fabsf(de);

  const float lift = qbar * S * CL;
  const float drag = qbar * S * CD;
  const float ca = cosf(alpha);
  const float sa = sinf(alpha);

  const float fxAero = -drag * ca + lift * sa;
  const float fzAero = -drag * sa - lift * ca;
  const float fyAero = qbar * S * (prm->CY0 + prm->CY_beta * beta + prm->CY_p * p_hat + prm->CY_r * r_hat + prm->CY_da * da + prm->CY_dr * dr);

  // Propulsion force along +X_body
  float fProp = 0.5f * prm->rho * prm->propArea * prm->propCoeff * ((prm->kMotor * dt) * (prm->kMotor * dt) - Va2);
  if (fProp < 0.0f) fProp = 0.0f;

  // Specific force in Body FRD (aero + prop) / mass
  const float sfX = (fxAero + fProp) / prm->mass;
  const float sfY = fyAero / prm->mass;
  const float sfZ = fzAero / prm->mass;

  // Gravity in Body FRD: R^T * [0, 0, g]
  const float gx = R[2][0] * prm->gravity;
  const float gy = R[2][1] * prm->gravity;
  const float gz = R[2][2] * prm->gravity;

  *fxOut = fxAero + fProp + prm->mass * gx;
  *fyOut = fyAero + prm->mass * gy;
  *fzOut = fzAero + prm->mass * gz;

  // Moments
  const float L = qbar * S * b * (prm->Cl0 + prm->Cl_beta * beta + prm->Cl_p * p_hat + prm->Cl_r * r_hat + prm->Cl_da * da + prm->Cl_dr * dr)
                - prm->kTp * (prm->kOmega * dt) * (prm->kOmega * dt);
  const float M = qbar * S * c * (prm->Cm0 + prm->Cm_alpha * alpha + prm->Cm_q * q_hat + prm->Cm_de * de);
  const float N = qbar * S * b * (prm->Cn0 + prm->Cn_beta * beta + prm->Cn_p * p_hat + prm->Cn_r * r_hat + prm->Cn_da * da + prm->Cn_dr * dr);

  *lOut = L;
  *mOut = M;
  *nOut = N;
  if (vaOut) *vaOut = Va;
  if (alphaOut) *alphaOut = alpha;
  if (betaOut) *betaOut = beta;
  if (specFxOut) *specFxOut = sfX;
  if (specFyOut) *specFyOut = sfY;
  if (specFzOut) *specFzOut = sfZ;
}

static void evalDerivatives(const fw6dofParams_t *prm,
                            const rkState_t *s,
                            const fwWind_t *wind,
                            const fwActuators_t *act,
                            rkState_t *ds) {
  float fx, fy, fz, L, M, N;
  computeForcesAndMoments(prm, s, wind, act,
                          &fx, &fy, &fz, &L, &M, &N,
                          NULL, NULL, NULL, NULL, NULL, NULL);

  float R[3][3];
  float qn[4] = { s->q[0], s->q[1], s->q[2], s->q[3] };
  normalizeQuat(qn);
  quatToRotMat(qn, R);

  // Position derivatives in NED
  ds->pn = R[0][0]*s->u + R[0][1]*s->v + R[0][2]*s->w;
  ds->pe = R[1][0]*s->u + R[1][1]*s->v + R[1][2]*s->w;
  ds->pd = R[2][0]*s->u + R[2][1]*s->v + R[2][2]*s->w;

  // Body velocity derivatives
  ds->u = s->r * s->v - s->q_rate * s->w + fx / prm->mass;
  ds->v = s->p * s->w - s->r * s->u + fy / prm->mass;
  ds->w = s->q_rate * s->u - s->p * s->v + fz / prm->mass;

  // Quaternion derivatives
  const float q0 = qn[0], q1 = qn[1], q2 = qn[2], q3 = qn[3];
  ds->q[0] = 0.5f * (-s->p*q1 - s->q_rate*q2 - s->r*q3);
  ds->q[1] = 0.5f * ( s->p*q0 + s->r*q2      - s->q_rate*q3);
  ds->q[2] = 0.5f * ( s->q_rate*q0 - s->r*q1 + s->p*q3);
  ds->q[3] = 0.5f * ( s->r*q0 + s->q_rate*q1 - s->p*q2);

  // Angular rate derivatives (Beard & McLain Gamma formulation)
  const float Jx = prm->Jx, Jy = prm->Jy, Jz = prm->Jz, Jxz = prm->Jxz;
  const float Gamma = Jx * Jz - Jxz * Jxz;
  const float Gamma1 = (Jxz * (Jx - Jy + Jz)) / Gamma;
  const float Gamma2 = (Jz * (Jz - Jy) + Jxz * Jxz) / Gamma;
  const float Gamma3 = Jz / Gamma;
  const float Gamma4 = Jxz / Gamma;
  const float Gamma5 = (Jz - Jx) / Jy;
  const float Gamma6 = Jxz / Jy;
  const float Gamma7 = ((Jx - Jy) * Jx + Jxz * Jxz) / Gamma;
  const float Gamma8 = Jx / Gamma;

  ds->p      = Gamma1 * s->p * s->q_rate - Gamma2 * s->q_rate * s->r + Gamma3 * L + Gamma4 * N;
  ds->q_rate = Gamma5 * s->p * s->r - Gamma6 * (s->p * s->p - s->r * s->r) + M / Jy;
  ds->r      = Gamma7 * s->p * s->q_rate - Gamma1 * s->q_rate * s->r + Gamma4 * L + Gamma8 * N;
}

static void addScaledState(const rkState_t *base, const rkState_t *k, float h, rkState_t *out) {
  out->pn = base->pn + h * k->pn;
  out->pe = base->pe + h * k->pe;
  out->pd = base->pd + h * k->pd;
  out->u  = base->u  + h * k->u;
  out->v  = base->v  + h * k->v;
  out->w  = base->w  + h * k->w;
  for (int i = 0; i < 4; i++) {
    out->q[i] = base->q[i] + h * k->q[i];
  }
  out->p      = base->p      + h * k->p;
  out->q_rate = base->q_rate + h * k->q_rate;
  out->r      = base->r      + h * k->r;
}

static void updateDerivedOutputs(fw6dofModel_t *model) {
  fw6dofState_t *st = &model->state;
  const fw6dofParams_t *prm = &model->params;

  quatToEuler(st->q, &st->roll, &st->pitch, &st->yaw);

  float R[3][3];
  quatToRotMat(st->q, R);
  st->vn = R[0][0]*st->u + R[0][1]*st->v + R[0][2]*st->w;
  st->ve = R[1][0]*st->u + R[1][1]*st->v + R[1][2]*st->w;
  st->vd = R[2][0]*st->u + R[2][1]*st->v + R[2][2]*st->w;

  rkState_t rks = {
    st->pn, st->pe, st->pd,
    st->u, st->v, st->w,
    {st->q[0], st->q[1], st->q[2], st->q[3]},
    st->p, st->q_rate, st->r
  };
  float fx, fy, fz, L, M, N;
  computeForcesAndMoments(prm, &rks, &model->wind, &st->actualActuators,
                          &fx, &fy, &fz, &L, &M, &N,
                          &st->airspeed, &st->alpha, &st->beta,
                          &st->specForceX, &st->specForceY, &st->specForceZ);
  st->accBodyX = fx / prm->mass;
  st->accBodyY = fy / prm->mass;
  st->accBodyZ = fz / prm->mass;
}

void fw6dofInit(fw6dofModel_t *model, const fw6dofParams_t *params) {
  if (!model) return;
  memset(model, 0, sizeof(*model));
  if (params) {
    model->params = *params;
  } else {
    fw6dofGetDefaultParams(&model->params);
  }
  model->state.q[0] = 1.0f;
  updateDerivedOutputs(model);
}

void fw6dofSetPoseEuler(fw6dofModel_t *model,
                        float pn, float pe, float pd,
                        float rollRad, float pitchRad, float yawRad,
                        float u, float v, float w,
                        float p, float q, float r) {
  if (!model) return;
  fw6dofState_t *st = &model->state;
  st->pn = pn;
  st->pe = pe;
  st->pd = pd;
  eulerToQuat(rollRad, pitchRad, yawRad, st->q);
  normalizeQuat(st->q);
  st->u = u;
  st->v = v;
  st->w = w;
  st->p = p;
  st->q_rate = q;
  st->r = r;
  updateDerivedOutputs(model);
}

// With zero wind and theta = alpha + path angle, pitch moment fixes elevator.
// Thrust is along body X, so body Z can be solved independently from throttle.
static float trimResidual(const fw6dofParams_t *prm, float va, float alpha, float pathRad,
                          fwActuators_t *act, float *requiredThrust) {
  rkState_t s = {0};
  const fwWind_t calm = {0};
  s.u = va * cosf(alpha);
  s.w = va * sinf(alpha);
  eulerToQuat(0.0f, alpha + pathRad, 0.0f, s.q);
  float de = -(prm->Cm0 + prm->Cm_alpha * alpha) / prm->Cm_de;
  act->elevator = clampf(de / prm->maxElevatorRad, -1.0f, 1.0f);
  float fx, fy, fz, l, m, n;
  computeForcesAndMoments(prm, &s, &calm, act, &fx, &fy, &fz, &l, &m, &n,
                          NULL, NULL, NULL, NULL, NULL, NULL);
  *requiredThrust = -fx;
  return fz;
}

void fw6dofComputeLevelTrim(fw6dofModel_t *model,
                            float targetAirspeed,
                            float altitudeMeters,
                            float headingRad,
                            fwActuators_t *trimActuatorsOut,
                            bool applyToModel) {
  fw6dofComputePathTrim(model, targetAirspeed, altitudeMeters, headingRad, 0.0f,
                       trimActuatorsOut, applyToModel);
}

void fw6dofComputePathTrim(fw6dofModel_t *model, float targetAirspeed,
                          float altitudeMeters, float headingRad, float pathRad,
                          fwActuators_t *trimActuatorsOut, bool applyToModel) {
  if (!model) return;
  const fw6dofParams_t *prm = &model->params;
  const float Va = (targetAirspeed > 5.0f) ? targetAirspeed : 16.0f;
  fwActuators_t trimAct = {0};
  float thrust = 0.0f;
  // Scan for the first crossing because lift can fall near stall.
  float lo = -prm->alphaStall, hi = lo;
  for (int i = 1; i <= 80; ++i) {
    hi = prm->alphaStall * (i / 40.0f - 1.0f);
    if (trimResidual(prm, Va, hi, pathRad, &trimAct, &thrust) <= 0.0f) break;
    lo = hi;
  }
  for (int i = 0; i < 24; ++i) {
    float mid = 0.5f * (lo + hi);
    if (trimResidual(prm, Va, mid, pathRad, &trimAct, &thrust) > 0.0f) lo = mid;
    else hi = mid;
  }
  const float alpha = 0.5f * (lo + hi);
  trimResidual(prm, Va, alpha, pathRad, &trimAct, &thrust);
  const float propDenom = 0.5f * prm->rho * prm->propArea * prm->propCoeff;
  if (propDenom > 1e-6f && prm->kMotor > 1e-3f) {
    float exitSpeed = sqrtf(fmaxf(Va * Va + thrust / propDenom, 0.0f));
    trimAct.throttle = clampf(exitSpeed / prm->kMotor, 0.0f, 1.0f);
  }

  if (trimActuatorsOut) {
    *trimActuatorsOut = trimAct;
  }

  if (applyToModel) {
    model->state.actualActuators = trimAct;
    fw6dofSetPoseEuler(model,
                       0.0f, 0.0f, -altitudeMeters,
                       0.0f, alpha + pathRad, headingRad,
                       Va * cosf(alpha), 0.0f, Va * sinf(alpha),
                       0.0f, 0.0f, 0.0f);
    model->state.simTimeSec = 0.0;
  }
}

void fw6dofStep(fw6dofModel_t *model, const fwActuators_t *cmd, float dt) {
  if (!model || !cmd || dt <= 0.0f) return;

  const fw6dofParams_t *prm = &model->params;
  fw6dofState_t *st = &model->state;

  // Clamp commands and apply first-order servo dynamics
  fwActuators_t target = {
    clampf(cmd->aileron, -1.0f, 1.0f),
    clampf(cmd->elevator, -1.0f, 1.0f),
    clampf(cmd->rudder, -1.0f, 1.0f),
    clampf(cmd->throttle, 0.0f, 1.0f)
  };

  if (prm->actuatorTau > 1e-5f) {
    const float a = dt / (prm->actuatorTau + dt);
    st->actualActuators.aileron  += a * (target.aileron  - st->actualActuators.aileron);
    st->actualActuators.elevator += a * (target.elevator - st->actualActuators.elevator);
    st->actualActuators.rudder   += a * (target.rudder   - st->actualActuators.rudder);
    st->actualActuators.throttle += a * (target.throttle - st->actualActuators.throttle);
  } else {
    st->actualActuators = target;
  }

  rkState_t y0 = {
    st->pn, st->pe, st->pd,
    st->u, st->v, st->w,
    {st->q[0], st->q[1], st->q[2], st->q[3]},
    st->p, st->q_rate, st->r
  };

  rkState_t k1, k2, k3, k4, tmp;
  evalDerivatives(prm, &y0, &model->wind, &st->actualActuators, &k1);
  addScaledState(&y0, &k1, 0.5f * dt, &tmp);
  evalDerivatives(prm, &tmp, &model->wind, &st->actualActuators, &k2);
  addScaledState(&y0, &k2, 0.5f * dt, &tmp);
  evalDerivatives(prm, &tmp, &model->wind, &st->actualActuators, &k3);
  addScaledState(&y0, &k3, dt, &tmp);
  evalDerivatives(prm, &tmp, &model->wind, &st->actualActuators, &k4);

  const float h6 = dt / 6.0f;
  st->pn += h6 * (k1.pn + 2.0f*k2.pn + 2.0f*k3.pn + k4.pn);
  st->pe += h6 * (k1.pe + 2.0f*k2.pe + 2.0f*k3.pe + k4.pe);
  st->pd += h6 * (k1.pd + 2.0f*k2.pd + 2.0f*k3.pd + k4.pd);
  st->u  += h6 * (k1.u  + 2.0f*k2.u  + 2.0f*k3.u  + k4.u);
  st->v  += h6 * (k1.v  + 2.0f*k2.v  + 2.0f*k3.v  + k4.v);
  st->w  += h6 * (k1.w  + 2.0f*k2.w  + 2.0f*k3.w  + k4.w);
  for (int i = 0; i < 4; i++) {
    st->q[i] += h6 * (k1.q[i] + 2.0f*k2.q[i] + 2.0f*k3.q[i] + k4.q[i]);
  }
  normalizeQuat(st->q);
  st->p      += h6 * (k1.p      + 2.0f*k2.p      + 2.0f*k3.p      + k4.p);
  st->q_rate += h6 * (k1.q_rate + 2.0f*k2.q_rate + 2.0f*k3.q_rate + k4.q_rate);
  st->r      += h6 * (k1.r      + 2.0f*k2.r      + 2.0f*k3.r      + k4.r);

  // Straight runway with a rigid normal constraint and rolling resistance.
  // Release the nose wheel for rotation. During rollout lower the nose at
  // a bounded rate and apply longitudinal braking without reversing.
  if (model->runwayMode != FW_RUNWAY_OFF &&
      (st->pd >= 0.0f || model->runwayMode == FW_RUNWAY_BRAKE)) {
    float roll, pitch, yaw;
    quatToEuler(st->q, &roll, &pitch, &yaw);
    const bool braking = model->runwayMode == FW_RUNWAY_BRAKE;
    const float decel = 0.02f * prm->gravity + (braking ? model->brakeDecel : 0.0f);
    const float speed = fmaxf(0.0f, st->u*cosf(pitch) + st->w*sinf(pitch) - decel*dt);
    if (braking) {
      const float oldPitch = st->pitch;
      pitch = oldPitch - clampf(oldPitch, -0.3f*dt, 0.3f*dt);
      st->q_rate = (pitch - oldPitch) / dt;
    } else if (model->runwayMode == FW_RUNWAY_ROLL || pitch < 0.0f) {
      pitch = 0.0f;
      st->q_rate = 0.0f;
    }
    st->pd = st->v = st->p = st->r = 0.0f;
    st->u = speed * cosf(pitch);
    st->w = speed * sinf(pitch);
    eulerToQuat(0.0f, pitch, yaw, st->q);
    updateDerivedOutputs(model);
    // Include the runway reaction in the simulated accelerometer.
    const float accel = (speed - hypotf(y0.u, y0.w)) / dt;
    st->specForceX = accel*cosf(pitch) + prm->gravity*sinf(pitch);
    st->specForceY = 0.0f;
    st->specForceZ = accel*sinf(pitch) - prm->gravity*cosf(pitch);
    st->simTimeSec += (double)dt;
    return;
  }
  if (prm->enableGroundClamp && st->pd > 0.0f) {
    st->pd = 0.0f;
    if (st->w > 0.0f) st->w = 0.0f;
  }

  st->simTimeSec += (double)dt;
  updateDerivedOutputs(model);
}
