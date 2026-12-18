import ctypes
from enum import IntEnum


class FeedbackSource(IntEnum):
    KALMAN = 0
    TRUTH = 1


class FlightMode(IntEnum):
    MANUAL = 0
    RATE = 1
    STABILIZE = 2
    WAYPOINT = 3


class RunwayMode(IntEnum):
    OFF = 0
    ROLL = 1
    ROTATE = 2
    BRAKE = 3


class MpuAccRange(IntEnum):
    ACC_2G = 0
    ACC_4G = 1
    ACC_8G = 2
    ACC_16G = 3


class MpuGyroRange(IntEnum):
    GYRO_250DPS = 0
    GYRO_500DPS = 1
    GYRO_1000DPS = 2
    GYRO_2000DPS = 3


class QmcRange(IntEnum):
    RANGE_2G = 0
    RANGE_8G = 1
    RANGE_12G = 2
    RANGE_30G = 3


class Fw6DofParams(ctypes.Structure):
    _fields_ = [
        ("mass", ctypes.c_float),
        ("Jx", ctypes.c_float),
        ("Jy", ctypes.c_float),
        ("Jz", ctypes.c_float),
        ("Jxz", ctypes.c_float),
        ("gravity", ctypes.c_float),
        ("rho", ctypes.c_float),
        ("wingArea", ctypes.c_float),
        ("wingSpan", ctypes.c_float),
        ("chord", ctypes.c_float),
        ("maxAileronRad", ctypes.c_float),
        ("maxElevatorRad", ctypes.c_float),
        ("maxRudderRad", ctypes.c_float),
        ("propArea", ctypes.c_float),
        ("propCoeff", ctypes.c_float),
        ("kMotor", ctypes.c_float),
        ("kTp", ctypes.c_float),
        ("kOmega", ctypes.c_float),
        ("CL0", ctypes.c_float),
        ("CL_alpha", ctypes.c_float),
        ("CL_q", ctypes.c_float),
        ("CL_de", ctypes.c_float),
        ("CDp", ctypes.c_float),
        ("oswaldE", ctypes.c_float),
        ("CD_de", ctypes.c_float),
        ("alphaStall", ctypes.c_float),
        ("stallBlend", ctypes.c_float),
        ("Cm0", ctypes.c_float),
        ("Cm_alpha", ctypes.c_float),
        ("Cm_q", ctypes.c_float),
        ("Cm_de", ctypes.c_float),
        ("CY0", ctypes.c_float),
        ("CY_beta", ctypes.c_float),
        ("CY_p", ctypes.c_float),
        ("CY_r", ctypes.c_float),
        ("CY_da", ctypes.c_float),
        ("CY_dr", ctypes.c_float),
        ("Cl0", ctypes.c_float),
        ("Cl_beta", ctypes.c_float),
        ("Cl_p", ctypes.c_float),
        ("Cl_r", ctypes.c_float),
        ("Cl_da", ctypes.c_float),
        ("Cl_dr", ctypes.c_float),
        ("Cn0", ctypes.c_float),
        ("Cn_beta", ctypes.c_float),
        ("Cn_p", ctypes.c_float),
        ("Cn_r", ctypes.c_float),
        ("Cn_da", ctypes.c_float),
        ("Cn_dr", ctypes.c_float),
        ("actuatorTau", ctypes.c_float),
        ("enableGroundClamp", ctypes.c_bool),
    ]


class FwActuators(ctypes.Structure):
    _fields_ = [
        ("aileron", ctypes.c_float),
        ("elevator", ctypes.c_float),
        ("rudder", ctypes.c_float),
        ("throttle", ctypes.c_float),
    ]


class Mpu6050SimConfig(ctypes.Structure):
    _fields_ = [
        ("accRange", ctypes.c_int),
        ("gyroRange", ctypes.c_int),
        ("sampleRateHz", ctypes.c_float),
        ("dlpfCutoffHz", ctypes.c_float),
        ("accBiasG", ctypes.c_float * 3),
        ("gyroBiasDeg", ctypes.c_float * 3),
        ("accNoiseStdG", ctypes.c_float),
        ("gyroNoiseStdDeg", ctypes.c_float),
        ("gyroBiasWalkDeg", ctypes.c_float),
        ("accScaleErr", ctypes.c_float * 3),
        ("gyroScaleErr", ctypes.c_float * 3),
        ("seed", ctypes.c_uint64),
    ]


class Qmc5883pSimConfig(ctypes.Structure):
    _fields_ = [
        ("range", ctypes.c_int),
        ("odrHz", ctypes.c_float),
        ("earthFieldNedGauss", ctypes.c_float * 3),
        ("hardIronGauss", ctypes.c_float * 3),
        ("softIronMat", (ctypes.c_float * 3) * 3),
        ("noiseStdGauss", ctypes.c_float),
        ("seed", ctypes.c_uint64),
    ]


class GpsNeo6mSimConfig(ctypes.Structure):
    _fields_ = [
        ("updateRateHz", ctypes.c_float),
        ("latencySec", ctypes.c_float),
        ("posNoiseStdHorizM", ctypes.c_float),
        ("posNoiseStdVertM", ctypes.c_float),
        ("velNoiseStdMps", ctypes.c_float),
        ("walkSigmaM", ctypes.c_float),
        ("walkTauSec", ctypes.c_float),
        ("homeLatDeg", ctypes.c_double),
        ("homeLonDeg", ctypes.c_double),
        ("homeAltM", ctypes.c_float),
        ("numSat", ctypes.c_uint8),
        ("dropoutActive", ctypes.c_bool),
        ("seed", ctypes.c_uint64),
    ]


class SensorsSimConfig(ctypes.Structure):
    _fields_ = [
        ("mpu", Mpu6050SimConfig),
        ("qmc", Qmc5883pSimConfig),
        ("gps", GpsNeo6mSimConfig),
    ]


class KalmanCoreConfig(ctypes.Structure):
    _fields_ = [
        ("procNoiseAcc_xy", ctypes.c_float),
        ("procNoiseAcc_z", ctypes.c_float),
        ("procNoiseVel", ctypes.c_float),
        ("procNoisePos", ctypes.c_float),
        ("procNoiseAtt", ctypes.c_float),
        ("measNoiseBaro", ctypes.c_float),
        ("measNoiseGyro_rollpitch", ctypes.c_float),
        ("measNoiseGyro_yaw", ctypes.c_float),
        ("initialX", ctypes.c_float),
        ("initialY", ctypes.c_float),
        ("initialZ", ctypes.c_float),
        ("initialYaw", ctypes.c_float),
        ("initialRoll", ctypes.c_float),
        ("initialPitch", ctypes.c_float),
        ("initialVx", ctypes.c_float),
        ("initialVy", ctypes.c_float),
        ("initialVz", ctypes.c_float),
        ("disableZeroReversion", ctypes.c_bool),
    ]


class FwKalmanConfig(ctypes.Structure):
    _fields_ = [
        ("coreCfg", KalmanCoreConfig),
        ("estimatorRateHz", ctypes.c_float),
        ("gpsPosStdHorizM", ctypes.c_float),
        ("gpsPosStdVertM", ctypes.c_float),
        ("gpsVelStdHorizMps", ctypes.c_float),
        ("gpsVelStdVertMps", ctypes.c_float),
        ("magYawStdRad", ctypes.c_float),
        ("accelGravStdMps2", ctypes.c_float),
        ("enableGpsPosFusion", ctypes.c_bool),
        ("enableGpsVelFusion", ctypes.c_bool),
        ("enableMagYawFusion", ctypes.c_bool),
        ("enableAccelGravFusion", ctypes.c_bool),
        ("maxPosBoundM", ctypes.c_float),
        ("maxVelBoundMps", ctypes.c_float),
    ]


class FwStabilizerConfig(ctypes.Structure):
    _fields_ = [
        ("rollRateKp", ctypes.c_float),
        ("rollRateKi", ctypes.c_float),
        ("rollRateKd", ctypes.c_float),
        ("rollRateILimit", ctypes.c_float),
        ("pitchRateKp", ctypes.c_float),
        ("pitchRateKi", ctypes.c_float),
        ("pitchRateKd", ctypes.c_float),
        ("pitchRateILimit", ctypes.c_float),
        ("yawRateKp", ctypes.c_float),
        ("yawRateKi", ctypes.c_float),
        ("yawRateKd", ctypes.c_float),
        ("yawRateILimit", ctypes.c_float),
        ("rollKp", ctypes.c_float),
        ("rollKi", ctypes.c_float),
        ("rollKd", ctypes.c_float),
        ("rollILimit", ctypes.c_float),
        ("maxRollRateDeg", ctypes.c_float),
        ("pitchKp", ctypes.c_float),
        ("pitchKi", ctypes.c_float),
        ("pitchKd", ctypes.c_float),
        ("pitchILimit", ctypes.c_float),
        ("maxPitchRateDeg", ctypes.c_float),
        ("speedKp", ctypes.c_float),
        ("speedKi", ctypes.c_float),
        ("speedKd", ctypes.c_float),
        ("speedILimit", ctypes.c_float),
        ("trimElevator", ctypes.c_float),
        ("trimThrottle", ctypes.c_float),
        ("maxBankDeg", ctypes.c_float),
        ("maxPitchUpDeg", ctypes.c_float),
        ("maxPitchDownDeg", ctypes.c_float),
        ("enableTurnCoordination", ctypes.c_bool),
        ("attitudeRateHz", ctypes.c_float),
        ("rateLoopHz", ctypes.c_float),
        ("dFilterCutoffHz", ctypes.c_float),
        ("enableDFilter", ctypes.c_bool),
    ]


class FwStabilizerSetpoint(ctypes.Structure):
    _fields_ = [
        ("rollDeg", ctypes.c_float),
        ("pitchDeg", ctypes.c_float),
        ("yawDeg", ctypes.c_float),
        ("rollRateDeg", ctypes.c_float),
        ("pitchRateDeg", ctypes.c_float),
        ("yawRateDeg", ctypes.c_float),
        ("airspeedMps", ctypes.c_float),
        ("throttle", ctypes.c_float),
        ("holdAirspeed", ctypes.c_bool),
        ("manualActuators", FwActuators),
    ]


class FwWaypoint(ctypes.Structure):
    _fields_ = [
        ("northM", ctypes.c_float),
        ("eastM", ctypes.c_float),
        ("altM", ctypes.c_float),
        ("speedMps", ctypes.c_float),
        ("acceptanceRadiusM", ctypes.c_float),
        ("loiterRadiusM", ctypes.c_float),
    ]


class FwWaypointNavConfig(ctypes.Structure):
    _fields_ = [
        ("navRateHz", ctypes.c_float),
        ("l1DistanceM", ctypes.c_float),
        ("l1Gain", ctypes.c_float),
        ("maxBankDeg", ctypes.c_float),
        ("altKp", ctypes.c_float),
        ("altKi", ctypes.c_float),
        ("altKd", ctypes.c_float),
        ("altILimit", ctypes.c_float),
        ("maxPitchUpDeg", ctypes.c_float),
        ("maxPitchDownDeg", ctypes.c_float),
        ("trimPitchDeg", ctypes.c_float),
        ("kOrbit", ctypes.c_float),
        ("loopMission", ctypes.c_bool),
    ]


class SilConfig(ctypes.Structure):
    _fields_ = [
        ("simDtSec", ctypes.c_float),
        ("feedbackSource", ctypes.c_int),
        ("runSensfusion6Compare", ctypes.c_bool),
        ("plantParams", Fw6DofParams),
        ("sensorCfg", SensorsSimConfig),
        ("kalmanCfg", FwKalmanConfig),
        ("stabCfg", FwStabilizerConfig),
        ("navCfg", FwWaypointNavConfig),
    ]


class SilTelemetry(ctypes.Structure):
    _fields_ = [
        ("timeSec", ctypes.c_double),
        ("stepCount", ctypes.c_uint64),
        ("truePn", ctypes.c_float),
        ("truePe", ctypes.c_float),
        ("truePd", ctypes.c_float),
        ("trueVn", ctypes.c_float),
        ("trueVe", ctypes.c_float),
        ("trueVd", ctypes.c_float),
        ("trueRollDeg", ctypes.c_float),
        ("truePitchDeg", ctypes.c_float),
        ("trueYawDeg", ctypes.c_float),
        ("trueP", ctypes.c_float),
        ("trueQ", ctypes.c_float),
        ("trueR", ctypes.c_float),
        ("trueAirspeedMps", ctypes.c_float),
        ("trueAlphaDeg", ctypes.c_float),
        ("trueBetaDeg", ctypes.c_float),
        ("mpuRawAcc", ctypes.c_int16 * 3),
        ("mpuRawGyro", ctypes.c_int16 * 3),
        ("mpuAccG", ctypes.c_float * 3),
        ("mpuGyroDeg", ctypes.c_float * 3),
        ("qmcRawMag", ctypes.c_int16 * 3),
        ("qmcMagGauss", ctypes.c_float * 3),
        ("qmcDataReady", ctypes.c_bool),
        ("gpsLatDeg", ctypes.c_double),
        ("gpsLonDeg", ctypes.c_double),
        ("gpsAltM", ctypes.c_float),
        ("gpsPosNed", ctypes.c_float * 3),
        ("gpsVelNed", ctypes.c_float * 3),
        ("gpsFixType", ctypes.c_uint8),
        ("gpsDataReady", ctypes.c_bool),
        ("estPn", ctypes.c_float),
        ("estPe", ctypes.c_float),
        ("estPd", ctypes.c_float),
        ("estVn", ctypes.c_float),
        ("estVe", ctypes.c_float),
        ("estVd", ctypes.c_float),
        ("estRollDeg", ctypes.c_float),
        ("estPitchDeg", ctypes.c_float),
        ("estYawDeg", ctypes.c_float),
        ("kalmanPredictCount", ctypes.c_uint32),
        ("kalmanGpsCount", ctypes.c_uint32),
        ("kalmanMagCount", ctypes.c_uint32),
        ("kalmanPosStd", ctypes.c_float * 3),
        ("kalmanAttStd", ctypes.c_float * 3),
        ("sf6RollDeg", ctypes.c_float),
        ("sf6PitchDeg", ctypes.c_float),
        ("sf6YawDeg", ctypes.c_float),
        ("cmdRollDeg", ctypes.c_float),
        ("cmdPitchDeg", ctypes.c_float),
        ("cmdAirspeedMps", ctypes.c_float),
        ("actAileron", ctypes.c_float),
        ("actElevator", ctypes.c_float),
        ("actRudder", ctypes.c_float),
        ("actThrottle", ctypes.c_float),
        ("navActiveWp", ctypes.c_uint32),
        ("navWpReached", ctypes.c_uint32),
        ("navDistToTargetM", ctypes.c_float),
        ("navCrossTrackErrM", ctypes.c_float),
        ("navAltErrM", ctypes.c_float),
        ("navMissionComplete", ctypes.c_bool),
        ("navLoitering", ctypes.c_bool),
    ]
