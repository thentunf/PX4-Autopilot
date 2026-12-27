/**
 * @file pid_rate_params.c
 * Tham so PID tu viet, vong toc do goc (PidRate.hpp) - F450, nhanh pid. Kp tuong duong K + k/Phi cua SMC.
 */

/**
 * Rate PID proportional gain, roll and pitch
 *
 * Bang do loi tuong duong cua SMC trong lop bien: 12 + 12/2.
 *
 * @unit 1/s
 * @min 0
 * @max 50
 * @decimal 1
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDR_KP_RP, 18.0f);

/**
 * Rate PID proportional gain, yaw
 *
 * Bang do loi tuong duong cua SMC trong lop bien: 3 + 12/2.
 * Bay that 09/12/2026: do loi yaw khoang 25-30 1/s gay dao dong 20 Hz. Khong tang theo SITL.
 *
 * @unit 1/s
 * @min 0
 * @max 25
 * @decimal 1
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDR_KP_Y, 9.0f);

/**
 * Rate PID integral gain, roll and pitch
 *
 * 0 = tat tich phan (thanh PD).
 * Don vi: 1/s^2.
 *
 * @min 0
 * @max 200
 * @decimal 1
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDR_KI_RP, 18.0f);

/**
 * Rate PID integral gain, yaw
 *
 * 0 = tat tich phan (thanh PD).
 * Don vi: 1/s^2.
 *
 * @min 0
 * @max 100
 * @decimal 1
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDR_KI_Y, 9.0f);

/**
 * Rate PID derivative gain, roll and pitch
 *
 * Nhan voi gia toc goc do duoc (da loc IMU_DGYRO_CUTOFF). Mac dinh 0: SMC khong co khau nay o vong toc do goc.
 *
 * @min 0
 * @max 2
 * @decimal 3
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDR_KD_RP, 0.0f);

/**
 * Rate PID derivative gain, yaw
 *
 * Nhu PIDR_KD_RP.
 *
 * @min 0
 * @max 2
 * @decimal 3
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDR_KD_Y, 0.0f);

/**
 * Integral torque limit, roll and pitch
 *
 * Gioi han phan mo-men do tich phan sinh ra.
 *
 * @unit Nm
 * @min 0
 * @max 5
 * @decimal 3
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDR_IMAX_RP, 0.3f);

/**
 * Integral torque limit, yaw
 *
 * Gioi han phan mo-men do tich phan sinh ra.
 *
 * @unit Nm
 * @min 0
 * @max 1
 * @decimal 3
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDR_IMAX_Y, 0.08f);

/**
 * Torque limit, roll and pitch
 *
 * Giong SMCR_TMAX_RP.
 *
 * @unit Nm
 * @min 0.05
 * @max 10
 * @decimal 3
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDR_TMAX_RP, 1.5f);

/**
 * Torque limit, yaw
 *
 * Giong SMCR_TMAX_Y.
 *
 * @unit Nm
 * @min 0.01
 * @max 5
 * @decimal 3
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDR_TMAX_Y, 0.15f);

/**
 * Nominal inertia Jxx
 *
 * Giong SMCR_JXX.
 *
 * @unit kg m^2
 * @min 0.001
 * @max 1
 * @decimal 5
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDR_JXX, 0.01484f);

/**
 * Nominal inertia Jyy
 *
 * Giong SMCR_JYY.
 *
 * @unit kg m^2
 * @min 0.001
 * @max 1
 * @decimal 5
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDR_JYY, 0.01547f);

/**
 * Nominal inertia Jzz
 *
 * Giong SMCR_JZZ.
 *
 * @unit kg m^2
 * @min 0.001
 * @max 1
 * @decimal 5
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDR_JZZ, 0.02492f);

/**
 * Torque per unit normalized roll/pitch torque
 *
 * Giong SMCR_S_RP: 2 sqrt(2) a f_max.
 *
 * @unit Nm
 * @min 0.01
 * @max 50
 * @decimal 3
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDR_S_RP, 4.517f);

/**
 * Torque per unit normalized yaw torque
 *
 * Giong SMCR_S_Y: 4 kappa f_max.
 *
 * @unit Nm
 * @min 0.001
 * @max 10
 * @decimal 3
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDR_S_Y, 0.64f);

/**
 * Cutoff frequency of rate setpoint derivative
 *
 * Giong SMCR_WSPD_CUT.
 *
 * @unit Hz
 * @min 1
 * @max 100
 * @decimal 1
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDR_WSPD_CUT, 20.0f);
