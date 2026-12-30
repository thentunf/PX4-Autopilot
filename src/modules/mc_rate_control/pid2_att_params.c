/**
 * @file pid2_att_params.c
 * Tham so bo PD 2 tang tu viet, vong trong tu the -> mo-men (Pid2Att.hpp) - F450, nhanh pid2.
 * Mac dinh Ki = 0 (PD), tu 30/12/2026. Bo PID truoc do (commit 598ef8c979): KP 108 / 33.75, KI 90 / 24.75, PIDP_KI_XY 1.
 */

/**
 * Attitude PID proportional gain, roll and pitch
 *
 * Do loi tuong duong cua SMC 2 tang trong lop bien: (K + k/Phi) lambda = 18 x 5.
 * Khi bat tich phan (KI 90) thi dung 108.
 * Don vi: 1/s^2.
 *
 * @min 0
 * @max 300
 * @decimal 1
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PID2_KP_RP, 90.0f);

/**
 * Attitude PID proportional gain, yaw
 *
 * Do loi tuong duong cua SMC 2 tang trong lop bien: (K + k/Phi) lambda = 9 x 2.75.
 * Khi bat tich phan (KI 24.75) thi dung 33.75.
 * Don vi: 1/s^2.
 *
 * @min 0
 * @max 150
 * @decimal 2
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PID2_KP_Y, 24.75f);

/**
 * Attitude PID integral gain, roll and pitch
 *
 * 0 = tat tich phan (PD, mac dinh). Bo PID: 90, kem KP 108.
 * Don vi: 1/s^3.
 *
 * @min 0
 * @max 500
 * @decimal 1
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PID2_KI_RP, 0.0f);

/**
 * Attitude PID integral gain, yaw
 *
 * 0 = tat tich phan (PD, mac dinh). Bo PID: 24.75, kem KP 33.75.
 * Don vi: 1/s^3.
 *
 * @min 0
 * @max 200
 * @decimal 2
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PID2_KI_Y, 0.0f);

/**
 * Attitude PID derivative gain, roll and pitch
 *
 * Nhan voi toc do goc do duoc. Bang Kd tuong duong cua SMC 2 tang: 18 + 5.
 *
 * @unit 1/s
 * @min 0
 * @max 50
 * @decimal 1
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PID2_KD_RP, 23.0f);

/**
 * Attitude PID derivative gain, yaw
 *
 * Nhan voi toc do goc do duoc. Bang Kd tuong duong cua SMC 2 tang: 9 + 2.75.
 * Bay that 09/12/2026: do loi yaw khoang 25-30 1/s gay dao dong 20 Hz. Khong tang theo SITL.
 *
 * @unit 1/s
 * @min 0
 * @max 25
 * @decimal 2
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PID2_KD_Y, 11.75f);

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
PARAM_DEFINE_FLOAT(PID2_IMAX_RP, 0.3f);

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
PARAM_DEFINE_FLOAT(PID2_IMAX_Y, 0.08f);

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
PARAM_DEFINE_FLOAT(PID2_TMAX_RP, 1.5f);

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
PARAM_DEFINE_FLOAT(PID2_TMAX_Y, 0.15f);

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
PARAM_DEFINE_FLOAT(PID2_JXX, 0.01484f);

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
PARAM_DEFINE_FLOAT(PID2_JYY, 0.01547f);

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
PARAM_DEFINE_FLOAT(PID2_JZZ, 0.02492f);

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
PARAM_DEFINE_FLOAT(PID2_S_RP, 4.517f);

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
PARAM_DEFINE_FLOAT(PID2_S_Y, 0.64f);
