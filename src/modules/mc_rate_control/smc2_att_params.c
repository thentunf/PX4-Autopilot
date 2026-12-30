/**
 * @file smc2_att_params.c
 * Tham so SMC 2 tang, vong trong tu the -> mo-men (Smc2Att.hpp) - F450, nhanh smc2.
 */

/**
 * Sliding surface slope, roll and pitch
 *
 * lambda trong s = w_e - lambda e_q. Quy doi tu SMC 3 tang: K_a + k_a/Phi_a = 3 + 0.8/0.4.
 *
 * @unit 1/s
 * @min 0
 * @max 20
 * @decimal 2
 * @group Multicopter SMC
 */
PARAM_DEFINE_FLOAT(SMC2_LAM_RP, 5.0f);

/**
 * Sliding surface slope, yaw
 *
 * lambda trong s = w_e - lambda e_q. Quy doi tu SMC 3 tang: 1.5 + 0.5/0.4.
 *
 * @unit 1/s
 * @min 0
 * @max 20
 * @decimal 2
 * @group Multicopter SMC
 */
PARAM_DEFINE_FLOAT(SMC2_LAM_Y, 2.75f);

/**
 * Linear reaching gain K, roll and pitch
 *
 * Giong SMCR_K_RP cua SMC 3 tang.
 *
 * @unit 1/s
 * @min 0
 * @max 50
 * @decimal 1
 * @group Multicopter SMC
 */
PARAM_DEFINE_FLOAT(SMC2_K_RP, 12.0f);

/**
 * Linear reaching gain K, yaw
 *
 * Giong SMCR_K_Y cua SMC 3 tang.
 *
 * @unit 1/s
 * @min 0
 * @max 50
 * @decimal 1
 * @group Multicopter SMC
 */
PARAM_DEFINE_FLOAT(SMC2_K_Y, 3.0f);

/**
 * Switching gain k
 *
 * Phai lon hon chan tren cua nhieu |H|. Giong SMCR_KS.
 *
 * @unit rad/s^2
 * @min 0
 * @max 100
 * @decimal 2
 * @group Multicopter SMC
 */
PARAM_DEFINE_FLOAT(SMC2_KS, 12.0f);

/**
 * Boundary layer width Phi, roll and pitch
 *
 * Be day lop bien cua sat(s/Phi). Do loi giam chan Kd = K + k/Phi + lambda = 23 1/s.
 *
 * @unit rad/s
 * @min 0.01
 * @max 5
 * @decimal 3
 * @group Multicopter SMC
 */
PARAM_DEFINE_FLOAT(SMC2_PHI_RP, 2.0f);

/**
 * Boundary layer width Phi, yaw
 *
 * Do loi giam chan Kd = K + k/Phi + lambda = 11.75 1/s.
 * Bay that 09/12/2026: do loi yaw khoang 25-30 1/s gay dao dong 20 Hz. Khong giam Phi theo SITL.
 *
 * @unit rad/s
 * @min 0.01
 * @max 5
 * @decimal 3
 * @group Multicopter SMC
 */
PARAM_DEFINE_FLOAT(SMC2_PHI_Y, 2.0f);

/**
 * Torque limit, roll and pitch
 *
 * Giong SMCR_TMAX_RP.
 *
 * @unit Nm
 * @min 0.05
 * @max 10
 * @decimal 3
 * @group Multicopter SMC
 */
PARAM_DEFINE_FLOAT(SMC2_TMAX_RP, 1.5f);

/**
 * Torque limit, yaw
 *
 * Giong SMCR_TMAX_Y.
 *
 * @unit Nm
 * @min 0.01
 * @max 5
 * @decimal 3
 * @group Multicopter SMC
 */
PARAM_DEFINE_FLOAT(SMC2_TMAX_Y, 0.15f);

/**
 * Nominal inertia Jxx
 *
 * Giong SMCR_JXX.
 *
 * @unit kg m^2
 * @min 0.001
 * @max 1
 * @decimal 5
 * @group Multicopter SMC
 */
PARAM_DEFINE_FLOAT(SMC2_JXX, 0.01484f);

/**
 * Nominal inertia Jyy
 *
 * Giong SMCR_JYY.
 *
 * @unit kg m^2
 * @min 0.001
 * @max 1
 * @decimal 5
 * @group Multicopter SMC
 */
PARAM_DEFINE_FLOAT(SMC2_JYY, 0.01547f);

/**
 * Nominal inertia Jzz
 *
 * Giong SMCR_JZZ.
 *
 * @unit kg m^2
 * @min 0.001
 * @max 1
 * @decimal 5
 * @group Multicopter SMC
 */
PARAM_DEFINE_FLOAT(SMC2_JZZ, 0.02492f);

/**
 * Torque per unit normalized roll/pitch torque
 *
 * Giong SMCR_S_RP: 2 sqrt(2) a f_max.
 *
 * @unit Nm
 * @min 0.01
 * @max 50
 * @decimal 3
 * @group Multicopter SMC
 */
PARAM_DEFINE_FLOAT(SMC2_S_RP, 4.517f);

/**
 * Torque per unit normalized yaw torque
 *
 * Giong SMCR_S_Y: 4 kappa f_max.
 *
 * @unit Nm
 * @min 0.001
 * @max 10
 * @decimal 3
 * @group Multicopter SMC
 */
PARAM_DEFINE_FLOAT(SMC2_S_Y, 0.64f);
