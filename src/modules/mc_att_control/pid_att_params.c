/**
 * @file pid_att_params.c
 * Tham so PID tu viet, tang tu the (PidAtt.hpp, chi khau P) - F450, nhanh pid.
 */

/**
 * Attitude proportional gain, roll and pitch
 *
 * Bang do loi tuong duong cua SMC trong lop bien: 3 + 0.8/0.4.
 *
 * @unit 1/s
 * @min 0
 * @max 12
 * @decimal 2
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDA_KP_RP, 5.0f);

/**
 * Attitude proportional gain, yaw
 *
 * Bang do loi tuong duong cua SMC trong lop bien: 1.5 + 0.5/0.4.
 *
 * @unit 1/s
 * @min 0
 * @max 12
 * @decimal 2
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDA_KP_Y, 2.75f);
