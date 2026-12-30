/**
 * @file pid_pos_params.c
 * Tham so PD/PID tu viet, vong ngoai (PidPos.hpp) - F450, nhanh pid2.
 * Mac dinh: PD o truc xy, con tich phan o truc z (de ha canh tu disarm). Bo PID truoc 30/12/2026: PIDP_KI_XY 1.
 * Tuong duong SMC trong lop bien: Kd = Lambda + Gamma + k/Phi,  Kp = Lambda (Gamma + k/Phi).
 */

/**
 * Position PID proportional gain, x and y
 *
 * Bang do loi tuong duong cua SMC trong lop bien: 1.2 (1 + 2/1).
 * Don vi: 1/s^2.
 *
 * @min 0
 * @max 20
 * @decimal 2
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDP_KP_XY, 3.6f);

/**
 * Position PID proportional gain, z
 *
 * Bang do loi tuong duong cua SMC trong lop bien: 1.5 (1.5 + 2/0.5).
 * Don vi: 1/s^2.
 *
 * @min 0
 * @max 40
 * @decimal 2
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDP_KP_Z, 8.25f);

/**
 * Position PID integral gain, x and y
 *
 * 0 = tat tich phan (PD, mac dinh). Bo PID: 1.0.
 * Don vi: 1/s^3.
 *
 * @min 0
 * @max 10
 * @decimal 2
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDP_KI_XY, 0.0f);

/**
 * Position PID integral gain, z
 *
 * 0 = tat tich phan (thanh PD). Khi do ha canh co the khong tu disarm: dat 0 chi cho truc xy.
 * Don vi: 1/s^3.
 *
 * @min 0
 * @max 20
 * @decimal 2
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDP_KI_Z, 2.5f);

/**
 * Position PID derivative gain, x and y
 *
 * Bang do loi tuong duong cua SMC trong lop bien: 1.2 + 1 + 2/1.
 *
 * @unit 1/s
 * @min 0.1
 * @max 20
 * @decimal 2
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDP_KD_XY, 4.2f);

/**
 * Position PID derivative gain, z
 *
 * Bang do loi tuong duong cua SMC trong lop bien: 1.5 + 1.5 + 2/0.5.
 *
 * @unit 1/s
 * @min 0.1
 * @max 20
 * @decimal 2
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDP_KD_Z, 7.0f);

/**
 * Position PID integral limit per axis
 *
 * Gioi han phan gia toc do tich phan sinh ra.
 *
 * @unit m/s^2
 * @min 0
 * @max 10
 * @decimal 1
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDP_IMAX, 4.0f);

/**
 * Acceleration limit per axis
 *
 * Giong SMCP_AMAX.
 *
 * @unit m/s^2
 * @min 1
 * @max 15
 * @decimal 1
 * @group Multicopter Custom PID
 */
PARAM_DEFINE_FLOAT(PIDP_AMAX, 5.0f);
