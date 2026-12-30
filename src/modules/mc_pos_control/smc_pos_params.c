/**
 * @file smc_pos_params.c
 * Tham so vong ngoai SMC (vi tri - van toc) - Bang 4.2, muc 2.8.
 */

/**
 * Lambda_p, x and y
 *
 * He so mat truot s_p = e_v + Lambda_p e_p (2.18).
 *
 * @unit 1/s
 * @min 0.1
 * @max 10
 * @decimal 2
 * @group Multicopter SMC Position
 */
PARAM_DEFINE_FLOAT(SMCP_LAM_XY, 1.2f);

/**
 * Lambda_p, z
 *
 * He so mat truot s_p = e_v + Lambda_p e_p (2.18).
 *
 * @unit 1/s
 * @min 0.1
 * @max 10
 * @decimal 2
 * @group Multicopter SMC Position
 */
PARAM_DEFINE_FLOAT(SMCP_LAM_Z, 1.5f);

/**
 * Gamma_p, x and y
 *
 * Do loi tuyen tinh trong (2.19).
 *
 * @unit 1/s
 * @min 0
 * @max 10
 * @decimal 2
 * @group Multicopter SMC Position
 */
PARAM_DEFINE_FLOAT(SMCP_GAM_XY, 1.0f);

/**
 * Gamma_p, z
 *
 * Do loi tuyen tinh trong (2.19).
 *
 * @unit 1/s
 * @min 0
 * @max 10
 * @decimal 2
 * @group Multicopter SMC Position
 */
PARAM_DEFINE_FLOAT(SMCP_GAM_Z, 1.5f);

/**
 * Boundary layer Phi_p, x and y
 *
 * Be day lop bien cua sat(s_p/Phi_p).
 * Chot 1.0 tu thu Gazebo: K_v = Lambda_p + Gamma_p + k_p/Phi_p = 4.2 1/s, K_v*tau ~ 0.63 < 1
 * (0.5 bam tot hon 1 cm nhung gia toc cham 5 m/s^2, nghieng 24 do, rung gap doi).
 *
 * @unit m/s
 * @min 0.05
 * @max 5
 * @decimal 2
 * @group Multicopter SMC Position
 */
PARAM_DEFINE_FLOAT(SMCP_PHI_XY, 1.0f);

/**
 * Boundary layer Phi_p, z
 *
 * Be day lop bien cua sat(s_p/Phi_p).
 *
 * @unit m/s
 * @min 0.05
 * @max 5
 * @decimal 2
 * @group Multicopter SMC Position
 */
PARAM_DEFINE_FLOAT(SMCP_PHI_Z, 0.5f);

/**
 * Switching gain k_p
 *
 * Do loi chuyen mach vong ngoai (Bang 4.1).
 *
 * @unit m/s^2
 * @min 0
 * @max 20
 * @decimal 2
 * @group Multicopter SMC Position
 */
PARAM_DEFINE_FLOAT(SMCP_KS, 2.0f);

/**
 * Acceleration limit per axis
 *
 * Gioi han |a_v| moi truc (Bang 4.2).
 *
 * @unit m/s^2
 * @min 1
 * @max 15
 * @decimal 1
 * @group Multicopter SMC Position
 */
PARAM_DEFINE_FLOAT(SMCP_AMAX, 5.0f);

/**
 * Landing assist integral gain
 *
 * SMC toan trinh: khi da cham dat ma van co lenh ha (lenh ha, |vz| < 0,15 m/s lien tuc 1 s),
 * a_L = -k_L * tich phan s_p,z duoc cong vao truc z de keo luc nang xuong nguong low-throttle
 * cua land_detector (thay tich phan PID). 0 = tat.
 *
 * @unit m/s^2
 * @min 0
 * @max 20
 * @decimal 1
 * @group Multicopter SMC Position
 */
PARAM_DEFINE_FLOAT(SMCP_KI_LND, 3.0f);
