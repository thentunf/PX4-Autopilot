/**
 * SmcPos.hpp - Dieu khien truot vong ngoai (vi tri - van toc) cho PX4 mc_pos_control (F450).
 *
 * Luat (bao cao, muc 2.8), he NED, tung truc:
 *   e_p = p - p_d                                                    (2.18)
 *   e_v = v - v_d                                                    (2.18)
 *   s_p = e_v + Lambda_p e_p                                         (2.18)
 *   a_v = a_d - Lambda_p e_v - Gamma_p s_p - k_p sat(s_p/Phi_p)   (2.19)
 *
 * Xu ly thuc te trong PX4 (khong co trong bao cao, nen ghi vao muc 4.6):
 *  - PX4 dung NaN cho truc khong dieu khien:
 *      co p_d           -> e_p nhu (2.18)
 *      chi co v_d       -> e_p = 0, s_p = e_v (vd. ha canh, keo can o Position mode)
 *      chi co a_d       -> truyen thang a_v = a_d (vd. "idle" tren mat dat: a_d = +100)
 *  - Van toc tham chieu v_r = v_d - Lambda_p e_p bi gioi han boi MPC_XY_VEL_MAX, MPC_Z_VEL_MAX_UP/DN
 *    (giong PX4), s_p = v - v_r. Khi bi gioi han, so hang -Lambda_p e_v bi bo.
 *  - Gioi han |a_v| <= a_max moi truc; rieng chieu XUONG truc z cho toi g (luc nang ve MPC_THR_MIN,
 *    can khi ha canh de land_detector nhan ra cham dat).
 *  - Ho tro ha canh: khi mat dat chan UAV ma van co lenh ha, them
 *      a_L = -k_L * integral(s_p,z) dt,   0 <= a_L <= g
 *    vao truc z (chi trong pha nay, reset khi het lenh ha). s_p,z < 0 (UAV cham hon v_r) nen a_L tang dan,
 *    luc nang giam toi nguong low-throttle cua land_detector -> PX4 tu cat luc nang. Thay vai tro tich phan PID.
 */
#pragma once

#include <matrix/math.hpp>
#include <mathlib/mathlib.h>
#include <px4_platform_common/defines.h>
#include <lib/geo/geo.h>                 // CONSTANTS_ONE_G

class SmcPos
{
public:
	struct Params {
		matrix::Vector3f lambda{1.2f, 1.2f, 1.5f};   // 1/s   Lambda_p
		matrix::Vector3f gamma{1.f, 1.f, 1.5f};      // 1/s   Gamma_p
		matrix::Vector3f phi{0.5f, 0.5f, 0.5f};      // m/s   Phi_p
		float k{2.f};                                // m/s^2 k_p do loi chuyen mach
		float acc_max{5.f};                          // m/s^2 gioi han |a_v| moi truc
		float k_land{3.f};                           // 1/s^2 k_L ho tro ha canh (SMCP_KI_LND)
	};

	void setParams(const Params &p) { _p = p; }

	/**
	 * @param pos, vel        p, v do duoc (NED)
	 * @param pos_sp, vel_sp  p_d, v_d tu trajectory_setpoint (co the NaN)
	 * @param acc_ff          a_d tu trajectory_setpoint (NaN -> 0)
	 * @param vel_max_xy      gioi han van toc ngang [m/s]
	 * @param vel_max_up      gioi han van toc len [m/s] (>= 0)
	 * @param vel_max_down    gioi han van toc xuong [m/s] (>= 0)
	 * @return a_v (NED, m/s^2) - gia toc dat truoc buoc chuyen doi sang luc nang + tu the
	 */
	matrix::Vector3f update(const matrix::Vector3f &pos, const matrix::Vector3f &vel,
				const float pos_sp[3], const float vel_sp[3], const float acc_ff[3],
				const float vel_max_xy, const float vel_max_up, const float vel_max_down)
	{
		bool has_pos[3];
		bool controlled[3];
		matrix::Vector3f v_d{};
		matrix::Vector3f a_d{};

		_e_p.setZero();

		for (int i = 0; i < 3; i++) {
			has_pos[i] = PX4_ISFINITE(pos_sp[i]) && PX4_ISFINITE(pos(i));
			const bool has_vel = PX4_ISFINITE(vel_sp[i]);
			controlled[i] = (has_pos[i] || has_vel) && PX4_ISFINITE(vel(i));
			_controlled[i] = controlled[i];

			if (has_pos[i]) {
				_e_p(i) = pos(i) - pos_sp[i];                      // (2.18)
			}

			v_d(i) = has_vel ? vel_sp[i] : 0.f;
			a_d(i) = PX4_ISFINITE(acc_ff[i]) ? acc_ff[i] : 0.f;
		}

		// Van toc tham chieu v_r = v_d - Lambda_p e_p, gioi han giong PX4
		matrix::Vector3f v_r = v_d - _p.lambda.emult(_e_p);
		bool sat[3] {};

		const float v_r_xy = sqrtf(v_r(0) * v_r(0) + v_r(1) * v_r(1));

		if (vel_max_xy > 0.f && v_r_xy > vel_max_xy) {
			v_r(0) *= vel_max_xy / v_r_xy;
			v_r(1) *= vel_max_xy / v_r_xy;
			sat[0] = sat[1] = true;
		}

		const float v_r_z = math::constrain(v_r(2), -vel_max_up, vel_max_down);   // NED: am = len
		sat[2] = fabsf(v_r_z - v_r(2)) > 1e-4f;
		v_r(2) = v_r_z;
		_v_r = v_r;

		// Luat (2.19), tung truc
		for (int i = 0; i < 3; i++) {
			if (!controlled[i]) {
				_e_v(i) = 0.f;
				_s(i) = 0.f;
				_a_v(i) = a_d(i);           // chi co gia toc dat: truyen thang
				continue;
			}

			_e_v(i) = vel(i) - v_d(i);                           // (2.18)
			_s(i) = vel(i) - v_r(i);                             // (2.18): = e_v + Lambda_p e_p khi khong gioi han

			// -Lambda_p e_v la dao ham cua -Lambda_p e_p: bo khi khong co p_d hoac v_r dang bi gioi han
			const float lam_ev = (has_pos[i] && !sat[i]) ? _p.lambda(i) * _e_v(i) : 0.f;
			const float sat_s = math::constrain(_s(i) / math::max(_p.phi(i), 1e-3f), -1.f, 1.f);

			float a = a_d(i) - lam_ev - _p.gamma(i) * _s(i) - _p.k * sat_s;   // (2.19)

			if (i == 2) {
				a += _a_land;                                    // ho tro ha canh (0 khi khong ha)
			}

			const float a_hi = (i == 2) ? CONSTANTS_ONE_G : _p.acc_max;   // chieu xuong truc z toi g
			_a_v(i) = math::constrain(a, -_p.acc_max, a_hi);
		}

		return _a_v;
	}

	// ------------------------------------------------------------------ ho tro ha canh
	/**
	 * Goi TRUOC update() moi chu ky. active = da cham dat khi ha (co lenh ha nhung khong ha duoc).
	 * Dung s_p,z cua chu ky truoc. Het active -> a_L = 0 ngay.
	 */
	void updateLandAssist(const bool active, const float dt)
	{
		if (!active || !PX4_ISFINITE(dt) || dt <= 0.f || dt > 0.1f) {
			_a_land = active ? _a_land : 0.f;
			return;
		}

		_a_land = math::constrain(_a_land - _p.k_land * _s(2) * dt, 0.f, CONSTANTS_ONE_G);
	}

	float landAssist() const { return _a_land; }

	// Getter ghi log
	const matrix::Vector3f &errorPos() const { return _e_p; }
	const matrix::Vector3f &errorVel() const { return _e_v; }
	const matrix::Vector3f &slidingSurface() const { return _s; }
	const matrix::Vector3f &velRef() const { return _v_r; }
	const matrix::Vector3f &accCmd() const { return _a_v; }
	bool controlled(int i) const { return _controlled[i]; }

private:
	Params _p{};
	matrix::Vector3f _e_p{};
	matrix::Vector3f _e_v{};
	matrix::Vector3f _s{};
	matrix::Vector3f _v_r{};
	float _a_land{0.f};                // a_L ho tro ha canh [m/s^2]
	matrix::Vector3f _a_v{};
	bool _controlled[3] {};

};
