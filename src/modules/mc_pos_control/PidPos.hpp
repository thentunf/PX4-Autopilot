/**
 * PidPos.hpp - PID tu viet cho vong ngoai (vi tri) cua PX4 mc_pos_control (F450). Bo doi chung cua SmcPos (nhanh smc).
 *
 * Luat, he NED, tung truc:
 *   e_p = p - p_d ,  e_v = v - v_d
 *   a_v = a_d - Kp e_p - I - Kd e_v
 *   dI/dt = Ki e_p
 *
 * Kp, Kd mac dinh = do loi tuong duong cua SMC trong lop bien (khai trien luat (2.19) voi sat(s/Phi) = s/Phi):
 *   Kd = Lambda + Gamma + k/Phi      : 1.2 + 1.0 + 2/1.0 = 4.2 (xy),   1.5 + 1.5 + 2/0.5 = 7.0 (z)
 *   Kp = Lambda (Gamma + k/Phi)      : 1.2 * 3.0 = 3.6 (xy),           1.5 * 5.5 = 8.25 (z)
 * Nhanh pid2: mac dinh Ki_xy = 0 (PD), Ki_z = 2.5 giu lai de ha canh tu disarm (SMC dung a_L cho viec nay).
 * Khac biet voi SMC: khau bao hoa sat(s/Phi) (SMC co) va tich phan truc z (SMC khong co khi dang bay).
 *
 * Xu ly thuc te trong PX4 (cung cach voi SmcPos):
 *  - NaN = truc khong dieu khien. Chi co a_d -> truyen thang a_v = a_d (vd. "idle" tren mat dat: a_d = +100).
 *  - Gioi han van toc: Kd e_v + Kp e_p = Kd (v - v_r) voi v_r = v_d - (Kp/Kd) e_p; v_r bi gioi han boi MPC_XY_VEL_MAX,
 *    MPC_Z_VEL_MAX_UP/DN. Khi v_r khong cham gioi han, luat dung bang PID o tren.
 *  - Khong co p_d (keo can o Position, ha canh): khau P mat, tich phan lay theo e_v (dI/dt = Ki e_v), giu nguyen
 *    phan tich phan da co. Nho vay luc nang van bu dung va giam dan khi mat dat chan UAV luc ha canh.
 *  - Gioi han |a_v| <= a_max moi truc; rieng chieu XUONG truc z cho toi g (giong SmcPos).
 *  - Chong bao hoa: |I| <= I_max; ngung tich phan khi a_v hoac v_r cham gioi han theo cung chieu.
 */
#pragma once

#include <matrix/math.hpp>
#include <mathlib/mathlib.h>
#include <px4_platform_common/defines.h>
#include <lib/geo/geo.h>                 // CONSTANTS_ONE_G

class PidPos
{
public:
	struct Params {
		matrix::Vector3f kp{3.6f, 3.6f, 8.25f};      // 1/s^2
		matrix::Vector3f ki{0.f, 0.f, 2.5f};         // 1/s^3  (theo e_p); 1/s^2 khi chi co v_d
		matrix::Vector3f kd{4.2f, 4.2f, 7.f};        // 1/s
		float i_max{4.f};                            // m/s^2  gioi han phan tich phan moi truc
		float acc_max{5.f};                          // m/s^2  gioi han |a_v| moi truc
	};

	void setParams(const Params &p) { _p = p; }

	void resetIntegral() { _i.setZero(); }

	/**
	 * @param pos, vel        p, v do duoc (NED)
	 * @param pos_sp, vel_sp  p_d, v_d tu trajectory_setpoint (co the NaN)
	 * @param acc_ff          a_d tu trajectory_setpoint (NaN -> 0)
	 * @param vel_max_xy      gioi han van toc ngang [m/s]
	 * @param vel_max_up      gioi han van toc len [m/s] (am trong ramp cat canh)
	 * @param vel_max_down    gioi han van toc xuong [m/s] (>= 0)
	 * @param dt              chu ky [s]
	 * @return a_v (NED, m/s^2) - gia toc dat truoc buoc chuyen doi sang luc nang + tu the
	 */
	matrix::Vector3f update(const matrix::Vector3f &pos, const matrix::Vector3f &vel,
				const float pos_sp[3], const float vel_sp[3], const float acc_ff[3],
				const float vel_max_xy, const float vel_max_up, const float vel_max_down, const float dt)
	{
		bool has_pos[3];
		bool controlled[3];
		matrix::Vector3f v_d{};
		matrix::Vector3f a_d{};
		matrix::Vector3f v_r{};

		_e_p.setZero();
		_e_v.setZero();

		for (int i = 0; i < 3; i++) {
			has_pos[i] = PX4_ISFINITE(pos_sp[i]) && PX4_ISFINITE(pos(i));
			const bool has_vel = PX4_ISFINITE(vel_sp[i]);
			controlled[i] = (has_pos[i] || has_vel) && PX4_ISFINITE(vel(i));

			v_d(i) = has_vel ? vel_sp[i] : 0.f;
			a_d(i) = PX4_ISFINITE(acc_ff[i]) ? acc_ff[i] : 0.f;

			if (has_pos[i]) {
				_e_p(i) = pos(i) - pos_sp[i];
			}

			if (controlled[i]) {
				_e_v(i) = vel(i) - v_d(i);
			}

			v_r(i) = v_d(i) - _p.kp(i) / math::max(_p.kd(i), 0.01f) * _e_p(i);
		}

		// Gioi han van toc tham chieu, giong SmcPos va PX4
		const matrix::Vector3f v_r_raw = v_r;
		const float v_r_xy = sqrtf(v_r(0) * v_r(0) + v_r(1) * v_r(1));

		if (vel_max_xy > 0.f && v_r_xy > vel_max_xy) {
			v_r(0) *= vel_max_xy / v_r_xy;
			v_r(1) *= vel_max_xy / v_r_xy;
		}

		v_r(2) = math::constrain(v_r(2), -vel_max_up, vel_max_down);   // NED: am = len
		_v_r = v_r;

		for (int i = 0; i < 3; i++) {
			if (!controlled[i]) {
				_term_p(i) = _term_d(i) = _term_i(i) = 0.f;
				_i(i) = 0.f;
				_a_v(i) = a_d(i);           // chi co gia toc dat: truyen thang
				continue;
			}

			// (1) P, I, D. Phan v_r bi cat (neu co) tru vao khau P de P + D = -Kd (v - v_r)
			const float kd = math::max(_p.kd(i), 0.01f);
			_term_d(i) = -kd * _e_v(i);
			_term_p(i) = kd * (v_r(i) - v_d(i));
			_term_i(i) = -_i(i);

			// (2) Gioi han gia toc
			const float a = a_d(i) + _term_p(i) + _term_i(i) + _term_d(i);
			const float a_hi = (i == 2) ? CONSTANTS_ONE_G : _p.acc_max;
			_a_v(i) = math::constrain(a, -_p.acc_max, a_hi);

			// (3) Tich phan co chong bao hoa. e < 0 lam a_v tang, e > 0 lam a_v giam.
			const float e = has_pos[i] ? _e_p(i) : _e_v(i);
			const bool sat_up = (a > a_hi) || (v_r(i) < v_r_raw(i) - 1e-4f);
			const bool sat_down = (a < -_p.acc_max) || (v_r(i) > v_r_raw(i) + 1e-4f);

			if (_p.ki(i) <= 0.f) {
				_i(i) = 0.f;                                   // Ki = 0: thanh PD

			} else if (PX4_ISFINITE(dt) && dt > 0.f && dt < 0.1f
				   && !(sat_up && e < 0.f) && !(sat_down && e > 0.f)) {
				_i(i) = math::constrain(_i(i) + _p.ki(i) * e * dt, -_p.i_max, _p.i_max);
			}
		}

		return _a_v;
	}

	// Getter ghi log
	const matrix::Vector3f &errorPos() const { return _e_p; }
	const matrix::Vector3f &errorVel() const { return _e_v; }
	const matrix::Vector3f &termP() const { return _term_p; }
	const matrix::Vector3f &termI() const { return _term_i; }
	const matrix::Vector3f &termD() const { return _term_d; }
	const matrix::Vector3f &velRef() const { return _v_r; }

private:
	Params _p{};
	matrix::Vector3f _e_p{};
	matrix::Vector3f _e_v{};
	matrix::Vector3f _v_r{};
	matrix::Vector3f _i{};                 // Ki * tich phan e [m/s^2]
	matrix::Vector3f _term_p{};
	matrix::Vector3f _term_i{};
	matrix::Vector3f _term_d{};
	matrix::Vector3f _a_v{};
};
