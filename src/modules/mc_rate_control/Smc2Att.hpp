/**
 * Smc2Att.hpp - Vong trong cua bo SMC 2 TANG (F450, nhanh smc2): tu the -> mo-men.
 *
 * Hai tang: SmcPos (mc_pos_control, vi tri -> gia toc) va Smc2Att (tu the -> mo-men). Khong co tang toc do goc
 * rieng: mc_att_control cua PX4 chi con chuyen luc day, w_sp cua no khong duoc dung.
 *
 * Luat, tung truc (he than FRD):
 *   q_e    = q^-1 * q_d ,  e_q = 2 q_e,v ,  w_e = w - w_d       (w_d: toc do yaw dat; roll, pitch lay bang 0)
 *   s      = w_e - lambda e_q                                   (dang s = de + lambda e, vi e = -e_q va de = w_e)
 *   tau_c  = J [ -lambda w_e - K s - k sat(s/Phi) ]
 *   tau    = sat(tau_c, tau_max)                                [N.m]
 *   tau_n  = tau / S                                            (chuan hoa cho control_allocator)
 *
 * Goc co bac tuong doi 2 so voi mo-men nen s = de + lambda e la mat truot chuan. Khi mo-men chua bao hoa:
 *   ds/dt = -K s - k sat(s/Phi) + H,  V = 1/2 s^2,  dV/dt < 0 ngoai lop bien khi k > |H|;
 *   tren s = 0:  de/dt = -lambda e  -> goc ve goc dat.
 * H gom con quay w x (J w), sai lech J, nhieu ngoai, dao ham cua w_d, toc do goc dat roll/pitch bo qua, va phan
 * bac cao cua de_q = -w_e (chi dung khi goc lech nho). Khong co tich phan: duoi nhieu khong doi goc lech xac lap
 *   |e| = |H| / (lambda (K + k/Phi)).
 *
 * Do loi mac dinh lay tu bo SMC 3 tang (nhanh smc): lambda = K_a + k_a/Phi_a = 5 / 2.75, K, k, Phi giu nguyen.
 * Trong lop bien (K_eq = K + k/Phi = 18 / 9) luat tuong duong PD voi Kp = K_eq lambda = 90 / 24.75 1/s^2,
 * Kd = K_eq + lambda = 23 / 11.75 1/s; Kd bang dung Kd cua PID 2 tang (nhanh pid2).
 * Khac bo 3 tang: khong co gioi han toc do goc dat (MC_*RATE_MAX), khong co dao ham cua w_sp.
 *
 * Cach rut gon tu the dat (uu tien roll/pitch, yaw nhan MC_YAW_WEIGHT), J, S, tau_max giong SMC 3 tang va pid2.
 */
#pragma once

#include <matrix/math.hpp>
#include <mathlib/mathlib.h>
#include <px4_platform_common/defines.h>

class Smc2Att
{
public:
	struct Params {
		matrix::Vector3f lambda{5.f, 5.f, 2.75f};          // 1/s     do doc mat truot
		matrix::Vector3f K{12.f, 12.f, 3.f};               // 1/s     do loi tuyen tinh
		float k{12.f};                                     // rad/s^2 do loi chuyen mach
		matrix::Vector3f phi{2.f, 2.f, 2.f};               // rad/s   be day lop bien
		matrix::Vector3f tau_max{1.5f, 1.5f, 0.15f};       // N.m     gioi han mo-men
		matrix::Vector3f J{0.01484f, 0.01547f, 0.02492f};  // kg.m^2  quan tinh danh dinh
		matrix::Vector3f S{4.517f, 4.517f, 0.64f};         // N.m     tren 1 don vi mo-men chuan hoa
		float yaw_weight{0.4f};                            // MC_YAW_WEIGHT
	};

	void setParams(const Params &p) { _p = p; }

	void setAttitudeSetpoint(const matrix::Quatf &q_d, float yawspeed_d)
	{
		_q_d = q_d;
		_q_d.normalize();
		_yawspeed_d = PX4_ISFINITE(yawspeed_d) ? yawspeed_d : 0.f;
	}

	/** Reset uoc luong goc cua EKF: xoay q_d theo cung luong (giong AttitudeControl::adaptAttitudeSetpoint) */
	void adaptAttitudeSetpoint(const matrix::Quatf &dq)
	{
		_q_d = dq * _q_d;
		_q_d.normalize();
	}

	/**
	 * @param q       tu the uoc luong (vehicle_attitude)
	 * @param rate    toc do goc do duoc w (rad/s), he FRD
	 * @return        mo-men chuan hoa cua PX4 tau_n
	 */
	matrix::Vector3f update(const matrix::Quatf &q, const matrix::Vector3f &rate)
	{
		using namespace matrix;

		if (!rate.isAllFinite() || !q.isAllFinite()) {
			return _tau_n;
		}

		// (1) Sai so tu the tren tu the dat da rut gon
		const Quatf qe = (q.inversed() * shapedSetpoint(q)).canonical();
		_e_q = 2.f * qe.imag();

		const float yaw_w = math::constrain(_p.yaw_weight, 0.f, 1.f);

		if (yaw_w > 1e-4f) {
			_e_q(2) /= yaw_w;
		}

		// (2) Feed-forward yaw quanh truc z the gioi, bieu dien trong he than (giong PX4)
		_w_d = q.inversed().dcm_z() * _yawspeed_d;
		_saturated = false;

		for (int i = 0; i < 3; i++) {
			// (3) Mat truot s = w_e - lambda e_q
			const float w_e = rate(i) - _w_d(i);
			_s(i) = w_e - _p.lambda(i) * _e_q(i);

			// (4) Dieu khien tuong duong + khau tuyen tinh + khau chuyen mach trong lop bien [rad/s^2]
			const float phi = math::max(_p.phi(i), 1e-3f);
			_term_eq(i) = -_p.lambda(i) * w_e;
			_term_k(i) = -_p.K(i) * _s(i);
			_term_sw(i) = -_p.k * math::constrain(_s(i) / phi, -1.f, 1.f);

			// (5) Mo-men, gioi han tau_max (khong vuot S) roi chuan hoa
			const float tau_cmd = _p.J(i) * (_term_eq(i) + _term_k(i) + _term_sw(i));
			const float lim = math::min(_p.tau_max(i), _p.S(i));
			_sat_dir[i] = (fabsf(tau_cmd) > lim) ? (tau_cmd > 0.f ? 1 : -1) : 0;
			_saturated = _saturated || (_sat_dir[i] != 0);
			_tau_n(i) = math::constrain(tau_cmd, -lim, lim) / _p.S(i);
		}

		return _tau_n;
	}

	// Getter ghi log
	const matrix::Vector3f &attitudeError() const { return _e_q; }
	const matrix::Vector3f &rateFeedForward() const { return _w_d; }
	const matrix::Vector3f &slidingSurface() const { return _s; }
	matrix::Vector3f torqueEq() const { return _p.J.emult(_term_eq); }   // N.m
	matrix::Vector3f torqueK() const { return _p.J.emult(_term_k); }     // N.m
	matrix::Vector3f torqueSw() const { return _p.J.emult(_term_sw); }   // N.m
	bool saturated() const { return _saturated; }
	const int8_t *satDir() const { return _sat_dir; }   // +1/-1/0 tung truc

private:
	// Giong AttitudeControl::update() cua PX4: q_d = q_d,red * q_d,dyaw voi goc yaw nhan yaw_weight
	matrix::Quatf shapedSetpoint(const matrix::Quatf &q) const
	{
		using namespace matrix;
		Quatf qd = _q_d;
		const float yaw_w = math::constrain(_p.yaw_weight, 0.f, 1.f);

		const Vector3f e_z = q.dcm_z();
		const Vector3f e_z_d = qd.dcm_z();
		Quatf qd_red(e_z, e_z_d);

		if (fabsf(qd_red(1)) > (1.f - 1e-5f) || fabsf(qd_red(2)) > (1.f - 1e-5f)) {
			qd_red = qd;

		} else {
			qd_red *= q;
		}

		Quatf qd_dyaw = qd_red.inversed() * qd;
		qd_dyaw.canonicalize();
		qd_dyaw(0) = math::constrain(qd_dyaw(0), -1.f, 1.f);
		qd_dyaw(3) = math::constrain(qd_dyaw(3), -1.f, 1.f);

		return qd_red * Quatf(cosf(yaw_w * acosf(qd_dyaw(0))), 0.f, 0.f, sinf(yaw_w * asinf(qd_dyaw(3))));
	}

	Params _p{};
	matrix::Quatf _q_d{};
	float _yawspeed_d{0.f};

	matrix::Vector3f _e_q{};
	matrix::Vector3f _w_d{};
	matrix::Vector3f _s{};
	matrix::Vector3f _term_eq{};
	matrix::Vector3f _term_k{};
	matrix::Vector3f _term_sw{};
	matrix::Vector3f _tau_n{};
	bool _saturated{false};
	int8_t _sat_dir[3] {};
};
