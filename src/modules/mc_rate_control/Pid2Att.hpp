/**
 * Pid2Att.hpp - Vong trong cua bo PD 2 TANG tu viet (F450, nhanh pid2): tu the -> mo-men.
 * Mac dinh Ki = 0 nen I = 0 (PD). Khau I van con trong code: dat PID2_KI_* > 0 thi thanh PID.
 *
 * Hai tang: PidPos (mc_pos_control, vi tri -> gia toc) va Pid2Att (tu the -> mo-men). Khong co toc do goc dat:
 * mc_att_control cua PX4 chi con chuyen luc day, w_sp cua no khong duoc dung.
 *
 * Luat, tung truc (he than FRD):
 *   q_e    = q^-1 * q_d ,  e_q = 2 q_e,v
 *   tau_c  = J [ Kp e_q + I - Kd (w - w_d) ]   (w_d: toc do yaw dat; roll, pitch xap xi 0)
 *   dI/dt  = Ki e_q                            (dung khi cham gioi han hoac chua bay)
 *   tau    = sat(tau_c, tau_max)               [N.m]
 *   tau_n  = tau / S                           (chuan hoa cho control_allocator)
 *
 * Khau D lay tren toc do goc do duoc (con quay), khong lay dao ham cua sai so goc.
 *
 * Do loi mac dinh = do loi tuong duong cua SMC 2 tang (nhanh smc2) trong lop bien, K_eq = K + k/Phi = 18 / 9:
 *   Kp = K_eq lambda = 90 / 24.75 ,  Ki = 0 ,  Kd = K_eq + lambda = 23 / 11.75
 * Duoi nhieu khong doi con lech goc xac lap |e| = |H| / Kp, giong SMC 2 tang trong lop bien.
 * Bo PID (mac dinh truoc 30/12/2026) quy doi tu bo 3 tang (nhanh pid), Ka = 5 / 2.75, Kw = Kiw = 18 / 9:
 *   Kp = Kw Ka + Kiw = 108 / 33.75 ,  Ki = Kiw Ka = 90 / 24.75 ,  Kd = Kw + Ka = 23 / 11.75
 * Tuong duong bo 3 tang khi goc lech nho, chua bao hoa va goc dat doi cham. Khac bo 3 tang: khong co gioi han toc do goc dat
 * (MC_*RATE_MAX) va khong co dao ham cua goc dat.
 *
 * Cach rut gon tu the dat (uu tien roll/pitch, yaw nhan MC_YAW_WEIGHT), J, S, tau_max giong SMC va PID 3 tang.
 */
#pragma once

#include <matrix/math.hpp>
#include <mathlib/mathlib.h>
#include <px4_platform_common/defines.h>

class Pid2Att
{
public:
	struct Params {
		matrix::Vector3f kp{90.f, 90.f, 24.75f};           // 1/s^2
		matrix::Vector3f ki{0.f, 0.f, 0.f};                 // 1/s^3   0 = PD
		matrix::Vector3f kd{23.f, 23.f, 11.75f};           // 1/s
		matrix::Vector3f i_max{0.3f, 0.3f, 0.08f};         // N.m     gioi han phan mo-men cua tich phan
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

	/** Khi arm hoac doi luat: xoa tich phan */
	void reset()
	{
		_i.setZero();
		_sat_dir[0] = _sat_dir[1] = _sat_dir[2] = 0;
	}

	/** Bao hoa do control_allocator bao ve: chan tich phan di tiep theo chieu do (mo-men am / duong) */
	void setAllocatorSaturation(const matrix::Vector<bool, 3> &positive, const matrix::Vector<bool, 3> &negative)
	{
		_alloc_sat_pos = positive;
		_alloc_sat_neg = negative;
	}

	/**
	 * @param q       tu the uoc luong (vehicle_attitude)
	 * @param rate    toc do goc do duoc w (rad/s), he FRD
	 * @param dt      chu ky (s)
	 * @param landed  dang tren mat dat: giu nguyen tich phan
	 * @return        mo-men chuan hoa cua PX4 tau_n
	 */
	matrix::Vector3f update(const matrix::Quatf &q, const matrix::Vector3f &rate, const float dt, const bool landed)
	{
		using namespace matrix;

		if (!PX4_ISFINITE(dt) || dt < 1e-4f || dt > 0.1f || !rate.isAllFinite() || !q.isAllFinite()) {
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
			// (3) Ba thanh phan P, I, D [rad/s^2]
			_term_p(i) = _p.kp(i) * _e_q(i);
			_term_i(i) = _i(i);
			_term_d(i) = -_p.kd(i) * (rate(i) - _w_d(i));

			// (4) Mo-men, gioi han tau_max (khong vuot S) roi chuan hoa
			const float tau_cmd = _p.J(i) * (_term_p(i) + _term_i(i) + _term_d(i));
			const float lim = math::min(_p.tau_max(i), _p.S(i));
			_sat_dir[i] = (fabsf(tau_cmd) > lim) ? (tau_cmd > 0.f ? 1 : -1) : 0;
			_saturated = _saturated || (_sat_dir[i] != 0);
			_tau_n(i) = math::constrain(tau_cmd, -lim, lim) / _p.S(i);

			// (5) Tich phan co chong bao hoa. e_q > 0 lam mo-men tang, e_q < 0 lam mo-men giam.
			const bool sat_up = (_sat_dir[i] > 0) || _alloc_sat_pos(i);
			const bool sat_down = (_sat_dir[i] < 0) || _alloc_sat_neg(i);
			const bool winding_up = (sat_up && _e_q(i) > 0.f) || (sat_down && _e_q(i) < 0.f);

			if (_p.ki(i) <= 0.f) {
				_i(i) = 0.f;                                   // Ki = 0: thanh PD, khong giu gia tri cu

			} else if (!landed && !winding_up) {
				const float i_lim = _p.i_max(i) / math::max(_p.J(i), 1e-6f);
				_i(i) = math::constrain(_i(i) + _p.ki(i) * _e_q(i) * dt, -i_lim, i_lim);
			}
		}

		return _tau_n;
	}

	// Getter ghi log
	const matrix::Vector3f &attitudeError() const { return _e_q; }
	const matrix::Vector3f &rateFeedForward() const { return _w_d; }
	matrix::Vector3f torqueP() const { return _p.J.emult(_term_p); }   // N.m
	matrix::Vector3f torqueI() const { return _p.J.emult(_term_i); }   // N.m
	matrix::Vector3f torqueD() const { return _p.J.emult(_term_d); }   // N.m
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
	matrix::Vector3f _i{};                 // Ki * tich phan e_q [rad/s^2]
	matrix::Vector3f _term_p{};
	matrix::Vector3f _term_i{};
	matrix::Vector3f _term_d{};
	matrix::Vector3f _tau_n{};
	matrix::Vector<bool, 3> _alloc_sat_pos{};
	matrix::Vector<bool, 3> _alloc_sat_neg{};
	bool _saturated{false};
	int8_t _sat_dir[3] {};
};
