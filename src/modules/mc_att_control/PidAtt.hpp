/**
 * PidAtt.hpp - Tang TU THE cua bo PID tu viet (F450): tu the -> toc do goc dat. Bo doi chung cua SmcAtt (nhanh smc).
 *
 *   q_e  = q^-1 * q_d ,   e_q = 2 q_e,v
 *   w_sp = sat( w_d + Kp e_q , w_max )
 *
 * Tang nay chi dung P: dong hoc tu the la mot khau tich phan biet chinh xac, lech xac lap do mo-men nhieu
 * da duoc tich phan cua PidRate khu. Kp mac dinh = do loi tuong duong cua SMC trong lop bien, K_a + k_a/Phi_a:
 * 3 + 0.8/0.4 = 5 (roll, pitch), 1.5 + 0.5/0.4 = 2.75 (yaw).
 *
 * Cach rut gon tu the dat (uu tien roll/pitch, yaw nhan MC_YAW_WEIGHT) va gioi han w_max giong het SmcAtt.
 */
#pragma once

#include <matrix/matrix/math.hpp>
#include <mathlib/mathlib.h>
#include <px4_platform_common/defines.h>

class PidAtt
{
public:
	struct Params {
		matrix::Vector3f kp{5.f, 5.f, 2.75f};        // 1/s
		matrix::Vector3f w_max{3.84f, 3.84f, 3.49f}; // rad/s  gioi han w_sp (MC_*RATE_MAX)
		float yaw_weight{0.4f};                      // MC_YAW_WEIGHT
	};

	void setParams(const Params &p) { _p = p; }

	void setAttitudeSetpoint(const matrix::Quatf &q_d, float yawspeed_d)
	{
		_q_d = q_d;
		_q_d.normalize();
		_yawspeed_d = PX4_ISFINITE(yawspeed_d) ? yawspeed_d : 0.f;
	}

	// Reset uoc luong goc cua EKF: xoay q_d theo cung luong (giong AttitudeControl::adaptAttitudeSetpoint)
	void adaptAttitudeSetpoint(const matrix::Quatf &dq)
	{
		_q_d = dq * _q_d;
		_q_d.normalize();
	}

	/**
	 * @param q       tu the uoc luong (vehicle_attitude)
	 * @return toc do goc dat w_sp [rad/s], he than FRD
	 */
	matrix::Vector3f update(const matrix::Quatf &q)
	{
		using namespace matrix;

		// (1) Sai so tu the tren tu the dat da rut gon
		const Quatf qd = shapedSetpoint(q);
		const Quatf qe = (q.inversed() * qd).canonical();
		_e_q = 2.f * qe.imag();

		const float yaw_w = math::constrain(_p.yaw_weight, 0.f, 1.f);

		if (yaw_w > 1e-4f) {
			_e_q(2) /= yaw_w;
		}

		// (2) Feed-forward yaw quanh truc z the gioi, bieu dien trong he than (giong PX4)
		const Vector3f w_d = q.inversed().dcm_z() * _yawspeed_d;

		// (3) Luat P
		for (int i = 0; i < 3; i++) {
			_w_sp(i) = math::constrain(w_d(i) + _p.kp(i) * _e_q(i), -_p.w_max(i), _p.w_max(i));
		}

		return _w_sp;
	}

	const matrix::Vector3f &attitudeError() const { return _e_q; }
	const matrix::Vector3f &rateSetpoint() const { return _w_sp; }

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
	matrix::Vector3f _w_sp{};
};
