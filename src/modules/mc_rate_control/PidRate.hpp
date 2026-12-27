/**
 * PidRate.hpp - PID tu viet cho vong toc do goc PX4 (F450). Bo doi chung cua SmcRate (nhanh smc).
 *
 * Luat, tung truc (he than FRD):
 *   e      = w - w_sp
 *   tau_c  = J [ w_sp_dot - Kp e - I - Kd w_dot ]
 *   dI/dt  = Ki e                              (dung khi cham gioi han hoac chua bay)
 *   tau    = sat(tau_c, tau_max)               [N.m]
 *   tau_n  = tau / S                           (chuan hoa cho control_allocator)
 *
 * Kp mac dinh = do loi tuong duong cua SMC trong lop bien, K + k/Phi: 12 + 12/2 = 18 (roll, pitch), 3 + 12/2 = 9 (yaw).
 * J, S, tau_max va bo loc w_sp_dot giong het SmcRate, nen khac biet giua hai bo chi la: tich phan (PID co, SMC khong)
 * va khau bao hoa sat(s/Phi) (SMC co, PID khong).
 * Khau D lay tren w_dot do duoc (khong lay tren e, tranh giat khi w_sp nhay); w_dot da duoc PX4 loc o IMU_DGYRO_CUTOFF.
 */
#pragma once

#include <matrix/math.hpp>
#include <mathlib/mathlib.h>
#include <mathlib/math/filter/AlphaFilter.hpp>
#include <px4_platform_common/defines.h>

class PidRate
{
public:
	struct Params {
		matrix::Vector3f kp{18.f, 18.f, 9.f};              // 1/s
		matrix::Vector3f ki{18.f, 18.f, 9.f};              // 1/s^2
		matrix::Vector3f kd{0.f, 0.f, 0.f};                // -
		matrix::Vector3f i_max{0.3f, 0.3f, 0.08f};         // N.m     gioi han phan mo-men cua tich phan
		matrix::Vector3f tau_max{1.5f, 1.5f, 0.15f};       // N.m     gioi han mo-men
		matrix::Vector3f J{0.01484f, 0.01547f, 0.02492f};  // kg.m^2  quan tinh danh dinh
		matrix::Vector3f S{4.517f, 4.517f, 0.64f};         // N.m     tren 1 don vi mo-men chuan hoa
		float rate_sp_dot_cutoff{20.f};                    // Hz      loc dao ham w_sp
	};

	void setParams(const Params &p) { _p = p; }

	/** Khi arm: xoa tich phan va bo loc w_sp_dot */
	void reset()
	{
		_i.setZero();
		_sat_dir[0] = _sat_dir[1] = _sat_dir[2] = 0;
		_rate_sp_prev.setNaN();
		_filter_rate_sp_dot.reset(matrix::Vector3f{});
	}

	/** Bao hoa do control_allocator bao ve: chan tich phan di tiep theo chieu do (mo-men am / duong) */
	void setAllocatorSaturation(const matrix::Vector<bool, 3> &positive, const matrix::Vector<bool, 3> &negative)
	{
		_alloc_sat_pos = positive;
		_alloc_sat_neg = negative;
	}

	/**
	 * @param rate      toc do goc do duoc w (rad/s), he FRD
	 * @param rate_sp   toc do goc dat w_sp (rad/s)
	 * @param rate_dot  gia toc goc do duoc, da loc (rad/s^2)
	 * @param dt        chu ky (s)
	 * @param landed    dang tren mat dat: giu nguyen tich phan
	 * @return          mo-men chuan hoa cua PX4 tau_n
	 */
	matrix::Vector3f update(const matrix::Vector3f &rate, const matrix::Vector3f &rate_sp,
				const matrix::Vector3f &rate_dot, const float dt, const bool landed)
	{
		if (!PX4_ISFINITE(dt) || dt < 1e-4f || dt > 0.1f || !rate.isAllFinite() || !rate_sp.isAllFinite()) {
			return _tau_n;
		}

		// (1) Dao ham toc do goc dat: sai phan lui + loc thong thap bac nhat (giong SmcRate)
		matrix::Vector3f rate_sp_dot_raw{};

		if (_rate_sp_prev.isAllFinite()) {
			rate_sp_dot_raw = (rate_sp - _rate_sp_prev) / dt;
		}

		_rate_sp_prev = rate_sp;
		_filter_rate_sp_dot.setCutoffFreq(1.f / dt, _p.rate_sp_dot_cutoff);
		const matrix::Vector3f rate_sp_dot = _filter_rate_sp_dot.update(rate_sp_dot_raw);

		_e = rate - rate_sp;
		_saturated = false;

		for (int i = 0; i < 3; i++) {
			// (2) Ba thanh phan P, I, D [rad/s^2]
			_term_p(i) = -_p.kp(i) * _e(i);
			_term_i(i) = -_i(i);
			_term_d(i) = PX4_ISFINITE(rate_dot(i)) ? -_p.kd(i) * rate_dot(i) : 0.f;

			// (3) Mo-men, gioi han tau_max (khong vuot S) roi chuan hoa
			const float tau_cmd = _p.J(i) * (rate_sp_dot(i) + _term_p(i) + _term_i(i) + _term_d(i));
			const float lim = math::min(_p.tau_max(i), _p.S(i));
			_sat_dir[i] = (fabsf(tau_cmd) > lim) ? (tau_cmd > 0.f ? 1 : -1) : 0;
			_saturated = _saturated || (_sat_dir[i] != 0);
			_tau_n(i) = math::constrain(tau_cmd, -lim, lim) / _p.S(i);

			// (4) Tich phan co chong bao hoa. e < 0 lam mo-men tang, e > 0 lam mo-men giam.
			const bool sat_up = (_sat_dir[i] > 0) || _alloc_sat_pos(i);
			const bool sat_down = (_sat_dir[i] < 0) || _alloc_sat_neg(i);
			const bool winding_up = (sat_up && _e(i) < 0.f) || (sat_down && _e(i) > 0.f);

			if (_p.ki(i) <= 0.f) {
				_i(i) = 0.f;                                   // Ki = 0: thanh PD, khong giu gia tri cu

			} else if (!landed && !winding_up) {
				const float i_lim = _p.i_max(i) / math::max(_p.J(i), 1e-6f);
				_i(i) = math::constrain(_i(i) + _p.ki(i) * _e(i) * dt, -i_lim, i_lim);
			}
		}

		return _tau_n;
	}

	// Getter ghi log
	const matrix::Vector3f &error() const { return _e; }
	matrix::Vector3f torqueP() const { return _p.J.emult(_term_p); }   // N.m
	matrix::Vector3f torqueI() const { return _p.J.emult(_term_i); }   // N.m
	matrix::Vector3f torqueD() const { return _p.J.emult(_term_d); }   // N.m
	bool saturated() const { return _saturated; }
	const int8_t *satDir() const { return _sat_dir; }   // +1/-1/0 tung truc

private:
	Params _p{};
	matrix::Vector3f _e{};
	matrix::Vector3f _i{};                 // Ki * tich phan e [rad/s^2]
	matrix::Vector3f _term_p{};
	matrix::Vector3f _term_i{};
	matrix::Vector3f _term_d{};
	matrix::Vector3f _rate_sp_prev{NAN, NAN, NAN};
	matrix::Vector3f _tau_n{};
	matrix::Vector<bool, 3> _alloc_sat_pos{};
	matrix::Vector<bool, 3> _alloc_sat_neg{};
	bool _saturated{false};
	int8_t _sat_dir[3] {};
	AlphaFilter<matrix::Vector3f> _filter_rate_sp_dot{};
};
