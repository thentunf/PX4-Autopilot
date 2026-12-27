# Trang thai PID tu viet, vong ngoai (mc_pos_control/PidPos.hpp). He NED, don vi SI.
uint64 timestamp          # time since system start (microseconds)
uint64 timestamp_sample   # timestamp cua vehicle_local_position

float32[3] pos_sp         # p_d  (trajectory_setpoint, NaN = truc khong dieu khien)
float32[3] vel_sp         # v_d
float32[3] acc_ff         # a_d
float32[3] pos            # p
float32[3] vel            # v

float32[3] e_p            # e_p = p - p_d
float32[3] e_v            # e_v = v - v_d
float32[3] acc_p          # phan P [m/s^2]
float32[3] acc_i          # phan I [m/s^2]
float32[3] acc_d          # phan D [m/s^2]
float32[3] acc_pid        # a_v PID tinh ra (sau gioi han a_max)
float32[3] acc_out        # gia toc PositionControl thuc su dung (sau gioi han tilt/luc nang)

float32 dt                # chu ky vong ngoai [s]
