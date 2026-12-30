# Trang thai vong ngoai SMC (mc_pos_control). He NED, don vi SI.
uint64 timestamp          # time since system start (microseconds)
uint64 timestamp_sample   # timestamp cua vehicle_local_position

uint8 law                 # 1 SMC (luon)

float32[3] pos_sp         # p_d  (trajectory_setpoint, NaN = truc khong dieu khien)
float32[3] vel_sp         # v_d
float32[3] acc_ff         # a_d
float32[3] pos            # p
float32[3] vel            # v
float32[3] acc_meas       # pdd tu EKF2 (ax, ay, az)

float32[3] e_p            # e_p = p - p_d               (2.18)
float32[3] e_v            # e_v = v - v_d               (2.18)
float32[3] s              # s_p = e_v + Lambda_p e_p    (2.18)

float32[3] acc_out        # gia toc PositionControl thuc su dung (sau gioi han tilt/luc nang)
float32[3] acc_smc        # a_v SMC tinh ra             (2.19)

float32 dt                # chu ky vong ngoai [s]
