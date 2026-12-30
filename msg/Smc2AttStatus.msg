# Trang thai SMC 2 tang, vong trong: tu the -> mo-men (mc_rate_control/Smc2Att.hpp)
uint64 timestamp          # time since system start (microseconds)
uint64 timestamp_sample   # thoi diem lay mau con quay

bool saturated            # mo-men cham gioi han (chi ghi log)
int8[3] sat_dir           # tung truc: +1 cham tran tren, -1 cham tran duoi, 0 khong
uint8 law                 # 0 chua arm hoac che do khong dieu khien tu the, 1 SMC 2 tang

float32[3] e_q            # sai so tu the 2 q_e,v (yaw da chia MC_YAW_WEIGHT) [rad]
float32[3] rate_ff        # w_d: feed-forward toc do yaw dat, he than [rad/s]
float32[3] rate           # w [rad/s]
float32[3] s              # mat truot s = w - w_d - lambda e_q [rad/s]

float32[3] tau_eq         # phan -J lambda w_e [N.m]
float32[3] tau_k          # phan -J K s [N.m]
float32[3] tau_sw         # phan -J k sat(s/Phi) [N.m]
float32[3] tau_n          # mo-men chuan hoa thuc su gui control_allocator

float32 dt                # chu ky [s]
