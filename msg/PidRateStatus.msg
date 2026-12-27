# Trang thai PID tu viet, vong toc do goc (mc_rate_control/PidRate.hpp)
uint64 timestamp          # time since system start (microseconds)
uint64 timestamp_sample   # thoi diem lay mau con quay

bool saturated            # mo-men cham gioi han
int8[3] sat_dir           # tung truc: +1 cham tran tren, -1 cham tran duoi, 0 khong
uint8 law                 # 0 chua arm, 1 PID tu viet

float32[3] rate_sp        # w_sp [rad/s]
float32[3] rate           # w [rad/s]
float32[3] rate_dot       # w_dot da loc [rad/s^2]
float32[3] e              # e = w - w_sp [rad/s]

float32[3] tau_p          # phan P [N.m]
float32[3] tau_i          # phan I [N.m]
float32[3] tau_d          # phan D [N.m]
float32[3] tau_n          # mo-men chuan hoa thuc su gui control_allocator

float32 dt                # chu ky [s]
