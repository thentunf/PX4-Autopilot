# Trang thai PID tu viet, tang tu the (mc_att_control/PidAtt.hpp): tu the -> toc do goc dat
uint64 timestamp          # time since system start (microseconds)
uint64 timestamp_sample   # thoi diem lay mau tu the

uint8 law                 # 0 chua arm, 1 PID tu viet

float32[3] e_q            # sai so tu the 2 q_e,v (yaw da chia MC_YAW_WEIGHT) [rad]
float32[3] rate_sp        # w_sp thuc su gui mc_rate_control [rad/s]

float32 dt                # chu ky [s]
