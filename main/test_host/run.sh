#!/bin/sh
# Test traj_exec.c tren may tinh voi driver GIA LAP (khong can ESP-IDF, khong can board).
# Chi kiem tra LOGIC (trinh tu, dung, loi). Khong thay the thu tren robot that.
set -e
cd "$(dirname "$0")"
C=../../components
gcc -std=gnu11 -Wall -Wextra -Werror -O1 -g \
  -Istub -I$C/trajectory/test_host/stub -I.. \
  -I$C/trajectory/include -I$C/ezservo_protocol/include \
  -I$C/foward_kinematic/include -I$C/inverse_kinematic/include \
  test_exec.c ../traj_exec.c $C/trajectory/traj.c \
  $C/foward_kinematic/robot_fk.c $C/inverse_kinematic/robot_ik.c \
  -lm -o /tmp/test_exec_host
/tmp/test_exec_host
