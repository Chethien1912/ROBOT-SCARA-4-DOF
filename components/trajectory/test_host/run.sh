#!/bin/sh
# Bien dich + chay bo test thu vien quy dao tren may tinh (khong can ESP-IDF).
# Muon nhap tham so va ve anh: xem run_plot.sh
set -e
cd "$(dirname "$0")"
C=..
BIN=/tmp/test_traj_host
gcc -std=c11 -Wall -Wextra -Werror -O1 -g \
  -Istub -I$C/include \
  -I$C/../foward_kinematic/include -I$C/../inverse_kinematic/include \
  test_traj.c $C/traj.c $C/../foward_kinematic/robot_fk.c \
  $C/../inverse_kinematic/robot_ik.c -lm -o $BIN
$BIN
