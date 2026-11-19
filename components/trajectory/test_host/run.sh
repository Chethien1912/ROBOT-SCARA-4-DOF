#!/bin/sh
# Bien dich + chay test quy dao tren may tinh (khong can ESP-IDF, khong can board)
set -e
cd "$(dirname "$0")"
C=..
gcc -std=c11 -Wall -Wextra -Werror -O1 -g \
  -Istub -I$C/include \
  -I$C/../foward_kinematic/include -I$C/../inverse_kinematic/include \
  test_traj.c $C/traj.c $C/../foward_kinematic/robot_fk.c \
  $C/../inverse_kinematic/robot_ik.c -lm -o /tmp/test_traj_host
/tmp/test_traj_host
