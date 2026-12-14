#!/bin/sh
# Nhap tham so -> in diem quy dao ra CSV -> ve anh bang Python.
#
#   ./run_plot.sh                      hoi tung tham so (Enter = mac dinh)
#   ./run_plot.sh p2p --P0 385 0 110 0 --Pf -128 252 50 0 --t0 0 --tf 5
#   ./run_plot.sh seq                  chuoi demo Home + 4 diem
#   ./run_plot.sh seq --wp 300 100 50 0 --wp 250 -50 30 0 --tz 1 --txy 3
#   ./run_plot.sh --help               xem tat ca cac co
#
# Dau ra tu dong theo che do:
#   p2p -> out/p2p/   (traj.csv, 1_motion.png, 2_joints.png, 3_cartesian.png)
#   seq -> out/seq/
# Muon luu noi khac: OUT=out/thu1 ./run_plot.sh p2p ...
# Muon mo cua so xem anh: python3 plot_traj.py out/p2p/traj.csv --out out/p2p --show
set -e
cd "$(dirname "$0")"
C=..
BIN=/tmp/traj_cli_host
TMP=/tmp/traj_run_$$.csv
trap 'rm -f "$TMP"' EXIT
gcc -std=c11 -Wall -Wextra -Werror -O1 -g \
  -Istub -I$C/include \
  -I$C/../foward_kinematic/include -I$C/../inverse_kinematic/include \
  traj_cli.c $C/traj.c $C/../foward_kinematic/robot_fk.c \
  $C/../inverse_kinematic/robot_ik.c -lm -o $BIN
case "$1" in --help | -h) $BIN --help; exit 0 ;; esac

$BIN "$@" --out "$TMP"

# Che do lay tu dong "# mode=..." dau file CSV (ke ca khi nhap tuong tac)
MODE=$(sed -n 's/^# mode=//p' "$TMP" | head -n 1)
OUT=${OUT:-out/$MODE}
mkdir -p "$OUT"
cp "$TMP" "$OUT/traj.csv"
python3 plot_traj.py "$OUT/traj.csv" --out "$OUT"
