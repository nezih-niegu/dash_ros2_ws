#!/usr/bin/env bash
# Re-runs every "expected response" of the eight projects headless and collects the score cards.
#   ./tools/verify_projects.sh <out_dir>
set -uo pipefail
OUT=${1:-/tmp/project_results}
mkdir -p "$OUT"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-63}
RES="$OUT/results.txt"
: > "$RES"

head_run() {  # name, duration, args...
  local name=$1 dur=$2; shift 2
  timeout $((dur + 45)) ros2 launch dashgo_projects head.launch.py "$@" record:=true headless:=true \
    duration:="$dur" csv:="$OUT/$name.csv" > "$OUT/$name.log" 2>&1
  echo "$name | $* | $(grep -m1 -o 'RESULT.*' "$OUT/$name.log")" | tee -a "$RES"
}
nav_run() {
  local name=$1 dur=$2; shift 2
  timeout $((dur + 45)) ros2 launch dashgo_projects nav.launch.py "$@" record:=true headless:=true \
    duration:="$dur" csv:="$OUT/$name.csv" > "$OUT/$name.log" 2>&1
  echo "$name | $* | $(grep -m1 -o 'RESULT.*' "$OUT/$name.log") $(grep -m1 -o 'RESULT patrol.*' "$OUT/$name.log")" | tee -a "$RES"
}

servo_run() {  # name, args...   (the run ends by itself when find_and_reach finishes)
  local name=$1; shift
  timeout 240 ros2 launch dashgo_projects servo.launch.py "$@" record:=true headless:=true \
    csv:="$OUT/$name.csv" > "$OUT/$name.log" 2>&1
  echo "$name | $* | $(grep -m1 -o 'RESULT servo.*' "$OUT/$name.log") | $(grep -m1 -o 'RESULT nav.*' "$OUT/$name.log")" | tee -a "$RES"
}
ONLY=${ONLY:-all}   # ONLY=servo runs just the capstone matrix
if [ "$ONLY" = "servo" ]; then SKIP=1; else SKIP=0; fi

if [ $SKIP = 0 ]; then
# P1
head_run p1_book_sweep 30 law:=book rate_hz:=10.0
head_run p1_p_sweep 30 law:=pid kp:=4.0 ki:=0.0
head_run p1_pi_sweep 30 law:=pid kp:=4.0 ki:=2.0
head_run p1_book_step 30 law:=book rate_hz:=10.0 mode:=step
head_run p1_pi_step 30 law:=pid kp:=4.0 ki:=2.0 mode:=step
# P2
head_run p2_plugin_sweep 30 controller:=plugin
# P3
head_run p3_est_sweep 30 law:=pid reference:=estimate kp:=4.0 ki:=0.0
head_run p3_estff_sweep 30 law:=pid reference:=estimate feedforward:=true kp:=4.0 ki:=0.0
head_run p3_estff_r15 30 law:=pid reference:=estimate feedforward:=true kp:=4.0 ki:=0.0 r_pixels:=1.5
# P4
head_run p4_single_0 30 law:=pid kp:=4.0 ki:=0.0 executor:=single vision_load_ms:=0.0
head_run p4_single_28 30 law:=pid kp:=4.0 ki:=0.0 executor:=single vision_load_ms:=28.0
head_run p4_groups_28 30 law:=pid kp:=4.0 ki:=0.0 executor:=groups vision_load_ms:=28.0
head_run p4_separate_28 30 law:=pid kp:=4.0 ki:=0.0 executor:=separate vision_load_ms:=28.0
head_run p4_base_latest 30 law:=pid kp:=4.0 ki:=0.0 mode:=static base_rotation:=0.8 stamp_mode:=latest
head_run p4_base_stamp 30 law:=pid kp:=4.0 ki:=0.0 mode:=static base_rotation:=0.8 stamp_mode:=stamp
head_run p4_base_fixed 30 law:=pid kp:=4.0 ki:=0.0 mode:=static base_rotation:=0.8 stamp_mode:=fixed_frame
head_run p4_base_fixed_ff 30 law:=pid kp:=4.0 ki:=0.0 mode:=static base_rotation:=0.8 stamp_mode:=fixed_frame base_feedforward:=true
# P5
nav_run p5_book_utrap 40 project:=vff law:=book world:=u_trap "goal:=[4.0, 0.0, 1.0]"
nav_run p5_khatib_utrap 40 project:=vff law:=khatib world:=u_trap "goal:=[4.0, 0.0, 1.0]"
nav_run p5_book_corridor 40 project:=vff law:=book world:=corridor y0:=0.25 "goal:=[7.0, 0.0, 1.0]"
nav_run p5_khatib_corridor 40 project:=vff law:=khatib world:=corridor y0:=0.25 "goal:=[7.0, 0.0, 1.0]"
nav_run p5_khatib_arena 40 project:=vff law:=khatib world:=arena "goal:=[2.5, 2.2, 1.0]"
# P6
nav_run p6_book 120 project:=bumpgo variant:=book world:=clutter
nav_run p6_hybrid 120 project:=bumpgo variant:=hybrid world:=clutter
nav_run p6_book_lag 120 project:=bumpgo variant:=book world:=clutter motor_tau:=0.4
nav_run p6_hybrid_lag 120 project:=bumpgo variant:=hybrid world:=clutter motor_tau:=0.4
# P7
nav_run p7_L02 50 project:=pursuit world:=empty shape:=square safety:=false x0:=0.5 lookahead:=0.2
nav_run p7_L06 50 project:=pursuit world:=empty shape:=square safety:=false x0:=0.5 lookahead:=0.6
nav_run p7_L10 50 project:=pursuit world:=empty shape:=square safety:=false x0:=0.5 lookahead:=1.0
nav_run p7_L01_lag 50 project:=pursuit world:=empty shape:=square safety:=false x0:=0.5 lookahead:=0.1 motor_tau:=0.3
nav_run p7_posts_nosafety 55 project:=pursuit world:=posts shape:=square safety:=false x0:=0.5
nav_run p7_posts_safety 55 project:=pursuit world:=posts shape:=square safety:=true x0:=0.5
nav_run p7_figure8 50 project:=pursuit world:=empty shape:=figure8 safety:=false
# P8
nav_run p8_patrol 180 project:=patrol world:=patrol
fi
# P8 capstone: find the ball and drive to it (visual servo)
servo_run cap_visible_ibvs "object:=[3.5, -1.2]" mode:=ibvs
servo_run cap_visible_pbvs "object:=[3.5, -1.2]" mode:=pbvs
servo_run cap_hidden_ibvs  "object:=[5.0, 3.0]" mode:=ibvs
servo_run cap_hidden_pbvs  "object:=[5.0, 3.0]" mode:=pbvs
servo_run cap_hidden_pbvs_ground "object:=[5.0, 3.0]" mode:=pbvs localizer:=ground
servo_run cap_hidden_pbvs_size   "object:=[5.0, 3.0]" mode:=pbvs localizer:=size
servo_run cap_hidden_pbvs_latest "object:=[5.0, 3.0]" mode:=pbvs stamp_mode:=latest base_feedforward:=false
servo_run cap_hidden_ibvs_latest "object:=[5.0, 3.0]" mode:=ibvs stamp_mode:=latest base_feedforward:=false
echo "done" | tee -a "$RES"
