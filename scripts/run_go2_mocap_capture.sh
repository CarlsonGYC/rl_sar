#!/usr/bin/env bash
# Go2 policy test with mocap. Run ON THE ROBOT from the rl_sar root:  ./scripts/run_go2_mocap_capture.sh [eth1]
# Checks policy hashes, then opens tmux session go2_mocap: mocap recorder | mocap monitor | policy menu.
# A policy starts only after the operator picks it, mocap passes go2_mocap_check.py, and the operator types YES.
# Mocap -> recordings/mocap_supp_<stamp>/ ; telemetry -> recordings/<stamp>_<pid>/ (rl_real_go2 default).
set -uo pipefail
MOCAP_SERVER=${MOCAP_SERVER:-mocap-pc.lan}; MOCAP_TRACKER=${MOCAP_TRACKER:-go2_2}; export MOCAP_MAX_GAP=${MOCAP_MAX_GAP:-.1}
cd "$(dirname "$0")/.."; ROOT=$PWD; IFACE=${IFACE:-${1:-eth1}}; S=go2_mocap; CUR=/tmp/go2_mocap_current_dir; SELF=$ROOT/scripts/run_go2_mocap_capture.sh
E8C=robot_lab_go2_r50_e8c_scratch_envs8192_clip10_s42; RC1=robot_lab_go2_r48_cl_tcuft_clip10_s43
K30=robot_lab_go2_r53_s_kp30_kd1p5_s44; DLY=robot_lab_go2_r53_e8c_delay0_10ms_s43
SHA="ba73fe4c5d69af98942b21aaf376afe6ea460f9344b74a6db9215803e15575c7  $E8C/policy.onnx
85e677b75cb30ae4e18e047aa9451d41acd6d12d12eb37d4c7bccbebf311ffb8  $E8C/config.yaml
c70cfab8ffa218655d56a4588a439903c67b7e9f69400bad9334a74780ab9d5a  $RC1/policy.onnx
ae6d56c2652ef3901b87d9175140b89c8cb8d4aae4975d93f05c91af0be7fdfe  $RC1/config.yaml
6009814260eb242d5f46688e5a5163965ad3eb757aba64a8ce8ee9a9df9a069e  $K30/policy.onnx
a2da30c60fef0a1cc972be4a49ef57d7dccf61eaee36d781c4f31257e2922f18  $K30/config.yaml
b0f57fc456720b75fdab21e46f5d9b795b47c52c4c90a8e421e0e7d26921a113  $DLY/policy.onnx
2f9af88a4299228cb9da609ec50b726282772bbf7113510065a05dec5a066c56  $DLY/config.yaml"
check() { python3 "$ROOT/scripts/go2_mocap_check.py" "$(cat "$CUR")"; }

case "${MODE:-start}" in
start)
  if tmux has-session -t $S 2>/dev/null; then echo "reattaching to existing session $S"; exec tmux attach -t $S; fi
  if pgrep -x rl_real_go2 >/dev/null || pgrep -f "[m]ocap_record.py" >/dev/null; then echo "a controller or mocap recorder is already running; stop it first"; exit 1; fi
  (cd policy/go2 && sha256sum -c --quiet <<<"$SHA") || { echo "policy hash mismatch"; exit 1; }; echo "policy hashes ok (E8C, RC-1, K30, DLY)"
  out=$ROOT/recordings/mocap_supp_$(date +%Y%m%d_%H%M%S); mkdir -p "$out"; echo "$out" > "$CUR"
  m=$(tmux new-session -d -P -F '#{pane_id}' -s $S -n capture -x 180 -y 45 "MODE=mocap MOCAP_SERVER=$MOCAP_SERVER MOCAP_TRACKER=$MOCAP_TRACKER bash '$SELF'")
  tmux split-window -d -t "$m" -v -l 12 "MODE=monitor MOCAP_MAX_GAP=$MOCAP_MAX_GAP bash '$SELF'"
  width=$(tmux display-message -p -t "$m" '#{pane_width}')
  u=$(tmux split-window -P -F '#{pane_id}' -t "$m" -h -l $((width * 55 / 100)) "MODE=menu IFACE=$IFACE MOCAP_MAX_GAP=$MOCAP_MAX_GAP bash '$SELF'") || { tmux kill-session -t $S; echo 'tmux layout failed'; exit 1; }
  tmux select-pane -t "$u"; echo "session $S ready, mocap: $out"; exec tmux attach -t $S ;;
mocap)
  out=$(cat "$CUR"); echo "MOCAP $MOCAP_TRACKER@$MOCAP_SERVER -> $out"; echo "Stop this LAST with Ctrl+C, after the policy has stopped."
  ./scripts/go2_hardware_bench_v3/start_mocap_record.sh --output "$out" --server "$MOCAP_SERVER" --tracker "$MOCAP_TRACKER"; echo "mocap recorder exited rc=$?"; read -r -p "Enter closes this pane " _ ;;
monitor)
  while :; do printf '%s  ' "$(date +%T)"; check; sleep 5; done ;;
menu)
  while :; do
    printf '\n=== Go2 mocap capture ===\n1  E8C   %s\n2  RC-1  %s\n3  K30   %s  (loco SOTA)\n4  DLY   %s\nq  leave menu (mocap keeps recording)\n' "$E8C" "$RC1" "$K30" "$DLY"
    printf 'Protocol: stand 20 s | lateral full-stick cruise 3-4 s L/R x3, half-stick L/R x3 | lateral full-stick >=1 s then release L/R x5 | forward full-stick release x5\nPause 2-3 s between actions; after every release: hands off, count 3 s.\n'
    read -r -p 'choice> ' c
    case "$c" in 1) p=$E8C ;; 2) p=$RC1 ;; 3) p=$K30 ;; 4) p=$DLY ;; q) exit 0 ;; *) continue ;; esac
    if pgrep -x rl_real_go2 >/dev/null; then echo 'REFUSED: rl_real_go2 is already running'; continue; fi
    if ! check; then echo 'REFUSED: mocap check failed. Keep the robot still and retry, or fix mocap first.'; continue; fi
    read -r -p "Type YES to start $p: " y; [ "$y" = YES ] || { echo cancelled; continue; }
    echo "$(date +%F_%T) start $p" >> "$(cat "$CUR")/operator_log.txt"
    RL_SAR_GO2_POLICY=$p ./scripts/run_go2_policy.sh "$IFACE"; rc=$?
    echo "$(date +%F_%T) end $p rc=$rc" >> "$(cat "$CUR")/operator_log.txt"; echo "policy exited rc=$rc"
  done ;;
esac
