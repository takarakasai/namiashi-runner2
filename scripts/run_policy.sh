#!/bin/bash
# 原点とゲインの支度（prepare）をしてから T45 を動かす。支度が済まなければ脚は動かない。
# 追加の引数はそのまま policy に渡す。
# --fast: T54 以降の速い方策用に、位置ゲインと関節の速さの上限を上げる（この起動だけ。付けずに起動すれば元に戻る）。
# 操縦: 既定はキーボード。--gamepad か --sbus を付けるとそちらになる。
cd "$(dirname "$(readlink -f "$0")")/.." || exit 1
R=robots/namiashi_lw1.toml          # 校正値
MODEL=policies/nrl/t45_s1_lw1/model_1499.onnx   # 別の方策は引数の --model で（後に書いた方が効く）
RUN=robots/namiashi_lw1.run.toml    # prepare が書く、今回の電源投入での原点入り
POS=30; FAST=0
args=()
for a in "$@"; do if [ "$a" = --fast ]; then FAST=1; else args+=("$a"); fi; done
set -- "${args[@]}"
in=(--keys)
for a in "$@"; do case "$a" in --gamepad|--sbus) in=();; esac; done
for a in "$@"; do [ "$a" = --gamepad ] && in=(--gamepad-map dualsense); done
# 記録の名前に時刻を足す（同じコマンドを繰り返しても前の記録を消さない）
args=(); rec=0
for a in "$@"; do
  if [ $rec = 1 ]; then a="${a%.csv}_$(date +%m%d_%H%M%S).csv"; echo "== 記録: $a"; rec=0; fi
  [ "$a" = --record ] && rec=1
  args+=("$a")
done
set -- "${args[@]}"
[ $FAST = 1 ] && POS=38   # 学習の kp 25 → 32 と同じ比
pkill -x pose_web && sleep 1
echo "== 原点とゲインを確認します（モータは動きません）"
./target/release/namiashi-run prepare --robot $R --encoder-zero robots/namiashi_lw1.encoder_zero.txt --out $RUN \
  --pos $POS --hip-thigh-speed 10 --calf-speed 3 || { echo "中止しました。方策は動かしていません"; exit 1; }
if [ $FAST = 1 ]; then
  # 接続のときに position_pid が書かれるので、prepare の --pos と同じ値にそろえる
  F=robots/namiashi_lw1.fast.run.toml
  sed -E -e "s/^position_pid = .*/position_pid = { kp = $POS, ki = 0, kd = 0 }/" \
    -e 's/^max_target_rate_rad_s = .*/max_target_rate_rad_s = 9.5/' \
    -e 's/^default_max_speed_rad_s = .*/default_max_speed_rad_s = 11.0/' "$RUN" > "$F" || exit 1
  n=$(grep -cxE "position_pid = \{ kp = $POS, ki = 0, kd = 0 \}|max_target_rate_rad_s = 9.5|default_max_speed_rad_s = 11.0" "$F")
  [ "$n" = 3 ] || { echo "速い設定を作れません（$n/3 行）。方策は動かしていません"; exit 1; }
  RUN=$F
  echo "== 速い設定: 位置ゲイン $POS、目標角の変化 9.5 rad/s、関節の速さ 11 rad/s"
fi
echo "== まもなく脚が動きます"
# 状態はメモリ上のファイルへ（namiashi-dashboard が読む。居なくてもよい）
exec ./target/release/namiashi-run policy --robot $RUN --telemetry /dev/shm/namiashi_state.json --require-prepared --contract nrl --model $MODEL "${in[@]}" "$@"
