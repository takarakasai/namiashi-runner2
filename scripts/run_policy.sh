#!/bin/bash
# ゲインを 12 軸に書いて確かめてから T22 を動かす。追加の引数はそのまま policy に渡す。
# 操縦: 既定はキーボード。--gamepad か --sbus を付けるとそちらになる。
cd "$(dirname "$(readlink -f "$0")")/.." || exit 1
R=robots/namiashi_lw1.toml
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
pkill -x pose_web && sleep 1
echo "== ゲインを書いて確認します（約 1 秒、モータは動きません）"
./target/release/examples/set_gains --robot $R --pos 30 --hip-thigh-speed 10 --calf-speed 3 || { echo "中止しました。方策は動かしていません"; exit 1; }
echo "== まもなく脚が動きます"
exec ./target/release/namiashi-run policy --robot $R --contract nrl --model policies/nrl/t22_s1_lw1/model_1499.onnx "${in[@]}" "$@"
