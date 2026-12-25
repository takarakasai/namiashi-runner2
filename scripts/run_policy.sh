#!/bin/bash
# 原点とゲインの支度（prepare）をしてから T45 を動かす。支度が済まなければ脚は動かない。
# 追加の引数はそのまま policy に渡す。
# 操縦: 既定はキーボード。--gamepad か --sbus を付けるとそちらになる。
cd "$(dirname "$(readlink -f "$0")")/.." || exit 1
R=robots/namiashi_lw1.toml          # 校正値
MODEL=policies/nrl/t45_s1_lw1/model_1499.onnx   # 別の方策は引数の --model で（後に書いた方が効く）
RUN=robots/namiashi_lw1.run.toml    # prepare が書く、今回の電源投入での原点入り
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
echo "== 原点とゲインを確認します（モータは動きません）"
./target/release/namiashi-run prepare --robot $R --encoder-zero robots/namiashi_lw1.encoder_zero.txt --out $RUN \
  --pos 30 --hip-thigh-speed 10 --calf-speed 3 || { echo "中止しました。方策は動かしていません"; exit 1; }
echo "== まもなく脚が動きます"
# 状態はメモリ上のファイルへ（namiashi-dashboard が読む。居なくてもよい）
exec ./target/release/namiashi-run policy --robot $RUN --telemetry /dev/shm/namiashi_state.json --require-prepared --contract nrl --model $MODEL "${in[@]}" "$@"
