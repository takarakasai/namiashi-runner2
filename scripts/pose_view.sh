#!/bin/bash
# 姿勢をブラウザで見る（http://機体:8091/、読み取り専用）。原点を合わせる前でも正しい角度と「伏せとの差」が出る。
# 脚バスは同時に 1 つしか使えない。サービスや run_policy.sh が動いているときは使わない。
cd "$(dirname "$(readlink -f "$0")")/.." || exit 1
R=robots/namiashi_lw1.toml
V=robots/namiashi_lw1.view.run.toml
pgrep -x namiashi-run && { echo "namiashi-run が動いています。先に止めてください"; exit 1; }
pkill -x pose_web && sleep 1
./target/release/namiashi-run prepare --robot $R --encoder-zero robots/namiashi_lw1.encoder_zero.txt --out robots/namiashi_lw1.run.toml \
  --pos 30 --hip-thigh-speed 10 --calf-speed 3 --view $V || exit 1
exec ./target/release/examples/pose_web --robot $V --prone $R --desc "${DESC:-$HOME/work/namiashi_description_lw1}" --port 8091 "$@"
