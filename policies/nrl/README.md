# namiashi_rl の方策（`--contract nrl`）

namiashi_rl（Isaac Lab）で学習し、`tools/export_deploy.py` で書き出したもの。ONNX と同じディレクトリの
`MODEL.nrl.json`（入力の並び・関節の順・既定姿勢・指令の範囲・歩容のリズム）を `--contract nrl` が読む。

| ディレクトリ | 学習 | 向き |
|---|---|---|
| `t19_s1_lw1/model_1999.onnx` | T19（2026-12-10）: 難しい地形（BLIND_TERRAIN_HARD）、指令 ±0.75 m/s | 初日に最初に試す。低速の追従が素直（前進 0.2 m/s で 101 %）。遅れ 60 ms・ゲイン ×0.6 には弱い |
| `t22_s1_lw1/model_1499.onnx` | T22（2026-12-12）: T21 から、速度の追従 重み 2.0・熱の罰 −1.5 | 新機体（12/22 ごろ）の本命。追従・熱・電力・ずれへの強さがそろう |

```sh
cargo run --release -- policy --contract nrl --model policies/nrl/t22_s1_lw1/model_1499.onnx --hold
```

MuJoCo（namiashi_rl の評価、遅れ 25 ms）: 平地の追従 79〜101 %、歩行の電力 19〜36 W、最大 RMS/定格 0.88（MG4005 の 1.0 N·m）、
学習の範囲の区画 128/128、競技リングの転倒 0/40。`policy --sim`（このバイナリ、旧実測モデル 3.295 kg）で前進 0.1/0.4/0.75 →
0.104/0.416/0.719、後退 0.75 → 0.691、横 0.2 → 0.186、旋回 0.8 → 0.653 rad/s、転倒なし。
取り違えの確認は `sha256sum -c SHA256SUMS`。初日の手順は doc/policy_bringup.md §7。
