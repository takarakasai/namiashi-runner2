"""高さ指令つき（観測 232 = 46 × 5 + 2）の方策の正解データを作る（src/nrl.rs の試験 matches_python_golden_height）。

    ~/work/keel/keel_rl_sys/.venv/bin/python tests/fixtures/nrl/make_golden_h.py \
        policies/nrl/t45_s1_lw1/model_1499.onnx tests/fixtures/nrl/t45_golden.json

namiashi_rl の tools/game/gamesim.py（ゲームの MuJoCo モデルと制御。観測の組み立ては scripts/nrl_policy.gd と同じ）で
閉ループに回し、方策の各 tick の入力（ジャイロ・重力方向・関節角・関節速度、Isaac 型順）と目標の指令・高さ、
返した q_des（Isaac 型順）・位相・ランプ後の高さを書く。途中で高さの目標を 0.245 → 0.15 → 0.20 m と変える。
"""
import json
import sys

import numpy as np

sys.path.insert(0, "/home/kasai/work/dp/namiashi_rl/tools/game")
import gamesim as G  # noqa: E402

onnx, out = sys.argv[1], sys.argv[2]
sim = G.GameSim(onnx)
sim.reset()
p2i = sim.c["policy_to_isaac"]
ramp = tuple(sim.c["cmd_ramp"])
seq = [((0.0, 0.0, 0.0), 0.245, 0.4), ((0.3, 0.0, 0.0), 0.245, 1.0), ((0.3, 0.0, 0.0), 0.15, 1.2),
       ((0.1, 0.15, 0.5), 0.15, 0.8), ((-0.2, 0.0, 0.0), 0.20, 0.8), ((0.0, 0.0, 0.0), 0.245, 0.6)]
ticks = []
orig = sim.policy_step


def rec(target_cmd, h_target, rmp):
    R = sim.R()
    gyro = sim.d.qvel[3:6].copy()
    grav = R.T @ np.array([0, 0, -1.0])
    q, dq = sim.q(), sim.dq()
    qdes = orig(target_cmd, h_target, rmp)
    qi, dqi, qdi = np.zeros(12), np.zeros(12), np.zeros(12)
    for i, k in enumerate(p2i):
        qi[k], dqi[k], qdi[k] = q[i], dq[i], qdes[i]
    ticks.append({"cmd_target": list(target_cmd), "h_target": h_target, "gyro": gyro.tolist(), "gravity": grav.tolist(),
                  "q_isaac": qi.tolist(), "dq_isaac": dqi.tolist(), "q_des_isaac": qdi.tolist(),
                  "phi": float(sim.phi), "h": float(sim.h)})
    return qdes


sim.policy_step = rec
for cmd, h, secs in seq:
    t_end = sim.t + secs
    while sim.t < t_end:
        sim.substep(cmd, h, ramp)
json.dump({"onnx": onnx, "ticks": ticks}, open(out, "w"))
print(out, len(ticks), "ticks", "最低の h", min(t["h"] for t in ticks))
