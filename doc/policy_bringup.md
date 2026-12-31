# RL 方策（`policy`）の立ち上げ手順 — 仮設定での実機投入

対象: go2_rl の namiashi WalkFlat 方策（**デプロイ標準 = v24 s103@5500**。
`doc/namiashi_policy_architecture.md` §18。§5 に要約）を
`namiashi-run policy` で実機に載せる。**アクチュエータの現物合わせ（内蔵
位置ループのステップ応答）は未了**なので、学習側の kp25/kd0.5 は近似で、
DR（ゲイン ×0.6–1.6、遅延 0–20 ms、摩擦 0.4–1.1、質量 −0.2..+0.6 kg）に
頼っている。以下はその前提で安全側に組んだ順番。

## 0. 何を送るか

50 Hz で脚 12 軸の**位置目標だけ**（MG4005E の位置制御 0xA4）。ゲイン・
トルク前置は送らない。速度上限はプロファイルの `default_max_speed_rad_s`
（8.0）。腕は触らない（Idle）。

観測: WIT IMU（gyro、rpy → 重力射影）とエンコーダ（q, dq）。足裏センサ不要。

## 1. MuJoCo で同じバイナリを回す（実機に触れる前）

```sh
cd namiashi-runner2
./scripts/policy_sim.sh                      # 既定モデル、WASD、articara 配信
./scripts/policy_sim.sh MODEL.onnx --kp 15 --kv 0.3 --duration 10 --vx 0.2
./scripts/policy_sim.sh MODEL.onnx --delay 4 --friction 0.5
```

既定（v24 + サーボ、15 s）の実測は §5 の表。`--wz-max` の既定は契約連動
（v15/v16/v24 = 0.4、v12 = 0.1）。**ONNX は全世代 47 入力で自動判別できない**
ので、v16 以前のチェックポイントを使うときは `--contract` を明示すること
（間違えても歩く。悪く。エラーは出ない）。

**判定は必ず体座標の `fwd=` / `lat=` を読む。** 併記の世界座標 dx/dy は旋回中に
円弧を弦で測るので過小評価になり、複合指令の前進が「12%」のように見える
（実際は 104%。go2_rl doc §15/§18 の計測アーティファクト）。

## 2. ベンチ（脚を浮かせる）

1. ベンチ電源、電流制限あり。機体を吊るか台に載せて 4 脚を浮かせる。
2. 電源投入時は**伏せ姿勢**（`zero_multiturn_on_boot` が初回にそのときの
   姿勢を原点にする — `run` と同じ）。
3. まず `--hold`（方策を走らせず立位を保持、観測を表示）:
   ```sh
   cargo run --release -- policy --model MODEL.onnx --robot robots/namiashi.toml --hold
   ```
   確認: rpy が水平で gyro_z ≈ 0、12 軸が立位（hip 0 / thigh 0.695 / calf −1.39）
   に収まる、脚バスのレートが落ちない、モータが熱くならない。
4. 次に方策を回す（浮かせたまま）:
   ```sh
   cargo run --release -- policy --model MODEL.onnx --keys --wz-max 0.0 --duration 20
   ```
   `W` で vx を 0.05 刻みに上げる。脚が trot の形で動き、片側だけ遅れる・
   振動する軸がないか見る。**ここで内蔵ループの応答を記録**しておくと
   後の現物合わせ（kp/kd の当てはめ）に使える: `--record bench.csv` で
   毎 tick の q_des・q・dq・IMU が CSV に残る。

## 3. 床（低速・短時間）

1. `--wz-max 0.0 --vx-max 0.15 --duration 15` から。W を 2 回（0.10 m/s）。
2. 傾き 45° の自動中断と CH5 の脱力は、速度 0 のブレーキで約 4 秒かけて沈めてから脱力。`q`・OPTIONS・時間切れは
   立位 → 伏せ（約 2 秒）と下ろしてから脱力。すぐ力が抜けるのはモータ電源断だけ。
   通常の終了では、下ろす前に速度 0 で足踏みを止める（最長 1.5 s。止まって待っていたならすぐ下ろす）。
   モータがどれか 70 ℃ になったときも、通常の終了と同じく下ろして終わる。
   立ち上がりは股を寄せてから（1 s）持ち上げる（2 s）。同時に動かすと足が開いたまま踏ん張り、股が発熱する。
   ブレーキは速度ゲイン（Kp だけ、Ki 0）に依存する。sim の下降速度: 脱力 0.82 → 0.2 m/s。
3. 前進 0.1 → 0.2、後退 0.1、横 0.1 の順。旋回は最後に `--wz-max 0.1` で。

## 4. 落ちどころ

- 起動直後に「まだ読めていない軸」: 脚バスの配線か電源。`namiashi-run legs` で確認。
- 立位で脚がガクつく: 内蔵ループが学習の kp25 より硬い/柔らかい。
  シムで `--kp 15` / `--kp 40` が歩けているので、まず速度上限
  （`default_max_speed_rad_s`）を疑う。
- 前進指令で横に流れる: 学習側と IMU の取り付け向きの不一致。`namiashi-run imu`
  で機体を前に傾けたとき pitch が + になるか。

## 5. デプロイ標準は v24（2026-09-25 に v16 から切り替え）

**既定**: `--contract v24`（フラグ省略時）、モデル
`.../2026-09-23_20-12-21_v24_long_s103/exported/policy_5500.onnx`、
**方位サーボ `--heading-hold 2 0.5 --heading-hold-turn` を付けて運用**。

体座標メトリクス + サーボ ON の Rust sim 25 ケースで v16 を全軸で上回る
（平均 |追従誤差| 5.1pt 対 11.2pt、最大傾き 4.5° 対 6.0°、転倒 0）:
前進 92–107% / 後退 105–111%（v16 は 71–72%）/ 横 99–104% / 旋回 100% /
複合 前進 101–104%・ヨー 100%。kp 15/40・遅延 4・摩擦 0.5 でも転倒なし。
経緯は go2_rl doc/namiashi_policy_architecture.md §18。

v16（`--contract v16`、`2026-09-19_01-11-02_v16_sgfwd/exported/policy_4598.onnx`）は
実機で比較するときの対照として残す。

## 6. 方位保持 `--heading-hold 2 0.5 --heading-hold-turn`（**推奨・常用**）

方策は世界系の方位参照を持たないので、前進指令でも小さなヨー偏り
（v24 系で −0.04〜−0.08 rad/s）がそのまま曲率になる。報酬（v31）では
消えなかったので、IMU ヨーで PI 補正する（misa-policy-runner
`heading::HeadingServo`、Go2 と同じ部品）。Rust sim 15 s で前進 0.2 の横流れ
−0.81 → −0.01 m、後退 +0.36 → +0.03 m（v16）、速度・傾き不変、補正 0.01–0.04
rad/s。静止中は補正しない。

**`--heading-hold-turn` を付けると旋回中も補正する**（参照は ∫wz_cmd を積むので
「指令どおりの角速度で回る」向き）。v24 の旋回 116/121% → **100/100%**、
複合のヨー 79/127% → **100/100%**、傾き・速度は不変、補正 0.02–0.08 rad/s。
**これがデプロイ標準の運用**（§5）。

**実機では IMU ヨーのドリフトが 1:1 で曲率になる**: 事前に静止 5 分の yaw を
ログし（`--hold --record yaw.csv`）、0.2 m/s で |横| ≤ 0.3 m/15 s を狙うなら
ドリフト ≲ 6°/min が目安。

## 6. namiashi_rl の方策（`--contract nrl`、2026-12-10〜）

Isaac Lab で学習した namiashi_rl（~/work/dp/namiashi_rl、T11〜 は歩容のリズム信号つき）の方策を同じ
`policy` で回す。参照歩容は無く、方策が関節目標を直接出す（q_des = 既定 + 0.25·a、位置目標のみ）。
実装は `src/nrl.rs`。

```sh
# 学習側で ONNX の隣に MODEL.nrl.json（観測の形・リズム信号の式・既定姿勢・指令の範囲）を書く
cd ~/work/dp/namiashi_rl
~/work/keel/keel_rl_sys/.venv/bin/python tools/export_deploy.py RUN/model_1499.onnx
# MODEL.onnx と MODEL.nrl.json を同じ場所に置いて
cargo run --release -- policy --contract nrl --model MODEL.onnx --hold
cargo run --release -- policy --contract nrl --model MODEL.onnx --keys --vx-max 0.15 --wz-max 0.3 --duration 15
```

- 観測（227 = 45 × 履歴 5 + 2）: 指令（学習と同じ 0.5 m/s²・0.7 rad/s² でランプした後）/ ジャイロ / 重力射影 /
  関節角 − 既定 / 関節速度 / 前回の行動、古い順に 5 フレーム、最後に (sin 2πφ, cos 2πφ)。
- リズム信号の位相 φ は開始時 0。指令の速さ s = |v_xy| + 0.15|wz| が 0.05 を超えるときだけ進む（止まると止まる）。
  歩調は 0.1 m/s で 3 Hz、0.3〜0.4 m/s で 2 Hz、0.75 m/s で 3 Hz（式と値は MODEL.nrl.json、T14〜 は f_low 3.5）。
- 指令の範囲は MODEL.nrl.json（T15〜 は vx ±0.75、vy ±0.3、wz ±1.0）でクランプ。`--vx-max` / `--vy-max` / `--wz-max` でさらに絞れる。
- T45 は横移動の急な停止・切り返しで揺れる（実機: 指令 0.17〜0.20 m/s で roll 最大 17.6°、0.16 以下で 9.6°。sim では再現しない）。
  サービスは `--vy-max 0.15 --vy-rate 0.3`（横の指令の変化を 0.3 m/s² まで = 約 0.5 s で停止）。
- **T22 の後退は 0.1 m/s まで（`--vx-back-max 0.1`）。** 実機の転倒停止 4 回（2026-12-25）はすべて 0.15 m/s 以上の後退の途中か直後だった。
  T45 は 0.2 m/s の後退を 1 回（2.1 s）通した。回数が少ないので、床ではロープを付けて続ける。
- 押されたら歩いて逃げる: `--yield-push 0.3`（既定は切、**実機では未確認**）。止まれの指令の間に胴が足先に対して 20 mm ずれたら、
  その向きへ 0.8 s 歩く。sim（T55）で手の押し込み 0.2〜0.35 m/s は転倒 16/16 → 0/16、0.5 m/s は 8/8 → 6/8。
  止まった後の揺れが収まるまで（約 0.5〜3 s）は反応しない。10 s に 5 回逃げたら 10 s 休む。触ると歩くので、机の上や段差の近くでは使わない。
  試験: `policy --sim ... --yield-push 0.3 --push-hand 90,0.2,0.3,3`（左へ 0.2 m/s で 0.3 m、3 s から）
- しゃがんで前へかがむ: `--lean 8`（既定は切、10° まで、**実機では未確認**）。高さの指令が 0.20 m を切ると入り始め、0.16 m 以下で全部。
  立てば戻る。方策には水平に見せて、関節の目標のほうをずらす（方策の学習は要らない）。sim（T68、`--kp 32`）:
  - 立ったまま: 8° の指令で、高さ 0.16 / 0.12 m の実際の前かがみは 12.7 / 13.8°（4° の指令で 8.8°、かがまないとき 0.16 m で 4.8°）。
  - 高さ 0.16 m・前進 0.3 m/s の平均: 遅れ 20 ms で 8.7°（かがまなければ 1.4°）。遅れ 40 ms では 20°（同 13°）と傾きすぎる。
    記録から推定した実機の遅れは 17〜20 ms。実機に合わせた別の sim では 4.4°。
    **実機は立ったまま 4° から始める**。歩くのはその後、0.15 m/s から。
  - 後ろから手で押す（0.2 m/s × 20 cm）と、かがまなくても倒れることがある（傾きの最大 51〜63°）。実機なら 45° の中断にかかる。
- 胴体を傾ける: `--tilt-max 15`（`--gamepad`、既定は切、**実機では未確認**）。DualSense は **R1 + 左スティック**: 前へ倒す = 前が下がる、
  左右へ倒す = その側が下がる。R1 を離すとその傾きのまま（L1 で歩ける）、スティック中立で R1 を押すと水平に戻る。R1 を押している間は進まない。
  上限はロール ±15°・後ろ 15°・前 10°（前 15° は標準の高さで後ろ足が届かず、sim で押すと倒れた）。始めから傾けるなら `--roll` / `--pitch`。
  足先を床に残す関節角のずれを目標に足し、方策には水平に見せる（方策の学習は不要）。T68 の sim は 0.7 m/s・旋回・横押し 0.65 m/s で転倒なし。
  旋回中は方策自身の傾き（左旋回で左へ約 8°）に足されるので、指令どおりの角度にはならない。
- 動かしたまま方策を替える: `--also policies/nrl/<run>/model_XXX.onnx`（何度でも。既定は切、**実機では未確認**）。DualSense は **L1 + ×** で次の方策へ、一周して戻る。
  指令・高さ・傾き・歩容の位相・観測の履歴を引き継ぐ。sim では T68・T66・T55・T47 を 0.5 m/s で歩きながら替えて転倒なし。
  位置ゲインと速度の上限（`--fast`）は起動のときに決まり、替わらない。観測の形が違う方策は起動時に断る。
- 手を振る: `--wave`（既定は切、**実機では未確認**）。標準の高さで水平に 1 s 止まってから、DualSense の **L1 + □**。約 8 s で左、右の前足を 1 回ずつ上げて振り、方策へ戻る。
- モデルベースの歩行: `--mbc walk`（`trot` / `crawl` も可。既定は切、**実機では未確認**）。DualSense の **L1 + R2** で、いったん止まってから MPC + WBC の歩行へ替わり、もう一度押すと止まってから方策へ戻る。速さは前後 0.3 m/s・横 0.08 m/s・旋回 0.6 rad/s まで。10° 傾くか、計算が 15 ms を 5 回続けて超えると、自動で方策へ戻る。戻るときに計算の最大時間を表示する。SBC で間に合わなければ `--mbc-no-wbc`（MPC と WBC を使わず、歩容の逆運動学だけ）。記録の `mode` は −2。
  方策は使わず、脚の運動学と重心の位置のモデルで動かす（src/modes.rs）。振っている間はスティックは効かず、脱力は効く。
  13° 傾いたら方策へ戻すが、**振っている間に横から押すと倒れることがある**（sim で 0.2 m/s × 10 cm の押し 16 回中 3 回）。最初は周りを空けて、支えられる状態で試す。
- 胴体の高さ: `--height-min 0.16`（`--sbus`、T27 以降の方策）で、CH3 を中立から下げるほど低くなる（中立以上は `--height`、既定 0.245 m）。
  0.1 m/s で動き、リンクが切れたら高さを保つ。CH8 が ON の間は元の高さに戻る。記録の `cmd_h` に残る。
- **その場旋回は `--wz-max` を 0.34 より大きくしないと足が動かない**（歩調は |v| + 0.15·|wz| > 0.05 で動く）。T45 は 0.7 で実機 0.45〜0.51 rad/s。
- 状態表示に `ramp=(…) φ=…` が出る（ランプ後の指令と位相）。立ち止まると φ が止まる。
- `cargo test nrl` が、namiashi_rl の MuJoCo sim2sim（Python）で回した T18 の 230 tick と同じ q_des を出すことを
  確かめる（`tests/fixtures/nrl/`、ずれ < 1e-4 rad）。
- 高さ指令つき（T26〜、T27・T42・T45 など。観測 232 = 46 × 5 + 2）も読める（2026-12-24〜）。1 フレームは指令 3 の直後に
  胴体の高さの指令 h [m]（足先から）。h は立位 0.245 から始まり、目標へ MODEL.nrl.json の `height_cmd.ramp_m_per_s`
  （T29〜 1.0 m/s）で近づく。目標は `--height 0.20` などで与え、学習の範囲 0.12〜0.245 にクランプ（省略で 0.245）。
  状態表示に `h=…` が出る。`cargo test nrl` が、namiashi_rl の gamesim で T45 を閉ループに回し高さの目標を
  0.245 → 0.15 → 0.20 → 0.245 m と変えた 241 tick（`tests/fixtures/nrl/make_golden_h.py`）と同じ q_des・位相・h を出すことも確かめる。

学習側の前提（実機で確かめること）:
- 内蔵位置ループは Kp 25 / Kd 0.5 相当、遅れ 25 ms、速度上限 8 rad/s、目標の変化 6 rad/s で模擬（DR は Kp・Kd ×0.6〜1.6 程度、
  遅れ 0〜60 ms）。ベンチで `--record` を取り、q_des → q の遅れと追従を見比べる。
- 機体は description main 452cc27（3.362 kg、A010 つき）。A010 を外すと 21 g 軽い（評価では差は出なかった）。
- 学習の評価（MuJoCo、遅れ 25 ms）: 平地の追従 90〜114 %（±0.75 m/s まで）、学習の範囲の階段・箱・斜面 39/40、
  競技リングのルート 10/10。
- `policy --sim` の既定の機体は `sim/tests/fixtures/namiashi/namiashi_lw1.misa`（LW1 脚、3.362 kg）、トルクの上限は robots/*.toml の
  `[wbc] torque_scale`（1.6667 = 瞬時 2.5 N·m）。2026-12-30 までは旧脚の質量と連続定格（1.5 N·m）で、しゃがんで歩くと実際より傾き、
  速い前進の上限も低く出ていた。下の表はその頃の値。旧脚の質量は `--misa sim/tests/fixtures/namiashi/namiashi_meas.misa`。
- `policy --sim`（このバイナリ + MuJoCo 3.8.0、物理 5 ms、位置 PD kp25/kv0.5、旧実測モデル 3.295 kg）で T18 1499 を
  15 s ずつ回した結果（2026-12-10）。体座標の平均速度（ランプ込み）、転倒なし、傾き最大 1〜11°:

  | 指令 | 結果 | 指令 | 結果 |
  |---|---|---|---|
  | 前進 0.1 | +0.107 | 後退 0.2 | −0.220 |
  | 前進 0.2 | +0.217 | 後退 0.4 | −0.442 |
  | 前進 0.4 | +0.412 | 後退 0.75 | −0.700 |
  | 前進 0.6 | +0.643 | 横 0.2 | +0.194 |
  | 前進 0.75 | +0.779 | 旋回 0.8 | +0.673 rad/s |
  | 前進 0.3 + 旋回 0.5 | +0.297 / +0.409 rad/s | 停止 | 0.000 |

  前進 0.4 の頑健さ: 遅れ 40 ms（`--delay 8`）+0.406、ゲイン ×0.6（`--kp 15 --kv 0.3`）+0.395、×1.6（`--kp 40 --kv 0.8`）
  +0.418、足の摩擦 0.4 +0.374、どれも転倒なし。
  回し方:
  ```sh
  export MUJOCO_DYNAMIC_LINK_DIR=$HOME/.mujoco/mujoco-3.8.0/lib LD_LIBRARY_PATH=$HOME/.mujoco/mujoco-3.8.0/lib
  cargo run --release --features sim -- policy --sim --contract nrl --model MODEL.onnx \
      --vx 0.4 --duration 15 --delay 4
  ```

### ゲームパッドで操縦する（`--gamepad`、DualSense）

`--keys` の代わり。`src/gamepad.rs`。**SBC では DualSense + `--gamepad-map dualsense`**（追加ドライバ不要、実物で確認済み 2026-12-25）。
Bluetooth の電源断はカーネルが気付くまで約 20 秒かかり、その間は許可ボタンが押されたまま残る。そこでデータが 300 ms 途絶えたら
速度 0 にする。DualSense ではアダプタの受信数を見るので、**SBC につなぐ Bluetooth 機器はパッド 1 台だけ**にする。

8BitDo Ultimate 2C Bluetooth は SBC（カーネル 5.15、AIC8800）では入力が届かず断念。開発 PC（7.0、hid-nintendo）では
`--gamepad-map xbox` の並びで動く。

最初に必ず `gamepad` で並びを確かめる。

SBC の準備（1 回だけ、要 sudo）:

```sh
sudo systemctl enable --now bluetooth
sudo usermod -aG input $USER        # ログインし直すと効く
bluetoothctl                        # power on / agent on / default-agent / scan on
                                    # パッドをペアリング状態にして pair MAC / trust MAC / connect MAC
```

確認（プロファイルもシリアルポートも開かない = 実機に触れない）と操縦:

```sh
./target/release/namiashi-run gamepad                              # 動かした軸・押したボタンの名前が出る
./target/release/namiashi-run gamepad --gamepad-map xbox           # 別の並びを試す
./target/release/namiashi-run policy --contract nrl --model MODEL.onnx --gamepad --vx-max 0.15 --vy-max 0 --wz-max 0.3 --hold
```

| 操作 | 既定（`switch`、推定） | `xbox`（hid-nintendo） | `dualsense`（hid-generic） |
|---|---|---|---|
| 前後 | 左スティック上下（ABS_Y） | 同じ | 同じ |
| 横 | 左スティック左右（ABS_X） | 同じ | 右スティック左右（ABS_Z） |
| 旋回 | 右スティック左右（ABS_RX） | 同じ | 左スティック左右（ABS_X） |
| 許可（押している間だけ動く） | BTN_TL（推定では ZL） | BTN_TL（L） | BTN_WEST（L1） |
| 許可 + 横と旋回の入れ替え（`swap=`） | なし | なし | BTN_TL（L2） |
| 胴体を傾ける（`pose=`、`--tilt-max` のとき） | なし | なし | BTN_Z（R1） |
| 許可と一緒に: 手を振る（`wave=`、`--wave` のとき） | なし | なし | BTN_SOUTH（□） |
| 許可と一緒に: 次の方策（`next=`、`--also` のとき） | なし | なし | BTN_EAST（×） |
| 許可と一緒に: 方策 ↔ モデルベースの歩行（`model=`、`--mbc` のとき） | なし | なし | BTN_TR（R2） |
| 終了（立位に戻して脱力） | BTN_TR2（推定では ＋） | BTN_START（＋） | BTN_TR2（OPTIONS） |

違っていれば `--gamepad-map vx=-ABS_Y,vy=-ABS_X,wz=-ABS_RX,enable=BTN_TL,quit=BTN_START` のように書く
（`-` は向きの反転、書かない項目は `switch` のまま。ほかに `h=`（高さ）`stand=` `relax=`）。`gamepad` の表示で、前・左・左旋回が + になるのが正しい向き。

- スティックいっぱい = `--vx-max` / `--vy-max` / `--wz-max` / 学習範囲のうち狭い方。中央 12 % は不感帯。
- 接続・再接続の直後は、許可ボタンを離してスティックを中央に戻した状態を一度見るまで動かない。切断が分かった時点で速度 0（歩容は続き、立ったまま）。
- 圏外・電池切れ・電源断では、データが 300 ms 途絶えた時点で速度 0 にする。戻ったら許可ボタンを離すところからやり直し。
  床に下ろす前に、`gamepad` の表示中に許可ボタンとスティックを保ったままパッドの電源を切り、すぐ「切断」が出るのを確かめる。
  ssh の端末の q / Space / Ctrl-C か、`--sbus` 併用なら CH5 でも止められる。

### S.BUS プロポで操縦する（`--sbus`、`--gamepad` と併用可）

`src/operator.rs`。チャンネル・範囲・不感帯・反転はプロファイルの `[teleop.*]`、解釈は misa-runner の `SbusPilot`。
スティックいっぱい = 方策の上限（学習範囲 ∩ `--vx-max` / `--vy-max` / `--wz-max`）。プロファイルの `[gait] max_*` は歩容の上限なので使わない
（namiashi.toml の 0.15 m/s ではなく方策の上限まで出る。**初回は必ず `--vx-max` / `--vy-max` / `--wz-max` で絞る**）。

```sh
./target/release/namiashi-run policy --contract nrl --model MODEL.onnx --sbus --vx-max 0.15 --wz-max 0.3
./target/release/namiashi-run policy --contract nrl --model MODEL.onnx --sbus --gamepad --vx-max 0.15 --wz-max 0.3
```

| プロポ | 動き |
|---|---|
| CH5 脱力 | **その場からブレーキで約 4 秒かけて沈め、脱力して終了**（立位には戻さない。下ろしている途中でも効く） |
| CH5 初期姿勢 | 速度 0 で立つ（方策は回ったまま） |
| CH5 歩行 | 前後 = `teleop.vx`、左右 = `teleop.vy`、旋回 = `teleop.wz` |
| CH8 チキンヘッド ON | `run` と同じく左右と旋回は 0（方策に胴体の傾けは無いので、前後だけ残る）。**OFF にしておく** |
| 高さ・歩容・ポーズ | 使わない（高さは `--height`） |

- 始め方: 起動すると、リンクが生きていて CH5 が脱力になるまで待つ → 立ち上げ手順 → CH5 を**脱力 → 初期姿勢**と動かすと
  励磁して立つ。歩行まで一気に上げた・途中で切れたときは脱力からやり直し。
- `--sbus --gamepad` ならどちらか片方だけでも始められる（パッドは後からつながってもよい）。**プロポのリンクが無いとき**、
  パッドの許可ボタン + stand を 0.5 s 押すと立つ。その後プロポの電源を入れるとプロポが優先になり、**CH5 が脱力ならその場で沈む**。
- DualSense: L1 + △ = 立つ、L1 + 左スティック = 前後・旋回、L1 + 右スティック = 左右で横・下げると低くなる（`--height-min`）、
  L1 の代わりに L2 を押す（両方でも同じ）と、横と旋回のスティックが入れ替わる、
  ○ = ブレーキで沈む（L1 不要、プロポで操縦中も効く）、OPTIONS = 伏せて脱力。L1 を離すと速度 0、高さはそのまま。
- 併用時の優先: ①リンクが生きているプロポの CH5（脱力はゲームパッドの操作中でも効く）②プロポのスティックが中立以外なら
  プロポだけ ③中立ならゲームパッド。足し合わせない。
- S.BUS が切れた（failsafe / frame lost / `teleop_timeout_ms`）: プロポの速度は 0、CH5 は最後の値のまま。
  ゲームパッドは許可ボタンを一度離すまで効かない（離せば、切れたままでも操縦できる）。
- 戻ったときに CH5 が脱力なら、その場から沈めて脱力する。送信機を入れ直すときは CH5 の位置に注意。
- `--sim` では使えない（受信機は機体の CH348 の先）。`--keys`・`--vx` などとも併用しない。

### 実機の起動: `scripts/run_policy.sh`

先に `cargo build --release --bin namiashi-run`。スクリプトは毎回 `namiashi-run prepare` を通し、済まなければ方策を動かさない。

- **ゲイン**: モータの RAM にしか無く、電源を切ると硬い既定値（速度 40/14）に戻る。12 軸に書いて読み直す。
- **原点**: 速度ゲインが既定なら電源が入れ直されたとみなし、ロータの絶対角と `robots/namiashi_lw1.encoder_zero.txt` から
  今の関節角を出して原点にする。伏せ姿勢から股・腿 6°、膝 5°、胴体の傾き 4° を超えていたら立たない。`calib clear-multiturn` は不要。
  結果は `robots/namiashi_lw1.run.toml`（追跡しない）。**`calib` などにもこちらを `--robot` で渡す。** 姿勢の画面は `scripts/pose_view.sh`（伏せ姿勢とのずれも出る）。
- 脚が 1 回転（股・腿で 36°）ずれた姿勢は絶対角だけでは見分けられない。**左右の脚を開いた伏せ姿勢で電源を入れる。**

電源投入だけで待ち受けるサービスは `doc/namiashi-policy.service`。

**バッテリ（LiFePO4 6 直）では `--low-voltage 18.0` を付ける**（1 セル 3.0 V。サービスには入っている）。
2 秒続けて下回ると足踏みを止めて伏せる。立つには 18.5 V 以上が要る。モータの保護は 16 V より下（`motor_map.md`）。
伏せた後も SBC と脱力中のモータは電池を使い続けるので、**伏せたら電源を切る。**

```sh
scripts/run_policy.sh --gamepad --vx-max 0.2 --vy-max 0 --wz-max 0.7 --smooth 0.5 --heading-hold 2 0.5 --duration 60 --record ~/walk.csv
scripts/run_policy.sh --sbus    --vx-max 0.2 --vy-max 0 --wz-max 0.7 --smooth 0.5 --heading-hold 2 0.5 --duration 60 --record ~/walk.csv
```

## 7. 新しい機体の初日（2026-12-22 ごろ、namiashi_rl の T19 / T22）

候補（namiashi_rl の `deploy/`）。どれも `--contract nrl`、MODEL.nrl.json を同じディレクトリに置く:

| 順 | 方策 | 向き |
|---|---|---|
| 1 | `t19_s1_lw1/model_1999.onnx`（このリポジトリの `policies/nrl/t19_s1_lw1/` にも同じもの） | 低速の追従が素直。遅れ 60 ms・ゲイン ×0.6 には弱い |
| 2 | `t22_s1_lw1/model_1499.onnx`（このリポジトリの `policies/nrl/t22_s1_lw1/` にも同じもの） | 本命。追従・熱・電力・ずれへの強さがそろう |

各段で `--record` を必ず取る。列は t, cmd(3), q_des(12), q(12), dq(12), rpy, gyro, **tau(12), temp(12), vbus, fault**
（2026-12-13 に tau 以降を追加。ドライバが返さない値は空欄）。後で namiashi_rl の `tools/real_log.py` に掛けると、
遅れ（sim2sim 換算）・追従の幅・RMS/定格・電力・熱抵抗と熱時定数・電池電圧が出る:

```sh
~/work/keel/keel_rl_sys/.venv/bin/python ~/work/dp/namiashi_rl/tools/real_log.py day1_d_vx02.csv --from 5
```

| 段 | コマンド（`--contract nrl --model M` は略） | 時間 | 見ること |
|---|---|---|---|
| a 吊り・保持 | `--hold --record day1_a_hold.csv` | 60 s | 12 軸が立位、rpy 水平、temp・vbus が入っているか |
| b 吊り・方策 | `--keys --vx-max 0.2 --wz-max 0.0 --duration 30 --record day1_b_air.csv`、W で 0.1 → 0.2 | 30 s | 片側だけ遅れる・振動する軸がない。**遅れの換算がここで出る** |
| c 床・立位 | `--hold --duration 60 --record day1_c_stand.csv` | 60 s | 立っているだけの発熱（模型では合計約 10 W） |
| d 床・低速 | `--vx 0.1`、次に `--vx 0.2`、各 `--duration 20 --record day1_d_vx01.csv` など | 各 20 s | 速さ（巻尺）、ふらつき |
| e 床・連続 | `--vx 0.3 --duration 300 --heading-hold 2 0.5 --record day1_e_5min.csv` | 5 分 | **温度の上がり方 → 熱時定数**、vbus の下がり方 → 稼働時間 |
| f 後退・横・旋回 | `--vx -0.2` / `--vy 0.15` / `--wz 0.5`、各 15 s | 各 15 s | 向きの取り違え（IMU、関節の符号） |

止めどころ:
- b で `real_log.py` の遅れの換算が **40 ms を超える**: 学習の幅（0〜40 ms）の外。T19 は使わず T22 にし、
  バスのレート・読み戻しの周期を先に疑う。
- b の「振れの比」が 0.7 未満、または 1.2 超: 内蔵位置ループの効きが模型（kp25 相当）と違う。ゲインを合わせてから床へ。
- e で温度が 60 °C を超える、または上がり続けて止まらない: すぐ止める。熱時定数と熱抵抗を `real_log.py` で出し、
  学習の熱の罰（namiashi_rl の hw.MOTOR_TAU_CONT = 1.5 N·m、データシートの定格は 1.0 N·m）を見直す材料にする。
- fault が 0 以外: その時刻の tau・vbus を見る（電圧降下か過電流か）。

電池（LiFe 1600 mAh・19.9 V、使えるのは約 27 Wh）の目安: 立位 約 95 分、0.2〜0.4 m/s で 40〜55 分、0.75 m/s で 30〜35 分
（MuJoCo の電力 + 損失 2 割 + 計算機 5 W の仮定）。e の vbus の下がり方で直す。

## 状態のダッシュボード

`http://機体:8080/` に、姿勢（立体表示）、電池、消費電力、モータの温度・電流、操縦、SBC の様子、サービスのログが出る。

- `run_policy.sh` は `--telemetry /dev/shm/namiashi_state.json` を付けて起動する。`namiashi-dashboard`（`doc/namiashi-dashboard.service`）はそれを読むだけで、
  脚バスにも触れず、指令も出さない。歩行中も見られる（`pose_view.sh` は脚バスを使うので歩行中は使えない）。
- **電流は測っていない。** 消費電力 = モータ（電流 iq と回転からの計算。0.06 N·m/A、1.4 Ω は販売店の仕様値）+ それ以外の一定値（初期値 10 W は仮）。
  電源装置で待機中に、その電流計の値を画面の「見積もりを合わせる」に入れると、一定値が実測に合う。
- 電池は 1.1 Ah × 19.2 V = 21.1 Wh とみなす（`--capacity-ah`）。22 V を超えていれば電源装置とみなし、消費に数えない。
  使った量は `~/work/logs/dashboard_battery.json` に 30 秒ごとに残る。**満充電の電池に替えたら画面のボタンで 0 に戻す。**
  脱力中の電圧が 19.2 / 18.6 / 18.0 V を割ると、残量を 20 / 5 / 0 % 以下に直す。
