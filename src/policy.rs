//! `policy` — namiashi WalkFlat 契約（misa-policy-runner `namiashi`）を実機で回す。
//!
//! ```text
//! namiashi-run policy --model policy.onnx [--robot robots/namiashi.toml]
//!                     [--keys] [--vx 0.1] [--vy 0] [--wz 0] [--wz-max 0.2]
//!                     [--duration 20] [--hold]
//! namiashi-run policy --sim ...   MuJoCo（--features sim、policy_sim.rs）
//! namiashi-run policy --contract nrl --model model_1499.onnx ...
//!                                  namiashi_rl の方策（src/nrl.rs、MODEL.nrl.json が隣に要る）
//! ```
//!
//! **位置目標だけ**を 50 Hz で送る。MG4005E の内蔵位置ループが学習側の
//! kp25/kd0.5 の実体で、ゲインは触らない（学習は ×0.6–1.6 の DR 済み）。
//!
//! 立ち上げは misa-runner の `run` と同じ手順（`runner::start_serial`:
//! IMU・マルチターン原点・12 軸の初回読み出し・電源投入後 1 回の原点張り直し）
//! を通してから、股を寄せて（1 s）立ち（2 s）、方策に渡す。
//!
//! 安全: 傾き 45°・観測の欠損や推論失敗の連続・CH5 の脱力では、ブレーキで沈めてから脱力。
//! モータが 70 ℃ になったら通常の終了に入る。通常の終了は立位 → 伏せと下ろしてから脱力（`soft_stop`）。**初回はベンチで脚を浮かせて**、
//! 内蔵ループの応答を確認してから床に下ろす（doc/ の立ち上げ手順）。

use std::io::{IsTerminal as _, Write as _};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use misa_policy_runner::namiashi::{
    clamp_cmd, gravity_from_rpy, misa_to_isaac, NamiashiObsInput, NamiashiRefController,
    CMD_VX_RANGE, CMD_VY_RANGE,
};
use misa_policy_runner::OnnxPolicy;
use misa_runner::misa_core::{AxisCommand, AxisId, Command, ControlMode, Observation, Plant};
use misa_runner::misa_hal::legs::BusRequest;
use misa_runner::misa_hal::ch348::PortMap;
use misa_runner::runner::{start_serial, RunOptions};
use misa_runner::AppConfig;

use crate::operator::{Action, Operator};

/// 推論と指令の周期（学習時の decimation 4 × 5 ms）。
pub(crate) const CONTROL_DT: f64 = 0.02;
/// これより傾いていたら立ち始めない（転倒停止の後に、転んだまま立とうとしない）。
const STAND_TILT_RAD: f64 = 15.0_f64.to_radians();
/// 傾きの中断 [rad]。速度 0 のブレーキで沈めてから脱力する。
pub(crate) const TILT_ABORT_RAD: f64 = 45.0_f64.to_radians();
/// 終了の前に、速度 0 の方策で足踏みを止めて揺れを収める周期数（1.5 s）。
const SETTLE_TICKS: u32 = 75;
/// 観測欠損・推論失敗がこれだけ連続したら中断。
const MAX_CONSECUTIVE_FAULTS: u32 = 10;
/// 運用の既定 |wz| 上限（契約世代ごと）。
///
/// v12〜v14 は MuJoCo で純旋回 0.2 でも転倒したので 0.1（回らないが転ばない）。
/// v15（種較正）は純旋回 ±0.4 が両エンジンで 99–115%・転倒なしなので学習域
/// いっぱいの 0.4（go2_rl doc/namiashi_policy_architecture.md §6）。
const DEFAULT_WZ_MAX_V12: f64 = 0.1;
const DEFAULT_WZ_MAX_V15: f64 = 0.4;

pub(crate) struct Args {
    pub model: String,
    /// 参照歩容の契約世代（--contract v12|v15|v16|v24。**既定 v24 = デプロイ標準
    /// = v24_long_s103/policy_5500**、2026-09-25 に v16 から切り替え）。ONNX はどの世代も 47 入力で自動判別
    /// できない — チェックポイントに合わせること（間違えると歩く。悪く。
    /// エラーは出ない）。`nrl` は namiashi_rl の方策（入力数と付属の MODEL.nrl.json で照合する）。
    pub contract: Contract,
    pub robot: String,
    pub sim: bool,
    pub keyboard: bool,
    /// ゲームパッド操縦（src/gamepad.rs）。デバイス（パスか名前の一部、省略で自動）と割り当て。
    pub gamepad: bool,
    /// S.BUS プロポで操縦する（`--gamepad` と併用可、調停は src/operator.rs）。実機だけ。
    pub sbus: bool,
    pub gamepad_device: Option<String>,
    pub gamepad_map: crate::gamepad::Map,
    pub cmd0: [f64; 3],
    pub wz_max: f64,
    pub vx_max: Option<f64>,
    /// 後退だけの上限（正の値）。`vx_max` より狭いときだけ効く。
    pub vx_back_max: Option<f64>,
    /// 左右移動の上限 [m/s]（`--vy-max`）。省略時は学習範囲まで。
    pub vy_max: Option<f64>,
    /// 左右の指令が変わる速さの上限 [m/s²]（`--vy-rate`）。急な停止・切り返しで横に揺れるのを抑える。省略時はなし。
    pub vy_rate: Option<f64>,
    pub duration: Option<f64>,
    pub hold: bool,
    pub viz: bool,
    pub viz_endpoint: Option<String>,
    pub viz_rate_hz: f64,
    /// `--sim` だけ: モデル・接触・ゲイン・遅延。
    pub misa: Option<String>,
    pub kp: f64,
    pub kv: f64,
    pub friction: Option<f64>,
    pub delay_substeps: usize,
    /// 関節の原点のずれ [rad]（Isaac 型順。測定角 = 本当の角 + これ）。
    pub joint_bias: [f64; 12],
    /// 毎 tick の指令・実測を CSV に落とす（実機のステップ応答・現物合わせ用）。
    pub record: Option<String>,
    /// 状態の書き出し先（`namiashi-dashboard` が読む）。
    pub telemetry: Option<String>,
    /// 電源電圧の下限 [V]。割り続けたら伏せて終わる。
    pub low_voltage: Option<f64>,
    /// 立つ直前に、`prepare` で書いたゲインが残っているか確かめる。
    pub require_prepared: bool,
    /// PI 方位保持（misa-policy-runner `heading::HeadingServo`）。方策の前進時
    /// ヨー偏り（v24 系で −0.04〜−0.08 rad/s、報酬では消えなかった）を IMU
    /// ヨーで閉じる。`--heading-hold KP KI`（Go2 実績 2 0.5）。
    pub heading_hold: Option<(f64, f64)>,
    /// 方位サーボを旋回指令中も効かせる（`--heading-hold-turn`）。既定は直進
    /// （|wz| < 0.05）だけ。旋回の過不足と複合指令のヨー偏りを直せるが、
    /// 姿勢の代償があり得る。
    pub heading_hold_turn: bool,
    /// `--contract nrl` の高さ指令つき（T26〜、観測 232）だけ: 胴体の高さの目標 [m]（足先から、学習の範囲 0.12〜0.245
    /// にクランプ）。省略で立位（MODEL.nrl.json の height_cmd.stand）。
    pub height: Option<f64>,
    /// プロポの高さのスティックをいっぱいに下げたときの高さ [m]。省略で高さは固定。
    pub height_min: Option<f64>,
    /// 方策を左右入れ替えて回す（`--mirror`、`nrl` だけ）。歩き方の癖が方策のものか機体のものかを切り分ける試験用。
    pub mirror: bool,
    /// 目標角の一次の均し（1 = なし）。毎 tick `出力 += smooth·(方策の目標 − 出力)`。
    /// 指令 0 で残る 1 tick ごとの震え（約 24 Hz）を抑えるため。前回の行動として方策に返すのは均す前の値。
    pub smooth: f64,
    /// 立っているときに押されたら、押された向きへこの速さ [m/s] で歩いて逃げる（`nrl` だけ、src/yield_push.rs）。
    pub yield_push: Option<f64>,
    /// しゃがんだときの前かがみ [°]（`nrl` の高さ指令つきだけ、src/nrl.rs）。
    pub lean: Option<f64>,
    /// 動かしたまま切り替えられる方策（`nrl` だけ、src/modes.rs）。
    pub also: Vec<String>,
    /// パッドのボタンで手を振る（src/modes.rs）。
    pub wave: bool,
    /// sim だけ: 手を振り始める時刻と、次の方策へ替える時刻 [s]。
    pub wave_at: Option<f64>,
    pub switch_at: Vec<f64>,
    /// モデルベースの歩行（MPC + WBC、src/walker.rs）へも切り替えられるようにする、その歩容。
    pub mbc: Option<misa_runner::misa_core::GaitSelect>,
    /// `--mbc` で WBC（と MPC）を使わない。
    pub mbc_no_wbc: bool,
    /// sim だけ: 方策とモデルベースを切り替える時刻 [s]。
    pub mbc_at: Vec<f64>,
    /// パッドで胴体を傾ける幅 [°]（`nrl` だけ。src/nrl.rs の set_tilt_target）。
    pub tilt_max: Option<f64>,
    /// 始めから傾けておく胴体のロール・ピッチ [°]。
    pub tilt: [f64; 2],
    /// `--sim` だけ: 手で押し込む [向き °（0 = 前へ、90 = 左へ）, 速さ m/s, 距離 m, 始まり s]。
    pub push_hand: Option<[f64; 4]>,
    /// `--sim` だけ: この時間 [s] で指令を 0 にする（歩いて止まる試験）。
    pub cmd_secs: Option<f64>,
}

/// `--smooth`。最初の値は立位から始める（切り替わりの段差も均す）。
pub(crate) struct Smoother {
    a: f64,
    y: [f64; 12],
}

impl Smoother {
    pub(crate) fn new(a: f64, start: [f64; 12]) -> Self {
        Self { a, y: start }
    }

    pub(crate) fn step(&mut self, q: [f64; 12]) -> [f64; 12] {
        for (y, x) in self.y.iter_mut().zip(q) {
            // a = 1 は丸め誤差も出さず素通し
            *y = if self.a >= 1.0 { x } else { *y + self.a * (x - *y) };
        }
        self.y
    }

    /// いま出している目標角。
    pub(crate) fn now(&self) -> [f64; 12] {
        self.y
    }

    /// 方策のほかから出した目標角に合わせる（次の [`Self::step`] はここから均す）。
    pub(crate) fn set(&mut self, q: [f64; 12]) {
        self.y = q;
    }
}

fn usage() -> String {
    "usage: namiashi-run policy --model policy.onnx [--robot robots/namiashi.toml] [--sim]\n\
     \x20  [--contract v12|v15|v16|v24|nrl] [--keys] [--vx V] [--vy V] [--wz V] [--wz-max 0.2] [--vx-max V] [--vx-back-max V] [--low-voltage V] [--vy-max V] [--vy-rate A] [--duration S] [--hold]\n\
     \x20  [--viz] [--viz-endpoint tcp/127.0.0.1:7447] [--viz-rate 100] [--record out.csv] [--telemetry /dev/shm/F] [--heading-hold 2 0.5] [--heading-hold-turn]\n\
     \x20  [--sbus] [--gamepad] [--gamepad-device /dev/input/eventN|名前の一部] [--gamepad-map switch|xbox|vx=-ABS_Y,...]（確認は `namiashi-run gamepad`）\n\
     \x20  nrl の高さ指令つきだけ: [--height 0.245] [--height-min 0.16]（プロポの CH3・パッドの h 軸を下げるとここまで低くなる）\n\
     \x20  nrl だけ: [--mirror]（方策を左右入れ替えて回す。癖が方策のものか機体のものかの切り分け用）\n\
     \x20  nrl だけ: [--also MODEL]...（パッドの許可 + next で次の方策へ）[--wave]（許可 + wave で手を振る）\n\
     \x20  nrl だけ: [--mbc walk|trot|crawl]（許可 + model で、方策 ↔ モデルベースの歩行）[--mbc-no-wbc]\n\
     \x20  nrl だけ: [--tilt-max 15]（パッドの傾けるボタン + 左スティックで胴体のロール・ピッチ °）[--roll 0] [--pitch 0]（始めの傾き °、右・前が下がる向きが正）\n\
     \x20  nrl だけ: [--yield-push 0.3]（立っているときに押されたら、その向きへ歩いて逃げる）\n\
     \x20  nrl の高さ指令つきだけ: [--lean 8]（しゃがむと前へかがむ °。高さ 0.20 m から入り、0.16 m 以下で全部）\n\
     \x20  目標角を均す: [--smooth 0.2..1]（1 = なし）\n\
     \x20  sim だけ: [--misa PATH] [--kp 25] [--kv 0.5] [--friction 0.8] [--delay 0..4] [--joint-bias RR_calf=3,...]（原点のずれ °。測定角 = 本当の角 + これ） [--push-hand 90,0.2,0.3,3]（手で押し込む: 向き °, m/s, m, 始まり s） [--cmd-secs S]（S 秒で指令を 0 に） [--wave-at S] [--switch-at S]... [--mbc-at S]...（S 秒で手を振る / 次の方策へ / モデルベースとの切り替え）"
        .into()
}

pub(crate) fn parse(args: &[String]) -> Result<Args, String> {
    let mut out = Args {
        model: String::new(),
        contract: Contract::V24,
        robot: "robots/namiashi.toml".into(),
        sim: false,
        keyboard: false,
        gamepad: false,
        sbus: false,
        gamepad_device: None,
        gamepad_map: crate::gamepad::Map::parse("switch")?,
        cmd0: [0.0; 3],
        wz_max: f64::NAN, // 契約確定後に埋める
        vx_max: None,
        vx_back_max: None,
        vy_max: None,
        vy_rate: None,
        duration: None,
        hold: false,
        viz: false,
        viz_endpoint: None,
        viz_rate_hz: 100.0,
        misa: None,
        kp: 25.0,
        kv: 0.5,
        friction: None,
        delay_substeps: 0,
        joint_bias: [0.0; 12],
        record: None,
        telemetry: None,
        require_prepared: false,
        low_voltage: None,
        heading_hold: None,
        heading_hold_turn: false,
        height: None,
        height_min: None,
        mirror: false,
        smooth: 1.0,
        yield_push: None,
        lean: None,
        also: Vec::new(),
        wave: false,
        wave_at: None,
        switch_at: Vec::new(),
        mbc: None,
        mbc_no_wbc: false,
        mbc_at: Vec::new(),
        tilt_max: None,
        tilt: [0.0; 2],
        push_hand: None,
        cmd_secs: None,
    };
    let mut it = args.iter();
    fn val<'a>(it: &mut std::slice::Iter<'a, String>, key: &str) -> Result<&'a str, String> {
        it.next().map(|s| s.as_str()).ok_or_else(|| format!("{key} に値がありません"))
    }
    fn num(it: &mut std::slice::Iter<'_, String>, key: &str) -> Result<f64, String> {
        val(it, key)?.parse().map_err(|e| format!("{key}: {e}"))
    }
    while let Some(a) = it.next() {
        match a.as_str() {
            "--model" => out.model = val(&mut it, "--model")?.to_string(),
            "--robot" => out.robot = val(&mut it, "--robot")?.to_string(),
            "--sim" => out.sim = true,
            "--keys" | "--keyboard" => out.keyboard = true,
            "--gamepad" => out.gamepad = true,
            "--sbus" => out.sbus = true,
            "--gamepad-device" => out.gamepad_device = Some(val(&mut it, "--gamepad-device")?.to_string()),
            "--gamepad-map" => out.gamepad_map = crate::gamepad::Map::parse(val(&mut it, "--gamepad-map")?)?,
            "--vx" => out.cmd0[0] = num(&mut it, "--vx")?,
            "--vy" => out.cmd0[1] = num(&mut it, "--vy")?,
            "--wz" => out.cmd0[2] = num(&mut it, "--wz")?,
            "--wz-max" => out.wz_max = num(&mut it, "--wz-max")?,
            "--contract" => {
                out.contract = match val(&mut it, "--contract")? {
                    "v12" => Contract::V12,
                    "v15" => Contract::V15,
                    "v16" => Contract::V16,
                    "v24" => Contract::V24,
                    "nrl" => Contract::Nrl,
                    other => return Err(format!("--contract は v12 / v15 / v16 / v24 / nrl です（{other:?}）")),
                }
            }
            "--vx-max" => out.vx_max = Some(num(&mut it, "--vx-max")?),
            "--low-voltage" => out.low_voltage = Some(num(&mut it, "--low-voltage")?),
            "--vx-back-max" => out.vx_back_max = Some(num(&mut it, "--vx-back-max")?),
            "--vy-max" => out.vy_max = Some(num(&mut it, "--vy-max")?),
            "--vy-rate" => {
                let r = num(&mut it, "--vy-rate")?;
                if !(r.is_finite() && r > 0.0) {
                    return Err(format!("--vy-rate は正の値（{r}）"));
                }
                out.vy_rate = Some(r);
            }
            "--duration" => out.duration = Some(num(&mut it, "--duration")?),
            "--hold" => out.hold = true,
            "--viz" => out.viz = true,
            "--viz-endpoint" => out.viz_endpoint = Some(val(&mut it, "--viz-endpoint")?.to_string()),
            "--viz-rate" => out.viz_rate_hz = num(&mut it, "--viz-rate")?,
            "--misa" => out.misa = Some(val(&mut it, "--misa")?.to_string()),
            "--kp" => out.kp = num(&mut it, "--kp")?,
            "--kv" => out.kv = num(&mut it, "--kv")?,
            "--friction" => out.friction = Some(num(&mut it, "--friction")?),
            "--delay" => out.delay_substeps = num(&mut it, "--delay")? as usize,
            "--joint-bias" => out.joint_bias = parse_joint_bias(val(&mut it, "--joint-bias")?)?,
            "--require-prepared" => out.require_prepared = true,
            "--telemetry" => out.telemetry = Some(val(&mut it, "--telemetry")?.to_string()),
            "--record" => out.record = Some(val(&mut it, "--record")?.to_string()),
            "--heading-hold" => {
                let kp = num(&mut it, "--heading-hold KP")?;
                let ki = num(&mut it, "--heading-hold KI")?;
                if !(kp > 0.0 && ki >= 0.0) {
                    return Err(format!("--heading-hold は KP > 0, KI ≥ 0（{kp} {ki}）"));
                }
                out.heading_hold = Some((kp, ki));
            }
            "--heading-hold-turn" => out.heading_hold_turn = true,
            "--smooth" => {
                out.smooth = num(&mut it, "--smooth")?;
                if !(0.2..=1.0).contains(&out.smooth) {
                    return Err(format!("--smooth は 0.2〜1（{}）", out.smooth));
                }
            }
            "--lean" => {
                let d = num(&mut it, "--lean")?;
                if !(d > 0.0 && d <= crate::nrl::LEAN_MAX_DEG) {
                    return Err(format!("--lean は 0 より大きく {}° まで（{d}）", crate::nrl::LEAN_MAX_DEG));
                }
                out.lean = Some(d);
            }
            "--mbc" => {
                use misa_runner::misa_core::GaitSelect;
                out.mbc = Some(match val(&mut it, "--mbc")? {
                    "walk" => GaitSelect::Walk,
                    "trot" => GaitSelect::Trot,
                    "crawl" => GaitSelect::Crawl,
                    o => return Err(format!("--mbc は walk / trot / crawl（{o}）")),
                });
            }
            "--mbc-no-wbc" => out.mbc_no_wbc = true,
            "--mbc-at" => out.mbc_at.push(num(&mut it, "--mbc-at")?),
            "--also" => out.also.push(val(&mut it, "--also")?.to_string()),
            "--wave" => out.wave = true,
            "--wave-at" => out.wave_at = Some(num(&mut it, "--wave-at")?),
            "--switch-at" => out.switch_at.push(num(&mut it, "--switch-at")?),
            o @ ("--tilt-max" | "--roll" | "--pitch") => {
                let (d, m) = (num(&mut it, o)?, crate::nrl::TILT_MAX_DEG);
                if !(-m..=m).contains(&d) || (o == "--tilt-max" && d <= 0.0) {
                    return Err(format!("{o} は {m}° まで（{d}）"));
                }
                match o {
                    "--tilt-max" => out.tilt_max = Some(d),
                    "--roll" => out.tilt[0] = d,
                    _ => out.tilt[1] = d,
                }
            }
            "--yield-push" => {
                let v = num(&mut it, "--yield-push")?;
                if !(0.1..=0.3).contains(&v) {
                    return Err(format!("--yield-push は 0.1〜0.3 m/s（{v}）"));
                }
                out.yield_push = Some(v);
            }
            "--cmd-secs" => out.cmd_secs = Some(num(&mut it, "--cmd-secs")?),
            "--push-hand" => {
                let s = val(&mut it, "--push-hand")?;
                let v: Vec<f64> = s.split(',').map_while(|x| x.parse().ok()).collect();
                out.push_hand = Some(v.try_into().map_err(|_| format!("--push-hand は 向き°,速さ m/s,距離 m,始まり s（{s}）"))?);
            }
            "--height-min" => out.height_min = Some(num(&mut it, "--height-min")?),
            "--mirror" => out.mirror = true,
            "--height" => out.height = Some(num(&mut it, "--height")?),
            "-h" | "--help" => return Err(usage()),
            other => return Err(format!("知らないオプション: {other}\n{}", usage())),
        }
    }
    if out.model.is_empty() {
        return Err(format!("--model が要ります\n{}", usage()));
    }
    if (out.gamepad || out.sbus) && (out.keyboard || out.cmd0 != [0.0; 3]) {
        return Err("--gamepad / --sbus は --keys・--vx / --vy / --wz と一緒に使えません".into());
    }
    if !out.sim && out.joint_bias != [0.0; 12] {
        return Err("--joint-bias は --sim だけです".into());
    }
    if out.sbus && out.sim {
        return Err("--sbus は実機だけです（受信機は機体の CH348 基板の先にある）。--sim では --gamepad か --keys を使ってください".into());
    }
    if !out.gamepad && out.gamepad_device.is_some() {
        return Err("--gamepad-device には --gamepad も要ります".into());
    }
    if out.height_min.is_some() && (out.sim || !(out.sbus || out.gamepad)) {
        return Err("--height-min は実機の --sbus（CH3）か --gamepad（h 軸）で使います".into());
    }
    if out.lean.is_some() && out.contract != Contract::Nrl {
        return Err("--lean は --contract nrl だけです".into());
    }
    if (out.tilt_max.is_some() || out.tilt != [0.0; 2]) && out.contract != Contract::Nrl {
        return Err("--tilt-max / --roll / --pitch は --contract nrl だけです".into());
    }
    if (out.wave || out.mbc.is_some() || out.wave_at.is_some() || !out.also.is_empty()) && (out.contract != Contract::Nrl || out.mirror || out.hold) {
        return Err("--also / --wave / --mbc は --contract nrl だけで、--mirror・--hold とは使えません".into());
    }
    if (out.wave_at.is_some() || !out.switch_at.is_empty() || !out.mbc_at.is_empty()) && !out.sim {
        return Err("--wave-at・--switch-at・--mbc-at は --sim だけです".into());
    }
    if (out.mbc_no_wbc || !out.mbc_at.is_empty()) && out.mbc.is_none() {
        return Err("--mbc-no-wbc・--mbc-at は --mbc と使います".into());
    }
    if out.tilt_max.is_some() && !out.gamepad {
        return Err("--tilt-max は --gamepad で使います".into());
    }
    if out.yield_push.is_some() && out.contract != Contract::Nrl {
        return Err("--yield-push は --contract nrl だけです".into());
    }
    if (out.push_hand.is_some() || out.cmd_secs.is_some()) && !out.sim {
        return Err("--push-hand・--cmd-secs は --sim だけです".into());
    }
    if out.mirror && out.contract != Contract::Nrl {
        return Err("--mirror は --contract nrl だけです".into());
    }
    if (out.height.is_some() || out.height_min.is_some()) && out.contract != Contract::Nrl {
        return Err("--height は --contract nrl（高さ指令つきの方策）だけです".into());
    }
    if out.wz_max.is_nan() {
        out.wz_max = match out.contract {
            Contract::V12 => DEFAULT_WZ_MAX_V12,
            Contract::V15 | Contract::V16 | Contract::V24 => DEFAULT_WZ_MAX_V15,
            // 学習の範囲（付属の MODEL.nrl.json、T15〜 は ±1.0）にクランプされる
            Contract::Nrl => f64::INFINITY,
        };
    }
    Ok(out)
}

/// `--record`: 1 tick 1 行の CSV。列は t, cmd(3), q_des(12, Isaac 型順),
/// q(12), dq(12), rpy(3), gyro(3), tau(12), temp(12), vbus, fault, cmd_h。実機の内蔵位置ループの応答（指令 → 実測の
/// 遅れ・追従幅）と、熱・電力（トルク・モータ温度・電源電圧）を後から当てはめるための生データ。
/// tau・temp・vbus はドライバが返すときだけ入り、返さなければ空欄。vbus は読めた軸の平均、
/// fault は 12 軸の異常ビットの OR。書けなければ止めずに警告。
pub(crate) struct Recorder {
    w: std::io::BufWriter<std::fs::File>,
    n: u64,
}

impl Recorder {
    pub(crate) fn open(path: &str) -> Result<Self, String> {
        let f = std::fs::File::create(path).map_err(|e| format!("--record {path}: {e}"))?;
        let mut w = std::io::BufWriter::new(f);
        let mut head = String::from("t,cmd_vx,cmd_vy,cmd_wz");
        for (pre, n) in [("qdes", 12), ("q", 12), ("dq", 12)] {
            for i in 0..n {
                head.push_str(&format!(",{pre}{i}"));
            }
        }
        head.push_str(",roll,pitch,yaw,gx,gy,gz");
        for pre in ["tau", "temp"] {
            for i in 0..12 {
                head.push_str(&format!(",{pre}{i}"));
            }
        }
        head.push_str(",vbus,fault,cmd_h,cmd_roll,cmd_pitch,mode\n");
        w.write_all(head.as_bytes()).map_err(|e| e.to_string())?;
        Ok(Self { w, n: 0 })
    }

    pub(crate) fn row(
        &mut self,
        t: f64,
        cmd: [f64; 3],
        q_des: &[f64; 12],
        inp: &NamiashiObsInput,
        rpy: [f64; 3],
        obs: &Observation,
        height: Option<f64>,
        tilt: [f64; 2],
        mode: i32,
    ) {
        let mut line = format!("{t:.3},{:.4},{:.4},{:.4}", cmd[0], cmd[1], cmd[2]);
        for v in q_des.iter().chain(inp.joint_q_isaac.iter()).chain(inp.joint_dq_isaac.iter()) {
            line.push_str(&format!(",{v:.5}"));
        }
        for v in rpy.iter().chain(inp.gyro_rad_s.iter()) {
            line.push_str(&format!(",{v:.5}"));
        }
        let (tau, temp, vbus, fault) = axis_extras(obs);
        for v in tau.iter().chain(temp.iter()) {
            match v {
                Some(x) => line.push_str(&format!(",{x:.4}")),
                None => line.push(','),
            }
        }
        match vbus {
            Some(x) => line.push_str(&format!(",{x:.3}")),
            None => line.push(','),
        }
        line.push_str(&format!(",{fault},"));
        if let Some(h) = height {
            line.push_str(&format!("{h:.4}"));
        }
        line.push_str(&format!(",{:.4},{:.4},{mode}\n", tilt[0], tilt[1]));
        if self.w.write_all(line.as_bytes()).is_ok() {
            self.n += 1;
        }
    }

    pub(crate) fn finish(mut self) -> u64 {
        let _ = self.w.flush();
        self.n
    }
}

/// 脚 12 軸のトルク・温度（Isaac 型順）、電源電圧（読めた軸の平均）、異常ビットの OR。
pub(crate) fn axis_extras(obs: &Observation) -> ([Option<f64>; 12], [Option<f64>; 12], Option<f64>, u32) {
    let (mut tau, mut temp) = ([None; 12], [None; 12]);
    let (mut vsum, mut vn, mut fault) = (0.0, 0u32, 0u32);
    for i in 0..12 {
        if let Some(st) = obs.get(AxisId::new(i as u16)) {
            let j = misa_to_isaac(i);
            tau[j] = st.torque_nm;
            temp[j] = st.health.temperature_c;
            if let Some(v) = st.health.voltage_v {
                vsum += v;
                vn += 1;
            }
            fault |= st.health.fault_raw;
        }
    }
    (tau, temp, (vn > 0).then(|| vsum / vn as f64), fault)
}

/// 指令のクランプ: 学習包絡 ∩ 運用上限。
pub(crate) type CmdClamp = Arc<dyn Fn([f64; 3]) -> [f64; 3] + Send + Sync>;

pub(crate) fn cmd_clamp(a: &Args, ctl: &Controller) -> CmdClamp {
    let wz_max = a.wz_max.abs();
    let (vx_max, vx_back_max, vy_max) = (a.vx_max, a.vx_back_max, a.vy_max);
    let nrl = match ctl {
        Controller::Nrl(n) => Some(n.c.clone()),
        Controller::Ref(_) => None,
    };
    Arc::new(move |c: [f64; 3]| {
        let mut c = match &nrl {
            Some(n) => n.clamp_cmd(c),
            None => clamp_cmd(c),
        };
        if let Some(m) = vx_max {
            c[0] = c[0].clamp(-m.abs(), m.abs());
        }
        if let Some(m) = vx_back_max {
            c[0] = c[0].max(-m.abs());
        }
        if let Some(m) = vy_max {
            c[1] = c[1].clamp(-m.abs(), m.abs());
        }
        c[2] = c[2].clamp(-wz_max, wz_max);
        c
    })
}

const STEP_V: f64 = 0.05;
const STEP_WZ: f64 = 0.05;

/// `--sbus` と一緒なら、パッドは後からつながってもよい。パッドだけなら無ければ Err。
pub(crate) fn open_gamepad(a: &Args) -> Result<Option<crate::gamepad::PadStart>, String> {
    if !a.gamepad {
        return Ok(None);
    }
    let (want, map) = (a.gamepad_device.clone(), a.gamepad_map.clone());
    let pad = match crate::gamepad::Pad::open(want.as_deref(), map.clone()) {
        Err(e) if !a.sbus => return Err(e),
        r => r.ok(),
    };
    Ok(Some(crate::gamepad::PadStart { pad, want, map }))
}

/// WASD テレオペ（別スレッド、crossterm の raw モード）。
/// 大文字（Shift / Caps Lock）と全角を小文字の半角にそろえる。`q`（終了）が黙って無視されないように。
fn normalize_key(code: crossterm::event::KeyCode) -> crossterm::event::KeyCode {
    use crossterm::event::KeyCode;
    match code {
        KeyCode::Char(c) => {
            let half = match c {
                '\u{3000}' => ' ',
                '\u{ff01}'..='\u{ff5e}' => char::from_u32(c as u32 - 0xfee0).unwrap_or(c),
                _ => c,
            };
            KeyCode::Char(half.to_ascii_lowercase())
        }
        other => other,
    }
}

pub(crate) fn spawn_keyboard(
    cmd: Arc<Mutex<[f64; 3]>>,
    quit: Arc<AtomicBool>,
    clamp: CmdClamp,
) -> Result<std::thread::JoinHandle<()>, String> {
    use crossterm::event::{self, Event, KeyCode};
    use crossterm::terminal::{disable_raw_mode, enable_raw_mode};
    enable_raw_mode().map_err(|e| format!("raw mode: {e}"))?;
    let vx_hi = clamp([100.0, 0.0, 0.0])[0];
    let vx_lo = clamp([-100.0, 0.0, 0.0])[0];
    let vy_hi = clamp([0.0, 100.0, 0.0])[1];
    let wz_hi = clamp([0.0, 0.0, 100.0])[2];
    eprintln!(
        "policy: keys — W/S = vx±{STEP_V:.2}, A/D = wz±{STEP_WZ:.2}, R/F = vy±{STEP_V:.2}, \
         0 か Space = 全部 0, Esc / q = 終了（立位に戻して脱力）\r\n\
         \x20      指令域: vx ∈ [{vx_lo:.2}, {vx_hi:.2}], |vy| ≤ {vy_hi:.2}, |wz| ≤ {wz_hi:.2}\r"
    );
    Ok(std::thread::spawn(move || {
        loop {
            if quit.load(Ordering::Relaxed) {
                break;
            }
            if let Ok(true) = event::poll(Duration::from_millis(100)) {
                if let Ok(Event::Key(k)) = event::read() {
                    let mut c = cmd.lock().unwrap();
                    match normalize_key(k.code) {
                        KeyCode::Char('w') | KeyCode::Up => c[0] += STEP_V,
                        KeyCode::Char('s') | KeyCode::Down => c[0] -= STEP_V,
                        KeyCode::Char('a') | KeyCode::Left => c[2] += STEP_WZ,
                        KeyCode::Char('d') | KeyCode::Right => c[2] -= STEP_WZ,
                        KeyCode::Char('r') => c[1] += STEP_V,
                        KeyCode::Char('f') => c[1] -= STEP_V,
                        KeyCode::Char('0') | KeyCode::Char(' ') => *c = [0.0; 3],
                        KeyCode::Esc | KeyCode::Char('q') => {
                            quit.store(true, Ordering::Relaxed);
                            break;
                        }
                        KeyCode::Char('c') if k.modifiers.contains(event::KeyModifiers::CONTROL) => {
                            quit.store(true, Ordering::Relaxed);
                            break;
                        }
                        other => {
                            eprint!("\r\npolicy: このキーは使いません: {other:?}（日本語入力はオフに）\r\n");
                        }
                    }
                    *c = clamp(*c);
                    eprint!("\rpolicy: cmd=({:+.2},{:+.2},{:+.2})      ", c[0], c[1], c[2]);
                    let _ = std::io::stderr().flush();
                }
            }
        }
        let _ = disable_raw_mode();
    }))
}

/// 観測（misa 脚順 12 軸 + IMU）→ 方策入力（Isaac 型順）。
pub(crate) fn obs_input(obs: &Observation) -> Result<(NamiashiObsInput, f64), String> {
    let imu = obs.imu.ok_or("IMU の観測がありません")?;
    let mut inp = NamiashiObsInput {
        gyro_rad_s: imu.gyro_rad_s,
        gravity_b: gravity_from_rpy(imu.rpy_rad),
        joint_q_isaac: [0.0; 12],
        joint_dq_isaac: [0.0; 12],
    };
    for i in 0..12 {
        let st = obs.get(AxisId::new(i as u16)).ok_or("脚 12 軸の観測が足りません")?;
        inp.joint_q_isaac[misa_to_isaac(i)] = st.position_rad;
        inp.joint_dq_isaac[misa_to_isaac(i)] = st.velocity_rad_s;
    }
    let tilt = (-inp.gravity_b[2]).clamp(-1.0, 1.0).acos();
    Ok((inp, tilt))
}

/// q_des（Isaac 型順）を脚 12 軸の位置指令に書く。他の軸は触らない。
/// `RR_calf=3,RL_thigh=-2`（°）を Isaac 型順の rad にする。
fn parse_joint_bias(s: &str) -> Result<[f64; 12], String> {
    let mut b = [0.0; 12];
    for w in s.split(',') {
        let bad = || format!("--joint-bias: {w}（例: RR_calf=3）");
        let (name, deg) = w.split_once('=').ok_or_else(bad)?;
        let (leg, part) = name.split_once('_').ok_or_else(bad)?;
        let l = ["FL", "FR", "RL", "RR"].iter().position(|x| *x == leg).ok_or_else(bad)?;
        let p = ["hip", "thigh", "calf"].iter().position(|x| *x == part).ok_or_else(bad)?;
        b[p * 4 + l] = deg.parse::<f64>().map_err(|_| bad())?.to_radians();
    }
    Ok(b)
}

pub(crate) fn write_leg_targets(cmd: &mut Command, q_isaac: &[f64; 12], kp: f64, kd: f64, max_speed: f64) {
    for i in 0..12 {
        if let Some(a) = cmd.get_mut(AxisId::new(i as u16)) {
            *a = AxisCommand {
                mode: ControlMode::Position,
                position_rad: q_isaac[misa_to_isaac(i)],
                velocity_rad_s: max_speed,
                torque_ff_nm: 0.0,
                kp_nm_per_rad: kp,
                kd_nm_s_per_rad: kd,
            };
        }
    }
}

/// 参照歩容の契約世代。
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Contract {
    V12,
    V15,
    V16,
    /// v24（後退の 3 段設計 + sg 1.25/0.78）。実機比較の第 2 候補 =
    /// v24_long_s103/exported/policy_5500.onnx（go2_rl doc §15）。
    V24,
    /// namiashi_rl（Isaac Lab）の方策。45 × 履歴 + 歩容のリズム信号（src/nrl.rs）。
    Nrl,
}

/// 契約ごとのコントローラ。入出力の関節はどちらも Isaac 型順。
pub(crate) enum Controller {
    Ref(NamiashiRefController),
    Nrl(crate::nrl::NrlController),
}

impl Controller {
    pub(crate) fn default_pose_isaac(&self) -> [f64; 12] {
        match self {
            Controller::Ref(c) => c.default_pose_isaac(),
            Controller::Nrl(c) => c.default_pose_isaac(),
        }
    }

    pub(crate) fn reset(&mut self) {
        match self {
            Controller::Ref(c) => c.reset(),
            Controller::Nrl(c) => c.reset(),
        }
    }

    pub(crate) fn hold(&self) -> [f64; 12] {
        match self {
            Controller::Ref(c) => c.hold(),
            Controller::Nrl(c) => c.hold(),
        }
    }

    pub(crate) fn gait_time_s(&self) -> f64 {
        match self {
            Controller::Ref(c) => c.gait_time_s(),
            Controller::Nrl(c) => c.gait_time_s(),
        }
    }

    /// 高さの指令（高さ指令つきの方策だけ）。
    pub(crate) fn height(&self) -> Option<f64> {
        match self {
            Controller::Ref(_) => None,
            Controller::Nrl(c) => c.height(),
        }
    }

    /// 今の胴体の傾きの指令（ロール、ピッチ）[rad]。`--lean` の分も入る。
    pub(crate) fn tilt(&self) -> [f64; 2] {
        match self {
            Controller::Ref(_) => [0.0; 2],
            Controller::Nrl(c) => c.tilt(),
        }
    }

    /// 傾きのスティック（−1..1）→ 目標。`None` なら今のまま。
    pub(crate) fn steer_tilt(&mut self, stick: Option<[f64; 2]>, max_deg: Option<f64>) {
        if let (Controller::Nrl(c), Some(s), Some(m)) = (self, stick, max_deg) {
            c.set_tilt_target(s.map(|x| x * m.to_radians()));
        }
    }

    /// 状態表示の追記（nrl: ランプ後の指令と歩容の位相）。
    pub(crate) fn status(&self) -> String {
        match self {
            Controller::Ref(_) => String::new(),
            Controller::Nrl(c) => {
                let r = c.ramped_cmd();
                let h = c.height().map_or(String::new(), |h| format!("h={h:.3} "));
                let t = c.tilt().map(f64::to_degrees);
                let l = if t != [0.0; 2] { format!("tilt=({:+.0},{:+.0})° ", t[0], t[1]) } else { String::new() };
                format!("ramp=({:+.2},{:+.2},{:+.2}) {h}{l}φ={:.2} ", r[0], r[1], r[2], c.phase())
            }
        }
    }

    /// ランプ後の前後・横の指令。
    fn ramped_lin(&self) -> [f64; 2] {
        match self {
            Controller::Ref(_) => [0.0; 2],
            Controller::Nrl(c) => [c.ramped_cmd()[0], c.ramped_cmd()[1]],
        }
    }

    /// 押されて逃げている間だけ、前後・横の指令を速く変える。
    pub(crate) fn set_lin_ramp(&mut self, ramp: Option<f64>) {
        if let Controller::Nrl(c) = self {
            c.lin_ramp = ramp;
        }
    }

    pub(crate) fn tick(&mut self, inp: &NamiashiObsInput, cmd: [f64; 3]) -> Result<[f64; 12], String> {
        match self {
            Controller::Ref(c) => c.tick(inp, cmd),
            Controller::Nrl(c) => c.tick(inp, cmd),
        }
    }
}

/// `--yield-push`: 指令と高さが止まっているかを見て、逃げる指令があれば返す。
pub(crate) fn yield_cmd(
    y: &mut crate::yield_push::Yielder,
    ctl: &mut Controller,
    inp: &NamiashiObsInput,
    driving: bool,
    last_h: &mut (Option<f64>, [f64; 2]),
) -> Option<[f64; 3]> {
    // 高さか傾きが変わっている間は、胴が足先に対して動くので見ない
    let h = (ctl.height(), ctl.tilt());
    let settled = h == *last_h && ctl.ramped_lin() == [0.0; 2];
    *last_h = h;
    let c = y.step(&inp.joint_q_isaac, inp.gravity_b, driving, settled, CONTROL_DT);
    ctl.set_lin_ramp(y.fast().then_some(crate::yield_push::RAMP_M_S2));
    c.map(|v| [v[0], v[1], 0.0])
}

/// 高さのスティックで目標の高さが動く速さ [m/s]。
const HEIGHT_RATE_M_S: f64 = 0.1;

/// 高さのスティック → 高さの目標。中立から上は `top`、下げるほど `min` へ。
struct HeightStick {
    top: f64,
    min: f64,
    now: f64,
}

impl HeightStick {
    fn step(&mut self, stick: f64, dt: f64) -> f64 {
        let goal = self.top + stick.clamp(-1.0, 0.0) * (self.top - self.min);
        self.now += (goal - self.now).clamp(-HEIGHT_RATE_M_S * dt, HEIGHT_RATE_M_S * dt);
        self.now
    }
}

/// `now` を `goal` へ、1 tick に `rate·dt` まで近づける。
pub(crate) fn slew(now: f64, goal: f64, rate: f64, dt: f64) -> f64 {
    now + (goal - now).clamp(-rate * dt, rate * dt)
}

impl Contract {
    fn label(self) -> &'static str {
        match self {
            Contract::V12 => "v12",
            Contract::V15 => "v15",
            Contract::V16 => "v16",
            Contract::V24 => "v24",
            Contract::Nrl => "nrl",
        }
    }
}

/// `--also` の方策を読んで、切り替えの用意をする。
pub(crate) fn load_modes(a: &Args, ctl: &Controller) -> Result<crate::modes::Modes, String> {
    let others = a.also.iter().map(|m| crate::nrl::NrlController::load(m)).collect::<Result<Vec<_>, _>>()?;
    for (i, o) in others.iter().enumerate() {
        eprintln!("policy: 切り替え先 {} = {}\r", i + 1, o.c.run);
    }
    let walker = match a.mbc {
        Some(gait) => {
            let cfg = crate::walker::WalkerCfg {
                robot: a.robot.clone(),
                misa: a.misa.clone().unwrap_or_else(|| "sim/tests/fixtures/namiashi/namiashi_lw1.misa".into()),
                gait,
                wbc: !a.mbc_no_wbc,
                // 実機のゲインは prepare の書いた値で、ここからは見えない。高い方（--fast の約 32）に合わせておく
                kp: a.kp.max(32.0),
                max: [0.3, 0.08, 0.6],
            };
            Some(crate::walker::Walker::new(cfg, &ctl.default_pose_isaac())?)
        }
        None => None,
    };
    Ok(crate::modes::Modes::new(ctl, others, a.wave || a.wave_at.is_some())?.with_walker(walker))
}

pub(crate) fn load_controller(a: &Args) -> Result<Controller, String> {
    use misa_policy_runner::namiashi::RefGaitCfg;
    if a.contract == Contract::Nrl {
        let mut ctl = crate::nrl::NrlController::load(&a.model)?;
        ctl.mirror = a.mirror;
        if let Some(d) = a.lean {
            if ctl.height().is_none() {
                return Err("--lean には高さ指令つきの方策が要ります".into());
            }
            ctl.lean_max = d.to_radians();
            eprintln!("policy: しゃがむと {d:.0}° 前へかがみます\r");
        }
        ctl.set_tilt_target(a.tilt.map(f64::to_radians));
        let h = match a.height {
            Some(h) => Some(ctl.set_height_target(h)?),
            None => ctl.height(),
        };
        let c = &ctl.c;
        eprintln!(
            "policy: {} を読み込みました — namiashi_rl 契約（{} 入力 = {} × {}{}、位置目標のみ、学習 {}、\
             学習域 vx {:.2}..{:.2} / |vy| ≤ {:.2} / |wz| ≤ {:.2}{}）",
            a.model,
            c.n_in,
            c.frame,
            c.n_hist,
            if c.clock.is_some() { " + リズム信号 2" } else { "" },
            c.run,
            c.cmd_range.vx[0], c.cmd_range.vx[1], c.cmd_range.vy[1], c.cmd_range.wz[1].min(a.wz_max),
            h.map_or(String::new(), |h| format!("、胴体の高さの目標 {h:.3} m"))
        );
        if a.mirror {
            eprintln!("policy: 方策を左右入れ替えて回します（--mirror、切り分けの試験用）");
        }
        return Ok(Controller::Nrl(ctl));
    }
    let policy = OnnxPolicy::load(&a.model, misa_policy_runner::namiashi::N_OBS)?;
    let gait = match a.contract {
        Contract::V12 => RefGaitCfg::v12(),
        Contract::V15 => RefGaitCfg::v15(),
        Contract::V16 => RefGaitCfg::v16(),
        Contract::V24 => RefGaitCfg::v24(),
        Contract::Nrl => unreachable!("nrl は上で返した"),
    };
    let ctl = Controller::Ref(NamiashiRefController::new(policy, gait)?);
    eprintln!(
        "policy: {} を読み込みました — namiashi {} 契約（47 入力、位置目標のみ、学習域 vx {:.2}..{:.2} / |vy| ≤ {:.2} / |wz| ≤ {:.2}）",
        a.model,
        a.contract.label(),
        CMD_VX_RANGE.0, CMD_VX_RANGE.1, CMD_VY_RANGE.1, a.wz_max
    );
    Ok(ctl)
}

/// 脱力の要求が全部の軸に届くまで待つ時間（1 回ぶん。2 回送る）。
const DISARM_SETTLE: Duration = Duration::from_millis(100);

/// **どの経路で抜けても脱力を届けてから Plant を畳む。**
///
/// `disarm` はバススレッドへの要求をキューに積むだけで、直後に Plant を drop するとスレッドが先に止まり、
/// Disable が届かない軸が残る（2026-12-24 の実機: `--hold` の終了後に RL の thigh / calf が保持したまま
/// 残った）。`run` は送ってから 100 ms 待つ。ここでは `?` での早期復帰と panic も含めて Drop で必ず通す。
struct Relaxing<P: Plant> {
    plant: P,
    quit: Arc<AtomicBool>,
}

impl<P: Plant> std::ops::Deref for Relaxing<P> {
    type Target = P;
    fn deref(&self) -> &P {
        &self.plant
    }
}

impl<P: Plant> std::ops::DerefMut for Relaxing<P> {
    fn deref_mut(&mut self) -> &mut P {
        &mut self.plant
    }
}

impl<P: Plant> Drop for Relaxing<P> {
    /// 端末が切れていると `eprintln!` は panic するので、ここでは何も表示しない。
    fn drop(&mut self) {
        // キー入力のスレッドにも知らせる（端末の raw モードを戻させる）。
        self.quit.store(true, Ordering::Relaxed);
        for _ in 0..2 {
            let _ = self.plant.disarm();
            std::thread::sleep(DISARM_SETTLE);
        }
    }
}

static SIGNALED: AtomicBool = AtomicBool::new(false);

extern "C" fn on_signal(_: libc::c_int) {
    SIGNALED.store(true, Ordering::Relaxed);
}

/// Ctrl-C・kill・SSH の切断（SIGHUP）でも、既定の「即終了 = モータは保持のまま」にせず終了操作として扱う。
fn quit_on_signal(quit: Arc<AtomicBool>) {
    let h = on_signal as extern "C" fn(libc::c_int) as libc::sighandler_t;
    // SAFETY: ハンドラは atomic への store だけ（async-signal-safe）。
    unsafe {
        for s in [libc::SIGINT, libc::SIGTERM, libc::SIGHUP] {
            libc::signal(s, h);
        }
    }
    std::thread::spawn(move || {
        while !SIGNALED.load(Ordering::Relaxed) {
            std::thread::sleep(Duration::from_millis(20));
        }
        quit.store(true, Ordering::Relaxed);
    });
}

pub(crate) fn run(args: &[String]) -> Result<(), String> {
    let a = parse(args)?;
    if a.sim {
        #[cfg(feature = "sim")]
        return crate::policy_sim::run(&a);
        #[cfg(not(feature = "sim"))]
        return Err("このビルドには sim が入っていません（--features sim で有効化。MUJOCO_DYNAMIC_LINK_DIR も要る）".into());
    }

    // 実機に触れる前に開く（見つからなければここで止まる）。
    let pad = open_gamepad(&a)?;
    let mut ctl = load_controller(&a)?;
    let mut modes = load_modes(&a, &ctl)?;
    let cfg = AppConfig::load(&a.robot)?;
    log::info!("ロボット {} のプロファイル {} を読みました", cfg.name, a.robot);

    // ── 接続と立ち上げ（misa-runner の run と同じ手順）──
    let map = PortMap::discover().map_err(|e| e.to_string())?;
    let plant = misa_runner::plant::SerialPlant::connect_with(&cfg, &map)?;
    let opts = RunOptions {
        // パッドでも始められるなら、送信機が無くても待ち受けに入る（立つ操作は wait_stand が見る）。
        allow_no_sbus: !a.sbus || a.gamepad,
        ..RunOptions::default()
    };
    let (plant, sbus, _pilot) = if a.sbus {
        let mut s = crate::operator::Sbus::connect(&cfg, &map)?;
        // start_serial も CH5 を見るが、フェイルセーフ中の保持値でも通るので先にリンクごと確かめる
        // （この後で原点の張り直しが走り得る）。
        if !a.gamepad || cfg.control.zero_multiturn_on_boot {
            s.wait_relax();
        }
        (start_serial(&cfg, &opts, plant, &s.pilot)?, Some(s), None)
    } else {
        let pilot = misa_runner::pilot::SbusPilot::connect_with(&cfg, &map, true)?;
        (start_serial(&cfg, &opts, plant, &pilot)?, None, Some(pilot))
    };
    let n = plant.axes().len();
    let max_speed = cfg.hardware.default_max_speed_rad_s();
    let mut obs = Observation::empty(n, 4);
    let mut cmd = Command::idle(n);

    let clamp = cmd_clamp(&a, &ctl);
    let quit = Arc::new(AtomicBool::new(false));
    quit_on_signal(quit.clone());
    let mut gear = [[1.0; 3]; 4];
    if let Ok(s) = cfg.hardware.serial() {
        for (g, name) in gear.iter_mut().zip(["FL", "FR", "RL", "RR"]) {
            for b in s.legs.bus.iter().filter(|b| b.leg == name) {
                for (g, m) in g.iter_mut().zip(&b.motors) {
                    *g = m.gear_ratio_or(s.legs.gear_ratio);
                }
            }
        }
    }
    let tele = crate::telemetry::Telemetry::start(a.telemetry.as_deref(), gear, a.low_voltage);
    tele.phase("wait");
    let mut plant = Relaxing { plant: crate::telemetry::Telling { plant, tele }, quit: quit.clone() };
    let mut op = (pad.is_some() || sbus.is_some())
        .then(|| Operator::start(pad, sbus, quit.clone(), clamp.clone()));
    if let Some(o) = op.as_mut() {
        let seen = |link| {
            plant.tele.drive(crate::telemetry::Drive { link, ..Default::default() });
            plant.tell();
        };
        if !o.wait_stand(seen) {
            eprintln!("policy: 励磁せずに終了しました\r");
            return Ok(());
        }
    }

    // CH5 を待つ間にモータ電源だけが入れ直されると、原点が無効のまま立ってしまう。
    if a.require_prepared {
        let legs = &plant.hw().legs;
        legs.request_all(BusRequest::ReadPid).map_err(|e| e.to_string())?;
        std::thread::sleep(Duration::from_millis(300));
        let t0 = Instant::now();
        let read = || legs.buses().iter().flat_map(|b| b.pids()).collect::<Option<Vec<_>>>();
        while read().is_none() && t0.elapsed() < Duration::from_secs(3) {
            std::thread::sleep(Duration::from_millis(20));
        }
        match read() {
            None => return Err("モータのゲインを読めません（モータ電源と配線を確認）".into()),
            Some(p) if p.iter().any(crate::prepare::is_default_speed) => {
                return Err("モータ電源が入れ直されています。支度（prepare）からやり直します".into())
            }
            Some(_) => {}
        }
    }

    plant.arm()?;
    // 脱力のまま数周期回して 12 軸と IMU を読む。
    for _ in 0..5 {
        plant.exchange(&cmd, &mut obs)?;
        std::thread::sleep(Duration::from_secs_f64(CONTROL_DT));
    }
    if obs.any_unread() {
        plant.disarm()?;
        return Err("まだ読めていない軸があります（配線・電源を確認）".into());
    }
    let (inp0, tilt0) = obs_input(&obs)?;
    if tilt0 > STAND_TILT_RAD {
        plant.disarm()?;
        return Err(format!("胴体が {:.0}° 傾いているので立ちません — 機体を水平に伏せてください", tilt0.to_degrees()));
    }
    let volts = crate::soft_stop::supply_voltage(&obs);
    eprintln!("policy: 電源 {}\r", volts.map_or("— V（読めません）".into(), |v| format!("{v:.1} V")));
    if let Some(lim) = a.low_voltage {
        let need = lim + crate::soft_stop::STAND_MARGIN_V;
        if volts.is_none_or(|v| v < need) {
            plant.disarm()?;
            return Err(format!("電源電圧が {need:.1} V に足りないか読めないので立ちません。充電してください"));
        }
    }
    let start_isaac = inp0.joint_q_isaac;
    let default_isaac = ctl.default_pose_isaac();

    let loop_start = Instant::now();
    let mut tick: u64 = 0;
    let sleep_until_next = |tick: &mut u64| {
        *tick += 1;
        let next = loop_start + Duration::from_secs_f64(CONTROL_DT * *tick as f64);
        if let Some(d) = next.checked_duration_since(Instant::now()) {
            std::thread::sleep(d);
        }
    };

    // キーはランプの前から受ける（動き出しの途中でも止められるように）。
    let cmd_shared = Arc::new(Mutex::new(clamp(a.cmd0)));
    let kb = if op.is_some() {
        None
    } else if a.keyboard {
        Some(spawn_keyboard(cmd_shared.clone(), quit.clone(), clamp.clone())?)
    } else {
        eprintln!(
            "policy: キーボード無効。vx={:.2} vy={:.2} wz={:.2} を保持",
            a.cmd0[0], a.cmd0[1], a.cmd0[2]
        );
        None
    };

    // ── A: 実測姿勢 → 立位へランプ ──
    eprintln!("policy: 股を寄せてから立ちます（{} s、q / Ctrl-C でその場から沈めて脱力）\r", crate::soft_stop::STAND_SECS);
    plant.tele.phase("stand");
    let ramp_n = (crate::soft_stop::STAND_SECS / CONTROL_DT) as u64;
    // ランプ中も CH5 の脱力と終了操作を見る。
    let mut relax = false;
    let stop = |op: &mut Option<Operator>, relax: &mut bool| {
        *relax = *relax || op.as_mut().is_some_and(|o| o.poll() == Action::Relax);
        *relax || quit.load(Ordering::Relaxed)
    };
    for i in 0..=ramp_n {
        if stop(&mut op, &mut relax) {
            break;
        }
        let q = crate::soft_stop::stand_target(&start_isaac, &default_isaac, i as f64 * CONTROL_DT);
        write_leg_targets(&mut cmd, &q, 0.0, 0.0, max_speed);
        plant.exchange(&cmd, &mut obs)?;
        sleep_until_next(&mut tick);
    }
    for _ in 0..(0.5 / CONTROL_DT) as u64 {
        if stop(&mut op, &mut relax) {
            break;
        }
        plant.exchange(&cmd, &mut obs)?;
        sleep_until_next(&mut tick);
    }

    // 立ち上がりの途中で止めたら、立位まで行かずにその場から沈めて脱力する。
    if relax || quit.load(Ordering::Relaxed) {
        plant.tele.phase("sink");
        eprintln!("\r\npolicy: 立ち上がりを中止しました。ブレーキで沈めてから脱力します\r");
        crate::soft_stop::brake(
            &mut plant.plant,
            &mut cmd,
            &mut obs,
            crate::soft_stop::BRAKE_SECS,
            &mut || sleep_until_next(&mut tick),
        );
        drop(plant);
        if let Some(h) = kb {
            let _ = h.join();
        }
        return Ok(());
    }

    // ── B: 方策ループ ──
    ctl.reset();
    let mut held = ctl.hold();
    let mut smooth = Smoother::new(a.smooth, default_isaac);
    let mut faults: u32 = 0;
    let mut status = Instant::now();
    let run_start = Instant::now();
    let mut abort: Option<String> = None;
    let mut rec = match a.record.as_deref() {
        Some(p) => Some(Recorder::open(p)?),
        None => None,
    };
    let mut servo = a.heading_hold.map(|(kp, ki)| {
        let mut sv = misa_policy_runner::heading::HeadingServo::new(kp, ki);
        if a.heading_hold_turn {
            sv.straight_wz = 10.0; // 実質「常に補正」
        }
        sv
    });
    if let Some(sv) = &servo {
        eprintln!("policy: 方位保持 ON（KP {} KI {}、補正 ±{} rad/s、{}、静止中は補正しない）\r",
            sv.kp, sv.ki, sv.clip, if a.heading_hold_turn { "旋回中も補正" } else { "直進のみ" });
    }
    eprintln!(
        "policy: {}\r",
        if a.hold { "--hold — 方策は走らせず立位を保持して観測だけ表示します" } else { "RUNNING" }
    );

    plant.tele.phase(if a.hold { "hold" } else { "run" });
    // 終了操作・時間切れ・過熱では、踏み替えの途中から下ろすとふらつく。速度 0 が SETTLE_TICKS 続いてから抜ける。
    let mut ending = false;
    let mut height = match (a.height_min, &mut ctl) {
        (Some(min), Controller::Nrl(c)) => {
            let (min, top) = (c.set_height_target(min)?, c.set_height_target(a.height.unwrap_or(f64::MAX))?);
            eprintln!("policy: 高さ — スティック中立以上 = {top:.3} m、いっぱい下 = {min:.3} m\r");
            Some(HeightStick { top, min: min.min(top), now: top })
        }
        _ => None,
    };
    let mut low_v = a.low_voltage.map(crate::soft_stop::LowVoltage::new);
    let mut still: u32 = 0;
    let mut yielder = a.yield_push.filter(|_| !a.hold).map(crate::yield_push::Yielder::new);
    let mut yield_h = (ctl.height(), ctl.tilt());
    if let Some(v) = a.yield_push {
        eprintln!("policy: 立っているときに押されたら {v:.2} m/s で逃げます\r");
    }
    let mut vy_now = 0.0;
    // 端末でなければ（サービスのログ）10 秒に 1 行にする。
    let (status_every, status_end) = if std::io::stderr().is_terminal() { (0.5, "   ") } else { (10.0, "\n") };
    while !relax {
        let timeout = a.duration.is_some_and(|d| run_start.elapsed().as_secs_f64() >= d);
        if !ending && (timeout || quit.load(Ordering::Relaxed)) {
            ending = true;
            eprintln!("\r\npolicy: 終了します。足踏みを止めてから下ろします\r");
        }
        if ending && (a.hold || still >= SETTLE_TICKS) {
            break;
        }
        plant.exchange(&cmd, &mut obs)?;
        if let Some((name, t)) = crate::soft_stop::overheated(&obs).filter(|_| !ending) {
            eprintln!("\r\npolicy: {name} が {t:.0} ℃ です。伏せまで下ろして終了します（冷めるまで待ってください）\r");
            ending = true;
        }
        let volts = crate::soft_stop::supply_voltage(&obs);
        if low_v.as_mut().is_some_and(|w| w.step(volts)) && !ending {
            eprintln!("\r\npolicy: 電源電圧が {:.1} V です。伏せまで下ろして終了します（充電してください）\r", volts.unwrap_or(f64::NAN));
            ending = true;
        }
        let cmd_user = match op.as_mut().map(Operator::poll) {
            Some(Action::Relax) => {
                relax = true;
                break;
            }
            Some(Action::Drive(c)) => c,
            None => *cmd_shared.lock().unwrap(),
        };
        // リンクが切れたら今の高さのまま。終わるときは元の高さへ戻す。
        let stick = if ending { Some(0.0) } else { op.as_ref().and_then(Operator::height) };
        if let (Some(hs), Some(x), Controller::Nrl(c)) = (height.as_mut(), stick, &mut ctl) {
            c.set_height_target(hs.step(x, CONTROL_DT))?;
        }
        if ending {
            ctl.steer_tilt(Some([0.0; 2]), Some(0.0));
        } else {
            ctl.steer_tilt(op.as_ref().and_then(Operator::tilt), a.tilt_max);
        }
        let mut cmd_user = if ending { [0.0; 3] } else { cmd_user };
        if let Some(rate) = a.vy_rate {
            vy_now = slew(vy_now, cmd_user[1], rate, CONTROL_DT);
            cmd_user[1] = vy_now;
        }
        still = if cmd_user == [0.0; 3] { still.saturating_add(1) } else { 0 };
        if modes.wants_stop() {
            cmd_user = [0.0; 3];
        }
        let mut cmd_now = match servo.as_mut() {
            Some(sv) => sv.apply(obs.imu.map(|i| i.rpy_rad[2]).unwrap_or(0.0), cmd_user, CONTROL_DT),
            None => cmd_user,
        };
        if let (Some(y), Ok((inp, _))) = (yielder.as_mut(), obs_input(&obs)) {
            if let Some(c) = yield_cmd(y, &mut ctl, &inp, ending || cmd_user != [0.0; 3] || modes.model_based(), &mut yield_h) {
                cmd_now = c;
                still = 0;
            }
        }
        let (source, link) = op.as_ref().map_or(("", None), Operator::source);
        plant.tele.drive(crate::telemetry::Drive { cmd: cmd_now, height: ctl.height(), source, link });
        let mut invalid = obs.any_unread();
        for i in 0..12 {
            if let Some(st) = obs.get(AxisId::new(i as u16)) {
                invalid |= !st.health.valid;
            }
        }
        match obs_input(&obs) {
            Ok((inp, tilt)) => {
                if tilt > TILT_ABORT_RAD {
                    abort = Some(format!("傾き {:.0}° — 脱力して中断しました", tilt.to_degrees()));
                    break;
                }
                if invalid {
                    faults += 1;
                } else if !a.hold {
                    let req = if ending { crate::modes::Request { walker: modes.walking(), ..Default::default() } } else { op.as_ref().map_or(Default::default(), Operator::request) };
                    if let Some(q) = modes.step(&mut ctl, &mut smooth, &inp, &obs, crate::modes::Step { req, cmd: cmd_now, tilt, dt: CONTROL_DT }) {
                        (held, faults, still) = (q, 0, 0);
                    } else {
                      match ctl.tick(&inp, cmd_now) {
                        Ok(q) => {
                            held = smooth.step(q);
                            faults = 0;
                        }
                        Err(e) => {
                            faults += 1;
                            eprintln!("policy: 推論失敗（保持）: {e}\r");
                            held = smooth.step(ctl.hold());
                        }
                      }
                    }
                }
                if let Some(r) = rec.as_mut() {
                    let rpy = obs.imu.map(|i| i.rpy_rad).unwrap_or([0.0; 3]);
                    let q_des = if a.hold { default_isaac } else { held };
                    r.row(run_start.elapsed().as_secs_f64(), cmd_now, &q_des, &inp, rpy, &obs, ctl.height(), ctl.tilt(), modes.code());
                }
            }
            Err(e) => {
                faults += 1;
                eprintln!("policy: 観測異常（保持）: {e}\r");
            }
        }
        if faults >= MAX_CONSECUTIVE_FAULTS {
            abort = Some("観測異常・推論失敗が連続したため中断しました".into());
            break;
        }
        let target = if a.hold { default_isaac } else { held };
        write_leg_targets(&mut cmd, &target, 0.0, 0.0, max_speed);
        sleep_until_next(&mut tick);

        if status.elapsed().as_secs_f64() > status_every {
            let imu = obs.imu.unwrap_or_default();
            eprint!(
                "\rpolicy: t={:6.1}s cmd=({:+.2},{:+.2},{:+.2}) {}rpy=({:+.2},{:+.2}) gyro_z={:+.2} {}{status_end}",
                ctl.gait_time_s(),
                cmd_now[0],
                cmd_now[1],
                cmd_now[2],
                ctl.status() + &op.as_ref().map_or(String::new(), Operator::status),
                imu.rpy_rad[0],
                imu.rpy_rad[1],
                imu.gyro_rad_s[2],
                plant.status_line()
            );
            let _ = std::io::stderr().flush();
            status = Instant::now();
        }
    }
    quit.store(true, Ordering::Relaxed);
    if let Some(r) = rec.take() {
        let n = r.finish();
        eprintln!("\r\npolicy: --record {} 行を書きました\r", n);
    }

    // ── C: 終了。中断と CH5 はブレーキで沈めてから、通常終了は立位 → 伏せと下ろしてから脱力 ──
    let mut wait = || sleep_until_next(&mut tick);
    plant.tele.drive(Default::default());
    if abort.is_some() || relax {
        plant.tele.phase("sink");
        if relax {
            eprintln!("\r\npolicy: 脱力の操作（CH5 かパッド）です。ブレーキで沈めてから脱力します\r");
        }
        crate::soft_stop::brake(&mut plant.plant, &mut cmd, &mut obs, crate::soft_stop::BRAKE_SECS, &mut wait);
        plant.disarm()?;
        if let Some(h) = kb {
            let _ = h.join();
        }
        return abort.map_or(Ok(()), Err);
    }
    let prone = crate::soft_stop::prone_pose(&cfg);
    eprintln!(
        "\r\npolicy: 立位へ戻し、{}から脱力します\r",
        if prone.is_some() { "伏せまで下ろして" } else { "ブレーキで沈めて" }
    );
    plant.tele.phase("lower");
    let (inp_end, _) = obs_input(&obs)?;
    let from = inp_end.joint_q_isaac;
    let down_n = (1.0 / CONTROL_DT) as u64;
    // 下ろす途中で CH5 が脱力になったら、下ろすのをやめてその場からブレーキで沈める。
    let mut relax = false;
    let mut cancel = || {
        relax = relax || op.as_mut().is_some_and(|o| o.poll() == Action::Relax);
        relax
    };
    for i in 0..=down_n {
        if cancel() {
            break;
        }
        let p = i as f64 / down_n as f64;
        let q: [f64; 12] = core::array::from_fn(|j| (1.0 - p) * from[j] + p * default_isaac[j]);
        write_leg_targets(&mut cmd, &q, 0.0, 0.0, max_speed);
        plant.exchange(&cmd, &mut obs)?;
        wait();
    }
    let mut lowered = false;
    if let Some(prone) = prone {
        let gains = (0.0, 0.0, max_speed);
        lowered = crate::soft_stop::lower(&mut plant.plant, &mut cmd, &mut obs, &prone, gains, &mut cancel, &mut wait)?;
    }
    let secs = if lowered { crate::soft_stop::SETTLE_SECS } else { crate::soft_stop::BRAKE_SECS };
    crate::soft_stop::brake(&mut plant.plant, &mut cmd, &mut obs, secs, &mut wait);
    plant.disarm()?;
    if let Some(h) = kb {
        let _ = h.join();
    }
    Ok(())
}

#[cfg(test)]
mod relax_tests {
    use super::*;
    use misa_runner::misa_core::{AxisTable, PlantCaps};
    use std::sync::mpsc::{channel, Sender};

    /// 実機のバスと同じく、要求は別スレッドが処理し、drop で先に停止フラグが立つ。
    struct SlowBus {
        tx: Sender<()>,
        stop: Arc<AtomicBool>,
        th: Option<std::thread::JoinHandle<()>>,
    }

    impl SlowBus {
        fn new(off: Arc<AtomicBool>) -> Self {
            let (tx, rx) = channel();
            let stop = Arc::new(AtomicBool::new(false));
            let s = stop.clone();
            let th = std::thread::spawn(move || {
                while !s.load(Ordering::Relaxed) {
                    std::thread::sleep(Duration::from_millis(20));
                    if !s.load(Ordering::Relaxed) && rx.try_recv().is_ok() {
                        off.store(true, Ordering::Relaxed);
                    }
                }
            });
            Self { tx, stop, th: Some(th) }
        }
    }

    impl Drop for SlowBus {
        fn drop(&mut self) {
            self.stop.store(true, Ordering::Relaxed);
            let _ = self.th.take().unwrap().join();
        }
    }

    impl Plant for SlowBus {
        fn axes(&self) -> &AxisTable {
            unimplemented!()
        }
        fn capabilities(&self) -> &PlantCaps {
            unimplemented!()
        }
        fn arm(&mut self) -> Result<(), String> {
            Ok(())
        }
        fn disarm(&mut self) -> Result<(), String> {
            self.tx.send(()).map_err(|e| e.to_string())
        }
        fn exchange(&mut self, _: &Command, _: &mut Observation) -> Result<(), String> {
            Ok(())
        }
    }

    #[test]
    fn height_stick_lowers_slowly_and_never_rises_above_top() {
        let mut h = HeightStick { top: 0.245, min: 0.16, now: 0.245 };
        assert_eq!(h.step(0.0, CONTROL_DT), 0.245);
        assert_eq!(h.step(1.0, CONTROL_DT), 0.245, "中立より上でも高くならない");
        assert!((h.step(-1.0, CONTROL_DT) - 0.243).abs() < 1e-12, "0.1 m/s を超えて動かない");
        for _ in 0..100 {
            h.step(-1.0, CONTROL_DT);
        }
        assert!((h.now - 0.16).abs() < 1e-12);
        for _ in 0..100 {
            h.step(-0.5, CONTROL_DT);
        }
        assert!((h.now - 0.2025).abs() < 1e-12);
    }

    #[test]
    fn disarm_reaches_the_bus_on_every_exit() {
        // 直す前の経路: 送ってすぐ畳むと届かない。
        let off = Arc::new(AtomicBool::new(false));
        let mut bare = SlowBus::new(off.clone());
        bare.disarm().unwrap();
        drop(bare);
        assert!(!off.load(Ordering::Relaxed), "模型が不具合を再現していない");

        let guard = |off: &Arc<AtomicBool>| Relaxing {
            plant: SlowBus::new(off.clone()),
            quit: Arc::new(AtomicBool::new(false)),
        };
        // 通常の復帰
        let off = Arc::new(AtomicBool::new(false));
        drop(guard(&off));
        assert!(off.load(Ordering::Relaxed));
        // `?` での早期復帰
        let off = Arc::new(AtomicBool::new(false));
        let r = (|| -> Result<(), String> {
            let _p = guard(&off);
            Err::<(), _>("途中のエラー".to_string())?;
            Ok(())
        })();
        assert!(r.is_err() && off.load(Ordering::Relaxed));
        // panic（端末が切れたときの eprintln! など）
        let off = Arc::new(AtomicBool::new(false));
        let g = guard(&off);
        let r = std::thread::spawn(move || {
            let _p = g;
            panic!("テスト用");
        })
        .join();
        assert!(r.is_err() && off.load(Ordering::Relaxed));
    }

    #[test]
    fn signal_becomes_quit() {
        let quit = Arc::new(AtomicBool::new(false));
        quit_on_signal(quit.clone());
        unsafe { libc::raise(libc::SIGHUP) };
        std::thread::sleep(Duration::from_millis(200));
        assert!(quit.load(Ordering::Relaxed));
    }
}

#[cfg(test)]
mod smooth_tests {
    #[test]
    fn sideways_command_ramps_to_exact_zero_and_through_a_reversal() {
        let (mut v, mut n) = (0.15, 0);
        while v != 0.0 {
            let next = super::slew(v, 0.0, 0.3, 0.02);
            assert!((next - v).abs() <= 0.006 + 1e-12);
            v = next;
            n += 1;
            assert!(n <= 26, "0.15 m/s から約 0.5 s で止まる");
        }
        assert!(n >= 25);
        for _ in 0..51 {
            v = super::slew(v, -0.15, 0.3, 0.02);
        }
        assert_eq!(v, -0.15);
    }

    use super::Smoother;

    #[test]
    fn smoother_passes_through_and_settles() {
        let mut s = Smoother::new(1.0, [0.0; 12]);
        assert_eq!(s.step([0.3; 12]), [0.3; 12]);
        let mut s = Smoother::new(0.5, [0.0; 12]);
        assert_eq!(s.step([1.0; 12]), [0.5; 12]);
        // 1 tick ごとに ±1 と振れる入力は a/(2−a) = 1/3 に縮む
        let mut y = 0.0;
        for k in 0..60 {
            y = s.step([if k % 2 == 0 { 1.0 } else { -1.0 }; 12])[0];
        }
        assert!((y.abs() - 1.0 / 3.0).abs() < 1e-6);
        for _ in 0..60 {
            s.step([1.0; 12]);
        }
        assert!((s.step([1.0; 12])[0] - 1.0).abs() < 1e-9);
    }
}

#[cfg(test)]
mod key_tests {
    use super::normalize_key;
    use crossterm::event::KeyCode;

    #[test]
    fn upper_and_full_width_keys_are_accepted() {
        for c in ['w', 'W', '\u{ff57}', '\u{ff37}'] {
            assert_eq!(normalize_key(KeyCode::Char(c)), KeyCode::Char('w'));
        }
        assert_eq!(normalize_key(KeyCode::Char('\u{ff51}')), KeyCode::Char('q'));
        assert_eq!(normalize_key(KeyCode::Char('\u{3000}')), KeyCode::Char(' '));
        assert_eq!(normalize_key(KeyCode::Up), KeyCode::Up);
    }
}
