//! `--contract nrl` — namiashi_rl（Isaac Lab、~/work/dp/namiashi_rl）の方策を回す。
//!
//! v12〜v24（misa-policy-runner `namiashi`、参照歩容 + 残差、47 入力）とは別の契約。
//! 学習側の `tools/export_deploy.py` が ONNX の隣に書く `MODEL.nrl.json` を読み、
//! 観測をその通りに組み立てる（ONNX の入力数とも照合する）。
//!
//! - 1 フレーム 45 値: 指令 3（ランプ後）/ ジャイロ 3（胴体系）/ 重力方向 3 /
//!   関節角 − 既定 12 / 関節速度 12 / 前回の生の行動 12。関節は**方策の並び**
//!   （脚 FL, FR, RL, RR ごとに calf, hip, thigh）。
//! - 高さ指令つき（T26〜、`height_cmd` があるとき）は 1 フレーム 46 値で、指令 3 の直後に胴体の高さの指令 h [m]
//!   （足先からの高さ）。h は開始時 `stand`、毎 tick 目標（`range` にクランプ、既定 `stand`）へ `ramp_m_per_s`·dt
//!   ずつ近づく（namiashi_rl の BaseHeightCommand・ゲームの scripts/nrl_policy.gd と同じ）。
//! - 履歴 `n_hist` フレーム（古い順）。最初の tick は全部の枠を最初のフレームで埋める。
//! - 歩容のリズム信号（`clock` があるとき、T11〜）: 位相 φ は開始時 0。2 tick 目からは
//!   ランプ後の指令の速さ s = |v_xy| + yaw_to_speed·|wz| が min_speed を超えるときだけ
//!   φ += f·dt（f は学習と同じ式）。観測の最後に (sin 2πφ, cos 2πφ)。
//! - 行動 12: q_des = 既定 + action_scale · a（位置目標だけ。内蔵位置ループが学習の
//!   Kp 25 / Kd 0.5 の実体）。
//! - 指令は学習と同じ加速度（既定 0.5 m/s²・0.5 m/s²・0.7 rad/s²）でランプする。
//!
//! 入出力の関節は、ホスト側（policy.rs）に合わせて **Isaac 型順**（hip×4, thigh×4, calf×4）。

use serde::Deserialize;
use tract_onnx::prelude::*;

use misa_policy_runner::namiashi::NamiashiObsInput;

pub(crate) const FRAME: usize = 45;
/// 高さ指令つきの 1 フレーム（指令 3 の直後に h）。
pub(crate) const FRAME_H: usize = FRAME + 1;
pub(crate) const N_ACT: usize = 12;

#[derive(Clone, Debug, Deserialize)]
pub(crate) struct ClockCfg {
    pub f_low: f64,
    pub f_min: f64,
    pub s_mid: f64,
    pub stride_max: f64,
    pub yaw_to_speed: f64,
    pub min_speed: f64,
}

impl ClockCfg {
    /// (歩調 f [Hz], 指令の速さ s)。
    pub(crate) fn freq(&self, cmd: [f64; 3]) -> (f64, f64) {
        let s = cmd[0].hypot(cmd[1]) + self.yaw_to_speed * cmd[2].abs();
        let f = (self.f_low - (self.f_low - self.f_min) * s / self.s_mid)
            .max(self.f_min)
            .max(s / self.stride_max);
        (f, s)
    }
}

#[derive(Clone, Debug, Deserialize)]
pub(crate) struct CmdRange {
    pub vx: [f64; 2],
    pub vy: [f64; 2],
    pub wz: [f64; 2],
}

/// 胴体の高さの指令（T26〜）。h は足先からの胴体の高さ [m]。
#[derive(Clone, Debug, Deserialize)]
pub(crate) struct HeightCfg {
    pub range: [f64; 2],
    pub stand: f64,
    pub ramp_m_per_s: f64,
}

/// `MODEL.nrl.json`（namiashi_rl `tools/export_deploy.py`）。
#[derive(Clone, Debug, Deserialize)]
pub(crate) struct NrlContract {
    pub contract: String,
    pub run: String,
    pub n_in: usize,
    pub frame: usize,
    pub n_hist: usize,
    pub clock: Option<ClockCfg>,
    pub joint_order: Vec<String>,
    /// 方策の並びの添字 i → Isaac 型順の添字。
    pub policy_to_isaac: Vec<usize>,
    /// 既定姿勢（方策の並び）。
    pub default_q: Vec<f64>,
    pub action_scale: f64,
    pub dt: f64,
    pub cmd_range: CmdRange,
    pub cmd_ramp: [f64; 3],
    #[serde(default)]
    pub frame_layout: Vec<String>,
    #[serde(default)]
    pub height_cmd: Option<HeightCfg>,
}

impl NrlContract {
    pub(crate) fn load(path: &str) -> Result<Self, String> {
        let s = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
        let c: Self = serde_json::from_str(&s).map_err(|e| format!("{path}: {e}"))?;
        c.validate()?;
        Ok(c)
    }

    fn validate(&self) -> Result<(), String> {
        if self.contract != "namiashi_rl" {
            return Err(format!("契約が namiashi_rl ではありません（{:?}）", self.contract));
        }
        match &self.height_cmd {
            None if self.frame != FRAME => {
                return Err(format!("1 フレームは {FRAME} 値のはず（{}、高さ指令なし）", self.frame));
            }
            Some(h) => {
                if self.frame != FRAME_H {
                    return Err(format!("高さ指令つきの 1 フレームは {FRAME_H} 値のはず（{}）", self.frame));
                }
                if !self.frame_layout.is_empty() && self.frame_layout.get(1).map(String::as_str) != Some("h(1)") {
                    return Err(format!("高さの指令は指令 3 の直後のはず（frame_layout {:?}）", self.frame_layout));
                }
                if !(h.range[0] > 0.0 && h.range[0] < h.range[1] && h.range[0] <= h.stand && h.stand <= h.range[1])
                    || !(h.ramp_m_per_s > 0.0)
                {
                    return Err(format!("height_cmd がおかしい: {h:?}"));
                }
            }
            None => {}
        }
        let want = self.frame * self.n_hist + if self.clock.is_some() { 2 } else { 0 };
        if want != self.n_in {
            return Err(format!("入力数が合いません: {} × {} + 信号 = {want} ≠ {}", self.frame, self.n_hist, self.n_in));
        }
        if self.policy_to_isaac.len() != N_ACT || self.default_q.len() != N_ACT || self.joint_order.len() != N_ACT {
            return Err("関節は 12 のはず".into());
        }
        let mut seen = [false; N_ACT];
        for &k in &self.policy_to_isaac {
            if k >= N_ACT || seen[k] {
                return Err(format!("policy_to_isaac が並べ替えになっていません: {:?}", self.policy_to_isaac));
            }
            seen[k] = true;
        }
        if (self.dt - 0.02).abs() > 1e-9 {
            return Err(format!("制御周期は 0.02 s のはず（{}）", self.dt));
        }
        Ok(())
    }

    /// `foo.onnx` → `foo.nrl.json`。
    pub(crate) fn sidecar_of(model: &str) -> String {
        match model.strip_suffix(".onnx") {
            Some(stem) => format!("{stem}.nrl.json"),
            None => format!("{model}.nrl.json"),
        }
    }

    /// 既定姿勢（Isaac 型順）。
    pub(crate) fn default_isaac(&self) -> [f64; 12] {
        let mut q = [0.0; 12];
        for (i, &k) in self.policy_to_isaac.iter().enumerate() {
            q[k] = self.default_q[i];
        }
        q
    }

    pub(crate) fn has_height(&self) -> bool {
        self.height_cmd.is_some()
    }

    /// 学習の指令範囲にクランプ。
    pub(crate) fn clamp_cmd(&self, c: [f64; 3]) -> [f64; 3] {
        let r = &self.cmd_range;
        [c[0].clamp(r.vx[0], r.vx[1]), c[1].clamp(r.vy[0], r.vy[1]), c[2].clamp(r.wz[0], r.wz[1])]
    }
}

type Plan = SimplePlan<TypedFact, Box<dyn TypedOp>, Graph<TypedFact, Box<dyn TypedOp>>>;

/// 入力 `obs[n_in]`（1 次元）→ 出力 `actions[12]` の ONNX。
pub(crate) struct NrlPolicy {
    plan: Plan,
    n_in: usize,
}

impl NrlPolicy {
    pub(crate) fn load(path: &str, n_in: usize) -> Result<Self, String> {
        let plan = tract_onnx::onnx()
            .model_for_path(path)
            .map_err(|e| format!("load onnx {path}: {e}"))?
            .with_input_fact(0, f32::fact([n_in]).into())
            .map_err(|e| format!("入力の形（{n_in} 入力の方策か？）: {e}"))?
            .into_optimized()
            .map_err(|e| format!("optimize: {e}"))?
            .into_runnable()
            .map_err(|e| format!("runnable: {e}"))?;
        Ok(Self { plan, n_in })
    }

    pub(crate) fn infer(&self, obs: &[f32]) -> Result<[f64; N_ACT], String> {
        if obs.len() != self.n_in {
            return Err(format!("obs length {} != {}", obs.len(), self.n_in));
        }
        let input: Tensor = tract_ndarray::Array1::<f32>::from_vec(obs.to_vec()).into();
        let out = self.plan.run(tvec!(input.into())).map_err(|e| format!("inference: {e}"))?;
        let view = out[0].to_array_view::<f32>().map_err(|e| format!("output view: {e}"))?;
        if view.len() != N_ACT {
            return Err(format!("expected {N_ACT} outputs, got {}", view.len()));
        }
        let mut a = [0.0f64; N_ACT];
        for (i, v) in view.iter().enumerate() {
            if !v.is_finite() {
                return Err(format!("non-finite action[{i}]"));
            }
            a[i] = *v as f64;
        }
        Ok(a)
    }
}

/// `--lean`: 高さの指令がこれ以上なら前かがみなし、[`LEAN_FULL_H`] 以下で全部 [m]。間は直線。
const LEAN_NONE_H: f64 = 0.20;
const LEAN_FULL_H: f64 = 0.16;
/// 前かがみの角度が変わる速さ [rad/s]。
const LEAN_RATE: f64 = 10.0_f64.to_radians();
/// `--lean` の上限 [°]。高さ 0.12 m で前の膝の目標が −2.6 rad になり、可動域（−2.705）に近い。
pub(crate) const LEAN_MAX_DEG: f64 = 10.0;
/// 胴体の傾きの指令の上限 [rad]。前（ピッチ正）だけ小さい: 標準の高さで 15° かがむと後ろ足が届かず、sim で押すと倒れた。
pub(crate) const TILT_MAX_DEG: f64 = 15.0;
const PITCH_FWD_MAX: f64 = 10.0_f64.to_radians();
/// 傾きの指令が変わる速さ [rad/s]。
const TILT_RATE: f64 = 20.0_f64.to_radians();

/// 傾き（ロール、ピッチ）の胴体で測ったベクトルを、水平な胴体で測った値に直す。
fn to_level([r, p]: [f64; 2], v: [f64; 3]) -> [f64; 3] {
    let ((sr, cr), (sp, cp)) = (r.sin_cos(), p.sin_cos());
    let (y, z) = (cr * v[1] - sr * v[2], sr * v[1] + cr * v[2]);
    [cp * v[0] + sp * z, y, cp * z - sp * v[0]]
}

/// [`to_level`] の逆。
pub(crate) fn to_tilted([r, p]: [f64; 2], v: [f64; 3]) -> [f64; 3] {
    let ((sr, cr), (sp, cp)) = (r.sin_cos(), p.sin_cos());
    let (x, z) = (cp * v[0] - sp * v[2], sp * v[0] + cp * v[2]);
    [x, cr * v[1] + sr * z, cr * z - sr * v[1]]
}

/// 足先を床の同じ場所に置いたまま胴体を `tilt`（ロール、ピッチ）だけ傾けるときの、関節角のずれ（Isaac 型順）。
/// `q0` は標準の立ち方、`drop` はそこから下げた高さ [m]。
fn tilt_offset(q0: &[f64; 12], drop: f64, tilt: [f64; 2]) -> [f64; 12] {
    let mut dq = [0.0; 12];
    for leg in 0..4 {
        let mut p = crate::yield_push::foot(q0, leg);
        p[2] += drop;
        let (a, b) = (crate::yield_push::leg_ik(p, leg), crate::yield_push::leg_ik(to_tilted(tilt, p), leg));
        for j in 0..3 {
            dq[4 * j + leg] = b[j] - a[j];
        }
    }
    dq
}

/// 左右の鏡像（namiashi_rl の symmetry.py と同じ規則）。Isaac 型順は股 4・腿 4・膝 4、それぞれ FL FR RL RR。
fn mirror_joints(q: &[f64; 12]) -> [f64; 12] {
    std::array::from_fn(|i| if i < 4 { -q[i ^ 1] } else { q[i ^ 1] })
}

/// 観測の組み立て + 推論 + デコード。50 Hz で [`Self::tick`] を呼ぶ。
pub(crate) struct NrlController {
    pub(crate) c: NrlContract,
    policy: NrlPolicy,
    /// ランプ後の指令（観測とリズム信号が使う）。
    cmd: [f64; 3],
    phi: f64,
    /// ランプ後の高さの指令と、その目標（高さ指令つきのときだけ使う）。
    h: f64,
    h_target: f64,
    hist: Vec<Vec<f32>>,
    last_action: [f64; N_ACT],
    held: [f64; 12],
    t: f64,
    /// 方策を左右入れ替えて回す（癖が方策のものか機体のものかを切り分ける試験用）。
    pub(crate) mirror: bool,
    /// 前後・横の指令の変化の速さを、学習の値より上げる [m/s²]（`--yield-push` で逃げるときだけ）。
    pub(crate) lin_ramp: Option<f64>,
    /// しゃがんだときの前かがみ [rad]（`--lean`）と、その今の値。
    pub(crate) lean_max: f64,
    lean: f64,
    /// 胴体の傾き（ロール、ピッチ）[rad] の目標と、その今の値。
    tilt_target: [f64; 2],
    tilt: [f64; 2],
}

impl NrlController {
    pub(crate) fn load(model: &str) -> Result<Self, String> {
        let side = NrlContract::sidecar_of(model);
        let c = NrlContract::load(&side)?;
        let policy = NrlPolicy::load(model, c.n_in)?;
        let held = c.default_isaac();
        let h = c.height_cmd.as_ref().map_or(0.0, |h| h.stand);
        Ok(Self { c, policy, cmd: [0.0; 3], phi: 0.0, h, h_target: h, hist: Vec::new(), last_action: [0.0; N_ACT], held, t: 0.0, mirror: false, lin_ramp: None, lean_max: 0.0, lean: 0.0, tilt_target: [0.0; 2], tilt: [0.0; 2] })
    }

    /// 高さの指令の目標 [m]（学習の範囲にクランプ）。高さ指令なしの方策では Err。
    pub(crate) fn set_height_target(&mut self, h: f64) -> Result<f64, String> {
        let hc = self.c.height_cmd.as_ref().ok_or("この方策は高さの指令を取りません（観測 45 値のフレーム）")?;
        if !h.is_finite() {
            return Err(format!("高さの指令が数ではありません（{h}）"));
        }
        self.h_target = h.clamp(hc.range[0], hc.range[1]);
        Ok(self.h_target)
    }

    /// ランプ後の高さの指令（高さ指令なしなら None）。
    pub(crate) fn height(&self) -> Option<f64> {
        self.c.has_height().then_some(self.h)
    }

    pub(crate) fn default_pose_isaac(&self) -> [f64; 12] {
        self.c.default_isaac()
    }

    pub(crate) fn reset(&mut self) {
        self.cmd = [0.0; 3];
        self.phi = 0.0;
        if let Some(hc) = &self.c.height_cmd {
            self.h = hc.stand;
        }
        self.hist.clear();
        self.last_action = [0.0; N_ACT];
        self.held = self.c.default_isaac();
        self.lean = 0.0;
        self.tilt = [0.0; 2];
        self.t = 0.0;
    }

    /// 胴体の傾きの目標（ロール = 右が下がる向き、ピッチ = 前が下がる向き）[rad]。範囲にクランプする。
    pub(crate) fn set_tilt_target(&mut self, [r, p]: [f64; 2]) {
        let m = TILT_MAX_DEG.to_radians();
        let ok = |x: f64| if x.is_finite() { x } else { 0.0 };
        self.tilt_target = [ok(r).clamp(-m, m), ok(p).clamp(-m, PITCH_FWD_MAX)];
    }

    /// 今の胴体の傾きの指令（ロール、ピッチ）[rad]。`--lean` の分も入る。
    pub(crate) fn tilt(&self) -> [f64; 2] {
        [self.tilt[0], (self.tilt[1] + self.lean).min(PITCH_FWD_MAX)]
    }

    /// 今の前かがみ [rad]。
    #[cfg(test)]
    fn lean(&self) -> f64 {
        self.lean
    }

    pub(crate) fn hold(&self) -> [f64; 12] {
        self.held
    }

    pub(crate) fn gait_time_s(&self) -> f64 {
        self.t
    }

    pub(crate) fn phase(&self) -> f64 {
        self.phi
    }

    pub(crate) fn ramped_cmd(&self) -> [f64; 3] {
        if self.mirror { [self.cmd[0], -self.cmd[1], -self.cmd[2]] } else { self.cmd }
    }

    /// 1 tick。`cmd_target` は学習の範囲にクランプしてからランプする。返り値は q_des（Isaac 型順）。
    /// 胴体を傾けるとき（`lean_max`・傾きの目標）は、方策には水平に立っているように見せて、目標角のほうへ傾きの分を足す。
    /// 方策は傾けることを学習していない（前かがみを学習させても、指令の半分しか傾かなかった）。
    pub(crate) fn tick(&mut self, inp: &NamiashiObsInput, cmd_target: [f64; 3]) -> Result<[f64; 12], String> {
        for (t, g) in self.tilt.iter_mut().zip(self.tilt_target) {
            *t += (g - *t).clamp(-TILT_RATE * self.c.dt, TILT_RATE * self.c.dt);
        }
        if self.lean_max == 0.0 && self.tilt == [0.0; 2] {
            return self.tick_mirror(inp, cmd_target);
        }
        let want = self.lean_max * ((LEAN_NONE_H - self.h) / (LEAN_NONE_H - LEAN_FULL_H)).clamp(0.0, 1.0);
        let lim = LEAN_RATE * self.c.dt;
        self.lean += (want - self.lean).clamp(-lim, lim);
        let tilt = self.tilt();
        let drop = self.c.height_cmd.as_ref().map_or(0.0, |hc| hc.stand - self.h);
        let dq = tilt_offset(&self.c.default_isaac(), drop, tilt);
        let level = NamiashiObsInput {
            gyro_rad_s: to_level(tilt, inp.gyro_rad_s),
            gravity_b: to_level(tilt, inp.gravity_b),
            joint_q_isaac: std::array::from_fn(|i| inp.joint_q_isaac[i] - dq[i]),
            joint_dq_isaac: inp.joint_dq_isaac,
        };
        let q = self.tick_mirror(&level, cmd_target)?;
        self.held = std::array::from_fn(|i| q[i] + dq[i]);
        Ok(self.held)
    }

    /// `mirror` なら、鏡に映した世界で方策を回して、出てきた目標角を元へ戻す。
    fn tick_mirror(&mut self, inp: &NamiashiObsInput, cmd_target: [f64; 3]) -> Result<[f64; 12], String> {
        if !self.mirror {
            return self.tick_plain(inp, cmd_target);
        }
        let m = NamiashiObsInput {
            gyro_rad_s: [-inp.gyro_rad_s[0], inp.gyro_rad_s[1], -inp.gyro_rad_s[2]],
            gravity_b: [inp.gravity_b[0], -inp.gravity_b[1], inp.gravity_b[2]],
            joint_q_isaac: mirror_joints(&inp.joint_q_isaac),
            joint_dq_isaac: mirror_joints(&inp.joint_dq_isaac),
        };
        let q = mirror_joints(&self.tick_plain(&m, [cmd_target[0], -cmd_target[1], -cmd_target[2]])?);
        self.held = q;
        Ok(q)
    }

    fn tick_plain(&mut self, inp: &NamiashiObsInput, cmd_target: [f64; 3]) -> Result<[f64; 12], String> {
        let target = self.c.clamp_cmd(cmd_target);
        if let Some(hc) = &self.c.height_cmd {
            let lim = hc.ramp_m_per_s * self.c.dt;
            self.h += (self.h_target - self.h).clamp(-lim, lim);
        }
        for k in 0..3 {
            let ramp = self.lin_ramp.filter(|_| k < 2).unwrap_or(self.c.cmd_ramp[k]);
            let lim = ramp * self.c.dt;
            self.cmd[k] += (target[k] - self.cmd[k]).clamp(-lim, lim);
        }
        let first = self.push_frame(inp);
        let mut obs: Vec<f32> = Vec::with_capacity(self.c.n_in);
        for h in &self.hist {
            obs.extend_from_slice(h);
        }
        if let Some(clk) = &self.c.clock {
            let (fc, s) = clk.freq(self.cmd);
            if first {
                self.phi = 0.0;
            } else if s > clk.min_speed {
                self.phi = (self.phi + fc * self.c.dt).rem_euclid(1.0);
            }
            let ang = 2.0 * std::f64::consts::PI * self.phi;
            obs.push(ang.sin() as f32);
            obs.push(ang.cos() as f32);
        }
        let a = self.policy.infer(&obs)?;
        let mut q = [0.0f64; 12];
        for (i, &k) in self.c.policy_to_isaac.iter().enumerate() {
            q[k] = self.c.default_q[i] + self.c.action_scale * a[i];
        }
        self.last_action = a;
        self.held = q;
        self.t += self.c.dt;
        Ok(q)
    }

    /// 方策を回さずに、観測の履歴だけ進める。`q_des` は代わりに出している目標角（Isaac 型順）で、方策には自分の前回の動作に見せる。
    pub(crate) fn observe(&mut self, inp: &NamiashiObsInput, q_des: [f64; 12]) {
        self.push_frame(inp);
        for (i, &k) in self.c.policy_to_isaac.iter().enumerate() {
            self.last_action[i] = (q_des[k] - self.c.default_q[i]) / self.c.action_scale;
        }
        self.held = q_des;
        self.t += self.c.dt;
    }

    /// 指令 0・標準の高さ・傾きなしで落ち着いている。
    pub(crate) fn at_rest(&self) -> bool {
        self.cmd == [0.0; 3] && self.tilt() == [0.0; 2] && !self.mirror && self.c.height_cmd.as_ref().is_none_or(|h| (self.h - h.stand).abs() < 1e-3)
    }

    /// 動かしたまま切り替えられるか（観測と動作の並びが同じか）。
    pub(crate) fn compatible(&self, o: &Self) -> Result<(), String> {
        let (a, b) = (&self.c, &o.c);
        let same = (a.n_in, a.n_hist, a.frame, a.has_height()) == (b.n_in, b.n_hist, b.frame, b.has_height())
            && a.policy_to_isaac == b.policy_to_isaac
            && a.default_q == b.default_q
            && a.action_scale == b.action_scale;
        if same { Ok(()) } else { Err(format!("--also: {} は {} と観測か動作の形が違うので、切り替えられません", b.run, a.run)) }
    }

    /// `from` の続きから動かす（指令・高さ・傾き・位相・観測の履歴・前回の動作を引き継ぐ）。
    pub(crate) fn take_over(&mut self, from: &Self) {
        (self.cmd, self.phi, self.h, self.h_target) = (from.cmd, from.phi, from.h, from.h_target);
        (self.hist, self.last_action, self.held, self.t) = (from.hist.clone(), from.last_action, from.held, from.t);
        (self.mirror, self.lin_ramp, self.lean_max, self.lean) = (from.mirror, from.lin_ramp, from.lean_max, from.lean);
        (self.tilt_target, self.tilt) = (from.tilt_target, from.tilt);
    }

    /// 今の指令と観測で 1 フレーム作り、履歴に足す。最初のフレームなら true（履歴を全部それで埋める）。
    fn push_frame(&mut self, inp: &NamiashiObsInput) -> bool {
        let mut f = vec![0.0f32; self.c.frame];
        for k in 0..3 {
            f[k] = self.cmd[k] as f32;
        }
        // 高さ指令つきは指令の直後に h、残りは 1 つずれる
        let o = if self.c.has_height() {
            f[3] = self.h as f32;
            4
        } else {
            3
        };
        for k in 0..3 {
            f[o + k] = inp.gyro_rad_s[k] as f32;
            f[o + 3 + k] = inp.gravity_b[k] as f32;
        }
        for (i, &k) in self.c.policy_to_isaac.iter().enumerate() {
            f[o + 6 + i] = (inp.joint_q_isaac[k] - self.c.default_q[i]) as f32;
            f[o + 18 + i] = inp.joint_dq_isaac[k] as f32;
            f[o + 30 + i] = self.last_action[i] as f32;
        }
        let first = self.hist.is_empty();
        if first {
            self.hist = vec![f; self.c.n_hist];
        } else {
            self.hist.remove(0);
            self.hist.push(f);
        }
        first
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DIR: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/fixtures/nrl");

    #[derive(Deserialize)]
    struct Tick {
        cmd_target: [f64; 3],
        gyro: [f64; 3],
        gravity: [f64; 3],
        q_isaac: [f64; 12],
        dq_isaac: [f64; 12],
        q_des_isaac: [f64; 12],
        phi: Option<f64>,
        #[serde(default)]
        h_target: Option<f64>,
        #[serde(default)]
        h: Option<f64>,
    }

    #[derive(Deserialize)]
    struct Golden {
        ticks: Vec<Tick>,
    }

    /// namiashi_rl の MuJoCo sim2sim（Python + onnxruntime）で閉ループに回した T18 の 230 tick に、
    /// 同じ入力を入れて同じ q_des が出る（観測の並び・履歴・リズム信号・ランプ・デコードの一致）。
    #[test]
    fn matches_python_sim2sim_golden() {
        let model = format!("{DIR}/t18_model_1499.onnx");
        let mut ctl = NrlController::load(&model).expect("load");
        assert_eq!(ctl.c.n_in, 227);
        let g: Golden = serde_json::from_str(&std::fs::read_to_string(format!("{DIR}/t18_golden.json")).unwrap()).unwrap();
        assert!(g.ticks.len() > 200);
        let mut worst = 0.0f64;
        for (n, t) in g.ticks.iter().enumerate() {
            let inp = NamiashiObsInput { gyro_rad_s: t.gyro, gravity_b: t.gravity, joint_q_isaac: t.q_isaac, joint_dq_isaac: t.dq_isaac };
            let q = ctl.tick(&inp, t.cmd_target).unwrap();
            if let Some(p) = t.phi {
                let d = (ctl.phase() - p).abs();
                assert!(d.min(1.0 - d) < 1e-9, "tick {n}: phi {} vs {p}", ctl.phase());
            }
            for k in 0..12 {
                worst = worst.max((q[k] - t.q_des_isaac[k]).abs());
            }
        }
        // f32 の推論同士（tract と onnxruntime）の差だけが残る
        assert!(worst < 1e-4, "最大のずれ {worst:e} rad");
    }

    /// 高さ指令つき（T45、観測 232）: namiashi_rl の gamesim（観測はゲームの scripts/nrl_policy.gd と同じ）で
    /// 閉ループに回し、高さの目標を 0.245 → 0.15 → 0.20 → 0.245 m と変えた 241 tick（make_golden_h.py）と同じ
    /// q_des・位相・ランプ後の高さが出る。
    #[test]
    fn matches_python_golden_height() {
        let model = format!("{DIR}/t45_model_1499.onnx");
        let mut ctl = NrlController::load(&model).expect("load");
        assert_eq!(ctl.c.n_in, 232);
        assert_eq!(ctl.height(), Some(0.245));
        let g: Golden = serde_json::from_str(&std::fs::read_to_string(format!("{DIR}/t45_golden.json")).unwrap()).unwrap();
        assert!(g.ticks.len() > 200);
        let mut worst = 0.0f64;
        for (n, t) in g.ticks.iter().enumerate() {
            ctl.set_height_target(t.h_target.unwrap()).unwrap();
            let inp = NamiashiObsInput { gyro_rad_s: t.gyro, gravity_b: t.gravity, joint_q_isaac: t.q_isaac, joint_dq_isaac: t.dq_isaac };
            let q = ctl.tick(&inp, t.cmd_target).unwrap();
            let p = t.phi.unwrap();
            let d = (ctl.phase() - p).abs();
            assert!(d.min(1.0 - d) < 1e-9, "tick {n}: phi {} vs {p}", ctl.phase());
            assert!((ctl.height().unwrap() - t.h.unwrap()).abs() < 1e-9, "tick {n}: h {:?} vs {:?}", ctl.height(), t.h);
            for k in 0..12 {
                worst = worst.max((q[k] - t.q_des_isaac[k]).abs());
            }
        }
        assert!(worst < 1e-4, "最大のずれ {worst:e} rad");
    }

    /// 鏡に映した記録を `mirror` で回すと、鏡に映した q_des が出る（並び・符号の一致）。
    #[test]
    fn mirror_reproduces_the_mirrored_golden() {
        let mut ctl = NrlController::load(&format!("{DIR}/t45_model_1499.onnx")).expect("load");
        ctl.mirror = true;
        let g: Golden = serde_json::from_str(&std::fs::read_to_string(format!("{DIR}/t45_golden.json")).unwrap()).unwrap();
        for (n, t) in g.ticks.iter().enumerate() {
            ctl.set_height_target(t.h_target.unwrap()).unwrap();
            let inp = NamiashiObsInput {
                gyro_rad_s: [-t.gyro[0], t.gyro[1], -t.gyro[2]],
                gravity_b: [t.gravity[0], -t.gravity[1], t.gravity[2]],
                joint_q_isaac: mirror_joints(&t.q_isaac),
                joint_dq_isaac: mirror_joints(&t.dq_isaac),
            };
            let c = t.cmd_target;
            let q = ctl.tick(&inp, [c[0], -c[1], -c[2]]).unwrap();
            let want = mirror_joints(&t.q_des_isaac);
            for k in 0..12 {
                assert!((q[k] - want[k]).abs() < 1e-4, "tick {n} 関節 {k}: {} vs {}", q[k], want[k]);
            }
            assert_eq!(ctl.hold(), q);
        }
    }

    /// 前かがみの差を足すと、傾いた胴体でも 4 つの足先が同じ高さで、股の真下に残る。
    /// 傾けても足先は床の同じ場所に残り、IMU の値は方策には水平に見える。
    #[test]
    fn tilt_offset_keeps_the_feet_in_place() {
        let q0 = NrlController::load(&format!("{DIR}/t45_model_1499.onnx")).expect("load").default_pose_isaac();
        for drop in [0.0, 0.045, 0.085] {
            for deg in [[15.0, 0.0], [-15.0, 0.0], [0.0, 10.0], [0.0, -15.0], [10.0, -10.0]] {
                let tilt = deg.map(f64::to_radians);
                let level = tilt_offset(&q0, drop, [0.0; 2]);
                assert!(level.iter().all(|x| x.abs() < 1e-12), "{level:?}");
                let dq = tilt_offset(&q0, drop, tilt);
                for leg in 0..4 {
                    let mut want = crate::yield_push::foot(&q0, leg);
                    want[2] += drop;
                    let a = crate::yield_push::leg_ik(want, leg);
                    let q: [f64; 12] = std::array::from_fn(|i| if i % 4 == leg { a[i / 4] + dq[i] } else { 0.0 });
                    let got = to_level(tilt, crate::yield_push::foot(&q, leg));
                    for k in 0..3 {
                        assert!((got[k] - want[k]).abs() < 1e-9, "{deg:?}° 脚 {leg}: {got:?} vs {want:?}");
                    }
                }
                let g = to_level(tilt, to_tilted(tilt, [0.0, 0.0, -1.0]));
                assert!(g[0].abs() < 1e-12 && g[1].abs() < 1e-12 && (g[2] + 1.0).abs() < 1e-12, "{g:?}");
            }
        }
        // 向き: ロール正 = 右が下がる → 右の脚が縮む（膝が深い）、ピッチ正 = 前が下がる → 前の脚が縮む
        let r = tilt_offset(&q0, 0.0, [0.1, 0.0]);
        assert!(r[9] < -0.02 && r[8] > 0.02, "{r:?}");
        let p = tilt_offset(&q0, 0.0, [0.0, 0.1]);
        assert!(p[8] < -0.05 && p[10] > 0.05, "{p:?}");
    }

    /// 傾きの目標は範囲に収まり、決めた速さで動き、方策の出力はずらした分しか変わらない。
    #[test]
    fn tilt_ramps_and_only_shifts_the_targets() {
        let load = || NrlController::load(&format!("{DIR}/t45_model_1499.onnx")).expect("load");
        let (mut a, mut b) = (load(), load());
        let q0 = a.default_pose_isaac();
        a.set_tilt_target([-1.0, 1.0]);
        assert_eq!(a.tilt_target, [-15.0_f64.to_radians(), PITCH_FWD_MAX]);
        a.set_tilt_target([f64::NAN, -1.0]);
        assert_eq!(a.tilt_target, [0.0, -15.0_f64.to_radians()]);
        for goal in [[10.0, -12.0], [0.0, 0.0]] {
            let goal: [f64; 2] = goal.map(f64::to_radians);
            a.set_tilt_target(goal);
            for _ in 0..60 {
                let lim = TILT_RATE * a.c.dt;
                let next: [f64; 2] = std::array::from_fn(|i| a.tilt[i] + (goal[i] - a.tilt[i]).clamp(-lim, lim));
                let dq = tilt_offset(&q0, 0.0, next);
                let level = NamiashiObsInput { gyro_rad_s: [0.1, -0.2, 0.3], gravity_b: [0.0, 0.0, -1.0], joint_q_isaac: q0, joint_dq_isaac: [0.0; 12] };
                let tilted = NamiashiObsInput {
                    gyro_rad_s: to_tilted(next, level.gyro_rad_s),
                    gravity_b: to_tilted(next, level.gravity_b),
                    joint_q_isaac: std::array::from_fn(|i| q0[i] + dq[i]),
                    ..level
                };
                let (qa, qb) = (a.tick(&tilted, [0.0; 3]).unwrap(), b.tick(&level, [0.0; 3]).unwrap());
                assert_eq!(a.tilt(), next);
                for i in 0..12 {
                    assert!((qa[i] - qb[i] - dq[i]).abs() < 1e-3, "関節 {i}: {} vs {} + {}", qa[i], qb[i], dq[i]);
                }
            }
            assert!(a.tilt().iter().zip(goal).all(|(x, g)| (x - g).abs() < 1e-9), "{:?}", a.tilt());
        }
    }

    /// 前かがみは、しゃがんだときだけ、決めた速さで入って、立てば戻る。方策の出力はずらした分しか変わらない。
    #[test]
    fn lean_follows_the_height() {
        let load = || NrlController::load(&format!("{DIR}/t45_model_1499.onnx")).expect("load");
        let (mut a, mut b) = (load(), load());
        a.lean_max = 8.0_f64.to_radians();
        let q0 = a.default_pose_isaac();
        let mut last = 0.0;
        for (h, want) in [(0.245, 0.0), (0.16, 8.0), (0.18, 4.0), (0.20, 0.0)] {
            a.set_height_target(h).unwrap();
            b.set_height_target(h).unwrap();
            for _ in 0..150 {
                // a には、b と同じ関節と姿勢を、次の tick の前かがみの分だけずらして見せる
                let mut probe = a.lean;
                let w = a.lean_max * ((LEAN_NONE_H - a.h) / (LEAN_NONE_H - LEAN_FULL_H)).clamp(0.0, 1.0);
                probe += (w - probe).clamp(-LEAN_RATE * a.c.dt, LEAN_RATE * a.c.dt);
                let dq = tilt_offset(&q0, a.c.height_cmd.as_ref().unwrap().stand - a.h, [0.0, probe]);
                let level = NamiashiObsInput { gyro_rad_s: [0.0; 3], gravity_b: [0.0, 0.0, -1.0], joint_q_isaac: q0, joint_dq_isaac: [0.0; 12] };
                let tilted = NamiashiObsInput {
                    gravity_b: [probe.sin(), 0.0, -probe.cos()],
                    joint_q_isaac: std::array::from_fn(|i| q0[i] + dq[i]),
                    ..level
                };
                let (qa, qb) = (a.tick(&tilted, [0.0; 3]).unwrap(), b.tick(&level, [0.0; 3]).unwrap());
                assert!((a.lean() - last).abs() <= LEAN_RATE * a.c.dt + 1e-12);
                last = a.lean();
                for i in 0..12 {
                    assert!((qa[i] - qb[i] - dq[i]).abs() < 1e-3, "関節 {i}: {} vs {} + {}", qa[i], qb[i], dq[i]);
                }
                assert_eq!(a.hold(), qa);
            }
            assert!((a.lean().to_degrees() - want).abs() < 1e-6, "h {h}: {}", a.lean().to_degrees());
        }
        a.reset();
        assert_eq!(a.lean(), 0.0);
    }

    #[test]
    fn height_target_is_clamped_and_rejected_without_height() {
        let mut h = NrlController::load(&format!("{DIR}/t45_model_1499.onnx")).unwrap();
        assert_eq!(h.set_height_target(0.05).unwrap(), 0.12);
        assert_eq!(h.set_height_target(0.40).unwrap(), 0.245);
        let mut n = NrlController::load(&format!("{DIR}/t18_model_1499.onnx")).unwrap();
        assert!(n.set_height_target(0.2).is_err());
        assert_eq!(n.height(), None);
    }

    #[test]
    fn clock_freq_follows_training_rule() {
        let c = ClockCfg { f_low: 3.5, f_min: 2.0, s_mid: 0.3, stride_max: 0.25, yaw_to_speed: 0.15, min_speed: 0.05 };
        assert!((c.freq([0.1, 0.0, 0.0]).0 - 3.0).abs() < 1e-12);
        assert!((c.freq([0.3, 0.0, 0.0]).0 - 2.0).abs() < 1e-12);
        assert!((c.freq([0.75, 0.0, 0.0]).0 - 3.0).abs() < 1e-12);
    }

    #[test]
    fn sidecar_name() {
        assert_eq!(NrlContract::sidecar_of("a/b/model_1499.onnx"), "a/b/model_1499.nrl.json");
    }
}
