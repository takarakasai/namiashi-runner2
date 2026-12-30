//! 動かしたままの切り替え: 方策 ↔ 方策（`--also`）、方策 ↔ モデルベースの動作（`--wave`）。
//!
//! 手を振る動作は、脚の運動学と「胴体の真下あたりに重心がある」というモデルだけで作る（方策は使わない）。
//! 上げる前足と反対の後ろへ胴体を寄せて、残り 3 本の三角形の中へ重心を入れてから、前足を上げて左右に振る。
//! その間も方策の観測の履歴は続けて作り、終わったら同じ姿勢から方策へ戻す。

use crate::nrl::{to_tilted, NrlController};
use crate::policy::{Controller, Smoother};
use crate::yield_push::{foot, leg_ik};
use misa_policy_runner::namiashi::NamiashiObsInput;

/// 胴体を寄せる量 [m]（後ろ、横、下）と、胸を上げる角度 [rad]（前下がりが正）。
const SHIFT: [f64; 3] = [0.03, 0.05, 0.03];
const PITCH: f64 = 0.0;
/// 前足を上げる位置（前、上）と、左右に振る幅 [m]。
const REACH: [f64; 2] = [0.08, 0.14];
const SWAY_M: f64 = 0.06;
const SWAY_HZ: f64 = 2.0;
const SWAYS: f64 = 4.0;
/// 胴体を寄せる時間、足を上げる（下ろす）時間 [s]。
const SHIFT_S: f64 = 0.7;
const LIFT_S: f64 = 0.4;
/// 始めに、方策の最後の目標角から乗り換える時間 [s]。
const BLEND_S: f64 = 0.4;
/// これより傾いたら、振るのをやめて方策に立て直させる [rad]。
const ABORT_RAD: f64 = 13.0_f64.to_radians();
/// 指令 0 がこれだけ続いてから始める [tick]。
const STILL_TICKS: u32 = 50;

/// 0 → 1 のなめらかな変化（速度と加速度の端が 0）。
fn ease(t: f64, from: f64, len: f64) -> f64 {
    let x = ((t - from) / len).clamp(0.0, 1.0);
    x * x * x * (10.0 - 15.0 * x + 6.0 * x * x)
}

/// 左 → 右の順に手を振る動作。
struct Waver {
    t: f64,
    /// 立っているときの足先（胴体の座標）と、始めの目標角。
    feet: [[f64; 3]; 4],
    from: [f64; 12],
}

impl Waver {
    fn new(stand: &[f64; 12], from: [f64; 12]) -> Self {
        Self { t: 0.0, feet: std::array::from_fn(|l| foot(stand, l)), from }
    }

    /// `t` 秒の目標角（Isaac 型順）。終わっていれば `None`。
    fn at(&self, t: f64) -> Option<[f64; 12]> {
        let sway_s = SWAYS / SWAY_HZ;
        let hold = 2.0 * LIFT_S + sway_s;
        let left = SHIFT_S;
        let right = left + hold + 1.5 * SHIFT_S;
        let back = right + hold;
        if t > back + SHIFT_S {
            return None;
        }
        // 左前足を上げる間は右後ろへ、右前足を上げる間は左後ろへ
        let on = ease(t, 0.0, SHIFT_S) - ease(t, back, SHIFT_S);
        let side = -ease(t, 0.0, SHIFT_S) + 2.0 * ease(t, left + hold, 1.5 * SHIFT_S) - ease(t, back, SHIFT_S);
        let body = [-SHIFT[0] * on, SHIFT[1] * side, -SHIFT[2] * on];
        let tilt = [0.0, PITCH * on];
        let mut q = [0.0; 12];
        for leg in 0..4 {
            let mut p = self.feet[leg];
            if leg < 2 {
                let (start, out) = if leg == 0 { (left, 1.0) } else { (right, -1.0) };
                let up = ease(t, start, LIFT_S) - ease(t, start + LIFT_S + sway_s, LIFT_S);
                let s = (t - start - LIFT_S).clamp(0.0, sway_s);
                let env = (s.min(sway_s - s) / 0.15).min(1.0);
                p[0] += up * REACH[0];
                p[1] += out * SWAY_M * env * (2.0 * std::f64::consts::PI * SWAY_HZ * s).sin();
                p[2] += up * REACH[1];
            }
            let r = leg_ik(to_tilted(tilt, std::array::from_fn(|k| p[k] - body[k])), leg);
            for j in 0..3 {
                q[4 * j + leg] = r[j];
            }
        }
        let c = ease(t, 0.0, BLEND_S);
        Some(std::array::from_fn(|i| self.from[i] + c * (q[i] - self.from[i])))
    }
}

/// 押された（新しく頼まれた）切り替え。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Request {
    pub wave: bool,
    pub next_policy: bool,
}

/// いまの動かし方と、切り替え先の方策。
#[derive(Default)]
pub(crate) struct Modes {
    /// 切り替え先（使っていない方策）。次に使う順。
    others: std::collections::VecDeque<(usize, NrlController)>,
    current: usize,
    wave_on: bool,
    waver: Option<Waver>,
    still: u32,
}

impl Modes {
    /// `others` は `ctl` と観測・動作の並びが同じ方策だけ。
    pub(crate) fn new(ctl: &Controller, others: Vec<NrlController>, wave_on: bool) -> Result<Self, String> {
        if let Controller::Nrl(c) = ctl {
            for o in &others {
                c.compatible(o)?;
            }
        }
        Ok(Self { others: others.into_iter().enumerate().map(|(i, c)| (i + 1, c)).collect(), wave_on, ..Self::default() })
    }

    pub(crate) fn waving(&self) -> bool {
        self.waver.is_some()
    }

    /// 記録用: 使っている方策の番号（`--model` = 0、`--also` = 1..）、手を振っている間は −1。
    pub(crate) fn code(&self) -> i32 {
        if self.waving() { -1 } else { self.current as i32 }
    }

    /// 1 tick。`Some` はモデルベース側の目標角（方策は回さない）。`idle` は進む指令が無いとき、`tilt` は実測の傾き [rad]。
    pub(crate) fn step(
        &mut self,
        ctl: &mut Controller,
        smooth: &mut Smoother,
        inp: &NamiashiObsInput,
        req: Request,
        idle: bool,
        tilt: f64,
        dt: f64,
    ) -> Option<[f64; 12]> {
        let Controller::Nrl(c) = ctl else { return None };
        self.still = if idle && c.at_rest() { self.still.saturating_add(1) } else { 0 };
        if req.next_policy && self.waver.is_none() {
            if let Some((i, mut n)) = self.others.pop_front() {
                n.take_over(c);
                std::mem::swap(c, &mut n);
                self.others.push_back((std::mem::replace(&mut self.current, i), n));
                eprintln!("\r\npolicy: 方策を {}（{} 番）へ切り替えました\r", c.c.run, i);
            } else {
                eprintln!("\r\npolicy: 切り替え先の方策がありません（--also で足す）\r");
            }
        }
        if req.wave && self.wave_on && self.waver.is_none() {
            if self.still >= STILL_TICKS && tilt < ABORT_RAD {
                eprintln!("\r\npolicy: 手を振ります（終わるまでスティックは効きません。脱力は効きます）\r");
                self.waver = Some(Waver::new(&c.default_pose_isaac(), smooth.now()));
            } else {
                eprintln!("\r\npolicy: 標準の高さで水平に立って止まってから、手を振れます\r");
            }
        }
        let w = self.waver.as_mut()?;
        w.t += dt;
        let q = if tilt > ABORT_RAD {
            eprintln!("\r\npolicy: {:.0}° 傾いたので、手を振るのをやめて方策へ戻します\r", tilt.to_degrees());
            None
        } else {
            w.at(w.t)
        };
        match q {
            Some(q) => {
                c.observe(inp, q);
                smooth.set(q);
            }
            None => (self.waver, self.still) = (None, 0),
        }
        q
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DIR: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/fixtures/nrl");

    fn load() -> NrlController {
        NrlController::load(&format!("{DIR}/t45_model_1499.onnx")).expect("load")
    }

    #[test]
    fn wave_starts_and_ends_at_the_stance_without_jumps() {
        let stand = load().default_pose_isaac();
        let w = Waver::new(&stand, stand);
        let (mut last, mut top, mut n) = (stand, [0.0_f64; 2], 0);
        while let Some(q) = w.at(n as f64 * 0.02) {
            for i in 0..12 {
                assert!((q[i] - last[i]).abs() < 9.0 * 0.02, "{n}: 関節 {i} {} → {}", last[i], q[i]);
            }
            for (l, t) in top.iter_mut().enumerate() {
                // 浮いているのは片方の前足だけで、胴体はその反対の後ろへ寄っている
                let (f, o) = (foot(&q, l), foot(&q, 3 - l));
                let lift = f[2] - o[2];
                *t = t.max(lift);
                if lift > 0.02 {
                    let c: f64 = [1 - l, 2, 3].iter().map(|&k| foot(&q, k)[1]).sum::<f64>() / 3.0;
                    assert!(c * if l == 0 { 1.0 } else { -1.0 } > 0.0, "{n}: 脚 {l}");
                    assert!((foot(&q, 1 - l)[2] - o[2]).abs() < 1e-6);
                }
            }
            (last, n) = (q, n + 1);
        }
        assert!(top.iter().all(|&t| (t - REACH[1]).abs() < 1e-3), "{top:?}");
        assert!(last.iter().zip(stand).all(|(a, b)| (a - b).abs() < 1e-3), "{last:?}");
    }

    #[test]
    fn requests_need_a_still_level_stance_and_keep_the_state() {
        let mut ctl = Controller::Nrl(load());
        let mut m = Modes::new(&ctl, vec![load()], true).unwrap();
        let q0 = load().default_pose_isaac();
        let inp = NamiashiObsInput { gyro_rad_s: [0.0; 3], gravity_b: [0.0, 0.0, -1.0], joint_q_isaac: q0, joint_dq_isaac: [0.0; 12] };
        let mut s = Smoother::new(1.0, q0);
        let wave = Request { wave: true, ..Default::default() };
        let next = Request { next_policy: true, ..Default::default() };
        assert!(m.step(&mut ctl, &mut s, &inp, wave, true, 0.0, 0.02).is_none(), "止まってすぐは始めない");
        for _ in 0..STILL_TICKS {
            m.step(&mut ctl, &mut s, &inp, Request::default(), true, 0.0, 0.02);
        }
        assert!(m.step(&mut ctl, &mut s, &inp, wave, false, 0.0, 0.02).is_none(), "進んでいる間は始めない");
        for _ in 0..STILL_TICKS {
            m.step(&mut ctl, &mut s, &inp, Request::default(), true, 0.0, 0.02);
        }
        assert!(m.step(&mut ctl, &mut s, &inp, wave, true, 0.0, 0.02).is_some());
        assert_eq!(m.code(), -1);
        m.step(&mut ctl, &mut s, &inp, next, true, 0.0, 0.02);
        assert_eq!(m.current, 0, "振っている間は方策を替えない");
        assert!(m.step(&mut ctl, &mut s, &inp, Request::default(), true, 0.5, 0.02).is_none(), "傾いたら方策へ戻す");
        assert_eq!(m.code(), 0);
        // 替えても、指令・高さ・履歴は続きから
        let Controller::Nrl(c) = &mut ctl else { unreachable!() };
        for _ in 0..30 {
            c.tick(&inp, [0.2, 0.0, 0.0]).unwrap();
        }
        let (cmd, phase) = (c.ramped_cmd(), c.phase());
        m.step(&mut ctl, &mut s, &inp, next, false, 0.0, 0.02);
        let Controller::Nrl(c) = &ctl else { unreachable!() };
        assert_eq!((m.code(), c.ramped_cmd(), c.phase()), (1, cmd, phase));
        m.step(&mut ctl, &mut s, &inp, next, false, 0.0, 0.02);
        assert_eq!(m.code(), 0, "一周して戻る");
    }
}
