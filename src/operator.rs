//! `policy` の操縦入力をまとめる: S.BUS プロポ（`--sbus`）とゲームパッド（`--gamepad`）の調停。
//!
//! 規則（[`Arbiter::decide`]、純粋関数）:
//! 1. リンクが生きているプロポの CH5（`teleop.mode`）が常に優先。脱力はゲームパッドの操作中でも効く（ブレーキで沈めてから力を抜く）。
//! 2. CH5 が歩行でなければ速度 0（方策は回したまま立つ）。
//! 3. 歩行なら、プロポのスティックが中立から外れていればプロポ、中立ならゲームパッド。**足し合わせない。**
//! 4. S.BUS が切れたら（failsafe / frame lost / timeout）プロポの速度は 0、CH5 は最後の値のまま。
//!    ゲームパッドは、切れた後に許可ボタンが離れているのを見るまで受け付けない。
//! 5. `--sbus` が無ければゲームパッドだけで決まる。
//!
//! 始め方: リンクが生きた状態で CH5 が脱力 → 初期姿勢と動くか（[`StartGate`]）、プロポのリンクが無いときに
//! ゲームパッドの許可ボタン + stand が [`PAD_STAND_POLLS`] 続くまで励磁しない。
//! パッドで始めたら、プロポがつながるまでは 5. と同じ。**つながったら 1. に戻る（CH5 が脱力ならその場で沈む）。**
//! パッドの relax は、どちらで操縦していても CH5 の脱力と同じに効く。
//!
//! スティックの解釈（チャンネル・範囲・不感帯・反転・CH8 で横移動と旋回を止めること）は misa-runner の
//! `SbusPilot` とプロファイルの `[teleop.*]` のもの。`[gait] max_*` は**歩容の上限**で方策の上限ではないので、
//! いったん割って −1..1 に戻し、方策の指令範囲（学習範囲 ∩ --vx-max / --wz-max）へ掛け直す。

use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

use misa_runner::misa_core::{Intent, ModeRequest, Pilot as _, Time};
use misa_runner::misa_hal::ch348::PortMap;
use misa_runner::pilot::SbusPilot;
use misa_runner::AppConfig;

use crate::gamepad::{PadOut, PadStart};
use crate::policy::CmdClamp;

/// −1..1 の操作量 → 速度指令。いっぱい = その向きの上限（クランプが決める）。
pub(crate) fn scale(axes: [f64; 3], clamp: &CmdClamp) -> [f64; 3] {
    clamp(core::array::from_fn(|i| {
        let mut full = [0.0; 3];
        full[i] = 100.0f64.copysign(axes[i]);
        clamp(full)[i].abs() * axes[i]
    }))
}

/// ある時点のプロポ。
#[derive(Clone, Copy, Debug, PartialEq)]
struct SbusIn {
    link: bool,
    /// リンクが切れている間は最後に受けた値。
    mode: ModeRequest,
    /// vx, vy, wz（−1..1、不感帯の適用後 = 中立はちょうど 0）
    axes: [f64; 3],
    /// 高さのスティック（−1..1）。リンクが切れている間は 0。
    height: f64,
}

impl SbusIn {
    /// `max` はプロファイルの `[gait]` の (vx, vy, wz, 高さの幅)（`Teleop` が掛けた分を戻す）。
    fn new(intent: &Intent, frame_lost: bool, max: [f64; 4]) -> Self {
        let link = intent.link_ok && !frame_lost;
        let v = [intent.velocity.vx_m_s, intent.velocity.vy_m_s, intent.velocity.wz_rad_s, intent.height_offset_m];
        let [x, y, w, height]: [f64; 4] = core::array::from_fn(|i| {
            if link && max[i] > 0.0 {
                (v[i] / max[i]).clamp(-1.0, 1.0)
            } else {
                0.0
            }
        });
        Self { link, mode: intent.mode, axes: [x, y, w], height }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Action {
    /// 直ちに脱力して終わる。
    Relax,
    Drive([f64; 3]),
}

struct Arbiter {
    link: bool,
    /// S.BUS が切れた後、許可ボタンが離れるのを待っている。
    pad_locked: bool,
    /// プロポを見るか。パッドで始めたときは、リンクが来るまで false。
    engaged: bool,
    /// いまパッドの入力で動かしている。
    pad_drives: bool,
}

impl Default for Arbiter {
    fn default() -> Self {
        Self { link: true, pad_locked: false, engaged: true, pad_drives: false }
    }
}

impl Arbiter {
    fn decide(&mut self, sbus: Option<&SbusIn>, pad: &PadOut, clamp: &CmdClamp) -> Action {
        self.pad_drives = false;
        self.engaged |= sbus.is_some_and(|s| s.link);
        let sbus = sbus.filter(|_| self.engaged);
        if let Some(s) = sbus {
            if self.link && !s.link {
                self.pad_locked = true;
            }
            self.link = s.link;
        }
        if !pad.enable {
            self.pad_locked = false;
        }
        if let Some(s) = sbus {
            if s.link && s.mode == ModeRequest::Relax {
                return Action::Relax;
            }
            if s.mode != ModeRequest::Walk {
                return Action::Drive([0.0; 3]);
            }
            if s.link && s.axes != [0.0; 3] {
                return Action::Drive(scale(s.axes, clamp));
            }
        }
        if pad.enable && !self.pad_locked {
            self.pad_drives = true;
            Action::Drive(clamp(pad.cmd))
        } else {
            Action::Drive([0.0; 3])
        }
    }
}

/// 励磁してよいかの判定。リンクが生きたまま 脱力 → 初期姿勢 と動いたときだけ通す。
#[derive(Default)]
struct StartGate {
    relax_seen: bool,
}

impl StartGate {
    fn update(&mut self, s: &SbusIn) -> bool {
        match (s.link, s.mode) {
            (true, ModeRequest::Relax) => self.relax_seen = true,
            (true, ModeRequest::Stand) => return self.relax_seen,
            // 歩行まで一気に上げた・リンクが切れた → 脱力からやり直し
            _ => self.relax_seen = false,
        }
        false
    }
}

/// 受信中のプロポ。
pub(crate) struct Sbus {
    pub(crate) pilot: SbusPilot,
    max: [f64; 4],
}

impl Sbus {
    /// **受信が無いときに起立を合成させない**（`allow_no_sbus = false`）。
    pub(crate) fn connect(cfg: &AppConfig, map: &PortMap) -> Result<Self, String> {
        Ok(Self {
            pilot: SbusPilot::connect_with(cfg, map, false)?,
            max: [cfg.gait.max_vx_m_s, cfg.gait.max_vy_m_s, cfg.gait.max_wz_rad_s, cfg.gait.height_range_m],
        })
    }

    fn read(&mut self) -> SbusIn {
        let intent = self.pilot.poll(Time::ZERO);
        SbusIn::new(&intent, self.pilot.state().frame_lost, self.max)
    }

    /// リンクが生きていて CH5 が脱力なのを見るまで待つ（モータにはまだ何もしない）。
    pub(crate) fn wait_relax(&mut self) {
        let mut last = None;
        loop {
            let s = self.read();
            if s.link && s.mode == ModeRequest::Relax {
                return;
            }
            if last != Some((s.link, s.mode)) {
                eprintln!("policy: 待機中 — プロポの電源を入れ、CH5 を脱力にしてください（リンク {}、CH5 {:?}）", s.link, s.mode);
                last = Some((s.link, s.mode));
            }
            std::thread::sleep(POLL);
        }
    }
}

const POLL: Duration = Duration::from_millis(20);
/// パッドで立つには、許可ボタン + stand をこの回数（0.5 s）押し続ける。
const PAD_STAND_POLLS: u32 = 25;

/// 操縦入力の束。落とすと入力スレッドを止め、端末を元に戻す。
pub(crate) struct Operator {
    arb: Arbiter,
    sbus: Option<Sbus>,
    pad: Arc<Mutex<PadOut>>,
    has_pad: bool,
    /// パッドの relax が押された回数と、そのうち処理済みの数。
    pad_relax: Arc<AtomicU32>,
    relax_done: u32,
    /// いまの高さのスティック（−1..1）。
    height: Option<f64>,
    /// いまの傾きのスティック。
    tilt: Option<[f64; 2]>,
    /// 前の周期に押されていたボタン（手を振る、次の方策、モデルベース）と、新しく押されたもの。
    held: [bool; 3],
    request: crate::modes::Request,
    clamp: CmdClamp,
    quit: Arc<AtomicBool>,
    threads: Vec<JoinHandle<()>>,
    last: Option<SbusIn>,
}

impl Operator {
    pub(crate) fn start(pad: Option<PadStart>, sbus: Option<Sbus>, quit: Arc<AtomicBool>, clamp: CmdClamp) -> Self {
        let out = Arc::new(Mutex::new(PadOut::default()));
        let (has_pad, pad_relax) = (pad.is_some(), Arc::new(AtomicU32::new(0)));
        let mut threads: Vec<_> = spawn_quit_keys(quit.clone()).into_iter().collect();
        if let Some(p) = pad {
            threads.push(crate::gamepad::spawn(p, out.clone(), pad_relax.clone(), quit.clone(), clamp.clone()));
        }
        if sbus.is_some() {
            eprintln!("policy: S.BUS — CH5 脱力 = ブレーキで沈めて脱力・終了 / 初期姿勢 = 速度 0 / 歩行 = スティックで操縦\r");
        }
        Self { arb: Arbiter::default(), sbus, pad: out, has_pad, pad_relax, relax_done: 0, height: None, tilt: None, held: [false; 3], request: Default::default(), clamp, quit, threads, last: None }
    }

    /// 立つ操作（CH5 の 脱力 → 初期姿勢、またはパッドの許可ボタン + stand）を待つ。終了操作なら false。
    /// `each` は待っている間、毎回呼ばれる（状態の書き出し用）。
    pub(crate) fn wait_stand(&mut self, mut each: impl FnMut(Option<bool>)) -> bool {
        if self.sbus.is_some() {
            eprintln!("policy: CH5 を脱力から初期姿勢（中段）へ動かすと励磁して立ちます\r");
        }
        if self.has_pad {
            eprintln!("policy: プロポがつながっていなければ、パッドの許可ボタン + stand（DualSense は L1 + △）を 0.5 s 押すと励磁して立ちます\r");
        }
        let (mut gate, mut held) = (StartGate::default(), 0);
        while !self.quit.load(Ordering::Relaxed) {
            let s = self.sbus.as_mut().map(Sbus::read);
            each(s.map(|s| s.link));
            let by_radio = s.is_some_and(|s| gate.update(&s));
            let pad = *self.pad.lock().unwrap_or_else(|e| e.into_inner());
            held = if pad.stand && !s.is_some_and(|s| s.link) { held + 1 } else { 0 };
            if by_radio || held >= PAD_STAND_POLLS {
                self.arb.engaged = by_radio;
                // 待っている間に押された relax は数えない。
                self.relax_done = self.pad_relax.load(Ordering::Relaxed);
                return true;
            }
            std::thread::sleep(POLL);
        }
        false
    }

    /// 1 周期ぶん。
    pub(crate) fn poll(&mut self) -> Action {
        let s = self.sbus.as_mut().map(Sbus::read);
        if let (Some(s), Some(p)) = (&s, &self.last) {
            if s.link != p.link {
                let m = if s.link { "S.BUS が戻りました" } else { "S.BUS が切れました。プロポの速度は 0（ゲームパッドは許可ボタンを一度離すと効きます）" };
                eprintln!("\r\npolicy: {m}\r");
            }
        }
        self.last = s;
        let pad = *self.pad.lock().unwrap_or_else(|e| e.into_inner());
        let n = self.pad_relax.load(Ordering::Relaxed);
        if std::mem::replace(&mut self.relax_done, n) != n {
            return Action::Relax;
        }
        let action = self.arb.decide(s.as_ref(), &pad, &self.clamp);
        self.height = if self.arb.pad_drives { pad.height } else { s.filter(|s| s.link).map(|s| s.height) };
        self.tilt = pad.tilt.filter(|_| self.arb.pad_drives);
        let now = [pad.wave, pad.next, pad.model].map(|b| b && self.arb.pad_drives);
        self.request = crate::modes::Request { wave: now[0] && !self.held[0], next_policy: now[1] && !self.held[1], walker: now[2] && !self.held[2] };
        self.held = now;
        action
    }

    /// 動かしている側の高さのスティック（−1..1）。どちらも効いていなければ `None`（= 今の高さのまま）。
    pub(crate) fn height(&self) -> Option<f64> {
        self.height
    }

    /// 胴体の傾き（ロール、ピッチ、−1..1）。パッドで動かしていて、傾けるボタンを押している間だけ。
    pub(crate) fn tilt(&self) -> Option<[f64; 2]> {
        self.tilt
    }

    /// この周期に新しく押された切り替え。
    pub(crate) fn request(&self) -> crate::modes::Request {
        self.request
    }

    /// いま効いている操縦（"propo" / "pad" / ""）と、プロポの電波の有無。
    pub(crate) fn source(&self) -> (&'static str, Option<bool>) {
        let link = self.last.map(|s| s.link);
        (if self.arb.pad_drives { "pad" } else if link == Some(true) { "propo" } else { "" }, link)
    }

    /// 状態表示の断片。
    pub(crate) fn status(&self) -> String {
        match &self.last {
            Some(s) if s.link => format!("S.BUS {:?} ", s.mode),
            Some(_) => "S.BUS 断 ".into(),
            None => String::new(),
        }
    }
}

impl Drop for Operator {
    fn drop(&mut self) {
        self.quit.store(true, Ordering::Relaxed);
        for t in self.threads.drain(..) {
            let _ = t.join();
        }
    }
}

/// 端末からの停止（パッドが圏外になったときの予備）。速度は触らない。
fn spawn_quit_keys(quit: Arc<AtomicBool>) -> Option<JoinHandle<()>> {
    use crossterm::event::{self, Event, KeyCode as K, KeyModifiers};
    use crossterm::terminal::{disable_raw_mode, enable_raw_mode};
    if let Err(e) = enable_raw_mode() {
        eprintln!("policy: 端末のキーは使えません（{e}）。停止はプロポの CH5 かゲームパッドの終了ボタンだけです");
        return None;
    }
    eprintln!("policy: 端末の q / Space / Esc / Ctrl-C = 終了（立位に戻して脱力）\r");
    Some(std::thread::spawn(move || {
        while !quit.load(Ordering::Relaxed) {
            if let Ok(true) = event::poll(Duration::from_millis(100)) {
                if let Ok(Event::Key(k)) = event::read() {
                    let ctrl_c = k.code == K::Char('c') && k.modifiers.contains(KeyModifiers::CONTROL);
                    if ctrl_c || matches!(k.code, K::Char('q') | K::Char(' ') | K::Esc) {
                        quit.store(true, Ordering::Relaxed);
                    }
                }
            }
        }
        let _ = disable_raw_mode();
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use misa_runner::misa_hal::sbus::{Counters, SbusState};
    use misa_runner::teleop::Teleop;
    use ModeRequest::{Relax, Stand, Walk};

    const Z: Action = Action::Drive([0.0; 3]);
    const PAD: [f64; 3] = [0.1, 0.0, 0.3];

    fn clamp() -> CmdClamp {
        Arc::new(|c| [c[0].clamp(-0.4, 0.6), c[1].clamp(-0.3, 0.3), c[2].clamp(-1.0, 1.0)])
    }
    fn sb(link: bool, mode: ModeRequest, axes: [f64; 3]) -> SbusIn {
        SbusIn { link, mode, axes, height: 0.0 }
    }
    fn held() -> PadOut {
        PadOut { cmd: PAD, enable: true, ..Default::default() }
    }
    fn released() -> PadOut {
        PadOut::default()
    }

    #[test]
    fn relax_wins_even_while_gamepad_drives() {
        let mut a = Arbiter::default();
        assert_eq!(a.decide(Some(&sb(true, Walk, [0.0; 3])), &held(), &clamp()), Action::Drive(PAD));
        assert_eq!(a.decide(Some(&sb(true, Relax, [0.0; 3])), &held(), &clamp()), Action::Relax);
    }

    #[test]
    fn stand_blocks_both_velocities() {
        let mut a = Arbiter::default();
        assert_eq!(a.decide(Some(&sb(true, Stand, [1.0; 3])), &held(), &clamp()), Z);
    }

    #[test]
    fn sticks_beat_gamepad_without_adding() {
        let mut a = Arbiter::default();
        // vx だけ倒しても、ゲームパッドの wz は混ざらない
        let s = sb(true, Walk, [0.5, 0.0, 0.0]);
        assert_eq!(a.decide(Some(&s), &held(), &clamp()), Action::Drive([0.3, 0.0, 0.0]));
        assert_eq!(a.decide(Some(&s), &released(), &clamp()), Action::Drive([0.3, 0.0, 0.0]));
        // 中立ならゲームパッド、それも離していれば 0
        assert_eq!(a.decide(Some(&sb(true, Walk, [0.0; 3])), &held(), &clamp()), Action::Drive(PAD));
        assert_eq!(a.decide(Some(&sb(true, Walk, [0.0; 3])), &released(), &clamp()), Z);
    }

    #[test]
    fn sbus_loss_alone_is_zero_velocity() {
        let mut a = Arbiter::default();
        assert_eq!(a.decide(Some(&sb(false, Walk, [1.0; 3])), &released(), &clamp()), Z);
        // 切れている間の「脱力」は最後の値でしかないので、脱力に落とさない
        assert_eq!(a.decide(Some(&sb(false, Relax, [0.0; 3])), &released(), &clamp()), Z);
    }

    #[test]
    fn sbus_loss_locks_gamepad_until_enable_is_released() {
        let mut a = Arbiter::default();
        let lost = sb(false, Walk, [0.0; 3]);
        assert_eq!(a.decide(Some(&sb(true, Walk, [0.0; 3])), &held(), &clamp()), Action::Drive(PAD));
        assert_eq!(a.decide(Some(&lost), &held(), &clamp()), Z);
        assert_eq!(a.decide(Some(&lost), &held(), &clamp()), Z);
        // 押したままリンクが戻っても、まだ受け付けない
        assert_eq!(a.decide(Some(&sb(true, Walk, [0.0; 3])), &held(), &clamp()), Z);
        assert_eq!(a.decide(Some(&lost), &released(), &clamp()), Z);
        assert_eq!(a.decide(Some(&sb(true, Walk, [0.0; 3])), &released(), &clamp()), Z);
        assert_eq!(a.decide(Some(&lost), &released(), &clamp()), Z);
        // 離した後は、切れたままでもゲームパッドが効く（最後の CH5 が歩行のとき）
        assert_eq!(a.decide(Some(&lost), &held(), &clamp()), Action::Drive(PAD));
        assert_eq!(a.decide(Some(&sb(false, Stand, [0.0; 3])), &held(), &clamp()), Z);
    }

    #[test]
    fn pad_start_ignores_the_radio_until_it_connects() {
        let mut a = Arbiter { engaged: false, ..Default::default() };
        // 送信機が切れている間の CH5 は脱力の保持値。パッドを止めない
        assert_eq!(a.decide(Some(&sb(false, Relax, [0.0; 3])), &held(), &clamp()), Action::Drive(PAD));
        assert!(a.pad_drives);
        assert_eq!(a.decide(Some(&sb(true, Stand, [0.0; 3])), &held(), &clamp()), Z);
        assert!(!a.pad_drives);
        assert_eq!(a.decide(Some(&sb(true, Relax, [0.0; 3])), &held(), &clamp()), Action::Relax);
        // 一度つながった後は、切れても元の規則（プロポで始めたとき）に戻る
        assert_eq!(a.decide(Some(&sb(false, Walk, [0.0; 3])), &held(), &clamp()), Z);
    }

    #[test]
    fn gamepad_alone() {
        let mut a = Arbiter::default();
        assert_eq!(a.decide(None, &held(), &clamp()), Action::Drive(PAD));
        assert_eq!(a.decide(None, &released(), &clamp()), Z);
    }

    #[test]
    fn everything_is_clamped_and_directional() {
        let mut a = Arbiter::default();
        let full = |x: f64| sb(true, Walk, [x; 3]);
        assert_eq!(a.decide(Some(&full(1.0)), &released(), &clamp()), Action::Drive([0.6, 0.3, 1.0]));
        assert_eq!(a.decide(Some(&full(-1.0)), &released(), &clamp()), Action::Drive([-0.4, -0.3, -1.0]));
        let wild = PadOut { cmd: [9.0, -9.0, 9.0], enable: true, ..Default::default() };
        assert_eq!(a.decide(None, &wild, &clamp()), Action::Drive([0.6, -0.3, 1.0]));
    }

    #[test]
    fn start_needs_live_relax_then_stand() {
        let z = [0.0; 3];
        let run = |seq: &[(bool, ModeRequest)]| {
            let mut g = StartGate::default();
            seq.iter().map(|&(l, m)| g.update(&sb(l, m, z))).collect::<Vec<_>>()
        };
        assert_eq!(run(&[(true, Relax), (true, Stand)]), [false, true]);
        assert_eq!(run(&[(true, Stand), (true, Walk)]), [false, false]);
        assert_eq!(run(&[(true, Relax), (true, Walk), (true, Stand)]), [false; 3]);
        assert_eq!(run(&[(false, Relax), (true, Stand)]), [false; 2]);
        assert_eq!(run(&[(true, Relax), (false, Relax), (true, Stand)]), [false; 3]);
        assert_eq!(run(&[(true, Relax), (false, Stand)]), [false; 2]);
    }

    /// この機体のプロファイルを通し、生のチャンネル値 → 操作量を見る。番号は全部プロファイルから引く。
    #[test]
    fn profile_mapping_reaches_policy_range() {
        let cfg = AppConfig::load("robots/namiashi.toml").unwrap();
        let t = cfg.teleop.clone();
        let max = [cfg.gait.max_vx_m_s, cfg.gait.max_vy_m_s, cfg.gait.max_wz_rad_s, cfg.gait.height_range_m];
        let mut teleop = Teleop::new(t.clone(), &cfg.gait, &cfg.hardware.serial().unwrap().arm);
        let mut st = SbusState {
            channels: [992; 16],
            counters: Counters { frames: 1, ..Default::default() },
            ..SbusState::default()
        };
        st.channels[t.chicken_head.channel - 1] = 172;
        st.channels[t.mode.channel - 1] = 1811;
        let mut read = |st: &SbusState, usable| SbusIn::new(&teleop.update(st, usable), st.frame_lost, max);
        assert_eq!(read(&st, true), sb(true, Walk, [0.0; 3]));

        for (i, ax) in [&t.vx, &t.vy, &t.wz].into_iter().enumerate() {
            let mut s = st;
            s.channels[ax.channel - 1] = ax.raw_max;
            let got = read(&s, true);
            let mut want = [0.0; 3];
            want[i] = if ax.reverse { -1.0 } else { 1.0 };
            assert!(got.axes.iter().zip(want).all(|(a, b)| (a - b).abs() < 1e-9), "{got:?}");
            // 歩容の上限（0.15 m/s など）ではなく方策の上限まで出る
            let full = scale(got.axes, &clamp())[i].abs();
            assert!(full > 0.29 && full + 1e-9 >= max[i], "{full}");
            // 不感帯（プロファイル）の中はちょうど 0 = 中立扱い
            s.channels[ax.channel - 1] = ax.raw_center + 20;
            assert_eq!(read(&s, true).axes, [0.0; 3]);
        }
        for (raw, want) in [(t.height.raw_min, -1.0), (t.height.raw_max, 1.0)] {
            let mut s = st;
            s.channels[t.height.channel - 1] = raw;
            let got = read(&s, true);
            assert!((got.height - want).abs() < 1e-9 && got.axes == [0.0; 3], "{got:?}");
        }
        let mut s = st;
        s.channels[t.vx.channel - 1] = t.vx.raw_max;
        s.frame_lost = true;
        assert_eq!(read(&s, true), sb(false, Walk, [0.0; 3]), "frame lost は断");
        s.frame_lost = false;
        assert_eq!(read(&s, false), sb(false, Walk, [0.0; 3]), "timeout / failsafe は断、CH5 は最後の値");
        for (raw, m) in [(172, Relax), (992, Stand), (1811, Walk)] {
            s.channels[t.mode.channel - 1] = raw;
            assert_eq!(read(&s, true).mode, m);
        }
    }
}
