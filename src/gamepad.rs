//! ゲームパッド操縦（Linux evdev、`policy --gamepad`）と、割り当ての確認表示（`namiashi-run gamepad`）。
//!
//! 指令はキーボード（`policy.rs` の `spawn_keyboard`）と同じ共有変数に書き、同じクランプを通す。
//!
//! 安全の決まり:
//! - **許可ボタンを押している間だけ**速度を出す。離す・スティックを戻すと 0。
//! - つないだ直後と再接続の直後は、許可ボタンが一度**離れている**のを見るまで速度を出さない。
//! - 読み取り失敗（切断）で 0 にして、同じパッドが戻るのを待つ。
//! - スレッドがどう終わっても 0 に戻す（[`ZeroOnDrop`]）。
//! - evdev は無操作だとイベントが来ない。**「来ない」を切断とは見なさない。** そのため Bluetooth の
//!   圏外・電池切れは、カーネルがデバイスを消すまで（リンクの監視時間、最長で数十秒になり得る）分からない。
//!   その間は最後の状態が残るので、ssh の端末（q / Space / Ctrl-C）でも止められるようにしてある。

use std::io;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use evdev::{AbsoluteAxisCode, Device, EventSummary, KeyCode};

use crate::policy::CmdClamp;

/// スティック中央の不感帯（片側、フルスケール比）。
const DEADBAND: f64 = 0.12;
const POLL: Duration = Duration::from_millis(10);
const REOPEN: Duration = Duration::from_millis(500);

/// Switch モードを標準 HID として見たときの並び（B A Y X L R ZL ZR − ＋ …）からの**推定**。実物で未確認。
const MAP_SWITCH: &str = "vx=-ABS_Y,vy=-ABS_X,wz=-ABS_RX,enable=BTN_TL,quit=BTN_TR2";
/// Xbox 系の並び（xpad ドライバ・hid-nintendo など）。enable = L1、quit = START / ＋。
const MAP_XBOX: &str = "vx=-ABS_Y,vy=-ABS_X,wz=-ABS_RX,enable=BTN_TL,quit=BTN_START";

/// 軸とボタンの割り当て。軸は (コード, 向き)。
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Map {
    /// vx, vy, wz
    axes: [(AbsoluteAxisCode, f64); 3],
    enable: KeyCode,
    quit: KeyCode,
}

impl Map {
    /// `switch` / `xbox` / `vx=-ABS_Y,enable=BTN_TL,...`（書いた項目だけ `switch` から差し替え）。
    pub(crate) fn parse(spec: &str) -> Result<Self, String> {
        match spec {
            "switch" => return Self::parse(MAP_SWITCH),
            "xbox" => return Self::parse(MAP_XBOX),
            _ => {}
        }
        let mut m = Self {
            axes: [
                (AbsoluteAxisCode::ABS_Y, -1.0),
                (AbsoluteAxisCode::ABS_X, -1.0),
                (AbsoluteAxisCode::ABS_RX, -1.0),
            ],
            enable: KeyCode::BTN_TL,
            quit: KeyCode::BTN_TR2,
        };
        for item in spec.split(',') {
            let (k, v) = item
                .split_once('=')
                .ok_or_else(|| format!("--gamepad-map: {item:?} は 名前=コード の形ではありません（switch / xbox も可）"))?;
            let key = |v: &str| v.parse::<KeyCode>().map_err(|_| format!("--gamepad-map: 知らないボタン {v:?}"));
            let i = match k.trim() {
                "vx" => 0,
                "vy" => 1,
                "wz" => 2,
                "enable" => {
                    m.enable = key(v.trim())?;
                    continue;
                }
                "quit" => {
                    m.quit = key(v.trim())?;
                    continue;
                }
                other => return Err(format!("--gamepad-map: 知らない項目 {other:?}（vx vy wz enable quit）")),
            };
            let v = v.trim();
            let (sign, name) = v.strip_prefix('-').map_or((1.0, v), |n| (-1.0, n));
            let code = name.parse().map_err(|_| format!("--gamepad-map: 知らない軸 {name:?}"))?;
            m.axes[i] = (code, sign);
        }
        if m.enable == m.quit {
            return Err("--gamepad-map: enable と quit が同じボタンです".into());
        }
        Ok(m)
    }

    /// デバイスに無いコードの名前。
    fn missing(&self, d: &Device) -> Vec<String> {
        let mut out = Vec::new();
        for (c, _) in self.axes {
            if !d.supported_absolute_axes().is_some_and(|s| s.contains(c)) {
                out.push(format!("{c:?}"));
            }
        }
        for k in [self.enable, self.quit] {
            if !d.supported_keys().is_some_and(|s| s.contains(k)) {
                out.push(format!("{k:?}"));
            }
        }
        out
    }
}

/// 生値 → −1..1（中央 = 範囲の真ん中）。不感帯の外を 0..1 に伸ばす。範囲が壊れていれば 0。
fn normalize(value: i32, min: i32, max: i32) -> f64 {
    if max <= min {
        return 0.0;
    }
    let (min, max) = (min as f64, max as f64);
    let x = ((value as f64 - (min + max) / 2.0) / ((max - min) / 2.0)).clamp(-1.0, 1.0);
    if x.abs() <= DEADBAND {
        0.0
    } else {
        x.signum() * (x.abs() - DEADBAND) / (1.0 - DEADBAND)
    }
}

/// ある時点の入力。`axes` は割り当てと向きを当てた vx, vy, wz（−1..1）。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Frame {
    axes: [f64; 3],
    enable: bool,
    quit: bool,
}

/// 許可ボタンの状態機械。
#[derive(Default)]
struct Gate {
    /// 接続後に許可ボタンが離れているのを見た。
    armed: bool,
}

impl Gate {
    fn command(&mut self, f: &Frame, clamp: &CmdClamp) -> [f64; 3] {
        if !f.enable {
            self.armed = true;
            return [0.0; 3];
        }
        if !self.armed {
            return [0.0; 3];
        }
        // スティックいっぱい = その向きの上限（--vx-max / --wz-max / 学習範囲のうち狭い方）。
        let c = core::array::from_fn(|i| {
            let mut full = [0.0; 3];
            full[i] = 100.0f64.copysign(f.axes[i]);
            clamp(full)[i].abs() * f.axes[i]
        });
        clamp(c)
    }
}

trait Source {
    fn poll(&mut self) -> io::Result<Frame>;
}

pub(crate) struct Pad {
    dev: Device,
    map: Map,
    /// 再接続のときに同じパッドだと見分けるための (名前, 固有 ID = Bluetooth の MAC)。
    id: (String, String),
    label: String,
}

impl Pad {
    /// パッドを開く。`want` は `/dev/input/eventN` か名前の一部。省略時は割り当てが全部そろう 1 台を選ぶ。
    pub(crate) fn open(want: Option<&str>, map: Map) -> Result<Self, String> {
        let mut found: Vec<Self> = match want {
            Some(p) if p.starts_with('/') => {
                let d = Device::open(p).map_err(|e| format!("ゲームパッド {p}: {e}"))?;
                vec![Self::wrap(p, d, map.clone())?]
            }
            _ => candidates(want)
                .into_iter()
                .map(|(p, d)| Self::wrap(&p, d, map.clone()))
                .collect::<Result<_, _>>()?,
        };
        if want.is_none() {
            found.retain(|p| p.map.missing(&p.dev).is_empty());
        }
        if found.len() > 1 {
            let l: Vec<_> = found.iter().map(|p| p.label.as_str()).collect();
            return Err(format!("ゲームパッドが複数あります。--gamepad-device で選んでください: {}", l.join(" / ")));
        }
        let pad = found.pop().ok_or(
            "ゲームパッドが見つかりません（接続・/dev/input の読み取り権限（input グループ）・割り当てを確認。\
             `namiashi-run gamepad` で見えているものを表示します）",
        )?;
        let miss = pad.map.missing(&pad.dev);
        if !miss.is_empty() {
            return Err(format!("{} に {} がありません。--gamepad-map で割り当てを直してください", pad.label, miss.join(", ")));
        }
        Ok(pad)
    }

    fn wrap(path: &str, dev: Device, map: Map) -> Result<Self, String> {
        dev.set_nonblocking(true).map_err(|e| format!("ゲームパッド {path}: {e}"))?;
        let id = identity(&dev);
        Ok(Self { label: format!("{:?} ({path})", id.0), dev, map, id })
    }

    /// 同じパッドが戻っていれば開き直す（event 番号は変わり得るので名前と固有 ID で探す）。
    fn reopen(id: &(String, String), map: &Map) -> Option<Self> {
        candidates(None)
            .into_iter()
            .filter(|(_, d)| identity(d) == *id)
            .filter_map(|(p, d)| Self::wrap(&p, d, map.clone()).ok())
            .find(|p| p.map.missing(&p.dev).is_empty())
    }
}

impl Source for Pad {
    fn poll(&mut self) -> io::Result<Frame> {
        // イベントは「短く押された終了ボタン」を拾うためだけに使い、状態はカーネルに直接聞く
        // （取りこぼし SYN_DROPPED があってもずれない）。
        let mut quit = false;
        match self.dev.fetch_events() {
            Ok(ev) => {
                for e in ev {
                    if let EventSummary::Key(_, k, 1) = e.destructure() {
                        quit |= k == self.map.quit;
                    }
                }
            }
            Err(e) if matches!(e.kind(), io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted) => {}
            Err(e) => return Err(e),
        }
        let keys = self.dev.get_key_state()?;
        let abs = self.dev.get_abs_state()?;
        Ok(Frame {
            axes: self.map.axes.map(|(c, sign)| {
                let a = abs[c.0 as usize];
                sign * normalize(a.value, a.minimum, a.maximum)
            }),
            enable: keys.contains(self.map.enable),
            quit: quit || keys.contains(self.map.quit),
        })
    }
}

fn identity(d: &Device) -> (String, String) {
    (d.name().unwrap_or("?").to_string(), d.unique_name().unwrap_or("").to_string())
}

/// 読めるデバイスのうち、スティックとボタンを持つもの（`name` があれば名前で絞る）。
fn candidates(name: Option<&str>) -> Vec<(String, Device)> {
    evdev::enumerate()
        .filter(|(_, d)| {
            d.supported_absolute_axes().is_some_and(|s| s.contains(AbsoluteAxisCode::ABS_X))
                && d.supported_keys().is_some_and(|s| s.contains(KeyCode::BTN_SOUTH))
        })
        .filter(|(_, d)| name.map_or(true, |n| d.name().is_some_and(|x| x.to_lowercase().contains(&n.to_lowercase()))))
        .map(|(p, d)| (p.display().to_string(), d))
        .collect()
}

fn set(cmd: &Mutex<[f64; 3]>, v: [f64; 3]) {
    *cmd.lock().unwrap_or_else(|e| e.into_inner()) = v;
}

/// スレッドが終わる（panic も含む）ときに速度を 0 に戻す。
struct ZeroOnDrop(Arc<Mutex<[f64; 3]>>);

impl Drop for ZeroOnDrop {
    fn drop(&mut self) {
        set(&self.0, [0.0; 3]);
    }
}

fn run_loop<S: Source>(
    src: S,
    mut reopen: impl FnMut() -> Option<S>,
    cmd: Arc<Mutex<[f64; 3]>>,
    quit: &AtomicBool,
    clamp: &CmdClamp,
    (poll, retry): (Duration, Duration),
) {
    let _zero = ZeroOnDrop(cmd.clone());
    let mut src = Some(src);
    let mut gate = Gate::default();
    while !quit.load(Ordering::Relaxed) {
        let Some(s) = src.as_mut() else {
            src = reopen();
            if src.is_some() {
                gate = Gate::default();
                eprintln!("\r\npolicy: ゲームパッドが戻りました（許可ボタンを一度離すと効きます）\r");
            } else {
                std::thread::sleep(retry);
            }
            continue;
        };
        match s.poll() {
            Ok(f) => {
                if f.quit {
                    quit.store(true, Ordering::Relaxed);
                    break;
                }
                set(&cmd, gate.command(&f, clamp));
                std::thread::sleep(poll);
            }
            Err(e) => {
                set(&cmd, [0.0; 3]);
                src = None;
                eprintln!("\r\npolicy: ゲームパッドが切れました（{e}）。速度 0 にして再接続を待ちます\r");
            }
        }
    }
}

pub(crate) fn spawn(
    pad: Pad,
    cmd: Arc<Mutex<[f64; 3]>>,
    quit: Arc<AtomicBool>,
    clamp: CmdClamp,
) -> std::thread::JoinHandle<()> {
    eprintln!(
        "policy: ゲームパッド {} — {:?} を押している間だけ動く、{:?} = 終了（立位に戻して脱力）。端末の q / Space / Ctrl-C でも終了\r",
        pad.label, pad.map.enable, pad.map.quit
    );
    let (id, map) = (pad.id.clone(), pad.map.clone());
    std::thread::spawn(move || {
        let keys = spawn_quit_keys(quit.clone());
        run_loop(pad, || Pad::reopen(&id, &map), cmd, &quit, &clamp, (POLL, REOPEN));
        if let Some(k) = keys {
            let _ = k.join();
        }
    })
}

/// 端末からの停止（パッドが圏外になったときの予備）。速度は触らない。
fn spawn_quit_keys(quit: Arc<AtomicBool>) -> Option<std::thread::JoinHandle<()>> {
    use crossterm::event::{self, Event, KeyCode as K, KeyModifiers};
    use crossterm::terminal::{disable_raw_mode, enable_raw_mode};
    if let Err(e) = enable_raw_mode() {
        eprintln!("policy: 端末のキーは使えません（{e}）。停止はゲームパッドの終了ボタンだけです");
        return None;
    }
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

/// `namiashi-run gamepad [--gamepad-device D] [--gamepad-map M]`: 入力の表示だけ。
/// **プロファイルもシリアルポートも開かない**（モータには触れない）。Ctrl-C で終わる。
pub(crate) fn monitor(args: &[String]) -> Result<(), String> {
    let (mut want, mut map) = (None, Map::parse("switch")?);
    let mut it = args.iter();
    while let Some(a) = it.next() {
        let mut val = || it.next().ok_or_else(|| format!("{a} に値がありません"));
        match a.as_str() {
            "--gamepad-device" => want = Some(val()?.clone()),
            "--gamepad-map" => map = Map::parse(val()?)?,
            _ => {
                return Err("usage: namiashi-run gamepad [--gamepad-device /dev/input/eventN|名前の一部] \
                            [--gamepad-map switch|xbox|vx=-ABS_Y,...]"
                    .into())
            }
        }
    }
    let list = match want.as_deref() {
        Some(p) if p.starts_with('/') => vec![(p.to_string(), Device::open(p).map_err(|e| format!("{p}: {e}"))?)],
        w => candidates(w),
    };
    for (p, d) in &list {
        let id = d.input_id();
        println!("{p}  {:?}  {:04x}:{:04x} {:?}", d.name().unwrap_or("?"), id.vendor(), id.product(), id.bus_type());
    }
    let (path, dev) = list.into_iter().next().ok_or(
        "ゲームパッドが見えません（接続と、/dev/input の読み取り権限 = input グループを確認）",
    )?;
    println!("→ {path} を表示します（Ctrl-C で終了）");
    for (c, i) in dev.get_absinfo().map_err(|e| e.to_string())? {
        println!("  軸 {c:?}: {}..{}（いま {}）", i.minimum(), i.maximum(), i.value());
    }
    if let Some(k) = dev.supported_keys() {
        println!("  ボタン: {:?}", k.iter().collect::<Vec<_>>());
    }
    let miss = map.missing(&dev);
    if !miss.is_empty() {
        println!("  ⚠ 今の割り当てのうち、このパッドに無いもの: {}", miss.join(", "));
    }
    let mut pad = Pad::wrap(&path, dev, map)?;
    let mut last = None;
    loop {
        match pad.dev.fetch_events() {
            Ok(ev) => {
                for e in ev {
                    match e.destructure() {
                        EventSummary::Key(_, k, v) => println!("ボタン {k:?} = {v}"),
                        EventSummary::AbsoluteAxis(_, c, v) => println!("軸 {c:?} = {v}"),
                        _ => {}
                    }
                }
            }
            Err(e) if matches!(e.kind(), io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted) => {}
            Err(e) => return Err(format!("切断: {e}")),
        }
        let f = pad.poll().map_err(|e| format!("切断: {e}"))?;
        if last != Some(f) {
            println!(
                "    → vx {:+.2}  vy {:+.2}  wz {:+.2}  許可 {}  終了 {}",
                f.axes[0], f.axes[1], f.axes[2], f.enable, f.quit
            );
            last = Some(f);
        }
        std::thread::sleep(Duration::from_millis(50));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;

    fn clamp() -> CmdClamp {
        Arc::new(|c| [c[0].clamp(-0.1, 0.2), c[1].clamp(-0.3, 0.3), c[2].clamp(-0.5, 0.5)])
    }
    fn frame(axes: [f64; 3], enable: bool) -> Frame {
        Frame { axes, enable, quit: false }
    }

    #[test]
    fn normalize_center_ends_deadband() {
        for (lo, hi) in [(0, 65535), (-32768, 32767), (0, 255)] {
            assert_eq!(normalize(lo, lo, hi), -1.0);
            assert_eq!(normalize(hi, lo, hi), 1.0);
            assert_eq!(normalize(((lo as i64 + hi as i64) / 2) as i32, lo, hi), 0.0);
        }
        assert_eq!(normalize(110, 0, 200), 0.0); // 10 % は不感帯の中
        let just_out = normalize(113, 0, 200);
        assert!(just_out > 0.0 && just_out < 0.02, "不感帯の縁で跳ばない: {just_out}");
        assert_eq!(normalize(5, 0, 0), 0.0);
    }

    #[test]
    fn map_specs() {
        let m = Map::parse("switch").unwrap();
        assert_eq!(m.axes[0], (AbsoluteAxisCode::ABS_Y, -1.0));
        assert_eq!((m.enable, m.quit), (KeyCode::BTN_TL, KeyCode::BTN_TR2));
        assert_eq!(Map::parse("xbox").unwrap().quit, KeyCode::BTN_START);
        let m = Map::parse("wz=ABS_Z,enable=BTN_WEST").unwrap();
        assert_eq!(m.axes[2], (AbsoluteAxisCode::ABS_Z, 1.0));
        assert_eq!(m.enable, KeyCode::BTN_WEST);
        for bad in ["", "vx", "vx=ABS_NOPE", "foo=ABS_X", "enable=BTN_TL,quit=BTN_TL"] {
            assert!(Map::parse(bad).is_err(), "{bad:?}");
        }
    }

    #[test]
    fn proportional_and_clamped() {
        let (mut g, c) = (Gate::default(), clamp());
        g.command(&frame([0.0; 3], false), &c);
        assert_eq!(g.command(&frame([1.0, -1.0, 1.0], true), &c), [0.2, -0.3, 0.5]);
        assert_eq!(g.command(&frame([0.5, 0.0, -0.5], true), &c), [0.1, 0.0, -0.25]);
        // 後退は後退側の上限が基準
        assert_eq!(g.command(&frame([-1.0, 0.0, 0.0], true), &c), [-0.1, 0.0, 0.0]);
        assert_eq!(g.command(&frame([0.0; 3], true), &c), [0.0; 3]);
        assert_eq!(g.command(&frame([1.0; 3], false), &c), [0.0; 3]);
    }

    #[test]
    fn enable_must_be_released_once_after_connect() {
        let (mut g, c) = (Gate::default(), clamp());
        assert_eq!(g.command(&frame([1.0; 3], true), &c), [0.0; 3]);
        g.command(&frame([1.0; 3], false), &c);
        assert_ne!(g.command(&frame([1.0; 3], true), &c), [0.0; 3]);
    }

    /// 台本どおりに返す入力。返す直前に共有指令の値を記録する。
    struct Script {
        steps: VecDeque<io::Result<Frame>>,
        cmd: Arc<Mutex<[f64; 3]>>,
        seen: Arc<Mutex<Vec<[f64; 3]>>>,
    }
    impl Source for Script {
        fn poll(&mut self) -> io::Result<Frame> {
            self.seen.lock().unwrap().push(*self.cmd.lock().unwrap());
            self.steps.pop_front().expect("台本切れ")
        }
    }

    #[test]
    fn disconnect_zeroes_and_reconnect_needs_release() {
        let cmd = Arc::new(Mutex::new([0.0; 3]));
        let seen = Arc::new(Mutex::new(Vec::new()));
        let script = |steps: Vec<io::Result<Frame>>| Script { steps: steps.into(), cmd: cmd.clone(), seen: seen.clone() };
        let go = || Ok(frame([1.0, 0.0, 0.0], true));
        let first = script(vec![
            Ok(frame([0.0; 3], false)),
            go(),
            go(), // 同じ状態が続いても（= 無操作）切断扱いしない
            Err(io::Error::from_raw_os_error(19)), // ENODEV
        ]);
        let mut second = Some(script(vec![
            go(), // 押したまま再接続 → 0
            Ok(frame([0.0; 3], false)),
            go(),
            Ok(Frame { quit: true, ..frame([1.0, 0.0, 0.0], true) }),
        ]));
        let quit = AtomicBool::new(false);
        let (at_reopen, mut tries) = (Arc::new(Mutex::new([9.0; 3])), 0);
        let reopen = || {
            *at_reopen.lock().unwrap() = *cmd.lock().unwrap();
            tries += 1;
            if tries < 3 { None } else { second.take() }
        };
        run_loop(first, reopen, cmd.clone(), &quit, &clamp(), (Duration::ZERO, Duration::ZERO));
        assert!(quit.load(Ordering::Relaxed));
        assert_eq!(*at_reopen.lock().unwrap(), [0.0; 3]);
        let z = [0.0; 3];
        let v = [0.2, 0.0, 0.0];
        assert_eq!(*seen.lock().unwrap(), vec![z, z, v, v, z, z, z, v]);
        assert_eq!(*cmd.lock().unwrap(), z, "終了時は 0");
    }

    #[test]
    fn panic_in_source_zeroes() {
        let cmd = Arc::new(Mutex::new([0.0; 3]));
        let s = Script {
            steps: vec![Ok(frame([0.0; 3], false)), Ok(frame([1.0; 3], true))].into(),
            cmd: cmd.clone(),
            seen: Arc::default(),
        };
        let c2 = cmd.clone();
        let r = std::thread::spawn(move || {
            run_loop(s, || None, c2, &AtomicBool::new(false), &clamp(), (Duration::ZERO, Duration::ZERO))
        })
        .join();
        assert!(r.is_err());
        assert_eq!(*cmd.lock().unwrap_or_else(|e| e.into_inner()), [0.0; 3]);
    }
}
