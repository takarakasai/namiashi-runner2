//! ゲームパッド操縦（Linux evdev、`policy --gamepad`）と、割り当ての確認表示（`namiashi-run gamepad`）。
//!
//! ここは許可ボタンを通した速度を [`PadOut`] に書くまで。S.BUS との調停は `operator.rs`。
//!
//! 安全の決まり:
//! - **許可ボタンを押している間だけ**速度を出す。離す・スティックを戻すと 0。
//! - つないだ直後と再接続の直後は、許可ボタンが**離れていて、スティックが中央にある**のを一度見るまで
//!   速度を出さない。
//! - 立つのは許可ボタン + stand を押し続けたとき、relax はいつでも（許可ボタンなしで）効く。
//! - 読み取り失敗（切断）で 0 にして、同じパッドが戻るのを待つ。
//! - スレッドがどう終わっても 0 に戻す（[`ZeroOnDrop`]）。
//! - evdev は無操作だとイベントが来ないので、本体の「来ない」は切断と見なせない。一方 Bluetooth の電源断・
//!   圏外では、カーネルがデバイスを消すまで約 20 秒、**許可ボタンが押されたまま残る**（8BitDo Ultimate 2C で実測）。
//!   そこで hid-nintendo が作る `… (IMU)` デバイス（常に流れ続ける）を心拍に使い、[`HEARTBEAT`] 途絶えたら
//!   切断として扱う。専用ドライバの無いパッド（SBC の DualSense）は、代わりに Bluetooth アダプタの ACL 受信数が
//!   増え続けることを見る（[`hci`]）。どちらも使えない Bluetooth パッドは操縦に使わせない。

use std::io;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use evdev::{AbsoluteAxisCode, BusType, Device, EventSummary, KeyCode};

use crate::policy::CmdClamp;

/// スティック中央の不感帯（片側、フルスケール比）。
const DEADBAND: f64 = 0.12;
const POLL: Duration = Duration::from_millis(10);
const REOPEN: Duration = Duration::from_millis(500);
/// 心拍がこれだけ途絶えたら切断とみなす（正常時は毎秒 60〜100 回）。
const HEARTBEAT: Duration = Duration::from_millis(300);

/// Switch モードを標準 HID として見たときの並び（B A Y X L R ZL ZR − ＋ …）からの**推定**。実物で未確認。
const MAP_SWITCH: &str = "vx=-ABS_Y,vy=-ABS_X,wz=-ABS_RX,h=-ABS_RY,enable=BTN_TL,quit=BTN_TR2,stand=BTN_NORTH,relax=BTN_EAST";
/// Xbox 系の並び（xpad ドライバ・hid-nintendo など）。enable = L1、quit = START / ＋。
const MAP_XBOX: &str = "vx=-ABS_Y,vy=-ABS_X,wz=-ABS_RX,h=-ABS_RY,enable=BTN_TL,quit=BTN_START,stand=BTN_NORTH,relax=BTN_EAST";

/// DualSense を hid-generic で見たときの並び（hid-playstation 無し）。enable = L1、swap = L2、pose = R1、quit = OPTIONS、
/// stand = △、relax = ○、wave = □、next = ×、model = R2（ボタンは □ × ○ △ L1 R1 L2 R2 … の順に BTN_SOUTH から並ぶ）。
const MAP_DUALSENSE: &str = "vx=-ABS_Y,vy=-ABS_Z,wz=-ABS_X,h=-ABS_RZ,enable=BTN_WEST,swap=BTN_TL,pose=BTN_Z,wave=BTN_SOUTH,next=BTN_EAST,model=BTN_TR,quit=BTN_TR2,stand=BTN_NORTH,relax=BTN_C";

/// 軸とボタンの割り当て。軸は (コード, 向き)。
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Map {
    /// vx, vy, wz, 高さ
    axes: [(AbsoluteAxisCode, f64); 4],
    enable: KeyCode,
    /// 許可ボタンの代わりに押すと、横と旋回のスティックを入れ替えて動く。
    swap: Option<KeyCode>,
    /// 許可ボタンの代わりに押すと、前後と旋回のスティックで胴体を傾ける（速度は 0）。離すとその傾きのまま。
    pose: Option<KeyCode>,
    /// 許可ボタンと一緒に押すと、手を振る / 次の方策へ切り替える（`--wave` / `--also`）。
    wave: Option<KeyCode>,
    next: Option<KeyCode>,
    /// 許可ボタンと一緒に押すと、方策とモデルベースの歩行を切り替える（`--mbc`）。
    model: Option<KeyCode>,
    quit: KeyCode,
    stand: KeyCode,
    relax: KeyCode,
}

impl Map {
    /// `switch` / `xbox` / `vx=-ABS_Y,enable=BTN_TL,...`（書いた項目だけ `switch` から差し替え）。
    pub(crate) fn parse(spec: &str) -> Result<Self, String> {
        match spec {
            "switch" => return Self::parse(MAP_SWITCH),
            "xbox" => return Self::parse(MAP_XBOX),
            "dualsense" => return Self::parse(MAP_DUALSENSE),
            _ => {}
        }
        let mut m = Self {
            axes: [
                (AbsoluteAxisCode::ABS_Y, -1.0),
                (AbsoluteAxisCode::ABS_X, -1.0),
                (AbsoluteAxisCode::ABS_RX, -1.0),
                (AbsoluteAxisCode::ABS_RY, -1.0),
            ],
            enable: KeyCode::BTN_TL,
            swap: None,
            pose: None,
            wave: None,
            next: None,
            model: None,
            quit: KeyCode::BTN_TR2,
            stand: KeyCode::BTN_NORTH,
            relax: KeyCode::BTN_EAST,
        };
        for item in spec.split(',') {
            let (k, v) = item
                .split_once('=')
                .ok_or_else(|| format!("--gamepad-map: {item:?} は 名前=コード の形ではありません（switch / xbox / dualsense も可）"))?;
            let key = |v: &str| v.parse::<KeyCode>().map_err(|_| format!("--gamepad-map: 知らないボタン {v:?}"));
            let i = match k.trim() {
                "vx" => 0,
                "vy" => 1,
                "wz" => 2,
                "h" => 3,
                "enable" => {
                    m.enable = key(v.trim())?;
                    continue;
                }
                "swap" => {
                    m.swap = Some(key(v.trim())?);
                    continue;
                }
                "pose" => {
                    m.pose = Some(key(v.trim())?);
                    continue;
                }
                "wave" => {
                    m.wave = Some(key(v.trim())?);
                    continue;
                }
                "next" => {
                    m.next = Some(key(v.trim())?);
                    continue;
                }
                "model" => {
                    m.model = Some(key(v.trim())?);
                    continue;
                }
                "quit" => {
                    m.quit = key(v.trim())?;
                    continue;
                }
                "stand" => {
                    m.stand = key(v.trim())?;
                    continue;
                }
                "relax" => {
                    m.relax = key(v.trim())?;
                    continue;
                }
                other => return Err(format!("--gamepad-map: 知らない項目 {other:?}（vx vy wz h enable swap pose wave next model quit stand relax）")),
            };
            let v = v.trim();
            let (sign, name) = v.strip_prefix('-').map_or((1.0, v), |n| (-1.0, n));
            let code = name.parse().map_err(|_| format!("--gamepad-map: 知らない軸 {name:?}"))?;
            m.axes[i] = (code, sign);
        }
        let keys = m.keys();
        if (1..keys.len()).any(|i| keys[..i].contains(&keys[i])) {
            return Err("--gamepad-map: enable / swap / pose / wave / next / model / quit / stand / relax に同じボタンがあります".into());
        }
        Ok(m)
    }

    fn keys(&self) -> Vec<KeyCode> {
        [self.enable, self.quit, self.stand, self.relax].into_iter().chain(self.swap).chain(self.pose).chain(self.wave).chain(self.next).chain(self.model).collect()
    }

    /// 押されているボタンから、動いてよいかと、スティックの割り当て（入れ替えボタンが優先）。
    fn steer(&self, mut axes: [f64; 4], held: impl Fn(KeyCode) -> bool) -> ([f64; 4], bool) {
        let swap = self.swap.is_some_and(&held);
        if swap {
            axes.swap(1, 2);
        }
        (axes, swap || held(self.enable))
    }

    /// デバイスに無いコードの名前。
    fn missing(&self, d: &Device) -> Vec<String> {
        let mut out = Vec::new();
        for (c, _) in self.axes {
            if !d.supported_absolute_axes().is_some_and(|s| s.contains(c)) {
                out.push(format!("{c:?}"));
            }
        }
        for k in self.keys() {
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

/// ある時点の入力。`axes` は割り当てと向きを当てた vx, vy, wz, 高さ（−1..1）。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Frame {
    axes: [f64; 4],
    enable: bool,
    /// 胴体を傾けるボタン（`enable` も立てる）。
    pose: bool,
    wave: bool,
    next: bool,
    model: bool,
    quit: bool,
    stand: bool,
    /// relax が新しく押された。
    relax: bool,
}

/// 制御ループへ渡す値。`cmd` は許可ボタンとクランプを通した後の速度。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct PadOut {
    pub cmd: [f64; 3],
    /// 許可ボタンが押されている（切断中は false）。
    pub enable: bool,
    /// 許可ボタンと stand が一緒に押されている。
    pub stand: bool,
    /// 高さのスティック（−1..1）。許可ボタンを離している間は `None`（= 今の高さのまま）。
    pub height: Option<f64>,
    /// 胴体の傾き（ロール = 右が下がる、ピッチ = 前が下がる、−1..1）。傾けるボタンを離している間は `None`（= 今の傾きのまま）。
    pub tilt: Option<[f64; 2]>,
    /// 許可ボタンと一緒に、手を振る / 次の方策のボタンが押されている。
    pub wave: bool,
    pub next: bool,
    pub model: bool,
}

/// 許可ボタンの状態機械。
#[derive(Default)]
struct Gate {
    /// 接続後に、許可ボタンが離れていて全軸が中央にあるのを見た。
    armed: bool,
}

impl Gate {
    fn command(&mut self, f: &Frame, clamp: &CmdClamp) -> [f64; 3] {
        if !f.enable {
            // 最初の入力が届くまでカーネルの軸の値は 0。範囲が 0..65535 のパッドでは「端まで倒した」に
            // 見えるので、全軸が中央にあるのも見てから有効にする。
            self.armed |= f.axes == [0.0; 4];
            return [0.0; 3];
        }
        if !self.armed || f.pose {
            return [0.0; 3];
        }
        let [x, y, w, _] = f.axes;
        crate::operator::scale([x, y, w], clamp)
    }

    fn output(&mut self, f: &Frame, clamp: &CmdClamp) -> PadOut {
        let cmd = self.command(f, clamp);
        let on = f.enable && self.armed;
        PadOut { cmd, enable: f.enable, stand: on && f.stand, height: on.then_some(f.axes[3]), tilt: (on && f.pose).then_some([-f.axes[2], f.axes[0]]), wave: on && f.wave, next: on && f.next, model: on && f.model }
    }
}

/// 心拍のもと。
enum Pulse {
    /// 常に流れ続ける `… (IMU)` デバイス。
    Imu(Device),
    /// アダプタの ACL 受信数（パッドが唯一の接続のときだけ使える）。
    Hci { link: hci::Link, rx: u32 },
}

/// 常に流れるデータの最終受信時刻。
struct Heartbeat {
    pulse: Pulse,
    last: Instant,
}

impl Heartbeat {
    fn find(pad: &Device) -> Option<Self> {
        let (name, uniq) = identity(pad);
        if uniq.is_empty() {
            return None;
        }
        let want = (format!("{name} (IMU)"), uniq.clone());
        let pulse = match evdev::enumerate().find(|(_, d)| identity(d) == want) {
            Some((_, dev)) => {
                dev.set_nonblocking(true).ok()?;
                Pulse::Imu(dev)
            }
            None if pad.input_id().bus_type() == BusType::BUS_BLUETOOTH => {
                let link = hci::Link::open(pad.physical_path()?, &uniq)?;
                let rx = link.acl_rx().ok()?;
                Pulse::Hci { link, rx }
            }
            None => return None,
        };
        Some(Self { pulse, last: Instant::now() })
    }

    /// 新しいデータが来ていれば時刻を更新する。
    fn drain(&mut self) -> io::Result<bool> {
        let any = match &mut self.pulse {
            Pulse::Imu(dev) => match dev.fetch_events() {
                Ok(ev) => ev.count() > 0,
                Err(e) if matches!(e.kind(), io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted) => false,
                Err(e) => return Err(e),
            },
            Pulse::Hci { link, rx } => {
                let now = link.acl_rx()?;
                std::mem::replace(rx, now) != now
            }
        };
        if any {
            self.last = Instant::now();
        }
        Ok(any)
    }

    /// 開いた後に**新しい**データが届くのを待つ。
    fn wait(&mut self, limit: Duration) -> bool {
        let t = Instant::now();
        while t.elapsed() < limit {
            if self.drain().unwrap_or(false) {
                return true;
            }
            std::thread::sleep(POLL);
        }
        false
    }

    fn kind(&self) -> &'static str {
        match self.pulse {
            Pulse::Imu(_) => "IMU",
            Pulse::Hci { .. } => "Bluetooth 受信数",
        }
    }
}

/// `hciconfig` と同じ ioctl でアダプタの統計を読む（root 不要）。
mod hci {
    use std::io;
    use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};

    const GET_DEV_INFO: u32 = 0x8004_48d3; // _IOR('H', 211, int)
    const GET_CONN_LIST: u32 = 0x8004_48d4; // _IOR('H', 212, int)
    const ACL_LINK: u8 = 1;
    const MAX_CONN: usize = 8;

    pub(super) struct Link {
        fd: OwnedFd,
        dev: u16,
        pad: [u8; 6],
    }

    /// `aa:bb:…` → カーネルの並び（逆順）。
    pub(super) fn bdaddr(s: &str) -> Option<[u8; 6]> {
        let mut out = [0; 6];
        let mut n = 0;
        for (i, p) in s.split(':').enumerate() {
            *out.get_mut(5usize.checked_sub(i)?)? = u8::from_str_radix(p, 16).ok()?;
            n += 1;
        }
        (n == 6).then_some(out)
    }

    impl Link {
        pub(super) fn open(adapter: &str, pad: &str) -> Option<Self> {
            let (adapter, pad) = (bdaddr(adapter)?, bdaddr(pad)?);
            // SAFETY: plain socket(2); the fd is owned right away.
            let fd = unsafe {
                let fd = libc::socket(libc::AF_BLUETOOTH, libc::SOCK_RAW | libc::SOCK_CLOEXEC, 1);
                if fd < 0 {
                    return None;
                }
                OwnedFd::from_raw_fd(fd)
            };
            let mut l = Self { fd, dev: 0, pad };
            for dev in 0..8 {
                l.dev = dev;
                if l.info().is_ok_and(|b| b[10..16] == adapter) {
                    return Some(l);
                }
            }
            None
        }

        fn ioctl(&self, req: u32, buf: &mut [u8]) -> io::Result<()> {
            // SAFETY: callers pass buffers at least as large as the kernel writes for `req`.
            let r = unsafe { libc::ioctl(self.fd.as_raw_fd(), req as _, buf.as_mut_ptr()) };
            if r < 0 { Err(io::Error::last_os_error()) } else { Ok(()) }
        }

        /// `struct hci_dev_info`（92 バイト）。
        fn info(&self) -> io::Result<[u8; 128]> {
            let mut b = [0u8; 128];
            b[..2].copy_from_slice(&self.dev.to_ne_bytes());
            self.ioctl(GET_DEV_INFO, &mut b)?;
            Ok(b)
        }

        /// ACL 受信数。ほかの機器もつながっていると、どちらのデータか分からないのでエラー。
        pub(super) fn acl_rx(&self) -> io::Result<u32> {
            let mut b = [0u8; 4 + 16 * MAX_CONN];
            b[..2].copy_from_slice(&self.dev.to_ne_bytes());
            b[2..4].copy_from_slice(&(MAX_CONN as u16).to_ne_bytes());
            self.ioctl(GET_CONN_LIST, &mut b)?;
            let n = (u16::from_ne_bytes([b[2], b[3]]) as usize).min(MAX_CONN);
            let c = &b[4..20];
            if n != 1 || c[2..8] != self.pad || c[8] != ACL_LINK {
                return Err(io::Error::other(format!("Bluetooth の接続がパッド 1 台だけではありません（{n} 台）")));
            }
            let i = self.info()?;
            Ok(u32::from_ne_bytes([i[72], i[73], i[74], i[75]]))
        }
    }
}

fn check_alive(since_last: Duration) -> io::Result<()> {
    if since_last > HEARTBEAT {
        return Err(io::Error::new(io::ErrorKind::TimedOut, "データが途絶えました"));
    }
    Ok(())
}

trait Source {
    fn poll(&mut self) -> io::Result<Frame>;
}

pub(crate) struct Pad {
    dev: Device,
    heartbeat: Option<Heartbeat>,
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
        let mut pad = found.pop().ok_or(
            "ゲームパッドが見つかりません（接続・/dev/input の読み取り権限（input グループ）・割り当てを確認。\
             `namiashi-run gamepad` で見えているものを表示します）",
        )?;
        let miss = pad.map.missing(&pad.dev);
        if !miss.is_empty() {
            return Err(format!("{} に {} がありません。--gamepad-map で割り当てを直してください", pad.label, miss.join(", ")));
        }
        let silent = pad.heartbeat.as_mut().is_some_and(|h| !h.wait(Duration::from_secs(1)));
        match pad.heartbeat {
            _ if silent => {
                return Err(format!("{}: つながっていますがデータが届いていません。つなぎ直してください", pad.label))
            }
            None if pad.dev.input_id().bus_type() == BusType::BUS_BLUETOOTH => {
                return Err(format!(
                    "{}: 切断をすぐ検出する手段がありません（ほかの Bluetooth 機器を外す。input グループも確認）。\
                     このままでは切断後も約 20 秒動き続けるため、操縦には使えません",
                    pad.label
                ))
            }
            _ => {}
        }
        Ok(pad)
    }

    fn wrap(path: &str, dev: Device, map: Map) -> Result<Self, String> {
        dev.set_nonblocking(true).map_err(|e| format!("ゲームパッド {path}: {e}"))?;
        let id = identity(&dev);
        let heartbeat = Heartbeat::find(&dev);
        Ok(Self { label: format!("{:?} ({path})", id.0), dev, heartbeat, map, id })
    }

    /// 同じパッドが戻っていれば開き直す（event 番号は変わり得るので名前と固有 ID で探す）。
    fn reopen(id: &(String, String), map: &Map) -> Option<Self> {
        candidates(None)
            .into_iter()
            .filter(|(_, d)| identity(d) == *id)
            .filter_map(|(p, d)| Self::wrap(&p, d, map.clone()).ok())
            .filter(|p| p.map.missing(&p.dev).is_empty())
            // 電源断の直後はデバイスだけ残っているので、データが来るまで「戻った」としない。
            .find_map(|mut p| match p.heartbeat.as_mut() {
                Some(h) => h.wait(HEARTBEAT).then_some(p),
                None => (p.dev.input_id().bus_type() != BusType::BUS_BLUETOOTH).then_some(p),
            })
    }
}

impl Source for Pad {
    fn poll(&mut self) -> io::Result<Frame> {
        if let Some(h) = self.heartbeat.as_mut() {
            h.drain()?;
            check_alive(h.last.elapsed())?;
        }
        // イベントは「短く押された終了ボタン」を拾うためだけに使い、状態はカーネルに直接聞く
        // （取りこぼし SYN_DROPPED があってもずれない）。
        let (mut quit, mut relax) = (false, false);
        match self.dev.fetch_events() {
            Ok(ev) => {
                for e in ev {
                    if let EventSummary::Key(_, k, 1) = e.destructure() {
                        quit |= k == self.map.quit;
                        relax |= k == self.map.relax;
                    }
                }
            }
            Err(e) if matches!(e.kind(), io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted) => {}
            Err(e) => return Err(e),
        }
        let keys = self.dev.get_key_state()?;
        let abs = self.dev.get_abs_state()?;
        let axes = self.map.axes.map(|(c, sign)| {
            let a = abs[c.0 as usize];
            sign * normalize(a.value, a.minimum, a.maximum)
        });
        let pose = self.map.pose.is_some_and(|k| keys.contains(k));
        let (axes, enable) = if pose { (axes, true) } else { self.map.steer(axes, |k| keys.contains(k)) };
        Ok(Frame {
            axes,
            enable,
            pose,
            wave: self.map.wave.is_some_and(|k| keys.contains(k)),
            next: self.map.next.is_some_and(|k| keys.contains(k)),
            model: self.map.model.is_some_and(|k| keys.contains(k)),
            quit: quit || keys.contains(self.map.quit),
            stand: keys.contains(self.map.stand),
            relax,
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

fn set(out: &Mutex<PadOut>, v: PadOut) {
    *out.lock().unwrap_or_else(|e| e.into_inner()) = v;
}

/// スレッドが終わる（panic も含む）ときに速度を 0 に戻す。
struct ZeroOnDrop(Arc<Mutex<PadOut>>);

impl Drop for ZeroOnDrop {
    fn drop(&mut self) {
        set(&self.0, PadOut::default());
    }
}

fn run_loop<S: Source>(
    mut src: Option<S>,
    mut reopen: impl FnMut() -> Option<S>,
    out: Arc<Mutex<PadOut>>,
    relax: &AtomicU32,
    quit: &AtomicBool,
    clamp: &CmdClamp,
    (poll, retry): (Duration, Duration),
) {
    let _zero = ZeroOnDrop(out.clone());
    let mut gate = Gate::default();
    while !quit.load(Ordering::Relaxed) {
        let Some(s) = src.as_mut() else {
            src = reopen();
            if src.is_some() {
                gate = Gate::default();
                eprintln!("\r\npolicy: ゲームパッドがつながりました（許可ボタンを一度離すと効きます）\r");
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
                if f.relax {
                    relax.fetch_add(1, Ordering::Relaxed);
                }
                set(&out, gate.output(&f, clamp));
                std::thread::sleep(poll);
            }
            Err(e) => {
                set(&out, PadOut::default());
                src = None;
                eprintln!("\r\npolicy: ゲームパッドが切れました（{e}）。速度 0 にして再接続を待ちます\r");
            }
        }
    }
}

/// どのパッドを使うか。`pad` が無ければ、つながるのを待って使い始める。
pub(crate) struct PadStart {
    pub pad: Option<Pad>,
    pub want: Option<String>,
    pub map: Map,
}

pub(crate) fn spawn(
    start: PadStart,
    out: Arc<Mutex<PadOut>>,
    relax: Arc<AtomicU32>,
    quit: Arc<AtomicBool>,
    clamp: CmdClamp,
) -> std::thread::JoinHandle<()> {
    let PadStart { pad, want, map } = start;
    eprintln!(
        "policy: ゲームパッド {} — {:?} を押している間だけ動く{}、{:?} = ブレーキで沈めて脱力、{:?} = 終了（伏せて脱力）\r",
        pad.as_ref().map_or("（接続待ち）", |p| p.label.as_str()),
        map.enable,
        map.swap.map_or(String::new(), |k| format!("（{k:?} なら横と旋回を入れ替え）")),
        map.relax,
        map.quit
    );
    let mut id = pad.as_ref().map(|p| p.id.clone());
    std::thread::spawn(move || {
        let reopen = || match &id {
            Some(id) => Pad::reopen(id, &map),
            None => {
                let p = Pad::open(want.as_deref(), map.clone()).ok()?;
                id = Some(p.id.clone());
                Some(p)
            }
        };
        run_loop(pad, reopen, out, &relax, &quit, &clamp, (POLL, REOPEN));
    })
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
                            [--gamepad-map switch|xbox|dualsense|vx=-ABS_Y,...]"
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
    match pad.heartbeat.as_mut() {
        Some(h) => {
            if !h.wait(Duration::from_secs(1)) {
                return Err("つながっていますがデータが届いていません。つなぎ直してください".into());
            }
            println!("  心拍: あり（{}、{} ms 途絶えたら切断扱い）", h.kind(), HEARTBEAT.as_millis());
        }
        None => println!("  ⚠ 心拍: なし（Bluetooth では操縦に使えません）"),
    }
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
                "    → vx {:+.2}  vy {:+.2}  wz {:+.2}  高さ {:+.2}  許可 {}  傾ける {}  立つ {}  沈む {}  終了 {}",
                f.axes[0], f.axes[1], f.axes[2], f.axes[3], f.enable, f.pose, f.stand, f.relax, f.quit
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
    fn frame([x, y, w]: [f64; 3], enable: bool) -> Frame {
        Frame { axes: [x, y, w, 0.0], enable, ..Default::default() }
    }

    #[test]
    fn stand_and_height_need_the_enable_button() {
        let (mut g, c) = (Gate::default(), clamp());
        let f = |enable, h| Frame { axes: [0.0, 0.0, 0.0, h], enable, stand: true, ..Default::default() };
        assert_eq!(g.output(&f(true, 0.0), &c), PadOut { enable: true, ..Default::default() }, "接続直後は効かない");
        assert_eq!(g.output(&f(false, 0.0), &c), PadOut::default());
        assert_eq!(g.output(&f(true, -1.0), &c), PadOut { enable: true, stand: true, height: Some(-1.0), ..Default::default() });
        assert_eq!(g.output(&f(false, -1.0), &c), PadOut::default(), "離したら高さは動かさない");
    }

    #[test]
    fn pose_button_tilts_without_driving() {
        let (mut g, c) = (Gate::default(), clamp());
        let f = |pose, x, w| Frame { axes: [x, 0.0, w, 0.0], enable: pose, pose, ..Default::default() };
        assert_eq!(g.output(&f(true, 1.0, 0.0), &c).tilt, None, "接続直後は効かない");
        g.output(&f(false, 0.0, 0.0), &c);
        // 前へ倒す = 前が下がる、左（旋回 +）へ倒す = 左が下がる
        let o = g.output(&f(true, 1.0, 0.5), &c);
        assert_eq!((o.cmd, o.tilt), ([0.0; 3], Some([-0.5, 1.0])));
        assert_eq!(g.output(&f(false, 1.0, 0.5), &c).tilt, None, "離したら今の傾きのまま");
    }

    #[test]
    fn dualsense_map_is_complete() {
        let m = Map::parse("dualsense").unwrap();
        use AbsoluteAxisCode as A;
        // 左スティック = 前後・旋回、右スティック = 横・高さ
        assert_eq!(m.axes, [(A::ABS_Y, -1.0), (A::ABS_Z, -1.0), (A::ABS_X, -1.0), (A::ABS_RZ, -1.0)]);
        assert_eq!(m.keys(), [KeyCode::BTN_WEST, KeyCode::BTN_TR2, KeyCode::BTN_NORTH, KeyCode::BTN_C, KeyCode::BTN_TL, KeyCode::BTN_Z, KeyCode::BTN_SOUTH, KeyCode::BTN_EAST, KeyCode::BTN_TR]);
    }

    #[test]
    fn swap_button_enables_and_exchanges_sideways_and_turning() {
        let m = Map::parse("dualsense").unwrap();
        let (l1, l2, ax) = (KeyCode::BTN_WEST, KeyCode::BTN_TL, [0.1, 0.2, 0.3, 0.4]);
        let swapped = [0.1, 0.3, 0.2, 0.4];
        assert_eq!(m.steer(ax, |_| false), (ax, false));
        assert_eq!(m.steer(ax, |k| k == l1), (ax, true));
        assert_eq!(m.steer(ax, |k| k == l2), (swapped, true));
        assert_eq!(m.steer(ax, |k| k == l1 || k == l2), (swapped, true), "両方なら入れ替え");
        assert_eq!(Map::parse("xbox").unwrap().steer(ax, |k| k == l1), (ax, false), "xbox に入れ替えは無い");
        assert!(Map::parse("enable=BTN_TL,swap=BTN_TL").is_err());
    }


    #[test]
    fn bdaddr_is_reversed() {
        assert_eq!(hci::bdaddr("11:22:33:44:55:66"), Some([0x66, 0x55, 0x44, 0x33, 0x22, 0x11]));
        for bad in ["", "11:22", "11:22:33:44:55:66:00", "zz:22:33:44:55:66"] {
            assert_eq!(hci::bdaddr(bad), None, "{bad:?}");
        }
    }

    #[test]
    fn heartbeat_limit() {
        assert!(check_alive(Duration::from_millis(100)).is_ok());
        assert_eq!(check_alive(Duration::from_millis(301)).unwrap_err().kind(), io::ErrorKind::TimedOut);
    }

    #[test]
    fn gate_waits_for_centred_sticks_after_connect() {
        let clamp = clamp();
        let mut g = Gate::default();
        let f = |x: f64, enable| frame([x, 0.0, 0.0], enable);
        // Kernel reports raw 0 (= full deflection on 0..65535) until the first input report.
        g.command(&f(1.0, false), &clamp);
        assert_eq!(g.command(&f(1.0, true), &clamp), [0.0; 3]);
        g.command(&f(0.0, false), &clamp);
        assert!(g.command(&f(1.0, true), &clamp)[0] > 0.0);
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
        g.command(&frame([0.0; 3], false), &c);
        assert_ne!(g.command(&frame([1.0; 3], true), &c), [0.0; 3]);
    }

    /// 台本どおりに返す入力。返す直前に共有指令の値を記録する。
    struct Script {
        steps: VecDeque<io::Result<Frame>>,
        cmd: Arc<Mutex<PadOut>>,
        seen: Arc<Mutex<Vec<[f64; 3]>>>,
    }
    impl Source for Script {
        fn poll(&mut self) -> io::Result<Frame> {
            self.seen.lock().unwrap().push(self.cmd.lock().unwrap().cmd);
            self.steps.pop_front().expect("台本切れ")
        }
    }

    #[test]
    fn disconnect_zeroes_and_reconnect_needs_release() {
        let cmd = Arc::new(Mutex::new(PadOut::default()));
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
            *at_reopen.lock().unwrap() = cmd.lock().unwrap().cmd;
            tries += 1;
            if tries < 3 { None } else { second.take() }
        };
        run_loop(Some(first), reopen, cmd.clone(), &AtomicU32::new(0), &quit, &clamp(), (Duration::ZERO, Duration::ZERO));
        assert!(quit.load(Ordering::Relaxed));
        assert_eq!(*at_reopen.lock().unwrap(), [0.0; 3]);
        let z = [0.0; 3];
        let v = [0.2, 0.0, 0.0];
        assert_eq!(*seen.lock().unwrap(), vec![z, z, v, v, z, z, z, v]);
        assert_eq!(*cmd.lock().unwrap(), PadOut::default(), "終了時は 0");
    }

    #[test]
    fn panic_in_source_zeroes() {
        let cmd = Arc::new(Mutex::new(PadOut::default()));
        let s = Script {
            steps: vec![Ok(frame([0.0; 3], false)), Ok(frame([1.0; 3], true))].into(),
            cmd: cmd.clone(),
            seen: Arc::default(),
        };
        let c2 = cmd.clone();
        let r = std::thread::spawn(move || {
            run_loop(Some(s), || None, c2, &AtomicU32::new(0), &AtomicBool::new(false), &clamp(), (Duration::ZERO, Duration::ZERO))
        })
        .join();
        assert!(r.is_err());
        assert_eq!(*cmd.lock().unwrap_or_else(|e| e.into_inner()), PadOut::default());
    }
}
