//! 実機の姿勢をブラウザで見る（**読み取り専用。モータへの指令は一切送らない**）。
//!
//! `cargo run --release --example pose_web -- --robot robots/namiashi_lw1.toml --desc DIR [--port 8091] [--csv F]`
//! `--prone P` はプロファイル P の zero_pose_rad を伏せ姿勢として、今の姿勢とのずれも出す。ふだんは `scripts/pose_view.sh` で起動する。
//! `--demo` は実機に触れず合成データを流す。`--desc` は namiashi_description（LW1 のある版）。
//!
//! 関節角は `namiashi-run legs` と同じ `LegArray`（既定の `JointMode::Idle` = 状態読みだけ）、
//! 姿勢は IMU の生のジャイロ・加速度から Madgwick（IMU 版、地磁気なし）。ヨーは積分なのでドリフトする。
use misa_runner::misa_hal::{imu::ImuReader, legs::LegArray};
use misa_runner::AppConfig;
use std::io::{BufRead, BufReader, Write};
use std::net::{TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const LEGS: [&str; 4] = ["FL", "FR", "RL", "RR"];
const BETA: f64 = 0.05;
const MAX_CLIENTS: usize = 16;

struct Madgwick {
    q: [f64; 4],
    init: bool,
}
impl Madgwick {
    fn new() -> Self {
        Self { q: [1.0, 0.0, 0.0, 0.0], init: false }
    }
    /// g: rad/s、a: 任意単位（水平静止で +z）、dt: s
    fn update(&mut self, g: [f64; 3], a: [f64; 3], dt: f64) {
        let n = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
        let ok = n.is_finite() && n > 1e-6;
        if !self.init {
            if !ok {
                return;
            }
            // 収束待ちを避けるため、最初は加速度の傾きから始める。
            let (r, p) = (a[1].atan2(a[2]), (-a[0]).atan2((a[1] * a[1] + a[2] * a[2]).sqrt()));
            let (sr, cr) = (r / 2.0).sin_cos();
            let (sp, cp) = (p / 2.0).sin_cos();
            self.q = [cr * cp, sr * cp, cr * sp, -sr * sp];
            self.init = true;
            return;
        }
        let [w, x, y, z] = self.q;
        let mut d = [
            0.5 * (-x * g[0] - y * g[1] - z * g[2]),
            0.5 * (w * g[0] + y * g[2] - z * g[1]),
            0.5 * (w * g[1] - x * g[2] + z * g[0]),
            0.5 * (w * g[2] + x * g[1] - y * g[0]),
        ];
        if ok {
            let [ax, ay, az] = [a[0] / n, a[1] / n, a[2] / n];
            let f = [
                2.0 * (x * z - w * y) - ax,
                2.0 * (w * x + y * z) - ay,
                2.0 * (0.5 - x * x - y * y) - az,
            ];
            let s = [
                -2.0 * y * f[0] + 2.0 * x * f[1],
                2.0 * z * f[0] + 2.0 * w * f[1] - 4.0 * x * f[2],
                -2.0 * w * f[0] + 2.0 * z * f[1] - 4.0 * y * f[2],
                2.0 * x * f[0] + 2.0 * y * f[1],
            ];
            let m = s.iter().map(|v| v * v).sum::<f64>().sqrt();
            if m > 1e-9 {
                for i in 0..4 {
                    d[i] -= BETA * s[i] / m;
                }
            }
        }
        for i in 0..4 {
            self.q[i] += d[i] * dt;
        }
        let m = self.q.iter().map(|v| v * v).sum::<f64>().sqrt();
        self.q.iter_mut().for_each(|v| *v /= m);
    }
    fn rpy(&self) -> [f64; 3] {
        let [w, x, y, z] = self.q;
        [
            (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y)),
            (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin(),
            (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z)),
        ]
    }
}

struct Opt {
    robot: String,
    desc: PathBuf,
    port: u16,
    csv: Option<String>,
    prone: Option<String>,
    demo: bool,
}

fn opts() -> Result<Opt, String> {
    let mut o = Opt { robot: "robots/namiashi_lw1.toml".into(), desc: PathBuf::new(), port: 8091, csv: None, prone: None, demo: false };
    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        if a == "--demo" {
            o.demo = true;
            continue;
        }
        let v = it.next().ok_or(format!("{a} に値が要ります"))?;
        match a.as_str() {
            "--robot" => o.robot = v,
            "--desc" => o.desc = v.into(),
            "--port" => o.port = v.parse().map_err(|e| format!("--port: {e}"))?,
            "--csv" => o.csv = Some(v),
            "--prone" => o.prone = Some(v),
            _ => return Err(format!("知らない引数 {a}")),
        }
    }
    if !o.desc.join("urdf/namiashi_lw1.urdf").is_file() {
        return Err("--desc に urdf/namiashi_lw1.urdf のある namiashi_description を指定してください".into());
    }
    Ok(o)
}

fn main() {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info")).init();
    if let Err(e) = run() {
        eprintln!("エラー: {e}");
        std::process::exit(1);
    }
}

fn run() -> Result<(), String> {
    let o = opts()?;
    let cfg = AppConfig::load(&o.robot)?;
    let prone: Option<Vec<Vec<f64>>> = match &o.prone {
        Some(p) => {
            let c = AppConfig::load(p)?;
            let s = c.hardware.serial().map_err(|e| e.to_string())?;
            let leg = |l: &str| s.legs.bus.iter().find(|b| b.leg == l).map(|b| b.motors.iter().map(|m| m.zero_pose_rad).collect());
            Some(LEGS.iter().map(|l| leg(l)).collect::<Option<_>>().ok_or(format!("{p}: 脚が 4 本ありません"))?)
        }
        None => None,
    };
    let listener = TcpListener::bind(("0.0.0.0", o.port)).map_err(|e| format!("port {}: {e}", o.port))?;
    let latest = Arc::new(Mutex::new(String::from("{}")));
    let (l2, desc) = (latest.clone(), o.desc.clone());
    std::thread::spawn(move || serve(listener, l2, desc));
    println!("http://0.0.0.0:{}/ （読み取り専用。指令は送りません）", o.port);

    let mut csv = match &o.csv {
        Some(p) => {
            let mut f = std::io::BufWriter::new(std::fs::File::create(p).map_err(|e| format!("{p}: {e}"))?);
            let _ = write!(f, "t,roll,pitch,yaw");
            for l in LEGS {
                let _ = write!(f, ",{l}_hip,{l}_thigh,{l}_calf");
            }
            let _ = writeln!(f, ",fresh");
            Some(f)
        }
        None => None,
    };
    let hw = if o.demo {
        None
    } else {
        let s = cfg.hardware.serial().map_err(|e| e.to_string())?;
        let legs = LegArray::connect(s, &cfg.name).map_err(|e| e.to_string())?;
        let imu = ImuReader::connect(&s.imu).map_err(|e| e.to_string())?;
        Some((legs, imu))
    };

    let mut ahrs = Madgwick::new();
    let start = Instant::now();
    let mut last_stamp: Option<Instant> = None;
    let mut next = Instant::now();
    loop {
        std::thread::sleep(Duration::from_millis(1));
        if let Some((_, imu)) = &hw {
            if let Some(s) = imu.sample() {
                if last_stamp != Some(s.stamp) {
                    let dt = last_stamp.map_or(0.005, |p| s.stamp.duration_since(p).as_secs_f64()).min(0.1);
                    ahrs.update(s.gyro_rad_s, s.accel_m_s2, dt);
                    last_stamp = Some(s.stamp);
                }
            }
        }
        if Instant::now() < next {
            continue;
        }
        next = Instant::now() + Duration::from_millis(20);
        let t = start.elapsed().as_secs_f64();
        let v = match &hw {
            Some((legs, imu)) => {
                let st = legs.states();
                let buses: Vec<_> = legs.buses().iter().map(|b| (b.stats().rate_hz, b.stats().errors)).collect();
                let s = imu.sample();
                let fresh = s.is_some_and(|s| s.is_fresh(Duration::from_millis(200)));
                serde_json::json!({
                    "t": t, "demo": false, "quat": ahrs.q, "rpy": ahrs.rpy(),
                    "wit": s.map(|s| s.rpy_rad), "gyro": s.map(|s| s.gyro_rad_s), "acc": s.map(|s| s.accel_m_s2),
                    "imu_ok": fresh && ahrs.init,
                    "q": st.map(|l| l.map(|j| j.position_rad)), "ok": st.map(|l| l.map(|j| j.ok)),
                    "temp": st.map(|l| l.map(|j| j.temperature_c)),
                    "bus": buses,
                })
            }
            None => {
                let (r, p) = (0.2 * (t * 0.7).sin(), 0.3 * (t * 0.5).sin());
                let a = [-p.sin(), r.sin() * p.cos(), r.cos() * p.cos()];
                ahrs.update([0.14 * (t * 0.7).cos(), 0.15 * (t * 0.5).cos(), 0.0], a, 0.02);
                let q: [[f64; 3]; 4] = core::array::from_fn(|i| {
                    let c = (t + i as f64).cos();
                    [0.1 * c, 0.8 + 0.3 * c, -1.7 - 0.8 * c]
                });
                let (ok, temp, bus) = ([[true; 3]; 4], [[30.0; 3]; 4], [(400.0, 0); 4]);
                serde_json::json!({"t": t, "demo": true, "quat": ahrs.q, "rpy": ahrs.rpy(), "wit": [r, p, 0.0],
                    "gyro": [0.0, 0.0, 0.0], "acc": a, "imu_ok": true, "q": q, "ok": ok,
                    "temp": temp, "bus": bus})
            }
        };
        if let Some(f) = csv.as_mut() {
            let _ = write!(f, "{t:.3}");
            for x in ahrs.rpy() {
                let _ = write!(f, ",{x:.5}");
            }
            for x in v["q"].as_array().into_iter().flatten().flat_map(|l| l.as_array().into_iter().flatten()) {
                let _ = write!(f, ",{:.5}", x.as_f64().unwrap_or(f64::NAN));
            }
            let all = v["ok"].as_array().into_iter().flatten().flat_map(|l| l.as_array().into_iter().flatten()).all(|b| b == true);
            let _ = writeln!(f, ",{}", u8::from(all && v["imu_ok"] == true));
            let _ = f.flush();
        }
        let mut v = v;
        v["prone"] = serde_json::json!(prone);
        *latest.lock().unwrap() = v.to_string();
    }
}

fn serve(l: TcpListener, latest: Arc<Mutex<String>>, desc: PathBuf) {
    let n = Arc::new(AtomicUsize::new(0));
    for s in l.incoming().flatten() {
        if n.fetch_add(1, Ordering::SeqCst) >= MAX_CLIENTS {
            n.fetch_sub(1, Ordering::SeqCst);
            continue;
        }
        let (n, latest, desc) = (n.clone(), latest.clone(), desc.clone());
        std::thread::spawn(move || {
            let _ = handle(s, &latest, &desc);
            n.fetch_sub(1, Ordering::SeqCst);
        });
    }
}

fn handle(mut s: TcpStream, latest: &Mutex<String>, desc: &Path) -> std::io::Result<()> {
    s.set_read_timeout(Some(Duration::from_secs(5)))?;
    s.set_write_timeout(Some(Duration::from_secs(5)))?;
    s.set_nodelay(true)?;
    let mut line = String::new();
    let mut r = BufReader::new(std::io::Read::take(s.try_clone()?, 16384));
    r.read_line(&mut line)?;
    let mut h = String::new();
    while r.read_line(&mut h)? > 2 {
        h.clear();
    }
    let mut w = line.split_whitespace();
    let (m, path) = (w.next().unwrap_or(""), w.next().unwrap_or("/"));
    if m != "GET" {
        return reply(&mut s, "405 Method Not Allowed", "text/plain", b"GET only");
    }
    const JS: &str = "text/javascript; charset=utf-8";
    match path {
        "/" => reply(&mut s, "200 OK", "text/html; charset=utf-8", include_bytes!("index.html")),
        "/three.js" => reply(&mut s, "200 OK", JS, include_bytes!("three.module.min.js")),
        "/orbit.js" => reply(&mut s, "200 OK", JS, include_bytes!("OrbitControls.js")),
        "/robot.urdf" => file(&mut s, &desc.join("urdf/namiashi_lw1.urdf"), "application/xml"),
        "/state" => {
            let b = latest.lock().unwrap().clone();
            reply(&mut s, "200 OK", "application/json", b.as_bytes())
        }
        "/events" => {
            s.write_all(b"HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n")?;
            loop {
                let b = latest.lock().unwrap().clone();
                s.write_all(format!("data: {b}\n\n").as_bytes())?;
                std::thread::sleep(Duration::from_millis(33));
            }
        }
        p => match p.strip_prefix("/meshes/") {
            Some(f) if f.ends_with(".stl") && f.bytes().all(|c| c.is_ascii_alphanumeric() || b"_-.".contains(&c)) => {
                file(&mut s, &desc.join("meshes").join(f), "model/stl")
            }
            _ => reply(&mut s, "404 Not Found", "text/plain", b"not found"),
        },
    }
}

fn file(s: &mut TcpStream, p: &Path, ty: &str) -> std::io::Result<()> {
    match std::fs::read(p) {
        Ok(b) => reply(s, "200 OK", ty, &b),
        Err(_) => reply(s, "404 Not Found", "text/plain", b"not found"),
    }
}

fn reply(s: &mut TcpStream, code: &str, ty: &str, b: &[u8]) -> std::io::Result<()> {
    write!(s, "HTTP/1.1 {code}\r\nContent-Type: {ty}\r\nContent-Length: {}\r\nCache-Control: no-cache\r\nConnection: close\r\n\r\n", b.len())?;
    s.write_all(b)
}
