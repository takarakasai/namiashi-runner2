//! `namiashi-dashboard` — 機体の状態を一覧で見る Web 画面（`http://機体:8080/`）。
//!
//! 値は `namiashi-run policy --telemetry F` が書く F（既定 `/dev/shm/namiashi_state.json`）を読むだけで、
//! **脚バスにも IMU にも触れず、機体への指令も出さない。** 止めても歩行に影響しない。
//! 書き込めるのは電池の見積もり（満充電にした・電流での校正）だけ。認証は無いので、信頼できる LAN で使う。

mod battery;

use battery::{Battery, Input};
use serde_json::{json, Value};
use std::collections::VecDeque;
use std::io::{BufRead, BufReader, Write};
use std::net::{TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

const LEGS: [&str; 4] = ["FL", "FR", "RL", "RR"];
const MAX_CLIENTS: usize = 16;
const STEP: Duration = Duration::from_millis(100);
/// これより古い値は「動いていない」とみなす。
const STALE: Duration = Duration::from_millis(1500);
/// グラフに残す長さ [s]（1 秒に 1 点）。
const HISTORY: usize = 900;

struct Opt {
    state: PathBuf,
    save: PathBuf,
    prone: String,
    desc: PathBuf,
    unit: String,
    port: u16,
    capacity_ah: f64,
    base_w: f64,
}

fn opts() -> Result<Opt, String> {
    let home = PathBuf::from(std::env::var("HOME").unwrap_or_default());
    let mut o = Opt {
        state: "/dev/shm/namiashi_state.json".into(),
        save: home.join("work/logs/dashboard_battery.json"),
        prone: "robots/namiashi_lw1.toml".into(),
        desc: home.join("work/namiashi_description_lw1"),
        unit: "namiashi-policy".into(),
        port: 8080,
        capacity_ah: 1.1,
        base_w: 10.0,
    };
    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        let v = it.next().ok_or(format!("{a} に値が要ります"))?;
        let num = |v: &str| v.parse::<f64>().ok().filter(|x| *x > 0.0 && x.is_finite()).ok_or(format!("{a}: 正の数ではありません（{v}）"));
        match a.as_str() {
            "--state" => o.state = v.into(),
            "--save" => o.save = v.into(),
            "--prone" => o.prone = v,
            "--desc" => o.desc = v.into(),
            "--unit" => o.unit = v,
            "--port" => o.port = v.parse().map_err(|e| format!("--port: {e}"))?,
            "--capacity-ah" => o.capacity_ah = num(&v)?,
            "--base-w" => o.base_w = num(&v)?,
            _ => {
                return Err(format!(
                    "知らない引数 {a}\nusage: namiashi-dashboard [--port 8080] [--state F] [--save F] [--prone PROFILE] [--desc DIR] [--unit U] [--capacity-ah 1.1] [--base-w 10]"
                ))
            }
        }
    }
    Ok(o)
}

struct Shared {
    battery: Battery,
    /// 最後に読めた状態。
    state: Option<Value>,
    history: VecDeque<[Option<f64>; 4]>,
    system: Value,
    /// 配信する文字列。
    out: String,
}

struct App {
    o: Opt,
    prone: Option<Vec<Vec<f64>>>,
    start: Instant,
    clients: AtomicUsize,
    shared: Mutex<Shared>,
}

impl App {
    fn lock(&self) -> MutexGuard<'_, Shared> {
        self.shared.lock().unwrap_or_else(|e| e.into_inner())
    }
}

fn main() {
    if let Err(e) = run() {
        eprintln!("エラー: {e}");
        std::process::exit(1);
    }
}

fn run() -> Result<(), String> {
    let o = opts()?;
    let prone = prone(&o.prone).map_err(|e| eprintln!("伏せとの差は出しません: {e}")).ok();
    let saved: Value = std::fs::read_to_string(&o.save).ok().and_then(|s| serde_json::from_str(&s).ok()).unwrap_or_default();
    let num = |k: &str, d: f64| saved[k].as_f64().filter(|x| x.is_finite() && *x >= 0.0).unwrap_or(d);
    let battery = Battery::new(o.capacity_ah * battery::NOMINAL_V, num("base_w", o.base_w), num("used_wh", 0.0));
    let l = TcpListener::bind(("0.0.0.0", o.port)).map_err(|e| format!("port {}: {e}", o.port))?;
    println!("http://0.0.0.0:{}/ （機体への指令は送りません）", o.port);
    let app = Arc::new(App {
        prone,
        start: Instant::now(),
        clients: AtomicUsize::new(0),
        shared: Mutex::new(Shared { battery, state: None, history: VecDeque::new(), system: Value::Null, out: "{}".into() }),
        o,
    });
    let a = app.clone();
    std::thread::spawn(move || system_loop(&a));
    let a = app.clone();
    std::thread::spawn(move || serve(l, a));
    update_loop(&app)
}

fn prone(path: &str) -> Result<Vec<Vec<f64>>, String> {
    let c = misa_runner::AppConfig::load(path)?;
    let s = c.hardware.serial().map_err(|e| e.to_string())?;
    LEGS.iter()
        .map(|l| s.legs.bus.iter().find(|b| b.leg == *l).map(|b| b.motors.iter().map(|m| m.zero_pose_rad).collect()))
        .collect::<Option<_>>()
        .ok_or(format!("{path}: 脚が 4 本ありません"))
}

/// 値の新しさ: ファイルの更新時刻と、制御ループが値を置いた時刻の両方を見る。
fn read_state(path: &Path) -> Option<Value> {
    let age = std::fs::metadata(path).ok()?.modified().ok()?.elapsed().unwrap_or_default();
    let v: Value = serde_json::from_str(&std::fs::read_to_string(path).ok()?).ok()?;
    (age < STALE && v["age_ms"].as_u64().is_some_and(|a| u128::from(a) < STALE.as_millis())).then_some(v)
}

fn save(path: &Path, used_wh: f64, base_w: f64) {
    let tmp = path.with_extension("tmp");
    let s = json!({"used_wh": used_wh, "base_w": base_w}).to_string();
    if let Err(e) = std::fs::write(&tmp, s).and_then(|()| std::fs::rename(&tmp, path)) {
        eprintln!("{}: {e}", path.display());
    }
}

fn update_loop(app: &App) -> ! {
    // モータの電力は一歩ごとに大きく揺れるので、累計の差から 1 秒平均にする。
    let (mut mark, mut motor_w): (Option<(u64, f64, f64)>, Option<f64>) = (None, None);
    let (mut last, mut saved, mut saved_wh, mut n) = (Instant::now(), Instant::now(), app.lock().battery.used_wh, 0u64);
    loop {
        std::thread::sleep(STEP);
        let now = Instant::now();
        let dt = now.duration_since(std::mem::replace(&mut last, now)).as_secs_f64();
        let live = read_state(&app.o.state);
        let mut g = app.lock();
        let s = &mut *g;
        let volt = live.as_ref().and_then(|v| v["volt"].as_f64());
        s.battery.step(
            dt,
            Input {
                volt,
                motor: live.as_ref().and_then(|v| Some((v["pid"].as_u64()?, v["motor_j"].as_f64()?))),
                resting: live.as_ref().is_some_and(|v| v["phase"] == "wait"),
            },
        );
        match live.as_ref().and_then(|v| Some((v["pid"].as_u64()?, v["t"].as_f64()?, v["motor_j"].as_f64()?))) {
            None => (mark, motor_w) = (None, None),
            Some(x) => match mark {
                Some(m) if m.0 == x.0 && x.1 - m.1 < 1.0 => {}
                Some(m) if m.0 == x.0 => (mark, motor_w) = (Some(x), Some((x.2 - m.2).max(0.0) / (x.1 - m.1))),
                _ => (mark, motor_w) = (Some(x), live.as_ref().and_then(|v| v["motor_w"].as_f64())),
            },
        }
        let watts = motor_w.map(|m| m + s.battery.base_w);
        n += 1;
        if n % 10 == 0 {
            let hot = live.as_ref().and_then(|v| {
                v["temp"].as_array()?.iter().filter_map(Value::as_array).flatten().filter_map(Value::as_f64).reduce(f64::max)
            });
            if s.history.len() >= HISTORY {
                s.history.pop_front();
            }
            s.history.push_back([Some(app.start.elapsed().as_secs_f64().round()), volt, watts, hot]);
        }
        let b = &s.battery;
        s.out = json!({
            "now": app.start.elapsed().as_secs_f64(),
            "live": live.is_some(),
            // 動いていないときは最後の値を、古いと分かる形で出す。
            "s": live.as_ref().or(s.state.as_ref()),
            "prone": app.prone,
            "b": {
                "on": b.on_battery, "left": b.left(), "used_wh": b.used_wh, "cap_wh": b.cap_wh,
                "used_ah": b.used_wh / battery::NOMINAL_V, "cap_ah": b.cap_wh / battery::NOMINAL_V,
                "min": b.minutes(), "w": watts, "avg_w": b.avg_w, "base_w": b.base_w, "a": watts.zip(volt).map(|(w, v)| w / v),
            },
            "sys": s.system,
        })
        .to_string();
        if live.is_some() {
            s.state = live;
        }
        let (used, base) = (s.battery.used_wh, s.battery.base_w);
        drop(g);
        // 電源は突然切られるので、こまめに残す。変わっていなければ書かない。
        if saved.elapsed() > Duration::from_secs(30) && (used - saved_wh).abs() > 1e-3 {
            save(&app.o.save, used, base);
            (saved, saved_wh) = (now, used);
        }
    }
}

/// SBC とサービスの様子。見ている人がいる間だけ、3 秒ごとに調べる。
fn system_loop(app: &App) -> ! {
    loop {
        if app.clients.load(Ordering::SeqCst) > 0 {
            let v = system(&app.o.unit, app.o.save.parent().unwrap_or(Path::new("/")));
            app.lock().system = v;
        }
        std::thread::sleep(Duration::from_secs(3));
    }
}

fn system(unit: &str, logs: &Path) -> Value {
    let read = |p: &str| std::fs::read_to_string(p).unwrap_or_default();
    let first = |s: &str| s.split_whitespace().next().and_then(|x| x.parse::<f64>().ok());
    let mem = read("/proc/meminfo");
    let kb = |k: &str| mem.lines().find_map(|l| first(l.strip_prefix(k)?));
    let cpu = (0..16).filter_map(|i| first(&read(&format!("/sys/class/thermal/thermal_zone{i}/temp")))).reduce(f64::max);
    let pads: Vec<_> = read("/proc/bus/input/devices")
        .split("\n\n")
        .filter(|b| b.lines().any(|l| l.starts_with("H:") && l.split([' ', '=']).any(|w| w.starts_with("js"))))
        .filter_map(|b| b.lines().find_map(|l| l.strip_prefix("N: Name=")).map(|n| n.trim_matches('"').to_string()))
        .collect();
    let out = |c: &str, a: &[&str]| {
        Command::new(c).args(a).output().map(|o| String::from_utf8_lossy(&o.stdout).into_owned()).unwrap_or_default()
    };
    json!({
        "uptime": first(&read("/proc/uptime")),
        "load": first(&read("/proc/loadavg")),
        "cores": std::thread::available_parallelism().map(|n| n.get()).ok(),
        "cpu_c": cpu.map(|t| t / 1000.0),
        "mem": kb("MemTotal:").zip(kb("MemAvailable:")).map(|(t, a)| 1.0 - a / t),
        "disk_gb": free_gb(logs),
        "wifi": read("/proc/net/wireless").lines().nth(2).and_then(|l| l.split_whitespace().nth(3)?.trim_end_matches('.').parse::<f64>().ok()),
        "pads": pads,
        "service": out("systemctl", &["is-active", unit]).trim(),
        "log": log_lines(&out("journalctl", &["-q", "-b", "-u", unit, "-n", "40", "--no-pager", "-a", "-o", "short"])),
    })
}

fn free_gb(p: &Path) -> Option<f64> {
    use std::os::unix::ffi::OsStrExt;
    let c = std::ffi::CString::new(p.as_os_str().as_bytes()).ok()?;
    // SAFETY: statvfs は POD。成功したときだけ中身を読む。
    unsafe {
        let mut s: libc::statvfs = std::mem::zeroed();
        (libc::statvfs(c.as_ptr(), &mut s) == 0).then(|| s.f_bavail as f64 * s.f_frsize as f64 / 1e9)
    }
}

/// `月 日 時刻 ホスト 名前[pid]: 本文` → `時刻 本文`。10 秒ごとの状態行と起動時の細かい情報は除き、最後の 12 行だけ。
fn log_lines(s: &str) -> Vec<String> {
    let mut v: Vec<String> = s
        .lines()
        .filter_map(|l| {
            let (head, body) = l.split_once("]: ")?;
            let body = body.replace(['\r', '\u{1b}'], "");
            let body = body.trim();
            (!body.is_empty() && !body.starts_with("policy: t=") && !body.contains(" INFO ")).then(|| format!("{} {body}", head.split_whitespace().nth(2).unwrap_or("")))
        })
        .collect();
    v.split_off(v.len().saturating_sub(12))
}

fn serve(l: TcpListener, app: Arc<App>) {
    for s in l.incoming().flatten() {
        if app.clients.fetch_add(1, Ordering::SeqCst) >= MAX_CLIENTS {
            app.clients.fetch_sub(1, Ordering::SeqCst);
            continue;
        }
        let app = app.clone();
        std::thread::spawn(move || {
            let _ = handle(s, &app);
            app.clients.fetch_sub(1, Ordering::SeqCst);
        });
    }
}

fn handle(mut s: TcpStream, app: &App) -> std::io::Result<()> {
    s.set_read_timeout(Some(Duration::from_secs(5)))?;
    s.set_write_timeout(Some(Duration::from_secs(5)))?;
    s.set_nodelay(true)?;
    let mut r = BufReader::new(std::io::Read::take(s.try_clone()?, 16384));
    let mut line = String::new();
    r.read_line(&mut line)?;
    let (mut h, mut ours) = (String::new(), false);
    while r.read_line(&mut h)? > 2 {
        ours |= h.to_ascii_lowercase().starts_with("x-dashboard:");
        h.clear();
    }
    let mut w = line.split_whitespace();
    let (m, path) = (w.next().unwrap_or(""), w.next().unwrap_or("/"));
    const JS: &str = "text/javascript; charset=utf-8";
    const HTML: &str = "text/html; charset=utf-8";
    match (m, path) {
        ("GET", "/") => reply(&mut s, "200 OK", HTML, include_bytes!("index.html")),
        ("GET", "/three.js") => reply(&mut s, "200 OK", JS, include_bytes!("../examples/pose_web/three.module.min.js")),
        ("GET", "/orbit.js") => reply(&mut s, "200 OK", JS, include_bytes!("../examples/pose_web/OrbitControls.js")),
        ("GET", "/robot.urdf") => file(&mut s, &app.o.desc.join("urdf/namiashi_lw1.urdf"), "application/xml"),
        ("GET", "/state") => {
            let b = app.lock().out.clone();
            reply(&mut s, "200 OK", "application/json", b.as_bytes())
        }
        ("GET", "/history") => {
            let b = json!(app.lock().history).to_string();
            reply(&mut s, "200 OK", "application/json", b.as_bytes())
        }
        ("GET", "/events") => {
            s.write_all(b"HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n")?;
            loop {
                let b = app.lock().out.clone();
                s.write_all(format!("data: {b}\n\n").as_bytes())?;
                std::thread::sleep(STEP);
            }
        }
        // ほかのサイトのページから押させない（独自のヘッダは同じ画面からしか付けられない）。
        ("POST", _) if !ours => reply(&mut s, "403 Forbidden", "text/plain", b"X-Dashboard header required"),
        ("POST", p) => match change(app, p) {
            Ok(m) => reply(&mut s, "200 OK", "text/plain; charset=utf-8", m.as_bytes()),
            Err(e) => reply(&mut s, "400 Bad Request", "text/plain; charset=utf-8", e.as_bytes()),
        },
        ("GET", p) => match p.strip_prefix("/meshes/") {
            Some(f) if f.ends_with(".stl") && f.bytes().all(|c| c.is_ascii_alphanumeric() || b"_-.".contains(&c)) => {
                file(&mut s, &app.o.desc.join("meshes").join(f), "model/stl")
            }
            _ => reply(&mut s, "404 Not Found", "text/plain", b"not found"),
        },
        _ => reply(&mut s, "405 Method Not Allowed", "text/plain", b"GET / POST only"),
    }
}

/// 電池の見積もりだけを変える。機体には何も送らない。
fn change(app: &App, path: &str) -> Result<String, String> {
    let mut s = app.lock();
    let msg = if path == "/battery/full" {
        s.battery.full();
        "消費を 0 に戻しました".to_string()
    } else if let Some(a) = path.strip_prefix("/battery/calibrate?a=") {
        let a: f64 = a.parse().map_err(|_| "電流を数字で入れてください".to_string())?;
        let v: Value = serde_json::from_str(&s.out).unwrap_or_default();
        if v["live"] != true || v["s"]["phase"] != "wait" {
            return Err("待機中（脱力）のときに合わせてください".into());
        }
        let volt = v["s"]["volt"].as_f64().ok_or("電圧を読めていません")?;
        let w = s.battery.calibrate(volt, a, v["s"]["motor_w"].as_f64().unwrap_or(0.0))?;
        format!("モータ以外の電力を {w:.1} W にしました")
    } else {
        return Err("知らない操作です".into());
    };
    save(&app.o.save, s.battery.used_wh, s.battery.base_w);
    Ok(msg)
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stale_or_missing_state_is_not_live() {
        let p = std::env::temp_dir().join(format!("namiashi_dash_{}.json", std::process::id()));
        assert!(read_state(&p).is_none());
        for (s, live) in [(r#"{"age_ms":20}"#, true), (r#"{"age_ms":5000}"#, false), (r#"{"age_ms":null}"#, false), ("{", false)] {
            std::fs::write(&p, s).unwrap();
            assert_eq!(read_state(&p).is_some(), live, "{s}");
        }
        let _ = std::fs::remove_file(p);
    }

    #[test]
    fn log_drops_the_periodic_status() {
        let s = "Dec 25 12:08:00 host run_policy.sh[2914]: policy: RUNNING\r\n\
                 Dec 25 12:08:10 host run_policy.sh[2914]: \rpolicy: t=  10.0s cmd=(+0.00)\n\
                 Dec 25 12:08:20 host run_policy.sh[2914]: [2026-12-25T12:08:20.1Z INFO misa_hal::legs] x\n\
                 Dec 25 12:08:26 host systemd[1]: Stopped x\n";
        assert_eq!(log_lines(s), ["12:08:00 policy: RUNNING", "12:08:26 Stopped x"]);
    }
}
