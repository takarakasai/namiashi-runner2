//! 1 軸だけの小さなステップ応答（内蔵位置ループの硬さと遅れを測る）。**対象の 1 軸だけが動く。**
//!
//! `joint_step --robot P --leg FL --joint calf --step 5 --csv F [--kp 30 --ki 0]`
//! `--hold-secs N`（1〜30）は段を入れず、いまの角度で保持する（手で押して硬さを見る）。Ctrl-C で脱力。
//! `--speed-kp N`（3..=40）/ `--speed-ki N`（0..=14）は速度ループ。`--no-move` は書いて読み直すだけ（動かさない）。
//! `--kp` / `--ki` は位置ループへ RAM 書き込み（電源を切れば戻る）。読み直して一致しなければ動かさない。
use misa_runner::misa_hal::legs::{BusRequest, LegBus, PidPartial, PidSet};
use misa_runner::misa_hal::{JointCommand, JointMode, LegSlot, LEG_JOINT_KINDS};
use misa_runner::AppConfig;
use std::io::Write;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

static STOP: AtomicBool = AtomicBool::new(false);
extern "C" fn on_signal(_: libc::c_int) {
    STOP.store(true, Ordering::Relaxed);
}
fn ms(n: u64) {
    std::thread::sleep(Duration::from_millis(n))
}
/// どう抜けても脱力を届ける。
struct Off<'a>(&'a LegBus);
impl Drop for Off<'_> {
    fn drop(&mut self) {
        for _ in 0..2 {
            self.0.set_commands([JointCommand::default(); 3]);
            let _ = self.0.request(BusRequest::Disable);
            ms(100);
        }
    }
}

fn main() {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("warn")).init();
    if let Err(e) = run() {
        let _ = writeln!(std::io::stderr(), "エラー: {e}");
        std::process::exit(1);
    }
}

fn run() -> Result<(), String> {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let get = |k: &str| a.iter().position(|x| x == k).and_then(|i| a.get(i + 1)).cloned();
    let need = |k: &str| get(k).ok_or(format!("{k} が要ります"));
    let gain = |k: &str| -> Result<Option<u16>, String> {
        get(k).map(|v| v.parse::<u16>().map_err(|e| format!("{k}: {e}"))).transpose()
    };
    let cfg = AppConfig::load(need("--robot")?)?;
    let leg = LegSlot::from_prefix(&need("--leg")?).ok_or("--leg は FL/FR/RL/RR")?;
    let joint = need("--joint")?;
    let k = LEG_JOINT_KINDS.iter().position(|x| *x == joint).ok_or("--joint は hip/thigh/calf")?;
    let step: f64 = need("--step")?.parse().map_err(|e| format!("--step: {e}"))?;
    if !(1.0..=8.0).contains(&step.abs()) {
        return Err("--step は 1〜8°".into());
    }
    let step = step.to_radians();
    let hold: Option<f64> = get("--hold-secs").map(|v| v.parse()).transpose().map_err(|e| format!("--hold-secs: {e}"))?;
    if hold.is_some_and(|h| !(1.0..=30.0).contains(&h)) {
        return Err("--hold-secs は 1〜30".into());
    }
    let (kp, ki, ski) = (gain("--kp")?, gain("--ki")?, gain("--speed-ki")?);
    let skp = gain("--speed-kp")?;
    if skp.is_some_and(|v| !(3..=40).contains(&v)) {
        return Err("--speed-kp は 3〜40（既定 40）".into());
    }
    if ski.is_some_and(|v| v > 14) {
        return Err("--speed-ki は 0〜14（既定 14）".into());
    }
    if kp.is_some_and(|v| v > 100) || ki.is_some_and(|v| v > 100) {
        return Err("既定（100）より上げることはこの測定ではしません".into());
    }
    let hw = cfg.hardware.serial().map_err(|e| e.to_string())?;
    let m = hw.bus_for(leg).and_then(|b| b.motors.get(k)).ok_or("軸がありません")?.clone();
    let mut csv = std::io::BufWriter::new(std::fs::File::create(need("--csv")?).map_err(|e| e.to_string())?);
    let h = on_signal as extern "C" fn(libc::c_int) as libc::sighandler_t;
    unsafe {
        for s in [libc::SIGINT, libc::SIGTERM, libc::SIGHUP] {
            libc::signal(s, h);
        }
    }

    let bus = LegBus::open_alone(hw, leg).map_err(|e| e.to_string())?;
    let end = Instant::now() + Duration::from_secs(3);
    while !(bus.is_anchored() && bus.state().iter().all(|s| s.ok)) {
        if Instant::now() > end {
            return Err("軸を読めません".into());
        }
        ms(10);
    }
    if kp.is_some() || ki.is_some() || ski.is_some() || skp.is_some() {
        let set = PidSet { position: PidPartial { kp, ki, kd: None }, speed: PidPartial { kp: skp, ki: ski, kd: None }, ..Default::default() };
        bus.request(BusRequest::SetPidJoint(k, set)).map_err(|e| e.to_string())?;
        ms(1200);
    }
    bus.request(BusRequest::ReadPid).map_err(|e| e.to_string())?;
    ms(2000);
    let p = bus.pids()[k].ok_or("ゲインを読み直せません")?;
    println!("{} {joint}: 位置 Kp {} Ki {} / 速度 Kp {} Ki {}", leg.prefix(), p.position_kp, p.position_ki, p.speed_kp, p.speed_ki);
    if kp.is_some_and(|v| v != p.position_kp) || ki.is_some_and(|v| v != p.position_ki) || ski.is_some_and(|v| v != p.speed_ki) || skp.is_some_and(|v| v != p.speed_kp) {
        return Err("書いた値と一致しません。動かさずに終わります".into());
    }

    if a.iter().any(|x| x == "--no-move") {
        return Ok(());
    }
    let q0 = bus.state()[k].position_rad;
    let lim = |x: f64| x.clamp(m.min_rad + 0.017, m.max_rad - 0.017);
    let base = lim(q0);
    if (base - q0).abs() > 0.06 || (lim(base + step) - base - step).abs() > 1e-9 {
        return Err(format!("開始角 {:.1}° からは可動域の中で動かせません", q0.to_degrees()));
    }
    let _off = Off(&bus);
    let send = |target: f64, speed: f64| {
        let mut c = [JointCommand::default(); 3];
        c[k] = JointCommand { mode: JointMode::Position, position_rad: target, max_speed_rad_s: speed, torque_nm: 0.0, velocity_rad_s: 0.0 };
        bus.set_commands(c);
    };
    send(base, 0.3);
    if let Some(h) = hold {
        println!("いまの角度 {:.1}° で {h:.0} 秒保持します。すねをゆっくり押してください（Ctrl-C で脱力）", base.to_degrees());
    }
    bus.request(BusRequest::EnableJoint(k)).map_err(|e| e.to_string())?;
    let _ = writeln!(csv, "t,target,q,dq,current");
    let t0 = Instant::now();
    let speed = cfg.hardware.default_max_speed_rad_s();
    let mut last = f64::NAN;
    let mut ticks = 0;
    // 1 s 落ち着かせ、上げ下げを 3 回（各 0.6 s）。
    while !STOP.load(Ordering::Relaxed) {
        let t = t0.elapsed().as_secs_f64();
        if t > hold.unwrap_or(1.0 + 6.0 * 0.6) {
            break;
        }
        let up = hold.is_none() && t >= 1.0 && ((t - 1.0) / 0.6) as u32 % 2 == 0;
        let target = if up { base + step } else { base };
        send(target, if t < 0.9 { 0.3 } else { speed });
        let s = bus.state()[k];
        if !s.ok || (s.position_rad - base).abs() > step.abs() + 0.15 {
            return Err(format!("想定外の動き（{:.1}°）。脱力しました", s.position_rad.to_degrees()));
        }
        if s.position_rad != last || ticks % 5 == 0 {
            let _ = writeln!(csv, "{t:.4},{target:.5},{:.5},{:.4},{:.4}", s.position_rad, s.velocity_rad_s, s.torque_nm);
            last = s.position_rad;
        }
        ticks += 1;
        ms(1);
    }
    let _ = csv.flush();
    println!("終わりました。脱力します（温度 {:.0} °C、バス {:.0} Hz、通信エラー {}）", bus.state()[k].temperature_c, bus.stats().rate_hz, bus.stats().errors);
    Ok(())
}
