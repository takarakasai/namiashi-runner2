//! 12 軸の位置 / 速度ループのゲインを RAM に書き、**読み直して全軸一致したときだけ** 0 で終わる。モータは動かさない。
//!
//! `set_gains --robot P --pos 30 --hip-thigh-speed 10 --calf-speed 3 [--check]`
//! Ki は位置・速度とも 0。`--check` は読むだけ。電源を切ると既定（100/100・40/14）に戻るので、
//! 方策の前に毎回 `set_gains ... && namiashi-run policy ...` の形で使う。
//! 出力側の硬さは 位置Kp × 速度Kp × 減速比² に比例する（膝 18.33、股・腿 10）ので、膝だけ速度 Kp が小さい。
use misa_runner::misa_hal::legs::{BusRequest, JointPids, LegBus, PidPartial, PidSet};
use misa_runner::misa_hal::config::SerialHardware;
use misa_runner::misa_hal::{LegSlot, LEG_JOINT_KINDS};
use misa_runner::AppConfig;
use std::time::{Duration, Instant};

fn main() {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("error")).init();
    if let Err(e) = run() {
        eprintln!("エラー: {e}");
        std::process::exit(1);
    }
}

fn run() -> Result<(), String> {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let get = |k: &str| a.iter().position(|x| x == k).and_then(|i| a.get(i + 1)).cloned().ok_or(format!("{k} が要ります"));
    let num = |k: &str, lo: u16, hi: u16| -> Result<u16, String> {
        let v: u16 = get(k)?.parse().map_err(|e| format!("{k}: {e}"))?;
        if (lo..=hi).contains(&v) { Ok(v) } else { Err(format!("{k} は {lo}〜{hi}")) }
    };
    let (pos, ht, calf) = (num("--pos", 20, 50)?, num("--hip-thigh-speed", 3, 40)?, num("--calf-speed", 3, 40)?);
    let check = a.iter().any(|x| x == "--check");
    let cfg = AppConfig::load(get("--robot")?)?;
    let hw = cfg.hardware.serial().map_err(|e| e.to_string())?;
    // 脚ごとにバスが独立しているので 4 脚を同時に進める。
    let results: Vec<(&str, Result<[Option<JointPids>; 3], String>)> = std::thread::scope(|sc| {
        let hs: Vec<_> = ["FL", "FR", "RL", "RR"]
            .map(|n| (n, sc.spawn(move || leg_gains(hw, n, (!check).then_some((pos, ht, calf))))))
            .into_iter()
            .collect();
        hs.into_iter().map(|(n, h)| (n, h.join().unwrap_or_else(|_| Err("処理が落ちました".into())))).collect()
    });
    let mut bad = Vec::new();
    for (name, r) in results {
        let pids = r.unwrap_or_else(|e| {
            eprintln!("{name}: {e}");
            [None; 3]
        });
        for (k, p) in pids.iter().enumerate() {
            let label = format!("{name} {}", LEG_JOINT_KINDS[k]);
            let speed = if LEG_JOINT_KINDS[k] == "calf" { calf } else { ht };
            match p {
                Some(p) => {
                    let ok = (p.position_kp, p.position_ki, p.speed_kp, p.speed_ki) == (pos, 0, speed, 0);
                    println!("{label:9} 位置 {:3}/{:<3} 速度 {:3}/{:<3} {}", p.position_kp, p.position_ki, p.speed_kp, p.speed_ki, if ok { "OK" } else { "不一致" });
                    if !ok {
                        bad.push(label);
                    }
                }
                None => {
                    println!("{label:9} 読めません");
                    bad.push(label);
                }
            }
        }
    }
    if bad.is_empty() { Ok(()) } else { Err(format!("ゲインがそろっていません: {}", bad.join(", "))) }
}

/// 1 脚ぶん書いて、モータから読み直した値を返す。`write` が None なら読むだけ。
///
/// `pids()` は開いた直後は全軸 None で、`SetPidJoint` は書いた後にモータから読み直した値を入れる。
/// だから 3 軸とも Some になれば、書き込み後の実値がそろっている。読めない軸があれば読み直しを 1 回頼む。
fn leg_gains(hw: &SerialHardware, name: &str, write: Option<(u16, u16, u16)>) -> Result<[Option<JointPids>; 3], String> {
    let leg = LegSlot::from_prefix(name).ok_or("脚の名前")?;
    let bus = LegBus::open_alone(hw, leg).map_err(|e| e.to_string())?;
    let wait = |limit: Duration| {
        let t = Instant::now();
        while t.elapsed() < limit && bus.pids().iter().any(|p| p.is_none()) {
            std::thread::sleep(Duration::from_millis(20));
        }
        bus.pids()
    };
    if let Some((pos, ht, calf)) = write {
        for k in 0..3 {
            let speed = if LEG_JOINT_KINDS[k] == "calf" { calf } else { ht };
            let set = PidSet {
                position: PidPartial { kp: Some(pos), ki: Some(0), kd: None },
                speed: PidPartial { kp: Some(speed), ki: Some(0), kd: None },
                ..Default::default()
            };
            bus.request(BusRequest::SetPidJoint(k, set)).map_err(|e| e.to_string())?;
        }
        let got = wait(Duration::from_secs(4));
        if got.iter().all(|p| p.is_some()) {
            return Ok(got);
        }
    }
    bus.request(BusRequest::ReadPid).map_err(|e| e.to_string())?;
    // 読み直しは古い値を消してから始まるので、消える前の値を拾わないよう少し待つ。
    std::thread::sleep(Duration::from_millis(300));
    Ok(wait(Duration::from_secs(3)))
}
