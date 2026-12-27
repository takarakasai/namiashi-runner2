//! `prepare`: 方策を動かす前の支度。原点を決めてゲインを RAM に書く。**モータは動かさない。**
//!
//! LKMTech の多回転カウンタは電源を切ると消え、入れ直した直後は「ロータの絶対角（1 回転内）」から始まる
//! （2026-12-25 に実測。電源をまたぐと 12 軸とも `0x94` = `0x92` mod 360）。原点を合わせる（`0x93`）と両方 0 になる。
//! そこで電源の入れ直し後に 1 回だけ、絶対角と `--encoder-zero` の値 の差から今の関節角を出し、その姿勢を原点にする。
//! 伏せ方が数度ずれていても角度は正しい。
//!
//! 電源が入れ直されたかは**速度ゲイン**で見分ける。RAM に書いた値は電源で既定（40/14）に戻る。
//! ゲインは最後に書くので、途中で落ちたら支度は済んでいない扱いになる。
//!
//! `--view F` は支度をせず、今の状態で正しい角度が出る表示用のプロファイルだけを書く（`scripts/pose_view.sh`）。
//!
//! 結果は、実際の原点姿勢を入れたプロファイル（`--out`）として書く。以後のコマンドはそれを `--robot` で使う。

use misa_runner::misa_hal::ch348::PortMap;
use misa_runner::misa_hal::imu::ImuReader;
use misa_runner::misa_hal::legs::{BusRequest, JointPids, LegBus, PidPartial, PidSet};
use misa_runner::misa_hal::{LegSlot, LEG_JOINT_KINDS};
use misa_runner::AppConfig;
use std::io::Write as _;
use std::time::{Duration, Instant};

const LEGS: [&str; 4] = ["FL", "FR", "RL", "RR"];
/// モータの既定の速度ゲイン (Kp, Ki)。電源を入れ直すとこれに戻る。
const DEFAULT_SPEED: (u16, u16) = (40, 14);
/// 伏せ姿勢からのずれの許容 [関節角 °]（股・腿・膝）。ロータ 1 回転は股・腿 36°、膝 19.6° なので、
/// 半回転よりずっと狭くして、1 回転ずれた姿勢を取り違えにくくする。
const TOL_DEG: [f64; 3] = [6.0, 6.0, 5.0];
/// 伏せているときの胴体の傾きの許容 [rad]。脚が胴体の下に入っていると傾く。
const TILT_TOL_RAD: f64 = 4.0 * std::f64::consts::PI / 180.0;

pub(crate) fn is_default_speed(p: &JointPids) -> bool {
    (p.speed_kp, p.speed_ki) == DEFAULT_SPEED
}

fn wrap(deg: f64) -> f64 {
    (deg + 180.0).rem_euclid(360.0) - 180.0
}

/// 絶対角 `enc`・基準 `zero` [モータ °] から、伏せ姿勢とのずれ [関節角 °] を出す。
fn offsets(enc: &[f64; 12], zero: &[f64; 12], gear: &[f64; 12], sign: &[f64; 12]) -> [f64; 12] {
    core::array::from_fn(|i| sign[i] * wrap(enc[i] - zero[i]) / gear[i])
}

/// 許容を超えた軸の一覧。空なら伏せ姿勢。
fn off_prone(off: &[f64; 12]) -> Vec<String> {
    (0..12)
        .filter(|&i| off[i].abs() > TOL_DEG[i % 3])
        .map(|i| format!("{} {:+.1}°", axis(i), off[i]))
        .collect()
}

fn axis(i: usize) -> String {
    format!("{} {}", LEGS[i / 3], LEG_JOINT_KINDS[i % 3])
}

#[derive(Debug, PartialEq)]
enum State {
    /// 電源が入れ直された。原点を決め直す。
    Fresh,
    /// 支度済み。
    Ready,
}

fn state(pids: &[JointPids; 12], has_run_file: bool) -> Result<State, String> {
    match pids.iter().filter(|p| is_default_speed(p)).count() {
        12 => Ok(State::Fresh),
        0 if has_run_file => Ok(State::Ready),
        0 => Err("ゲインは書いてあるのに、前回の原点の記録がありません。伏せ姿勢でモータ電源を入れ直してください".into()),
        n => Err(format!("{n} 軸だけ電源が入り直しています（電圧低下か配線）。伏せ姿勢でモータ電源を入れ直してください")),
    }
}

/// 脚のモータの `zero_pose_rad = ...` 12 行を差し替える（コメントは残る）。腕の節には触らない。
fn with_zero_pose(text: &str, pose: &[f64; 12]) -> Result<String, String> {
    let (mut n, mut leg) = (0, false);
    let out: Vec<String> = text
        .lines()
        .map(|l| {
            if l.starts_with('[') {
                leg = l.trim() == "[[hardware.legs.bus.motors]]";
            }
            if leg && l.starts_with("zero_pose_rad") {
                n += 1;
                pose.get(n - 1).map_or(l.to_string(), |q| format!("zero_pose_rad = {q:?}"))
            } else {
                l.to_string()
            }
        })
        .collect();
    if n != 12 {
        return Err(format!("プロファイルの脚の zero_pose_rad が 12 行ではありません（{n}）"));
    }
    Ok(out.join("\n") + "\n")
}

struct Axes {
    zero_pose: [f64; 12],
    gear: [f64; 12],
    sign: [f64; 12],
}

fn axes(cfg: &AppConfig) -> Result<Axes, String> {
    let hw = cfg.hardware.serial().map_err(|e| e.to_string())?;
    let mut a = Axes { zero_pose: [0.0; 12], gear: [0.0; 12], sign: [0.0; 12] };
    for (l, name) in LEGS.iter().enumerate() {
        let bus = hw.legs.bus.iter().find(|b| b.leg == *name).ok_or(format!("{name} の設定がありません"))?;
        for k in 0..3 {
            let m = bus.motors.get(k).ok_or(format!("{name} のモータが 3 個ありません"))?;
            a.zero_pose[l * 3 + k] = m.zero_pose_rad;
            a.gear[l * 3 + k] = m.gear_ratio_or(hw.legs.gear_ratio);
            a.sign[l * 3 + k] = m.sign;
        }
    }
    Ok(a)
}

/// `f` が 12 軸ぶんそろうまで待つ。
fn wait12<T: Copy>(buses: &[LegBus], limit: Duration, f: impl Fn(&LegBus) -> [Option<T>; 3]) -> Result<[T; 12], String> {
    let t0 = Instant::now();
    loop {
        let v: Vec<Option<T>> = buses.iter().flat_map(&f).collect();
        if v.iter().all(Option::is_some) {
            return Ok(core::array::from_fn(|i| v[i].unwrap()));
        }
        if t0.elapsed() > limit {
            let miss: Vec<String> = (0..12).filter(|&i| v[i].is_none()).map(axis).collect();
            return Err(format!("応答がありません（モータ電源と配線を確認）: {}", miss.join(", ")));
        }
        std::thread::sleep(Duration::from_millis(20));
    }
}

fn request(buses: &[LegBus], r: BusRequest) -> Result<(), String> {
    buses.iter().try_for_each(|b| b.request(r).map_err(|e| e.to_string()))
}

/// 要求は順に処理される。読み直しは古い値を消してから始まるので、消える前の値を拾わないよう少し待つ。
const CLEAR_WAIT: Duration = Duration::from_millis(300);
const READ_LIMIT: Duration = Duration::from_secs(4);

fn read_encoder(buses: &[LegBus]) -> Result<[f64; 12], String> {
    request(buses, BusRequest::ReadSingleTurn)?;
    std::thread::sleep(CLEAR_WAIT);
    Ok(wait12(buses, READ_LIMIT, LegBus::single_turn)?.map(|c| c as f64 / 100.0))
}

fn load_zero(path: &str) -> Result<[f64; 12], String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
    let v: Vec<f64> = text
        .lines()
        .map(|l| l.split('#').next().unwrap_or("").trim())
        .filter(|l| !l.is_empty())
        .flat_map(str::split_whitespace)
        .filter(|w| !LEGS.contains(w))
        .map(|w| w.parse::<f64>().map_err(|e| format!("{path}: {w}: {e}")))
        .collect::<Result<_, _>>()?;
    v.try_into().map_err(|v: Vec<f64>| format!("{path}: 12 個ではなく {} 個です", v.len()))
}

fn write_file(path: &str, text: &str) -> Result<(), String> {
    let tmp = format!("{path}.tmp");
    let mut f = std::fs::File::create(&tmp).map_err(|e| format!("{tmp}: {e}"))?;
    f.write_all(text.as_bytes()).and_then(|_| f.sync_all()).map_err(|e| format!("{tmp}: {e}"))?;
    std::fs::rename(&tmp, path).map_err(|e| format!("{path}: {e}"))
}

pub(crate) fn run(args: &[String]) -> Result<(), String> {
    let get = |k: &str| args.iter().position(|x| x == k).and_then(|i| args.get(i + 1)).cloned().ok_or(format!("{k} が要ります"));
    let num = |k: &str, lo: u16, hi: u16| -> Result<u16, String> {
        let v: u16 = get(k)?.parse().map_err(|e| format!("{k}: {e}"))?;
        if (lo..=hi).contains(&v) { Ok(v) } else { Err(format!("{k} は {lo}〜{hi}")) }
    };
    let (robot, out) = (get("--robot")?, get("--out")?);
    // 速度 Kp の上限を既定（40）より下にして、書いた後の値が既定と紛れないようにする。
    let (pos, ht, calf) = (num("--pos", 20, 50)?, num("--hip-thigh-speed", 3, 39)?, num("--calf-speed", 3, 39)?);
    let zero = load_zero(&get("--encoder-zero")?)?;
    let view = args.iter().any(|a| a == "--view").then(|| get("--view")).transpose()?;

    let cfg = AppConfig::load(&robot)?;
    let hw = cfg.hardware.serial().map_err(|e| e.to_string())?;
    let ax = axes(&cfg)?;
    let map = PortMap::discover().map_err(|e| e.to_string())?;
    let buses = LEGS
        .iter()
        .map(|n| LegBus::open(hw, LegSlot::from_prefix(n).ok_or("脚の名前")?, &map).map_err(|e| format!("{n}: {e}")))
        .collect::<Result<Vec<_>, String>>()?;

    request(&buses, BusRequest::ReadPid)?;
    std::thread::sleep(CLEAR_WAIT);
    let pids = wait12(&buses, READ_LIMIT, LegBus::pids)?;
    let st = state(&pids, std::path::Path::new(&out).exists())?;
    if let (State::Ready, Some(v)) = (&st, &view) {
        println!("支度は済んでいます");
        return std::fs::copy(&out, v).map(|_| ()).map_err(|e| format!("{v}: {e}"));
    }
    if st == State::Fresh {
        let enc = read_encoder(&buses)?;
        let off = offsets(&enc, &zero, &ax.gear, &ax.sign);
        println!("状態 {st:?}。伏せ姿勢とのずれ [°]（股 腿 膝）:");
        for (l, n) in LEGS.iter().enumerate() {
            println!("  {n} {:+6.1} {:+6.1} {:+6.1}", off[l * 3], off[l * 3 + 1], off[l * 3 + 2]);
        }
        let pose: [f64; 12] = core::array::from_fn(|i| ax.zero_pose[i] + off[i].to_radians());
        let text = std::fs::read_to_string(&robot).map_err(|e| format!("{robot}: {e}"))?;
        if let Some(v) = &view {
            // 原点を合わせる前なので、多回転カウンタの今の値とのずれを原点側で吸収する。
            let raw = wait12(&buses, READ_LIMIT, |b| b.state().map(|s| s.ok.then_some(s.position_rad)))?;
            return write_file(v, &with_zero_pose(&text, &core::array::from_fn(|i| ax.zero_pose[i] + pose[i] - raw[i]))?);
        }
        let bad = off_prone(&off);
        if !bad.is_empty() {
            return Err(format!("伏せ姿勢ではないので原点を決めません: {}。脚を伏せ姿勢に広げてください", bad.join(", ")));
        }
        let imu = ImuReader::connect_with(&hw.imu, &map).map_err(|e| format!("IMU: {e}"))?;
        let rpy = imu.wait_ready(Duration::from_secs(2)).map_err(|e| format!("IMU: {e}"))?.rpy_rad;
        if rpy[0].abs().max(rpy[1].abs()) > TILT_TOL_RAD {
            return Err(format!(
                "胴体が傾いています（{:+.1}° / {:+.1}°）。水平な床で、脚が胴体の下に入っていないか確かめてください",
                rpy[0].to_degrees(),
                rpy[1].to_degrees()
            ));
        }
        write_file(&out, &with_zero_pose(&text, &pose)?)?;
        let back = axes(&AppConfig::load(&out)?)?.zero_pose;
        if (0..12).any(|i| (back[i] - pose[i]).abs() > 1e-9) {
            return Err(format!("{out} の読み直しが合いません"));
        }
        request(&buses, BusRequest::ClearMultiTurn)?;
        std::thread::sleep(CLEAR_WAIT);
        let after = read_encoder(&buses)?;
        if let Some(i) = (0..12).find(|&i| wrap(after[i]).abs() > 3.0) {
            return Err(format!("{} の原点が 0 になりません（{:.1}°）。脚に触れずにモータ電源を入れ直してください", axis(i), after[i]));
        }
        println!("原点を合わせました（{out}）");
    }

    let want = |k: usize| if LEG_JOINT_KINDS[k] == "calf" { calf } else { ht };
    for b in &buses {
        for k in 0..3 {
            let set = PidSet {
                position: PidPartial { kp: Some(pos), ki: Some(0), kd: None },
                speed: PidPartial { kp: Some(want(k)), ki: Some(0), kd: None },
                ..Default::default()
            };
            b.request(BusRequest::SetPidJoint(k, set)).map_err(|e| e.to_string())?;
        }
    }
    request(&buses, BusRequest::ReadPid)?;
    std::thread::sleep(CLEAR_WAIT);
    // 書き込みの途中で読むと古い値がそろって見えるので、一致するまで待つ。
    let t0 = Instant::now();
    loop {
        let p = wait12(&buses, READ_LIMIT, LegBus::pids)?;
        let bad: Vec<String> = (0..12)
            .filter(|&i| (p[i].position_kp, p[i].position_ki, p[i].speed_kp, p[i].speed_ki) != (pos, 0, want(i % 3), 0))
            .map(axis)
            .collect();
        if bad.is_empty() {
            println!("ゲイン 12 軸 OK（位置 {pos}/0、速度 股・腿 {ht}/0、膝 {calf}/0）");
            return Ok(());
        }
        if t0.elapsed() > READ_LIMIT {
            return Err(format!("ゲインがそろっていません: {}", bad.join(", ")));
        }
        std::thread::sleep(Duration::from_millis(50));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ZERO: &str = "robots/namiashi_lw1.encoder_zero.txt";

    fn pid(kp: u16, ki: u16) -> JointPids {
        JointPids { position_kp: 30, speed_kp: kp, speed_ki: ki, ..Default::default() }
    }

    /// 2026-12-25 の電源の入れ直し: 直後の絶対角から、切る前に測っていた関節角が出る。
    #[test]
    fn recovers_the_pose_across_a_power_cycle() {
        let ax = axes(&AppConfig::load("robots/namiashi_lw1.toml").unwrap()).unwrap();
        let after = [60.17, 104.53, 63.68, 324.60, 30.38, 10.71, 143.93, 99.01, 266.75, 103.13, 165.21, 263.72];
        // 股は 2026-12-28 に直した原点での値（当時の読みから、直した分 0.1325 / 0.1014 rad だけ内側）。
        let before = [0.4755, 1.207, -2.668, -0.4705, 1.196, -2.687, 0.6456, 1.054, -2.571, -0.4626, 1.121, -2.688];
        let off = offsets(&after, &load_zero(ZERO).unwrap(), &ax.gear, &ax.sign);
        for i in 0..12 {
            let q = ax.zero_pose[i] + off[i].to_radians();
            assert!((q - before[i]).abs() < 0.002, "{} {q:.3} {:.3}", axis(i), before[i]);
        }
        // このとき左後ろ脚は開き切っていなかった。
        let bad = off_prone(&off);
        assert!(bad.iter().all(|b| b.starts_with("RL")) && !bad.is_empty(), "{bad:?}");
    }

    #[test]
    fn state_needs_all_axes_to_agree() {
        let mut p = [pid(40, 14); 12];
        assert_eq!(state(&p, false), Ok(State::Fresh));
        assert_eq!(state(&p, true), Ok(State::Fresh), "古い記録は使わない");
        p[7] = pid(10, 0);
        assert!(state(&p, true).is_err(), "一部だけ");
        let p = [pid(10, 0); 12];
        assert_eq!(state(&p, true), Ok(State::Ready));
        assert!(state(&p, false).is_err());
    }

    /// 原点を合わせた後・ゲインを書く前に落ちた状態（絶対角 0・ゲイン既定）を伏せと取り違えない。
    #[test]
    fn interrupted_run_is_not_taken_for_prone() {
        let ax = axes(&AppConfig::load("robots/namiashi_lw1.toml").unwrap()).unwrap();
        let off = offsets(&[0.0; 12], &load_zero(ZERO).unwrap(), &ax.gear, &ax.sign);
        assert!(!off_prone(&off).is_empty());
    }

    #[test]
    fn profile_keeps_everything_but_the_zero_pose() {
        let text = std::fs::read_to_string("robots/namiashi_lw1.toml").unwrap();
        let pose: [f64; 12] = core::array::from_fn(|i| 0.1 * i as f64 - 0.5);
        let new = with_zero_pose(&text, &pose).unwrap();
        assert_eq!(axes(&AppConfig::from_toml(&new).unwrap()).unwrap().zero_pose, pose);
        assert_eq!(text.lines().count(), new.lines().count());
        assert_eq!(text.lines().zip(new.lines()).filter(|(a, b)| a != b).count(), 12);
        assert!(with_zero_pose("zero_pose_rad = 1.0", &pose).is_err());
    }
}
