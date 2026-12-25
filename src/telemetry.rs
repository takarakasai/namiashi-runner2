//! 状態の書き出し（`policy --telemetry F`）。`namiashi-dashboard` が読んで画面に出す。
//!
//! 制御ループは [`Telling`] の `exchange` のついでに最新値を置くだけで、ファイルに書くのは別スレッド。
//! 読み手が居なくても、書けなくても、制御には影響しない（鍵が取れない周期は捨てる）。
//! 書き先は `/dev/shm`（メモリ上）を想定。書きかけを読ませないよう rename で入れ替える。

use std::ops::{Deref, DerefMut};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use misa_runner::misa_core::{AxisId, AxisTable, Command, Observation, Plant, PlantCaps};
use misa_runner::misa_hal::joint::JointState;
use misa_runner::misa_hal::legs::JointStatus;
use misa_runner::plant::SerialPlant;

const PERIOD: Duration = Duration::from_millis(100);

/// MG4005E-i10 のトルク定数 [N·m/A]（モータ軸）と巻線抵抗 [Ω]。**販売店の仕様表の値で、実測ではない。**
const KT: f64 = 0.06;
const R_PHASE: f64 = 1.4;

/// 1 軸の電力 [W] = 銅損 + 機械出力。負は回生。`iq` はモータ電流 [A]、`dq` は出力軸の角速度 [rad/s]。
fn joint_power(iq: f64, dq: f64, gear: f64) -> f64 {
    1.5 * R_PHASE * iq * iq + KT * iq * gear * dq
}

/// 操縦の状態。
#[derive(Clone, Copy, Default)]
pub(crate) struct Drive {
    pub cmd: [f64; 3],
    pub height: Option<f64>,
    /// "propo" / "pad" / ""（どちらも動かしていない）。
    pub source: &'static str,
    /// プロポの電波。S.BUS を使わないときは `None`。
    pub link: Option<bool>,
}

#[derive(Default)]
struct Latest {
    phase: &'static str,
    drive: Drive,
    legs: [[JointState; 3]; 4],
    status: [[JointStatus; 3]; 4],
    bus_hz: [f64; 4],
    imu: Option<([f64; 3], Instant)>,
    motor_w: f64,
    motor_j: f64,
    stamp: Option<Instant>,
}

impl Latest {
    /// 前回からの時間ぶん、モータの電力を積む。間が空いた分は数えない。
    fn integrate(&mut self, gear: &[[f64; 3]; 4], now: Instant) {
        let p: f64 = (0..12)
            .map(|i| (&self.legs[i / 3][i % 3], gear[i / 3][i % 3]))
            .filter(|(s, _)| s.ok)
            .map(|(s, g)| joint_power(s.torque_nm, s.velocity_rad_s, g))
            .sum();
        // 回生は他の軸で使われる分だけ差し引く（電源へは戻さない）。
        self.motor_w = if p.is_finite() { p.max(0.0) } else { 0.0 };
        if let Some(t) = self.stamp.replace(now) {
            let dt = now.duration_since(t).as_secs_f64();
            if dt < 0.5 {
                self.motor_j += self.motor_w * dt;
            }
        }
    }

    fn json(&self, start: Instant, low_voltage: Option<f64>) -> String {
        let each = |f: &dyn Fn(&JointState) -> f64| self.legs.map(|l| l.map(|s| round(f(&s))));
        let stat = |f: &dyn Fn(&JointStatus) -> f64| self.status.map(|l| l.map(|s| s.valid.then(|| f(&s))));
        let mut v: Vec<f64> = self.status.iter().flatten().filter(|s| s.valid).map(|s| s.voltage_v).collect();
        v.sort_by(f64::total_cmp);
        serde_json::json!({
            "pid": std::process::id(),
            "t": start.elapsed().as_secs_f64(),
            // 制御ループが最後に値を置いてからの時間。止まっていれば読み手が分かる。
            "age_ms": self.stamp.map(|s| s.elapsed().as_millis() as u64),
            "phase": self.phase,
            "cmd": self.drive.cmd.map(round), "height": self.drive.height,
            "source": self.drive.source, "link": self.drive.link,
            "q": each(&|s| s.position_rad), "dq": each(&|s| s.velocity_rad_s),
            "iq": each(&|s| s.torque_nm), "ok": self.legs.map(|l| l.map(|s| s.ok)),
            "temp": stat(&|s| s.temperature_c),
            "fault": self.status.map(|l| l.map(|s| s.error_raw)),
            "rpy": self.imu.map(|(r, _)| r.map(round)),
            "imu_ms": self.imu.map(|(_, t)| t.elapsed().as_millis() as u64),
            "bus_hz": self.bus_hz,
            "volt": v.get(v.len() / 2), "low_volt": low_voltage,
            "motor_w": round(self.motor_w), "motor_j": round(self.motor_j),
        })
        .to_string()
    }
}

fn round(x: f64) -> f64 {
    (x * 1e4).round() / 1e4
}

/// 書き出しの口。`None` で作れば何もしない。落とすとスレッドを止める。
pub(crate) struct Telemetry {
    latest: Arc<Mutex<Latest>>,
    stop: Arc<AtomicBool>,
    gear: [[f64; 3]; 4],
    on: bool,
}

impl Telemetry {
    pub(crate) fn start(path: Option<&str>, gear: [[f64; 3]; 4], low_voltage: Option<f64>) -> Self {
        let t = Self { latest: Arc::default(), stop: Arc::default(), gear, on: path.is_some() };
        if let Some(path) = path.map(str::to_owned) {
            let (latest, stop, start) = (t.latest.clone(), t.stop.clone(), Instant::now());
            std::thread::spawn(move || {
                let tmp = format!("{path}.tmp");
                let mut warned = false;
                while !stop.load(Ordering::Relaxed) {
                    // 鍵を持つのは値を文字列にする間だけ。
                    let s = latest.lock().unwrap_or_else(|e| e.into_inner()).json(start, low_voltage);
                    let r = std::fs::write(&tmp, s).and_then(|()| std::fs::rename(&tmp, &path));
                    if let (Err(e), false) = (r, warned) {
                        warned = true;
                        log::warn!("--telemetry {path}: {e}（表示用の値を書けません。制御は続けます）");
                    }
                    std::thread::sleep(PERIOD);
                }
            });
        }
        t
    }

    pub(crate) fn phase(&self, phase: &'static str) {
        if let Ok(mut l) = self.latest.lock() {
            l.phase = phase;
        }
    }

    pub(crate) fn drive(&self, d: Drive) {
        if let Ok(mut l) = self.latest.try_lock() {
            l.drive = d;
        }
    }

    fn push(&self, plant: &SerialPlant) {
        if !self.on {
            return;
        }
        let Ok(mut l) = self.latest.try_lock() else { return };
        let hw = plant.hw();
        l.legs = hw.legs.states();
        for (i, b) in hw.legs.buses().iter().enumerate().take(4) {
            l.status[i] = b.status();
            l.bus_hz[i] = b.stats().rate_hz;
        }
        l.imu = hw.imu.sample().map(|s| (s.rpy_rad, s.stamp));
        l.integrate(&self.gear, Instant::now());
    }
}

impl Drop for Telemetry {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

/// 実機の Plant。`exchange` のたびに最新値を [`Telemetry`] へ置く。ほかはそのまま渡す。
pub(crate) struct Telling {
    pub plant: SerialPlant,
    pub tele: Telemetry,
}

impl Telling {
    /// 指令は出さずに、読めている値だけを置く（励磁前の待機中）。
    pub(crate) fn tell(&self) {
        self.tele.push(&self.plant);
    }
}

impl Deref for Telling {
    type Target = SerialPlant;
    fn deref(&self) -> &SerialPlant {
        &self.plant
    }
}

impl DerefMut for Telling {
    fn deref_mut(&mut self) -> &mut SerialPlant {
        &mut self.plant
    }
}

impl Plant for Telling {
    fn axes(&self) -> &AxisTable {
        self.plant.axes()
    }
    fn capabilities(&self) -> &PlantCaps {
        self.plant.capabilities()
    }
    fn arm(&mut self) -> Result<(), String> {
        self.plant.arm()
    }
    fn disarm(&mut self) -> Result<(), String> {
        self.plant.disarm()
    }
    fn observe_aux(&mut self, axis: AxisId, value_rad: f64) {
        self.plant.observe_aux(axis, value_rad)
    }
    fn status_line(&self) -> String {
        self.plant.status_line()
    }
    fn describe_fault(&self, raw: u32) -> String {
        self.plant.describe_fault(raw)
    }
    fn exchange(&mut self, cmd: &Command, obs: &mut Observation) -> Result<(), String> {
        let r = self.plant.exchange(cmd, obs);
        self.tell();
        r
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn power_is_copper_loss_plus_mechanical() {
        assert!((joint_power(1.0, 0.0, 10.0) - 2.1).abs() < 1e-9);
        assert!((joint_power(1.0, 2.0, 10.0) - 3.3).abs() < 1e-9);
        assert!(joint_power(1.0, -10.0, 10.0) < 0.0, "外から回されれば回生");
    }

    #[test]
    fn energy_skips_gaps_and_unread_joints() {
        let (gear, t) = ([[10.0; 3]; 4], Instant::now());
        let mut l = Latest::default();
        l.legs[0][0] = JointState { torque_nm: 1.0, ok: true, ..Default::default() };
        l.legs[1][1] = JointState { torque_nm: 5.0, ok: false, ..Default::default() };
        l.integrate(&gear, t);
        assert_eq!(l.motor_j, 0.0);
        l.integrate(&gear, t + Duration::from_millis(100));
        assert!((l.motor_j - 0.21).abs() < 1e-9);
        l.integrate(&gear, t + Duration::from_secs(60));
        assert!((l.motor_j - 0.21).abs() < 1e-9, "止まっていた間は数えない");
    }

    #[test]
    fn file_is_complete_json_and_marks_unread_values() {
        let p = std::env::temp_dir().join(format!("namiashi_tele_{}.json", std::process::id()));
        let t = Telemetry::start(p.to_str(), [[10.0; 3]; 4], Some(18.0));
        t.phase("wait");
        std::thread::sleep(PERIOD * 3);
        let v: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&p).unwrap()).unwrap();
        assert_eq!((&v["phase"], v["low_volt"].as_f64()), (&"wait".into(), Some(18.0)));
        assert!(v["volt"].is_null() && v["temp"][0][0].is_null() && v["age_ms"].is_null());
        drop(t);
        let _ = std::fs::remove_file(p);
    }
}
