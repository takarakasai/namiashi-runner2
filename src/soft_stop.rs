//! 終わり方。いきなり脱力すると胴体がほぼ自由落下するので、その前に下ろす・沈める。
//!
//! - [`lower`]: 位置指令で伏せ姿勢までゆっくり下ろす（通常の終了）。
//! - [`brake`]: 速度 0 を指令する。モータの速度ループが P だけなら、関節の速さに比例した
//!   抵抗 = 粘性ダンピングになる。目標角が無いので、倒れた姿勢でも無理に動かさない（中断・CH5）。
//!   途中では打ち切れない。すぐ力を抜くにはモータ電源を切る。
//!
//! **どちらも脱力はしない。** 最後の `disarm` は呼び手が必ず行う。

use misa_runner::misa_core::{AxisCommand, AxisId, Command, ControlMode, Observation, Plant};
use misa_runner::AppConfig;

use crate::policy::{obs_input, CONTROL_DT, TILT_ABORT_RAD};

const LOWER_SECS: f64 = 2.0;
/// 立位から沈み切るまで（中断）。
pub(crate) const BRAKE_SECS: f64 = 4.0;
/// 伏せまで下ろしたあとの仕上げ。
pub(crate) const SETTLE_SECS: f64 = 0.3;
/// 膝は畳み切りの突き当たりがゼロ点なので、押し込まないよう手前で止める [rad]。
const CALF_MARGIN_RAD: f64 = 0.03;

/// 伏せ姿勢（脚 FL,FR,RL,RR × hip,thigh,calf）。プロファイルのゼロ出し姿勢を使う。
/// 膝が畳まれた姿勢でなければ伏せではない機体なので `None`。
pub(crate) fn prone_pose(cfg: &AppConfig) -> Option<[f64; 12]> {
    let serial = cfg.hardware.serial().ok()?;
    let mut q = [f64::NAN; 12];
    for (leg, name) in ["FL", "FR", "RL", "RR"].iter().enumerate() {
        let bus = serial.legs.bus.iter().find(|b| b.leg == *name)?;
        for k in 0..3 {
            q[leg * 3 + k] = bus.motors.get(k)?.zero_pose_rad;
        }
        if q[leg * 3 + 2] > -2.3 {
            return None;
        }
        q[leg * 3 + 2] += CALF_MARGIN_RAD;
    }
    Some(q)
}

/// 今の姿勢から `prone` へ下ろす。`cancel` が真になるか、傾きが中断の角度を超えたら途中で `false` を返す。
#[allow(clippy::too_many_arguments)]
pub(crate) fn lower(
    plant: &mut impl Plant,
    cmd: &mut Command,
    obs: &mut Observation,
    prone: &[f64; 12],
    (kp, kd, max_speed): (f64, f64, f64),
    cancel: &mut dyn FnMut() -> bool,
    wait: &mut dyn FnMut(),
) -> Result<bool, String> {
    let mut from = [0.0; 12];
    for (i, f) in from.iter_mut().enumerate() {
        *f = obs.get(AxisId::new(i as u16)).ok_or("脚 12 軸の観測が足りません")?.position_rad;
    }
    let n = (LOWER_SECS / CONTROL_DT) as u64;
    for t in 0..=n {
        if cancel() || obs_input(obs)?.1 > TILT_ABORT_RAD {
            return Ok(false);
        }
        let x = t as f64 / n as f64;
        let p = x * x * (3.0 - 2.0 * x);
        for i in 0..12 {
            if let Some(a) = cmd.get_mut(AxisId::new(i as u16)) {
                *a = AxisCommand {
                    mode: ControlMode::Position,
                    position_rad: from[i] + p * (prone[i] - from[i]),
                    velocity_rad_s: max_speed,
                    torque_ff_nm: 0.0,
                    kp_nm_per_rad: kp,
                    kd_nm_s_per_rad: kd,
                };
            }
        }
        plant.exchange(cmd, obs)?;
        wait();
    }
    Ok(true)
}

/// 速度 0 で `secs` だけ粘らせる。通信エラーが出ても残りの軸のために続ける。
pub(crate) fn brake(
    plant: &mut impl Plant,
    cmd: &mut Command,
    obs: &mut Observation,
    secs: f64,
    wait: &mut dyn FnMut(),
) {
    for i in 0..12 {
        if let Some(a) = cmd.get_mut(AxisId::new(i as u16)) {
            *a = AxisCommand {
                mode: ControlMode::Velocity,
                position_rad: 0.0,
                velocity_rad_s: 0.0,
                torque_ff_nm: 0.0,
                kp_nm_per_rad: 0.0,
                kd_nm_s_per_rad: 0.0,
            };
        }
    }
    for _ in 0..(secs / CONTROL_DT) as u64 {
        let _ = plant.exchange(cmd, obs);
        wait();
    }
}

#[cfg(all(test, feature = "sim"))]
mod tests {
    use super::*;
    use misa_plant_mujoco::{MujocoPlant, SimOptions};
    use misa_policy_runner::namiashi::{misa_to_isaac, DEFAULT_ISAAC};

    /// LW1 の伏せ姿勢。
    const PRONE: [f64; 12] = [
        0.5795, 1.1939, -2.6669, -0.5953, 1.1929, -2.6669, 0.5549, 1.1309, -2.6669, -0.5555, 1.1155, -2.6669,
    ];

    /// 立位から終わらせて、胴体が下がる最大の速さ [m/s] と最後の高さ [m] を返す。
    fn drop_from_stand(how: &str) -> (f64, f64) {
        let cfg = AppConfig::load("robots/namiashi.toml").unwrap();
        let axes = misa_runner::snapshot::axis_layout(&cfg).unwrap().table;
        let n = axes.len();
        let home = axes
            .axes()
            .iter()
            .enumerate()
            .map(|(i, a)| (a.name.clone(), if i < 12 { DEFAULT_ISAAC[misa_to_isaac(i)] } else { 0.0 }))
            .collect();
        let opts = SimOptions {
            misa_path: "sim/tests/fixtures/namiashi/namiashi_meas.misa".into(),
            control_period_s: CONTROL_DT,
            timestep_s: Some(0.005),
            actuator_kp: 31.0,
            actuator_kv: 1.04,
            velocity_kv: 1.04, // 実機の速度ゲイン 10（膝 3）に相当
            base_height_m: 0.27,
            home,
            root_link: "trunk".into(),
            ..SimOptions::default()
        };
        let mut plant = MujocoPlant::new(axes, &opts).unwrap();
        let mut obs = Observation::empty(n, 4);
        let mut cmd = Command::idle(n);
        crate::policy::write_leg_targets(&mut cmd, &DEFAULT_ISAAC, 31.0, 1.04, 0.0);
        for _ in 0..50 {
            plant.exchange(&cmd, &mut obs).unwrap();
        }
        struct Probe {
            p: MujocoPlant,
            z: f64,
            v: f64,
        }
        impl Plant for Probe {
            fn axes(&self) -> &misa_runner::misa_core::AxisTable {
                self.p.axes()
            }
            fn capabilities(&self) -> &misa_runner::misa_core::PlantCaps {
                self.p.capabilities()
            }
            fn arm(&mut self) -> Result<(), String> {
                Ok(())
            }
            fn disarm(&mut self) -> Result<(), String> {
                Ok(())
            }
            fn exchange(&mut self, c: &Command, o: &mut Observation) -> Result<(), String> {
                self.p.exchange(c, o)?;
                let z = self.p.base_position().unwrap()[2];
                self.v = self.v.max((self.z - z) / CONTROL_DT);
                self.z = z;
                Ok(())
            }
        }
        let z = plant.base_position().unwrap()[2];
        let mut p = Probe { p: plant, z, v: 0.0 };
        let (mut no, mut nop) = (|| false, || ());
        match how {
            "limp" => {
                for i in 0..12 {
                    let a = cmd.get_mut(AxisId::new(i as u16)).unwrap();
                    a.mode = ControlMode::Torque;
                    a.torque_ff_nm = 0.0;
                }
                for _ in 0..75 {
                    p.exchange(&cmd, &mut obs).unwrap();
                }
            }
            "brake" => brake(&mut p, &mut cmd, &mut obs, BRAKE_SECS, &mut nop),
            // 下ろす途中で CH5 を脱力にした。
            "cancelled" => {
                let mut k = 0;
                let mut ch5 = || {
                    k += 1;
                    k > 40
                };
                assert!(!lower(&mut p, &mut cmd, &mut obs, &PRONE, (31.0, 1.04, 0.0), &mut ch5, &mut nop).unwrap());
                brake(&mut p, &mut cmd, &mut obs, BRAKE_SECS, &mut nop);
            }
            _ => assert!(lower(&mut p, &mut cmd, &mut obs, &PRONE, (31.0, 1.04, 0.0), &mut no, &mut nop).unwrap()),
        }
        (p.v, p.z)
    }

    #[test]
    fn soft_endings_are_slower_than_going_limp() {
        let (limp, brake, lower) = (drop_from_stand("limp"), drop_from_stand("brake"), drop_from_stand("lower"));
        let cancelled = drop_from_stand("cancelled");
        assert!(cancelled.0 < 0.6 * limp.0 && cancelled.1 < 0.08, "{cancelled:?} {limp:?}");
        eprintln!("下がる最大の速さ / 最後の高さ: 脱力 {limp:?} ブレーキ {brake:?} 下ろす {lower:?} 途中で CH5 {cancelled:?}");
        assert!(brake.0 < 0.6 * limp.0, "{brake:?} {limp:?}");
        assert!(lower.0 < 0.6 * limp.0, "{lower:?} {limp:?}");
        // 残った高さは最後に自由落下する。
        assert!(brake.1 < 0.08 && lower.1 < 0.08, "沈み切っていない {brake:?} {lower:?}");
    }
}
