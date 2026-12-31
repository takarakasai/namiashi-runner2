//! モデルベースの歩行（misa-runner の MPC 歩容 + WBC）を、方策と切り替えて使うための包み（`--mbc`）。
//!
//! 方策と同じ足の位置に立つように組み立て、実機に触れないまま立ち姿勢まで進めておく。だから切り替えた周期から歩ける。
//! モータへ送れるのは目標角だけなので、WBC の前置トルクは「τ / 位置ゲイン」だけ目標角をずらして出す。

use crate::yield_push::foot;
use misa_core::{GaitSelect, Intent, ModeRequest, Observation, Velocity};
use misa_policy_runner::namiashi::misa_to_isaac;
use misa_runner::config::{GaitControllerKind, StanceFeet, WbcOutput};
use misa_runner::controller::Controller;
use misa_runner::estimator::{velocities_from, BodyEstimator};
use misa_runner::jointvec::JointVec;
use misa_runner::wbc::WbcRunner;
use misa_runner::{misa_core, AppConfig};

/// 歩容と、WBC の前置トルクを目標角に直すときの位置ゲイン [N·m/rad]。
#[derive(Clone, Debug)]
pub(crate) struct WalkerCfg {
    pub robot: String,
    pub misa: String,
    pub gait: GaitSelect,
    /// WBC（と MPC）を使う。使わないと、歩容の逆運動学だけで歩く。
    pub wbc: bool,
    /// 実機の本当のゲインより小さいと、トルクを足しすぎて傾く。大きい側は安全。
    pub kp: f64,
    /// 速度の上限 [前後, 横, 旋回]。
    pub max: [f64; 3],
}

pub(crate) struct Walker {
    ctl: Controller,
    est: BodyEstimator,
    wbc: Option<WbcRunner>,
    cfg: WalkerCfg,
}

fn to_isaac(q: &JointVec) -> [f64; 12] {
    let mut o = [0.0; 12];
    for i in 0..12 {
        o[misa_to_isaac(i)] = q.legs[i / 3][i % 3];
    }
    o
}

fn from_isaac(q: &[f64; 12]) -> JointVec {
    let mut o = JointVec::zeros();
    for i in 0..12 {
        o.legs[i / 3][i % 3] = q[misa_to_isaac(i)];
    }
    o
}

impl Walker {
    /// `stand` は方策の標準姿勢（Isaac 型順）。
    pub(crate) fn new(cfg: WalkerCfg, stand: &[f64; 12]) -> Result<Self, String> {
        let mut c = AppConfig::load(&cfg.robot)?;
        c.control.model = cfg.misa.clone();
        c.control.transition_s = 0.02;
        let f: [[f64; 3]; 4] = std::array::from_fn(|l| foot(stand, l));
        let g = &mut c.gait;
        g.stance_feet_body = Some(StanceFeet { fl: f[0], fr: f[1], rl: f[2], rr: f[3] });
        // MPC の結果（接地力）は WBC しか使わない
        g.controller = if cfg.wbc { GaitControllerKind::Mpc } else { GaitControllerKind::Champ };
        // robots/namiashi_mpc_wbc.toml（MuJoCo で詰めた値）と同じ
        (g.trot_cycle_s, g.walk_cycle_s, g.crawl_cycle_s) = (Some(0.32), Some(0.5), Some(0.8));
        (g.swing_height_m, g.mpc_capture_point_gain_s) = (0.04, 0.0);
        (g.max_vx_m_s, g.max_vy_m_s, g.max_wz_rad_s) = (cfg.max[0], cfg.max[1], cfg.max[2]);
        c.wbc.enabled = cfg.wbc;
        c.wbc.output = WbcOutput::Position;
        let robot = misa_runner::robot::load_from_config(&c)?;
        let wbc = WbcRunner::new(&robot, &c.wbc)?;
        let est = BodyEstimator::with_passive_scale(&robot, c.gait.estimator, c.gait.contact_passive_scale)
            .with_filters(c.gait.imu_gyro_lpf_hz, c.gait.estimator_velocity_lpf_hz);
        let mut w = Self { ctl: Controller::new(robot, c), est, wbc, cfg };
        let q = from_isaac(stand);
        let mut d = f64::INFINITY;
        for _ in 0..200 {
            let t = to_isaac(&w.ctl.tick(&w.intent([0.0; 3]), &q, [0.0; 3], 0.02).targets);
            d = t.iter().zip(stand).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
            if w.at_rest() && w.ctl.gait_select() == w.cfg.gait && d < 0.05 {
                return Ok(w);
            }
        }
        Err(format!("--mbc: 歩容の立ち姿勢に入れません（方策の姿勢と {:.1}° 違う）", d.to_degrees()))
    }

    fn intent(&self, cmd: [f64; 3]) -> Intent {
        Intent {
            velocity: Velocity { vx_m_s: cmd[0], vy_m_s: cmd[1], wz_rad_s: cmd[2] },
            mode: ModeRequest::Walk,
            gait: self.cfg.gait,
            link_ok: true,
            ..Intent::default()
        }
    }

    /// 速度 0 で 4 脚とも接地している。
    pub(crate) fn at_rest(&self) -> bool {
        self.ctl.is_standing_still()
    }

    /// 1 tick の目標角（Isaac 型順）。
    pub(crate) fn step(&mut self, obs: &Observation, cmd: [f64; 3], dt: f64) -> [f64; 12] {
        let cmd = std::array::from_fn(|k| cmd[k].clamp(-self.cfg.max[k], self.cfg.max[k]));
        let mut q = JointVec::zeros();
        for i in 0..12 {
            q.legs[i / 3][i % 3] = obs.axes()[i].position_rad;
        }
        let qd = velocities_from(obs);
        let imu = obs.imu.unwrap_or_default();
        let out = self.ctl.tick(&self.intent(cmd), &q, imu.rpy_rad, dt);
        let body = self.est.estimate(&q, &qd, &out.targets, imu.rpy_rad, imu.gyro_rad_s, Some(imu.accel_m_s2), out.stance, dt);
        self.ctl.observe_body(&body);
        let mut t = out.targets;
        if let Some(p) = self.wbc.as_mut().and_then(|w| w.tick(&out, obs, &q, &qd, &body, dt)) {
            self.ctl.wbc_stop_request(p.status.stop_requested);
            for (l, leg) in p.legs.iter().enumerate() {
                for (k, a) in leg.iter().enumerate() {
                    t.legs[l][k] = a.position_rad + a.torque_nm / self.cfg.kp;
                }
            }
        }
        to_isaac(&t)
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    pub(crate) fn load(gait: GaitSelect, stand: &[f64; 12]) -> Walker {
        let d = env!("CARGO_MANIFEST_DIR");
        let cfg = WalkerCfg {
            robot: format!("{d}/robots/namiashi_lw1.toml"),
            misa: format!("{d}/sim/tests/fixtures/namiashi/namiashi_lw1.misa"),
            gait,
            wbc: true,
            kp: 32.0,
            max: [0.3, 0.08, 0.6],
        };
        Walker::new(cfg, stand).expect("walker")
    }

    /// 切り替えた最初の目標角が、どの歩容でも方策の立ち姿勢のすぐ近くにある。
    #[test]
    fn starts_from_the_policy_stance() {
        let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/fixtures/nrl/t45_model_1499.onnx");
        let stand = crate::nrl::NrlController::load(dir).unwrap().default_pose_isaac();
        let mut obs = Observation::empty(13, 4);
        obs.imu = Some(Default::default());
        for i in 0..12 {
            obs.get_mut(misa_core::AxisId::new(i as u16)).unwrap().position_rad = stand[misa_to_isaac(i)];
        }
        for g in [GaitSelect::Crawl, GaitSelect::Walk, GaitSelect::Trot] {
            let q = load(g, &stand).step(&obs, [0.0; 3], 0.02);
            for i in 0..12 {
                assert!((q[i] - stand[i]).abs() < 0.15, "{g:?} 関節 {i}: {} / {}", q[i], stand[i]);
            }
        }
    }
}
