//! 電池の残量の見積もり。**電流は測っていない。** モータの電力（電流と回転からの計算）と、それ以外の
//! 一定の電力（SBC・モータの基板）を足して積む。脱力中の電圧が低ければ、残量を下へ直す。

/// LiFePO4 6 直の公称電圧 [V]（3.2 V × 6）。
pub const NOMINAL_V: f64 = 19.2;
/// これより高ければ電池ではなく電源装置（6 直の満充電は 21.9 V）。
pub const EXTERNAL_V: f64 = 22.0;
/// 脱力中の電圧 → 残量はこれ以下。平らな領域（3.25〜3.35 V/セル）からは分からないので、下の端だけ使う。
const REST_CAPS: [(f64, f64); 3] = [(18.0, 0.0), (18.6, 0.05), (19.2, 0.2)];
/// 電圧で直すまでに、待機がこれだけ続いていること [s]。歩いた直後は低く出る。
const REST_SECS: f64 = 30.0;

/// 1 回ぶんの入力。
#[derive(Clone, Copy, Default)]
pub struct Input {
    /// モータの電源電圧。制御プログラムが動いていなければ `None`。
    pub volt: Option<f64>,
    /// (プロセス番号, モータの電力の累計 [J])
    pub motor: Option<(u64, f64)>,
    /// 励磁せずに待っている。
    pub resting: bool,
}

pub struct Battery {
    pub cap_wh: f64,
    pub base_w: f64,
    pub used_wh: f64,
    /// 電池で動いているか。電圧を一度も読めていなければ `None`。
    pub on_battery: Option<bool>,
    /// 平均の電力 [W]（約 60 秒）。
    pub avg_w: f64,
    /// 電池か分かる前に使った分 [Wh]。
    pending: f64,
    last: Option<(u64, f64)>,
    rest: f64,
}

impl Battery {
    pub fn new(cap_wh: f64, base_w: f64, used_wh: f64) -> Self {
        Self { cap_wh, base_w, used_wh, on_battery: None, avg_w: base_w, pending: 0.0, last: None, rest: 0.0 }
    }

    pub fn step(&mut self, dt: f64, x: Input) {
        let motor_j = match (x.motor, self.last) {
            // 画面側だけ起動し直したときに、前からの累計を二重に数えない。
            (Some(_), None) => 0.0,
            (Some((p, j)), Some((q, k))) if p == q => (j - k).max(0.0),
            (Some((_, j)), Some(_)) => j,
            (None, _) => 0.0,
        };
        self.last = x.motor.or(self.last);
        let e = (self.base_w * dt + motor_j) / 3600.0;
        if dt > 0.0 {
            let a = (dt / 60.0).min(1.0);
            self.avg_w += a * (e * 3600.0 / dt - self.avg_w);
        }
        if let Some(v) = x.volt {
            let on = v <= EXTERNAL_V;
            if self.on_battery.is_none() && on {
                self.used_wh += self.pending;
            }
            self.on_battery = Some(on);
        }
        match self.on_battery {
            Some(true) => self.used_wh += e,
            Some(false) => {}
            None => self.pending += e,
        }
        self.rest = if x.resting && self.on_battery == Some(true) { self.rest + dt } else { 0.0 };
        if let (true, Some(v)) = (self.rest >= REST_SECS, x.volt) {
            if let Some((_, cap)) = REST_CAPS.iter().find(|(lim, _)| v < *lim) {
                self.used_wh = self.used_wh.max((1.0 - cap) * self.cap_wh);
            }
        }
    }

    /// 残量（0..1）。
    pub fn left(&self) -> f64 {
        (1.0 - self.used_wh / self.cap_wh).clamp(0.0, 1.0)
    }

    /// 今のペースでの残り時間 [分]。
    pub fn minutes(&self) -> Option<f64> {
        (self.avg_w > 0.5).then(|| self.left() * self.cap_wh / self.avg_w * 60.0)
    }

    pub fn full(&mut self) {
        (self.used_wh, self.pending) = (0.0, 0.0);
    }

    /// 電源装置の電流計の値から、モータ以外の電力を合わせる。
    pub fn calibrate(&mut self, volt: f64, amps: f64, motor_w: f64) -> Result<f64, String> {
        let w = volt * amps - motor_w;
        if !(0.5..=60.0).contains(&w) {
            return Err(format!("{volt:.1} V × {amps} A からモータの {motor_w:.1} W を引くと {w:.1} W になり、値がおかしいようです"));
        }
        self.base_w = w;
        Ok(w)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(b: &mut Battery, secs: u32, x: Input) {
        (0..secs * 10).for_each(|_| b.step(0.1, x));
    }
    fn at(v: f64) -> Input {
        Input { volt: Some(v), ..Default::default() }
    }

    #[test]
    fn counts_base_and_motor_energy_only_on_battery() {
        let mut b = Battery::new(20.0, 10.0, 0.0);
        run(&mut b, 360, at(24.2));
        assert_eq!((b.used_wh, b.on_battery), (0.0, Some(false)));
        run(&mut b, 360, at(20.0));
        assert!((b.used_wh - 1.0).abs() < 1e-6 && (b.left() - 0.95).abs() < 1e-6);
        b.step(0.0, Input { motor: Some((1, 100.0)), ..at(20.0) });
        assert!((b.used_wh - 1.0).abs() < 1e-6, "最初に見た累計は数えない");
        b.step(0.0, Input { motor: Some((1, 3700.0)), ..at(20.0) });
        assert!((b.used_wh - 2.0).abs() < 1e-6);
        b.step(0.0, Input { motor: Some((2, 3600.0)), ..at(20.0) });
        assert!((b.used_wh - 3.0).abs() < 1e-6, "起動し直したら 0 から");
    }

    #[test]
    fn energy_before_the_source_is_known_is_kept_for_battery_only() {
        for (v, want) in [(20.0, 1.0), (24.0, 0.0)] {
            let mut b = Battery::new(20.0, 10.0, 0.0);
            run(&mut b, 360, Input::default());
            assert_eq!(b.used_wh, 0.0);
            b.step(0.0, at(v));
            assert!((b.used_wh - want).abs() < 1e-6);
        }
        // 制御プログラムの起動し直しで電圧が途切れても、電池のまま数える。
        let mut b = Battery::new(20.0, 10.0, 0.0);
        b.step(0.0, at(20.0));
        run(&mut b, 360, Input::default());
        assert!((b.used_wh - 1.0).abs() < 1e-6);
    }

    #[test]
    fn low_resting_voltage_pulls_the_estimate_down() {
        let mut b = Battery::new(20.0, 0.0, 0.0);
        run(&mut b, 60, at(18.5));
        assert_eq!(b.left(), 1.0, "歩行中の電圧では直さない");
        let rest = |v| Input { resting: true, ..at(v) };
        run(&mut b, 20, rest(18.5));
        assert_eq!(b.left(), 1.0, "まだ落ち着いていない");
        run(&mut b, 20, rest(18.5));
        assert!((b.left() - 0.05).abs() < 1e-9);
        run(&mut b, 60, rest(20.0));
        assert!((b.left() - 0.05).abs() < 1e-9, "電圧が戻っても増やさない");
        b.full();
        assert_eq!(b.left(), 1.0);
    }

    #[test]
    fn calibration_rejects_nonsense() {
        let mut b = Battery::new(20.0, 10.0, 0.0);
        assert!((b.calibrate(24.0, 0.5, 2.0).unwrap() - 10.0).abs() < 1e-9);
        for a in [0.0, -1.0, f64::NAN, 9.0] {
            assert!(b.calibrate(24.0, a, 0.0).is_err());
        }
        assert!((b.base_w - 10.0).abs() < 1e-9);
    }
}
