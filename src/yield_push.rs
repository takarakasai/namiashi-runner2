//! `--yield-push V` — 立っているときに押されたら、押された向きへ歩いて逃げる。
//!
//! 指令ゼロでは歩容のリズム信号（位相）が止まるので、方策だけでは足踏みで逃げられず、踏ん張って倒れる。
//! 足先の中心に対する胴の位置（関節角の順運動学を重力の向きで水平に直したもの）が、立っているときの値から
//! ずれたら押されたとみなし、その向きへ V m/s の指令を [`HOLD_TICKS`] だけ入れる。止まってから [`BLIND_TICKS`]
//! 待ち、揺れが収まってから立っているときの値を取り直す。
//!
//! 値は MuJoCo の手の押し込み（0.2〜0.5 m/s × 10〜35 cm、4 方向）で決めた。見直しを 0.3 s に縮めると、
//! 止まりきる前の揺れで歩き出しを繰り返す。過去の実機の記録（立っていた 552 s、手で押した試験を含む）に当てると、
//! 反応は 14 回（揺れが収まるのを待たず 15 mm で見ると 31 回）。sim では押さないかぎり 0 回なので、値を変えるなら実機の記録でも確かめる。

/// 押されたとみなす胴のずれ [m]。
const THRESHOLD_M: f64 = 0.02;
/// ずれの速さを足し込む時間 [s]。速い押しほど早く気づく。
const LEAD_S: f64 = 0.08;
const HOLD_TICKS: u32 = 40;
const BLIND_TICKS: u32 = 25;
/// 直近 [`CALM_TICKS`] の動きの幅がこれ未満 [m] になってから、立っているときの値を取る。収まらなくても [`CALM_MAX_TICKS`] で取る
/// （押され続けているとき）。実機は止まった後も ±1 cm・約 1 s 周期で揺れ、その途中の値を取ると揺れの反対側で歩き出す。
const CALM_M: f64 = 0.005;
const CALM_TICKS: usize = 15;
const CALM_MAX_TICKS: u32 = 150;
/// 立っているときの値の追従（1 tick あたり）。
const BASE_RATE: f64 = 0.02;
/// 逃げている間と止まるときの、指令の変化の速さの上限 [m/s²]。学習の 0.5 では間に合わない。
pub(crate) const RAMP_M_S2: f64 = 2.0;
/// [`BURST_TICKS`] の間に [`BURST_MAX`] 回逃げたら、誤検知かもしれないので [`REST_TICKS`] 休む。
const BURST_MAX: usize = 5;
const BURST_TICKS: u64 = 500;
const REST_TICKS: u32 = 500;

/// LW1 の脚の寸法 [m]（namiashi_rl の assets/namiashi.xml と同じ）。
pub(crate) const HIP_X: f64 = 0.148;
const HIP_Y: f64 = 0.034;
const THIGH_Y: f64 = 0.07513;
const THIGH: f64 = 0.15226;
const CALF: f64 = 0.1528;

/// 足先の位置（胴体の座標）。`q` は Isaac 型順（股 4・腿 4・膝 4、それぞれ FL FR RL RR）。
pub(crate) fn foot(q: &[f64; 12], leg: usize) -> [f64; 3] {
    let front = if leg < 2 { 1.0 } else { -1.0 };
    let left = if leg % 2 == 0 { 1.0 } else { -1.0 };
    let (hip, th, ca) = (q[leg], q[4 + leg], q[8 + leg]);
    let x = -THIGH * th.sin() - CALF * (th + ca).sin();
    let z = -THIGH * th.cos() - CALF * (th + ca).cos();
    let y = left * THIGH_Y;
    let (s, c) = hip.sin_cos();
    [front * HIP_X + x, left * HIP_Y + c * y - s * z, s * y + c * z]
}

/// [`foot`] の逆: 足先の位置から 1 本の脚の [股, 腿, 膝]（膝は後ろ曲げ）。届かないときは脚を伸ばしきる。
pub(crate) fn leg_ik(p: [f64; 3], leg: usize) -> [f64; 3] {
    let front = if leg < 2 { 1.0 } else { -1.0 };
    let left = if leg % 2 == 0 { 1.0 } else { -1.0 };
    let (x, y) = (p[0] - front * HIP_X, p[1] - left * HIP_Y);
    let ty = left * THIGH_Y;
    let z = -(y * y + p[2] * p[2] - ty * ty).max(1e-6).sqrt();
    let hip = p[2].atan2(y) - z.atan2(ty);
    let hip = hip.sin().atan2(hip.cos());
    let k = ((x * x + z * z - THIGH * THIGH - CALF * CALF) / (2.0 * THIGH * CALF)).clamp(-1.0, 1.0);
    let ca = -k.acos();
    let th = (-x).atan2(-z) - (CALF * ca.sin()).atan2(THIGH + CALF * ca.cos());
    [hip, th, ca]
}

/// 4 足の中心から見た胴の水平の位置 [m]（前, 左）。`g` は胴体の座標の重力の向き（単位ベクトル）。
fn trunk_over_feet(q: &[f64; 12], g: [f64; 3]) -> [f64; 2] {
    let mut m = [0.0; 3];
    for leg in 0..4 {
        for (a, b) in m.iter_mut().zip(foot(q, leg)) {
            *a += b / 4.0;
        }
    }
    let up = [-g[0], -g[1], -g[2]];
    let n = (1.0 - up[0] * up[0]).max(1e-6).sqrt();
    let x = [(1.0 - up[0] * up[0]) / n, -up[0] * up[1] / n, -up[0] * up[2] / n];
    let y = [up[1] * x[2] - up[2] * x[1], up[2] * x[0] - up[0] * x[2], up[0] * x[1] - up[1] * x[0]];
    let dot = |a: [f64; 3]| -(a[0] * m[0] + a[1] * m[1] + a[2] * m[2]);
    [dot(x), dot(y)]
}

#[derive(Default)]
pub(crate) struct Yielder {
    speed: f64,
    prev: Option<[f64; 2]>,
    window: std::collections::VecDeque<[f64; 2]>,
    vel: [f64; 2],
    base: Option<[f64; 2]>,
    quiet: u32,
    active: u32,
    dir: [f64; 2],
    stopping: bool,
    tick: u64,
    recent: Vec<u64>,
    rest: u32,
    pub(crate) count: u32,
}

impl Yielder {
    pub(crate) fn new(speed: f64) -> Self {
        Self { speed, ..Self::default() }
    }

    /// 1 tick。`driving` は操縦の指令が入っているとき、`settled` は減速し終わって高さも動いていないとき。
    /// 返り値は逃げる指令（前, 左）[m/s]。
    pub(crate) fn step(&mut self, q: &[f64; 12], gravity_b: [f64; 3], driving: bool, settled: bool, dt: f64) -> Option<[f64; 2]> {
        self.tick += 1;
        let o = trunk_over_feet(q, gravity_b);
        let p = self.prev.replace(o).unwrap_or(o);
        for i in 0..2 {
            self.vel[i] = 0.6 * self.vel[i] + 0.4 * (o[i] - p[i]) / dt;
        }
        self.window.push_back(o);
        if self.window.len() > CALM_TICKS {
            self.window.pop_front();
        }
        if driving {
            (self.quiet, self.active, self.base, self.stopping) = (0, 0, None, false);
            return None;
        }
        if self.active > 0 {
            self.active -= 1;
            if self.active == 0 {
                (self.quiet, self.base, self.stopping) = (0, None, true);
                return None;
            }
            return Some(self.dir);
        }
        if !settled {
            (self.quiet, self.base) = (0, None);
            return None;
        }
        self.rest = self.rest.saturating_sub(1);
        self.quiet = self.quiet.saturating_add(1);
        if self.quiet < BLIND_TICKS {
            return None;
        }
        self.stopping = false;
        if self.base.is_none() && self.quiet < CALM_MAX_TICKS && !self.calm() {
            return None;
        }
        let b = self.base.get_or_insert(o);
        let e = [o[0] - b[0] + LEAD_S * self.vel[0], o[1] - b[1] + LEAD_S * self.vel[1]];
        let n = e[0].hypot(e[1]);
        if n <= THRESHOLD_M || self.rest > 0 {
            for i in 0..2 {
                b[i] += BASE_RATE * (o[i] - b[i]);
            }
            return None;
        }
        let now = self.tick;
        self.recent.retain(|t| now - t < BURST_TICKS);
        if self.recent.len() >= BURST_MAX {
            self.recent.clear();
            self.rest = REST_TICKS;
            eprintln!("\r\npolicy: 押されて逃げる動きが続いたので {:.0} 秒休みます\r", REST_TICKS as f64 * dt);
            return None;
        }
        self.recent.push(now);
        self.count += 1;
        self.active = HOLD_TICKS;
        self.dir = [e[0] / n * self.speed, e[1] / n * self.speed];
        Some(self.dir)
    }

    fn calm(&self) -> bool {
        (0..2).all(|i| {
            let (lo, hi) = self.window.iter().fold((f64::MAX, f64::MIN), |(l, h), w| (l.min(w[i]), h.max(w[i])));
            hi - lo < CALM_M
        })
    }

    /// 指令を速く変えてよいか（逃げている間と、その後に止まるまで）。
    pub(crate) fn fast(&self) -> bool {
        self.active > 0 || self.stopping
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const G: [f64; 3] = [0.0, 0.0, -1.0];
    const STAND: [f64; 12] = [0.0, 0.0, 0.0, 0.0, 0.7, 0.7, 0.7, 0.7, -1.4, -1.4, -1.4, -1.4];

    /// 胴を（前, 左）へ d だけ動かした関節角（足先は固定、ニュートン法）。
    fn shifted(d: [f64; 2]) -> [f64; 12] {
        let mut q = STAND;
        for leg in 0..4 {
            let f0 = foot(&STAND, leg);
            let want = [f0[0] - d[0], f0[1] - d[1], f0[2]];
            for _ in 0..60 {
                for (j, ax) in [(leg, 1), (4 + leg, 0), (8 + leg, 2)] {
                    let e = want[ax] - foot(&q, leg)[ax];
                    let mut r = q;
                    r[j] += 1e-5;
                    let g = (foot(&r, leg)[ax] - foot(&q, leg)[ax]) / 1e-5;
                    q[j] += 0.7 * e / g;
                }
            }
            for ax in 0..3 {
                assert!((foot(&q, leg)[ax] - want[ax]).abs() < 1e-4, "leg {leg} {d:?}");
            }
        }
        q
    }

    /// MuJoCo の足先（namiashi_rl の学習と同じ寸法のモデル）と合う。
    #[test]
    fn foot_matches_mujoco() {
        let q = [
            0.1551, 0.151, 0.3908, -0.1231, 0.6736, 0.5929, 0.8894, 0.5753, -1.2719, -1.3277, -1.5407, -1.3917,
        ];
        let want = [
            [0.139083, 0.146116, -0.230711],
            [0.165365, -0.072226, -0.24822],
            [-0.173629, 0.186289, -0.172414],
            [-0.1195, -0.137097, -0.221412],
        ];
        for (leg, w) in want.iter().enumerate() {
            for ax in 0..3 {
                assert!((foot(&q, leg)[ax] - w[ax]).abs() < 1e-5, "leg {leg} {:?} {w:?}", foot(&q, leg));
            }
        }
    }

    /// 胴が傾いても、水平に直した位置で測る（頭下げなら、胴は足先の中心より前へ出る）。
    #[test]
    fn tilt_is_levelled() {
        let a = 0.1_f64;
        let flat = trunk_over_feet(&STAND, G);
        let o = trunk_over_feet(&STAND, [a.sin(), 0.0, -a.cos()]);
        let z = foot(&STAND, 0)[2];
        assert!((o[0] - (flat[0] * a.cos() - z * a.sin())).abs() < 1e-9 && o[0] > flat[0] + 0.02, "{o:?}");
        assert!(o[1].abs() < 1e-9);
        let o = trunk_over_feet(&STAND, [0.0, a.sin(), -a.cos()]);
        assert!((o[1] + z * a.sin()).abs() < 1e-9, "{o:?}");
    }

    #[test]
    fn flees_the_way_it_is_pushed_and_stops() {
        for (d, name) in [([1.0, 0.0], "前"), ([-1.0, 0.0], "後"), ([0.0, 1.0], "左"), ([0.0, -1.0], "右")] {
            let mut y = Yielder::new(0.3);
            for _ in 0..100 {
                assert_eq!(y.step(&STAND, G, false, true, 0.02), None);
            }
            // 0.2 m/s で押される
            let mut hit = None;
            for k in 1..20 {
                let s = 0.2 * 0.02 * k as f64;
                if let Some(c) = y.step(&shifted([d[0] * s, d[1] * s]), G, false, true, 0.02) {
                    hit = Some((k, c));
                    break;
                }
            }
            let (k, c) = hit.expect(name);
            assert!(k <= 8, "{name}: {k} tick");
            assert!((c[0] - 0.3 * d[0]).abs() < 0.02 && (c[1] - 0.3 * d[1]).abs() < 0.02, "{name}: {c:?}");
            // 押すのをやめれば、いちど逃げて終わり
            let n = (0..200).filter(|_| y.step(&STAND, G, false, true, 0.02).is_some()).count();
            assert_eq!(n as u32, HOLD_TICKS - 1);
            assert_eq!(y.count, 1);
        }
    }

    #[test]
    fn ignores_small_sway_slow_settling_and_driving() {
        let mut y = Yielder::new(0.3);
        for k in 0..1500 {
            let t = k as f64 * 0.02;
            // 5 mm・1 Hz の揺れと、1 mm/s のゆっくりしたずれ
            let s = 0.005 * (std::f64::consts::TAU * t).sin() + 0.001 * t;
            assert_eq!(y.step(&shifted([s, 0.0]), G, false, true, 0.02), None, "t={t}");
        }
        let mut y = Yielder::new(0.3);
        for k in 0..300 {
            let s = 0.04 * (k as f64 * 0.3).sin();
            assert_eq!(y.step(&shifted([s, s]), G, true, true, 0.02), None);
        }
        assert!(!y.fast());
        // 指令を離しても、減速し終わって 0.5 s たつまでは見ない
        for k in 0..60 {
            let s = 0.04 * (k as f64 * 0.3).sin();
            assert_eq!(y.step(&shifted([s, s]), G, false, false, 0.02), None);
        }
    }

    /// 歩いて止まった直後の、だんだん収まる揺れ（±12 mm から）では歩き出さない。
    #[test]
    fn waits_for_the_sway_after_stopping() {
        let mut y = Yielder::new(0.3);
        for k in 0..400 {
            let t = k as f64 * 0.02;
            let s = 0.012 * (-t / 0.8).exp() * (std::f64::consts::TAU * t).cos();
            assert_eq!(y.step(&shifted([0.0, s]), G, false, true, 0.02), None, "t={t}");
        }
    }

    /// 誤検知で歩き続けない。
    #[test]
    fn rests_after_a_burst() {
        let mut y = Yielder::new(0.3);
        let mut on = 0;
        for k in 0..1500 {
            let s = if (k / 50) % 2 == 0 { 0.0 } else { 0.05 };
            on += y.step(&shifted([s, 0.0]), G, false, true, 0.02).is_some() as u32;
        }
        assert!(y.count as usize <= 3 * BURST_MAX, "{}", y.count);
        assert!(on < 1500 / 2, "{on}");
    }
}
