//! Fixed 2 ms model grid. The four moves last 4, 12, 28 and 56 ms.
//! Compute each move's effect on the block endpoints at compile time.
#![expect(
    clippy::indexing_slicing,
    reason = "fixed 4-element horizon solver is statically bounded and verified panic-free by ARM elf-audit"
)]

use super::{Bounds, Observation};
use crate::ride::{KT, RADIUS};

type Vector = [f32; 4];
type Matrix = [Vector; 4];
const TICKS: [u8; 4] = [2, 6, 14, 28];
const WEIGHTS: Vector = [2., 6., 14., 70.];
const P: f32 = 260_000.;
const P4: f32 = P / (0.061 * 0.061);
const RATE: f32 = 4000.;
const SURGE: f32 = 13_000.;
const SLEW: f32 = 0.08;

#[derive(Clone, Copy)]
pub(super) struct Model {
    pitch: f32,
    rate: f32,
    surge: f32,
    iq: f32,
    torque: f32,
}
impl Model {
    const ZERO: Self = Self {
        pitch: 0.,
        rate: 0.,
        surge: 0.,
        iq: 0.,
        torque: 0.,
    };
    pub(super) fn new(s: Observation, iq: f32, surge: f32, torque: f32) -> Self {
        Self {
            pitch: s.pitch.as_radians(),
            rate: s.rate.as_radians_per_second(),
            iq,
            surge,
            torque,
        }
    }
    pub(super) const fn advance(&mut self, amps: f32) {
        // Exact interval mean for a 2 ms first-order motor on this grid.
        let mean = self.iq + 0.367_879_45 * (amps - self.iq);
        self.iq += 0.632_120_55 * (amps - self.iq);
        let alpha = 2. * (self.torque - KT * mean - 120. * self.pitch - 6. * self.rate);
        self.pitch += 0.002 * self.rate + 0.000_002 * alpha;
        self.rate += 0.002 * alpha;
        self.surge = 0.996_008 * self.surge + 0.002 * KT * mean / (RADIUS * 88.4);
        self.torque *= 0.975_309_9;
    }
    const fn endpoints(mut self, moves: Vector) -> [Endpoint; 4] {
        let mut points = [Endpoint::ZERO; 4];
        let mut block = 0;
        while block < 4 {
            let mut tick = 0;
            while tick < TICKS[block] {
                self.advance(moves[block]);
                tick = tick.saturating_add(1);
            }
            points[block] = Endpoint {
                pitch: self.pitch,
                rate: self.rate,
                surge: self.surge,
            };
            block = block.saturating_add(1);
        }
        points
    }
}

#[derive(Clone, Copy)]
struct Endpoint {
    pitch: f32,
    rate: f32,
    surge: f32,
}
impl Endpoint {
    const ZERO: Self = Self {
        pitch: 0.,
        rate: 0.,
        surge: 0.,
    };
    // Keep the endpoint calculation in the caller's stack frame on Cortex-M.
    #[cfg_attr(target_arch = "arm", inline(always))]
    #[cfg_attr(
        target_arch = "arm",
        expect(
            clippy::inline_always,
            reason = "Keep the endpoint calculation in the caller's stack frame on Cortex-M."
        )
    )]
    fn moved(mut self, block: usize, moves: &Vector) -> Self {
        for (column, &amps) in EFFECT.iter().zip(moves) {
            let e = column[block];
            self.pitch += e.pitch * amps;
            self.rate += e.rate * amps;
            self.surge += e.surge * amps;
        }
        self
    }
}
const EFFECT: [[Endpoint; 4]; 4] = [
    Model::ZERO.endpoints([1., 0., 0., 0.]),
    Model::ZERO.endpoints([0., 1., 0., 0.]),
    Model::ZERO.endpoints([0., 0., 1., 0.]),
    Model::ZERO.endpoints([0., 0., 0., 1.]),
];

struct Problem<'a> {
    free: &'a [Endpoint; 4],
    issued: f32,
}
impl Problem<'_> {
    // Avoid stacking a second set of floating-point registers inside the solver.
    #[cfg_attr(target_arch = "arm", inline(always))]
    #[cfg_attr(
        target_arch = "arm",
        expect(
            clippy::inline_always,
            reason = "Avoid stacking a second set of floating-point registers inside the solver."
        )
    )]
    fn cost(&self, moves: &Vector) -> f32 {
        let mut cost = 0.;
        let mut prev = self.issued;
        for (b, &amps) in (0..4).zip(moves) {
            let e = self.free[b].moved(b, moves);
            let p2 = e.pitch * e.pitch;
            let du = amps - prev;
            cost += WEIGHTS[b]
                * ((P + 0.5 * P4 * p2) * p2 + RATE * e.rate * e.rate + SURGE * e.surge * e.surge)
                + f32::from(TICKS[b]) * amps * amps
                + SLEW * du * du;
            prev = amps;
        }
        cost
    }
    // Exclusive loop bounds remove the Cortex-M panic_bounds_check branch in the triangular solve.
    fn direction(&self, moves: &Vector, bounds: Bounds) -> Option<Vector> {
        let mut h = [[0.; 4]; 4];
        let mut grad = [0.; 4];
        for (i, &amps) in (0_usize..4).zip(moves) {
            let prev = if i == 0 {
                self.issued
            } else {
                moves[i.saturating_sub(1)]
            };
            h[i][i] = f32::from(TICKS[i]) + SLEW;
            grad[i] = f32::from(TICKS[i]) * amps + SLEW * (amps - prev);
            if i < 3 {
                let next = i.saturating_add(1);
                grad[i] += SLEW * (amps - moves[next]);
                h[i][i] += SLEW;
                h[next][i] = -SLEW;
            }
        }
        for (b, &free) in (0..4).zip(self.free) {
            let e = free.moved(b, moves);
            let cubic = P4 * e.pitch * e.pitch;
            for (i, col) in (0..b.saturating_add(1)).zip(&EFFECT) {
                let a = col[b];
                grad[i] += WEIGHTS[b]
                    * ((P + cubic) * e.pitch * a.pitch
                        + RATE * e.rate * a.rate
                        + SURGE * e.surge * a.surge);
                for (j, other) in (0..i.saturating_add(1)).zip(&EFFECT) {
                    let c = other[b];
                    h[i][j] += WEIGHTS[b]
                        * ((P + 3. * cubic) * a.pitch * c.pitch
                            + RATE * a.rate * c.rate
                            + SURGE * a.surge * c.surge);
                }
            }
        }
        // Remove coordinates that satisfy the one-sided optimality condition.
        for (i, &amps) in (0_usize..4).zip(moves) {
            if (amps <= bounds.low() && grad[i] >= 0.) || (amps >= bounds.high() && grad[i] <= 0.) {
                grad[i] = 0.;
                h[i] = [0.; 4];
                for row in &mut h {
                    row[i] = 0.;
                }
                h[i][i] = 1.;
            }
        }
        solve(&mut h, grad.map(|v| -v))
    }
}

// In-place symmetric elimination on the lower triangle of the positive
// definite Hessian. No square roots or heap allocation in the callback.
fn solve(h: &mut Matrix, mut rhs: Vector) -> Option<Vector> {
    for i in 0..4 {
        let pivot = h[i][i];
        if !pivot.is_finite() || pivot <= 0. {
            return None;
        }
        for j in i.saturating_add(1)..4 {
            let ratio = h[j][i] / pivot;
            rhs[j] -= ratio * rhs[i];
            let (above, below) = h.split_at_mut(j);
            let row = &mut below[0];
            for (element, other) in row.iter_mut().zip(above.iter()).skip(i.saturating_add(1)) {
                *element -= ratio * other[i];
            }
            row[j] -= ratio * row[i];
        }
    }
    for i in (0_usize..4).rev() {
        for j in i.saturating_add(1)..4 {
            rhs[i] -= h[j][i] * rhs[j];
        }
        rhs[i] /= h[i][i];
    }
    rhs.iter().all(|x| x.is_finite()).then_some(rhs)
}

pub(super) fn optimize(
    state: Model,
    initial: Vector,
    issued: f32,
    bounds: Bounds,
) -> Option<Vector> {
    let problem = Problem {
        free: &state.endpoints([0.; 4]),
        issued,
    };
    let mut moves = initial.map(|a| bounds.project(a));
    for _ in 0..6 {
        let delta = problem.direction(&moves, bounds)?;
        let before = problem.cost(&moves);
        let mut scale = 1.;
        let mut improved = false;
        for _ in 0..5 {
            let next = core::array::from_fn(|i| bounds.project(moves[i] + scale * delta[i]));
            if problem.cost(&next) <= before {
                moves = next;
                improved = true;
                break;
            }
            scale *= 0.5;
        }
        if !improved || delta.iter().all(|x| x.abs() < 0.0001) {
            break;
        }
    }
    Some(moves)
}
