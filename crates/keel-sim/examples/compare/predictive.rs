//! Host-only receding-horizon experiment. The deck model includes nominal
//! ankle compliance. Its unmodeled torque lumps together rider corrections
//! and external disturbances. It cannot identify intent.
//!
//! Project the delayed observations through the commands already in flight.
//! Then model four successive constant-current moves over 100 ms. At each
//! block boundary penalize pitch (quadratic and quartic), rate and transient
//! axle velocity. The objective also includes effort and changes in current.
//! The dynamics are linear. The quartic penalty raises the marginal cost of
//! large pitch errors without changing the near-level quadratic weight.
//!
//! Solve the bounded convex problem with at most six projected Newton steps.
//! Apply only the first current and solve again after the next sample. The
//! iteration budget gives no guarantee that every solve reaches the optimum.

use super::{DT, KT, LIMIT as I_MAX};
use std::sync::LazyLock;

/// First-order motor current lag time constant (s).
const TAU_MOTOR: f64 = 0.002;
/// Pipeline steps between sensor acquisition (`k - 2`) and new command entry (`k + 3`).
const PIPELINE_TICKS: usize = 5;
/// Number of move-blocked control segments in the MPC horizon.
const BLOCKS: usize = 4;
/// Ticks per control block (`[2, 6, 14, 28]` -> 50 ticks = 100 ms horizon).
const BLOCK_TICKS: [u8; BLOCKS] = [2, 6, 14, 28];

/// Nominal deck pitch inertia about the axle (kg*m^2).
const J_DECK: f64 = 0.5;
/// Nominal wheel rolling radius (m).
const RADIUS: f64 = 0.1325;
/// Nominal effective translating mass `M + J_w / r^2` (kg).
const M_EFF: f64 = 88.4;
// Eliminate rider angular acceleration between the horizontal momentum
// and ankle equations about upright. The remaining measured force residual
// includes rider lean, rolling losses, grade and any parameter error.
const RIDER_HEIGHT: f64 = 1.;
const ARM: f64 = 70. * RIDER_HEIGHT;
const COUPLING: f64 = ARM / (8. + ARM * RIDER_HEIGHT);
const FREE_MASS: f64 = 85. + 0.06 / (RADIUS * RADIUS) - ARM * COUPLING;

fn coupled_force(motor: f64, joint: f64) -> f64 {
    motor / RADIUS - COUPLING * joint
}

/// Nominal passive ankle stiffness coupling rider and deck (Nm/rad).
const K_ANKLE: f64 = 120.0;
/// Nominal passive ankle damping coupling rider and deck (Nm*s/rad).
const C_ANKLE: f64 = 6.0;

/// Time constant for relaxing transient wheel surge into travel speed (s).
const TAU_VEL: f64 = 0.50;
/// Physical rolling acceleration clip for rejecting wheel-spin encoder glitches (m/s^2).
const MAX_AXLE_ACCEL: f64 = 25.0;
/// Observer time constant for unmodeled deck torque estimate (s).
const TAU_DIST: f64 = 0.025;
/// Clamp on estimated external deck torque (Nm).
const DIST_LIMIT: f64 = 80.0;
/// Decay time constant of external deck torque over the prediction horizon (s).
const TAU_DIST_HORIZON: f64 = 0.080;
/// Motor current observer correction gain on `mean_iq` innovation.
const IQ_OBS_GAIN: f64 = 0.65;

/// Stage cost weight on quadratic deck pitch (`A^2 / rad^2`).
const Q_PITCH: f64 = 2.6e5;
/// Pitch angle where the quartic and quadratic gradients are equal (rad, ~3.5 deg).
const THETA_SOFT: f64 = 0.061;
/// Stage cost weight on quartic deck pitch (`A^2 / rad^4`).
const Q_PITCH4: f64 = Q_PITCH / (THETA_SOFT * THETA_SOFT);
/// Stage cost weight on deck pitch rate (`A^2 / (rad/s)^2`).
const Q_RATE: f64 = 4.0e3;
/// Stage cost weight on transient wheel surge velocity (`A^2 / (m/s)^2`).
const Q_SURGE: f64 = 1.3e4;
/// Control effort regularization weight (`1`, per tick).
const R_EFFORT: f64 = 1.0;
/// Control slew regularization weight between consecutive blocks (`1`).
const R_SLEW: f64 = 0.08;
/// Terminal block weight multiplier to approximate infinite-horizon tail cost.
const TERMINAL_MULT: f64 = 2.5;

/// Fixed maximum active-set projected Newton iterations per control tick.
const NEWTON_ITERS: usize = 6;

/// Four dynamic states and the force held over the prediction horizon.
#[derive(Clone, Copy, Default)]
struct PlantState {
    /// Deck pitch angle from horizontal, positive nose-down (rad).
    pitch: f64,
    /// Deck pitch angular velocity, positive nose-down (rad/s).
    rate: f64,
    /// Motor phase current at the instant (A).
    iq: f64,
    /// Transient axle velocity excursion relative to slow travel baseline (m/s).
    surge: f64,
    /// Estimated force omitted by the upright model (N).
    residual: f64,
}

/// Precomputed linear transition factors for one `DT` step.
#[derive(Clone, Copy)]
struct StepGains {
    /// End-of-interval motor current step fraction `1 - exp(-dt / tau)`.
    gain_e: f64,
    /// Interval-mean motor current fraction `1 - (1 - exp(-dt / tau)) / (dt / tau)`.
    gain_m: f64,
    /// Transient wheel-surge decay factor per tick `exp(-dt / tau_vel)`.
    alpha_v: f64,
    /// Horizon disturbance decay factor per tick `exp(-dt / tau_dist_horizon)`.
    alpha_d_hor: f64,
    residual_decay: f64,
    coupled: bool,
}

impl StepGains {
    fn compute() -> Self {
        let ratio = DT / TAU_MOTOR;
        let gain_e = -(-ratio).exp_m1();
        let gain_m = 1.0 - gain_e / ratio;
        Self {
            coupled: false,
            gain_e,
            gain_m,
            alpha_v: (-DT / TAU_VEL).exp(),
            alpha_d_hor: (-DT / TAU_DIST_HORIZON).exp(),
            // Treat the residual as correlated only over the observation
            // filter time. Holding it fixed can feed a constrained wheel's
            // last measured torque back into every candidate move.
            residual_decay: (-DT / TAU_DIST).exp(),
        }
    }
}

/// Advance the linear prediction model by one `DT` tick under held `u` and `dist`.
fn step_plant(s: PlantState, u: f64, dist: f64, g: StepGains) -> PlantState {
    let mean_iq = s.iq + g.gain_m * (u - s.iq);
    let next_iq = s.iq + g.gain_e * (u - s.iq);
    let deck_torque = -KT * mean_iq - K_ANKLE * s.pitch - C_ANKLE * s.rate + dist;
    let alpha = deck_torque / J_DECK;
    let next_pitch = s.pitch + DT * s.rate + 0.5 * DT * DT * alpha;
    let next_rate = s.rate + DT * alpha;
    let accel_wheel = if g.coupled {
        let joint = K_ANKLE * s.pitch + C_ANKLE * s.rate - dist;
        (coupled_force(KT * mean_iq, joint) + s.residual) / FREE_MASS
    } else {
        KT * mean_iq / (RADIUS * M_EFF)
    };
    let next_surge = g.alpha_v * s.surge + DT * accel_wheel;
    PlantState {
        pitch: next_pitch,
        rate: next_rate,
        iq: next_iq,
        surge: next_surge,
        residual: s.residual * g.residual_decay,
    }
}

// The dynamics and block durations are fixed across all trials.
static SENS: LazyLock<[[PlantState; BLOCKS]; BLOCKS]> =
    LazyLock::new(|| compute_sensitivities(StepGains::compute()));

static COUPLED_SENS: LazyLock<[[PlantState; BLOCKS]; BLOCKS]> = LazyLock::new(|| {
    compute_sensitivities(StepGains {
        coupled: true,
        ..StepGains::compute()
    })
});

/// Precomputed sensitivities `sens[block][ctrl]` = `d(x_{block+1}) / d(u_{ctrl})`.
fn compute_sensitivities(g: StepGains) -> [[PlantState; BLOCKS]; BLOCKS] {
    let mut sens = [[PlantState::default(); BLOCKS]; BLOCKS];
    for (ctrl, _) in BLOCK_TICKS.iter().enumerate() {
        let mut s = PlantState::default();
        for (block, &ticks) in BLOCK_TICKS.iter().enumerate() {
            let u = if block == ctrl { 1.0 } else { 0.0 };
            for _ in 0..ticks {
                s = step_plant(s, u, 0.0, g);
            }
            sens[block][ctrl] = s;
        }
    }
    sens
}

/// Solve a symmetric positive-definite linear system `A x = b` on the `free` subset
/// (up to 4x4) using exact Cholesky factorization. Returns zeros for fixed entries.
fn solve_spd_subset(
    matrix: &[[f64; BLOCKS]; BLOCKS],
    rhs: &[f64; BLOCKS],
    free: [bool; BLOCKS],
) -> [f64; BLOCKS] {
    let mut idx = [0usize; BLOCKS];
    let mut count = 0usize;
    for (i, &is_free) in free.iter().enumerate() {
        if is_free {
            idx[count] = i;
            count += 1;
        }
    }
    let mut solution = [0.0; BLOCKS];
    if count == 0 {
        return solution;
    }

    let mut lower = [[0.0; BLOCKS]; BLOCKS];
    for i in 0..count {
        for j in 0..=i {
            let mut sum = matrix[idx[i]][idx[j]];
            for (left, right) in lower[i][..j].iter().zip(&lower[j]) {
                sum -= left * right;
            }
            if i == j {
                if !(sum.is_finite() && sum > 1e-12) {
                    return [0.0; BLOCKS];
                }
                lower[i][j] = sum.sqrt();
            } else {
                lower[i][j] = sum / lower[j][j];
            }
        }
    }

    let mut intermediate = [0.0; BLOCKS];
    for i in 0..count {
        let mut sum = rhs[idx[i]];
        for k in 0..i {
            sum -= lower[i][k] * intermediate[k];
        }
        intermediate[i] = sum / lower[i][i];
    }

    let mut reduced = [0.0; BLOCKS];
    for i in (0..count).rev() {
        let mut sum = intermediate[i];
        for k in (i + 1)..count {
            sum -= lower[k][i] * reduced[k];
        }
        reduced[i] = sum / lower[i][i];
    }

    for i in 0..count {
        solution[idx[i]] = reduced[i];
    }
    solution
}

/// Causal host-only nonlinear model predictive balance controller.
#[derive(Default)]
pub(super) struct Predictive {
    pub(super) coupled: bool,
    residual: f64,
    /// Whether the causal observer has been seeded with its first finite sample.
    initialized: bool,
    /// Previous finite deck pitch rate (rad/s) for angular momentum balance.
    prev_gyro: f64,
    /// Previous finite nominal axle velocity `r * (rotor + gyro)` (m/s).
    prev_vel: f64,
    /// Estimated motor current at the end of the latest sensor interval (A).
    est_iq: f64,
    /// Estimated transient wheel velocity excursion relative to travel speed (m/s).
    est_surge: f64,
    /// Filtered unmodeled external deck torque `d_ext` (Nm, positive nose-down).
    est_dist: f64,
    /// Ring-ordered history of the 6 most recently commanded currents `[u_{k-6} .. u_{k-1}]` (A).
    /// Index 0 drove the interval ending at the latest sensor sample; indices 1..=5 are in flight.
    cmd_history: [f64; PIPELINE_TICKS + 1],
    /// Warm-started optimal control sequence from the previous tick (A).
    warm_u: [f64; BLOCKS],
}

impl Predictive {
    /// Compute finite motor current request (A) from aligned 4 ms-old measurements:
    /// - `pitch`: deck angle from horizontal, positive nose-down (rad)
    /// - `gyro`: deck pitch rate, positive nose-down (rad/s)
    /// - `rotor`: wheel angular rate relative to deck `v / r - gyro` (rad/s)
    /// - `mean_iq`: delivered mean motor current over interval ending at sensor tick (A)
    pub(super) fn command(&mut self, pitch: f64, gyro: f64, rotor: f64, mean_iq: f64) -> f64 {
        if ![pitch, gyro, rotor, mean_iq]
            .into_iter()
            .all(f64::is_finite)
        {
            return self.fallback_command();
        }

        let gains = StepGains {
            coupled: self.coupled,
            ..StepGains::compute()
        };
        let vel = RADIUS * (rotor + gyro);
        let clamped_iq = mean_iq.clamp(-I_MAX, I_MAX);

        if self.initialized {
            // 1. Motor end-of-interval current observer anchored to measured mean_iq.
            let u_del = self.cmd_history[0].clamp(-I_MAX, I_MAX);
            let pred_mean = self.est_iq + gains.gain_m * (u_del - self.est_iq);
            let pred_end = self.est_iq + gains.gain_e * (u_del - self.est_iq);
            self.est_iq = (pred_end + IQ_OBS_GAIN * (clamped_iq - pred_mean)).clamp(-I_MAX, I_MAX);

            // 2. Bounded transient wheel surge (high-pass velocity with physical acceleration clip).
            let max_dv = MAX_AXLE_ACCEL * DT;
            let dv_step = (vel - self.prev_vel).clamp(-max_dv, max_dv);
            self.est_surge = gains.alpha_v * self.est_surge + dv_step;

            // 3. Causal deck angular-momentum observer for unmodeled rider torque.
            let deck_alpha = (gyro - self.prev_gyro) / DT;
            let raw_dist = J_DECK * deck_alpha + KT * clamped_iq + K_ANKLE * pitch + C_ANKLE * gyro;
            let alpha_d = -(-DT / TAU_DIST).exp_m1();
            if self.coupled {
                // Use the interval-mean motor torque and gyro impulse. No
                // estimated rider posture or true terrain enters this fit.
                let motor = KT * clamped_iq;
                let joint = -motor - J_DECK * deck_alpha;
                let residual = FREE_MASS * (dv_step / DT) - coupled_force(motor, joint);
                self.residual += alpha_d * (residual - self.residual);
            }
            self.est_dist = (self.est_dist + alpha_d * (raw_dist - self.est_dist))
                .clamp(-DIST_LIMIT, DIST_LIMIT);

            self.prev_gyro = gyro;
            self.prev_vel = vel;
        } else {
            self.initialized = true;
            self.prev_gyro = gyro;
            self.prev_vel = vel;
            self.est_iq = clamped_iq;
            self.est_surge = 0.0;
            self.est_dist = 0.0;
        }

        // 4. Exact 5-tick forward propagation across the sensor + command dead time.
        let mut entry = PlantState {
            pitch,
            rate: gyro,
            iq: self.est_iq,
            surge: self.est_surge,
            residual: self.residual,
        };
        let mut dist_pipe = self.est_dist;
        for &queued in &self.cmd_history[1..] {
            entry = step_plant(entry, queued.clamp(-I_MAX, I_MAX), dist_pipe, gains);
            dist_pipe *= gains.alpha_d_hor;
        }

        // 5. Solve the 4-block constrained nonlinear receding-horizon MPC.
        let u_prev = self.cmd_history[PIPELINE_TICKS].clamp(-I_MAX, I_MAX);
        let u_opt = self.solve_mpc(entry, dist_pipe, u_prev, gains);
        self.warm_u = u_opt;

        let command = u_opt[0].clamp(-I_MAX, I_MAX);
        let bounded = if command.is_finite() { command } else { 0.0 };
        self.record_command(bounded);
        bounded
    }

    /// Bounded decay if any sensor channel produces a non-finite sample.
    fn fallback_command(&mut self) -> f64 {
        let decayed = (0.5 * self.cmd_history[PIPELINE_TICKS]).clamp(-I_MAX, I_MAX);
        let bounded = if decayed.is_finite() { decayed } else { 0.0 };
        self.record_command(bounded);
        bounded
    }

    fn record_command(&mut self, u: f64) {
        self.cmd_history.copy_within(1.., 0);
        self.cmd_history[PIPELINE_TICKS] = u;
    }

    fn solve_mpc(
        &self,
        entry: PlantState,
        dist_entry: f64,
        u_prev: f64,
        gains: StepGains,
    ) -> [f64; BLOCKS] {
        // Free-response rollout (u = 0) across the 4 horizon blocks.
        let mut free_states = [PlantState::default(); BLOCKS];
        let mut s = entry;
        let mut d = dist_entry;
        for (block, &ticks) in BLOCK_TICKS.iter().enumerate() {
            for _ in 0..ticks {
                s = step_plant(s, 0.0, d, gains);
                d *= gains.alpha_d_hor;
            }
            free_states[block] = s;
        }

        let sens = if gains.coupled {
            &*COUPLED_SENS
        } else {
            &*SENS
        };
        let weights = [
            f64::from(BLOCK_TICKS[0]),
            f64::from(BLOCK_TICKS[1]),
            f64::from(BLOCK_TICKS[2]),
            f64::from(BLOCK_TICKS[3]) * TERMINAL_MULT,
        ];

        let problem = Problem {
            free_states,
            // Keep the cost per joule of transient kinetic energy fixed
            // as rider rotation changes the effective mass at the axle.
            surge_weight: if gains.coupled {
                Q_SURGE * (FREE_MASS / M_EFF)
            } else {
                Q_SURGE
            },
            sens,
            weights,
            u_prev,
        };
        let mut u = self.warm_u.map(|amp| amp.clamp(-I_MAX, I_MAX));
        for _ in 0..NEWTON_ITERS {
            let (grad, hess) = problem.derivatives(&u);
            // Determine free variables for the box constraints [-I_MAX, I_MAX].
            let mut free = [true; BLOCKS];
            let mut kkt_norm = 0.0_f64;
            for j in 0..BLOCKS {
                let at_low = u[j] <= -I_MAX + 1e-9 && grad[j] >= 0.0;
                let at_high = u[j] >= I_MAX - 1e-9 && grad[j] <= 0.0;
                if at_low || at_high {
                    free[j] = false;
                } else {
                    kkt_norm = kkt_norm.max(grad[j].abs());
                }
            }
            if kkt_norm < 1e-8 {
                break;
            }

            let neg_grad = [-grad[0], -grad[1], -grad[2], -grad[3]];
            let step = solve_spd_subset(&hess, &neg_grad, free);

            // Projected backtracking line search guarantees monotonic descent.
            let base_cost = problem.cost(&u);
            let mut alpha = 1.0;
            let mut accepted = u;
            for _ in 0..5 {
                let mut cand = [0.0; BLOCKS];
                for j in 0..BLOCKS {
                    cand[j] = (u[j] + alpha * step[j]).clamp(-I_MAX, I_MAX);
                }
                if problem.cost(&cand) <= base_cost + 1e-12 {
                    accepted = cand;
                    break;
                }
                alpha *= 0.5;
            }
            u = accepted;
        }
        u
    }
}

type Moves = [f64; BLOCKS];

struct Problem {
    surge_weight: f64,
    free_states: [PlantState; BLOCKS],
    sens: &'static [[PlantState; BLOCKS]; BLOCKS],
    weights: Moves,
    u_prev: f64,
}

impl Problem {
    fn state(&self, b: usize, u: &Moves) -> PlantState {
        let mut state = self.free_states[b];
        for (sens, &current) in self.sens[b][..=b].iter().zip(u) {
            state.pitch += sens.pitch * current;
            state.rate += sens.rate * current;
            state.surge += sens.surge * current;
            state.iq += sens.iq * current;
        }
        state
    }

    fn cost(&self, u: &Moves) -> f64 {
        let mut cost = 0.;
        for j in 0..BLOCKS {
            let state = self.state(j, u);
            let p2 = state.pitch * state.pitch;
            cost += self.weights[j]
                * (0.5 * Q_PITCH * p2
                    + 0.25 * Q_PITCH4 * p2 * p2
                    + 0.5 * Q_RATE * state.rate * state.rate
                    + 0.5 * self.surge_weight * state.surge * state.surge);
            let prev = if j == 0 { self.u_prev } else { u[j - 1] };
            let du = u[j] - prev;
            cost +=
                0.5 * R_EFFORT * f64::from(BLOCK_TICKS[j]) * u[j] * u[j] + 0.5 * R_SLEW * du * du;
        }
        cost
    }
    fn derivatives(&self, u: &Moves) -> (Moves, [Moves; BLOCKS]) {
        let mut grad = [0.0; BLOCKS];
        let mut hess = [[0.0; BLOCKS]; BLOCKS];

        // Control effort and slew terms.
        for j in 0..BLOCKS {
            let effort = R_EFFORT * f64::from(BLOCK_TICKS[j]);
            let prev = if j == 0 { self.u_prev } else { u[j - 1] };
            grad[j] += effort * u[j] + R_SLEW * (u[j] - prev);
            hess[j][j] += effort + R_SLEW;
            if j > 0 {
                hess[j][j - 1] -= R_SLEW;
                hess[j - 1][j] -= R_SLEW;
            }
            if j + 1 < BLOCKS {
                grad[j] -= R_SLEW * (u[j + 1] - u[j]);
                hess[j][j] += R_SLEW;
            }
        }

        // State-cost gradient and exact Hessian across the 4 horizon blocks.
        for b in 0..BLOCKS {
            let PlantState {
                pitch, rate, surge, ..
            } = self.state(b, u);
            let w = self.weights[b];
            let p2 = pitch * pitch;
            let dp = w * (Q_PITCH + Q_PITCH4 * p2) * pitch;
            let d2p = w * (Q_PITCH + 3.0 * Q_PITCH4 * p2);
            let dr = w * Q_RATE * rate;
            let d2r = w * Q_RATE;
            let dv = w * self.surge_weight * surge;
            let d2v = w * self.surge_weight;

            for j in 0..=b {
                let sj = self.sens[b][j];
                grad[j] += dp * sj.pitch + dr * sj.rate + dv * sj.surge;
                for (m, sm) in self.sens[b][..=j].iter().enumerate() {
                    let h = d2p * sj.pitch * sm.pitch
                        + d2r * sj.rate * sm.rate
                        + d2v * sj.surge * sm.surge;
                    hess[j][m] += h;
                    if m != j {
                        hess[m][j] += h;
                    }
                }
            }
        }

        (grad, hess)
    }
}
#[cfg(test)]
mod tests;

#[cfg(test)]
mod embedded;
