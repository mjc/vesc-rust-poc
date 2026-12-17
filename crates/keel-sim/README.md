# Keel host experiments

Start with the flat-ground turn traces to compare course and body motion. The separate `compare` experiment runs independent simulated boards and feeds each controller delayed measurements. Both experiments run on the host.

```sh
cargo test -p keel-sim --lib --examples
cargo run -p keel-sim --release --example turns -- 3 6 70 15 1 > turns.csv
cargo run -p keel-sim --release --example compare > pairs.csv
cargo run -p keel-sim --release --example compare -- --runs > runs.csv
cargo run -p keel-sim --release --example compare -- --trace > trace.csv
cargo run -p keel-sim --release --example compare -- --loads > loads.csv
cargo run -p keel-sim --release --example compare -- --riders > riders.csv
cargo run -p keel-sim --release --example compare -- --momentum > momentum.csv
cargo run -p keel-sim --release --example compare -- --terrain > terrain.csv
cargo run -p keel-sim --release --example compare -- --impedance > impedance.csv
cargo run -p keel-sim --release --example compare -- --climbs > climbs.csv
cargo run -p keel-sim --release --example compare -- --climbs compare > grade-comparison.csv
cargo run -p keel-sim --release --example recovery -- --summary > recovery.csv
cargo run -p keel-sim --release --example recovery -- --clock > recovery-clock.csv
cargo run -p keel-sim --release --example recovery -- --downhill > recovery-downhill.csv
cargo run -p keel-sim --release --example recovery -- --downhill-eval > recovery-downhill-eval.csv
cargo run -p keel-sim --release --example recovery -- --brake > recovery-brake.csv
cargo run -p keel-sim --release --example recovery -- --carve > recovery-carve.csv
cargo run -p keel-sim --release --example recovery -- --mismatch > recovery-mismatch.csv
cargo run -p keel-sim --release --example recovery -- --loads > recovery-loads.csv
cargo run -p keel-sim --release --example recovery -- --matched-rides > recovery-matched-rides.csv
cargo run -p keel-sim --release --example recovery -- --trace heavy_accel_110kg > recovery-trace.csv
```

The default CSV reports Keel minus Refloat for each matched pair. Use `--runs` for absolute measurements and `--trace` for individual time steps. The full trace can occupy hundreds of megabytes.

## Rider effort, response and preference

Refloat is the primary comparison. `RefloatLevel` runs the level stabilization loop.
For the rolling comparison with the upstream tilt functions, set `REFLOAT` to the
Git checkout described under [Check the Refloat adapter](#check-the-refloat-adapter).
The resulting rows use `RefloatRolling`. The `TrailFeel` rows use the host port of
Float Out Boy's Trail preset. They show how another rideable design behaves under
the same inputs. They carry no pass threshold or assumed rider preference.

```sh
cargo run -p keel-sim --release --example compare -- --effort > effort.csv
cargo run -p keel-sim --release --example compare -- --response > response.csv
cargo run -p keel-sim --release --example compare -- --support > support.csv
cargo run -p keel-sim --release --example turns -- --qualify-demo > handling.csv
target_dir=$(cargo metadata --format-version 1 --no-deps | python3 -c 'import json,sys; print(json.load(sys.stdin)["target_directory"])')
python3 crates/keel-sim/examples/compare/refloat/verify.py --effort "$REFLOAT" "$target_dir/release/examples/compare" > rolling-effort.csv
python3 crates/keel-sim/examples/compare/refloat/verify.py --support "$REFLOAT" "$target_dir/release/examples/compare" > support-upstream.csv
python3 crates/keel-sim/examples/compare/refloat/verify.py --support-contact "$REFLOAT" "$target_dir/release/examples/compare" > support-contact.csv
```

- **Effort.** Compare entry, hold, release and recovery for each rider policy and
  direction. Match sustained acceleration and braking to ±1 m/s² within 5%.
  Check for a 10% reduction in feedback RMS during holds and flag total RMS
  increases above 5%. Feedback subtracts the model's signed holding torque
  from each ankle sample. Paired extra torque subtracts the same controller's
  flat run at matching ticks. These estimates overlap. Keep them separate.
  A static hold can require torque while doing zero mechanical work.
- **Response.** Pair each disturbance with the same controller and rider without
  the disturbance. Measure onset at 10% of the requested speed change and rise
  from 10% to 90%. A reversal uses the second request. Recovery requires pitch
  within 1° and pitch rate within 5°/s for 250 ms, starting within 750 ms.
  A peak above 8° or an early exit also fails recovery. Jitter holds every
  seventeenth capture. The 5 m/s cases form a separate holdout.
- **Support.** Cross ±40 A/rad of pitch feedback with 25 or 180 ms onset.
  Two more runs change release to 120 ms or add 2 A/(rad/s) damping to the
  firm, quick variant. The simulated offset is limited to ±1 A and clears at
  4° pitch, 0.5 rad/s pitch rate or 30 A of base demand. Check both rider
  policies and keep incomplete cases visible. The 85 kg and 97 kg values are
  total system mass, including the 15 kg board. `RefloatLevel` stays in the
  output as a level-loop reference; with the verifier command, support
  variants' `vs_refloat` guard compares against full `RefloatRolling`. Both
  controllers share the host motor's ±60 A limit, reduced to ±35 A for the
  97 kg holdout. The upstream C controller also keeps its internal 55 A drive
  and 35 A brake limits. Blank fields indicate missing measurements.
  `--support-contact` runs the same 48 cases and 480 controller rows with tire
  slip and airborne dynamics. It adds contact duration, lift/touchdown timing,
  recontacts, peak gap and wheel slip, final contact mode and settling
  columns. The verifier also exercises and clears the pinned Refloat wheelslip
  detector. `contact_settled` means the final 250 ms stayed rolling with at
  most 1 mm of gap; `settle_ms` measures pitch recovery after stimulus release.
  Exits and unresolved contact states remain in the CSV.
- **Handling.** The demo uses prescribed paths and synthetic observations.
  Measuring initiation requires an independent cue. Line error needs a measured
  trajectory and a reference path. Pitch alone cannot establish steering response.

### Prepare a paired rider study

```sh
cargo run -q -p keel-sim --example preferences -- protocol 4 234 > schedule.csv
cargo run -q -p keel-sim --example preferences -- sheet > ratings.csv
cargo run -q -p keel-sim --example preferences -- dry-run
cargo run -q -p keel-sim --example preferences -- analyze ratings.csv
```

The sheet starts with a header. Fill in two rows per pair before analysis.
Keep prior experience and familiarity with each setup by anonymous rider ID.
Use a separate file for each setup comparison, with a concealed X/Y mapping.
The schedule includes ten balanced pairs per context, one identical-setup
control and a repeat of the first pair in reverse order. Use the original pair
ID and repeat number 2 for that last pair. See `preferences --help` for the fields.

Keep each rider's answers separate by context. Someone may want more resistance
to start a climb and less to sustain a cruise. Report unmatched pairs, physical
failures and stops separately. Seven of ten eligible primary choices indicate
a preference for that rider in that context. A repeated rating difference is
descriptive. Neither result establishes recovery or qualifies hardware.

## Flat-ground circles, linked carves and figure eights

Pass forward speed (m/s), minimum turn radius (m), rider mass (kg), board mass (kg) and effective rider height above the axle (m). The runner prescribes the axle course at constant speed and solves for the lateral displacement of a point rider at fixed height. It assumes no roll moment at the support, flat ground and no sideslip. It does not simulate steering, tire deformation, deck roll, motor control or the rider's reactions during entry and exit.

For a circle the heading changes at speed divided by radius. For a carve or eight the heading is −A cos(phase). The phase rate gives the same peak curvature as the circle. Carves sweep ±0.5 rad about the direction of travel. The eight uses A ≈ 2.40483 rad so both lobes return to the crossing. The radius input describes the tightest turn, not the size of a lobe.

Take left as positive, with speed v, heading rate w, lateral rider offset q and height h. In the rotating frame the rider's lateral acceleration is v w + q″ − w² q. The line of support gives g q/h. Equating these yields a periodic boundary problem. The solver uses the entire cycle, so it cannot supply real-time feedback. The forward acceleration −2 w q′ − w′ q means equal axle speeds can require different longitudinal forces during direction changes.

Each (path, first_turn) has its own clock in seconds, with 2,048 equal intervals and a closing sample. Use time_s for alignment. A carve advances one wavelength. The other paths close. Coordinates x and y are horizontal meters and heading is unwrapped counterclockwise from +x. The axle and rider accelerations use horizontal forward and left axes, without gravity. The lean angle is atan(q/h). Force columns give the net horizontal force required at the ground in newtons. required_mu is its magnitude divided by total weight. The calculation neither checks tire grip nor predicts motor current.

### Check a board recording

The firmware reader sends no motor commands and changes no settings. The installed package still runs independently. Keel starts armed in Ride mode and can command the motor. Keep the board unoccupied and confirm it is disarmed before recording.

```sh
cargo run -p cargo-vescpkg -- motion-log --device "VESC BLE UART" --samples 100 --output motion.csv
cargo run -p keel-sim --release --example turns -- --check motion.csv
```

Start with a stationary recording. The report shows sensor noise, speed, sample rate, largest gap and maximum time between paired reads. Each channel uses the midpoint of its host request and reply. Sensor age inside the firmware remains unknown. The checker rejects firmware faults, changes of controller, multiple controllers, inconsistent clocks and unusable orientations.

For moving data on flat ground the checker projects the gyro and accelerometer onto horizontal heading and left axes using the firmware quaternion. It compares left acceleration with speed times heading rate. It interpolates firmware speed between adjacent readings up to 250 ms apart and skips speeds below 0.05 m/s in magnitude. Check the moving pair count before interpreting the residual. Wheel calibration, slip, sensor position, attitude error and transport delay can all affect it.

To compare one complete recorded period with a prescribed path, supply the path (`circle`, `carve` or `eight`), first turn (`left` or `right`), speed in m/s, minimum radius in meters and start time in seconds from the first IMU midpoint. For carves and eights, start at a heading-rate zero crossing into the first turn.

```sh
cargo run -p keel-sim --release --example turns -- --check recorded.csv carve left 3 6 0.5
```

The report gives sample RMS errors for speed, heading rate and left acceleration without fitting the path to the recording. Each channel needs at least 20 samples per period. Gaps and read skew must be at most 0.5 s and at most 5% of a period. These checks evaluate axle kinematics. The board sensors alone cannot verify rider lean or the predicted forces.

## Forward runs with separate rider and board masses

Use `--forward RIDER_KG BOARD_KG COM_HEIGHT_M RADIUS_M` to run the impedance comparisons in one travel direction, including braking. For example, these inputs reproduce the 85 kg forward subset of `--impedance`.

```sh
cargo run -p keel-sim --release --example compare -- --forward 70 15 1 0.1325 > forward.csv
```

The first two inputs add up to the total translating mass. Height is the distance from the axle to the rider’s center of mass. Radius is the effective rolling radius. Vary these independently if you only know standing height and tire pressure. The model keeps the inertias, joint properties and controller parameters fixed. It has no left/right stance or tire compliance.

The CSV appends all four inputs and `peak_shift_m`, the maximum absolute horizontal displacement of the simulated rider’s center of mass relative to the axle. This includes deliberate lean. For an early exit the peak covers only the simulated interval.

## How to interpret the experiments

The rider policies and terrain profiles are synthetic. A case that exceeds the rolling model's limits tells us where that particular simulation stopped. Even the level Refloat reference can exit on a small disturbance when the rider overcorrects. Compare identical cases, record which controllers completed each one, and compare effort only at similar achieved motion. Keep cases where both controllers exit visible. An exit count alone cannot rank ride quality.

The prescribed tilt test bypasses the mechanical plant. It supplies a constant 1° deck angle and zero wheel speed, then feeds the delayed motor response back into the controller. This isolates current feedback. The reference integrates the persistent error, so even a request above 30 A can follow directly from its control law. A real bump allows the wheel, deck and rider to move. The held-input test contributes no rows to the terrain or grade comparisons.

## What the comparison measures

* **Refloat** uses the normal level balance loop at zero setpoint. The adapter implements proportional, integral and rate feedback, torque conversion, current limiting and the output EMA. It assumes unity braking multipliers and a completed soft start. It excludes the attitude filter, ATR, torque tilt, brake tilt, booster, traction, pushback and other operating modes.
* **Ride** runs Keel's ride controller in the default sweep, traces, runs and load reports. The effort, response and support reports label this controller `Keel`. It waits for the slower of the IMU and encoder channels so both observations share a capture tick. Refloat uses the latest arrival on each channel.
* **Keel** in the separate `--riders` report tests a pitch and rate controller on the host. Given deck inertia D, natural frequency w and damping ratio z, the wheel torque request is D(w² × pitch + 2zw × pitch rate). Motor reaction applies the opposite torque to the deck. The experiment fixes D at 0.5 kg m², w at 32 rad/s and z at 0.85. These values describe the unloaded linear design. The coupled system has additional dynamics. This first hypothesis has no integral, terrain inference or command filter.
* Both use SI units internally. Positive pitch means nose down. The adapter converts to Refloat's degree convention. The motor generates 0.62775 N·m/A and the rotor has 15 pole pairs. The current limit is ±60 A, with 6 ms command delay and 2 ms first-order lag. The mechanical integrator holds the exact interval mean current for each 2 ms step. No voltage, thermal or battery model is active.

Each 2.5 s run starts level at ±7 m/s on flat ground with no rolling losses. At 200 ms the bump case applies a resisting force equal to total mass times 1 m/s² for 100 ms. The acceleration and braking cases bias the rider's lean target by ±3° for 700 ms. These names describe the stimulus. Check the trace for achieved motion. Coasting is a zero-input control.

The synthetic rider applies an active moment of m g l (0.35 × target − 1.25 × lean − rate gain × lean rate) on top of the passive joint. The delayed feedback represents a sensitivity assumption. The rider does not command motor torque or expose target lean to either controller. Each board has 15 kg of hardware. The sweep varies total mass (55, 85, 115 kg), IMU delay (2, 4, 8 ms), rider feedback delay (0, 20, 40, 80 ms) and rider rate gain (0.05, 0.1, 0.2, 0.4 s). Encoder delay is 4 ms. The two directions are symmetry checks. Cases share parameters and do not constitute independent rider trials.

## Reading results

An exit records the first sampled angle beyond 15° for rider or deck, lost contact, excess friction demand (coefficient 0.8) or invalid calculation. Peak excursion includes the crossing. A completed run stayed inside the model. Settling requires the deck to stay within 1° and 5°/s from the reported time after release until the end, with at least 250 ms of observation. A blank settling time means that condition was not established.

RMS current uses per-step mean Iq. The release impulse sums mass times absolute axle acceleration over one second after release, relative to undisturbed coasting. This includes intentional changes in motion. Limit time counts intervals where either the controller or actuator reaches its bound. On exit, the run retains partial metrics and leaves release impulse blank. The paired report withholds performance differences for incomplete pairs. Inspect both exit columns before summarizing the differences.

The `flags` column lists each threshold Keel exceeded relative to Refloat. The thresholds are 0.25° more peak pitch, 50 ms longer settling, 5% more RMS current and 5% more release impulse. The comparison uses unrounded values. Lower current cannot offset slower settling. `unsettled` means only Refloat settled. `both_unsettled` means neither did. An empty field says only that these checks found no regression. Motor current alone cannot measure rider effort.

For incomplete pairs, `new_exit` means only Keel exited and `reference_exited` means only Refloat exited. If both exited, `earlier_exit` identifies cases where Keel exited first. The remaining cases carry `both_exited`.

## How much of the response comes from the synthetic rider?

`--riders` holds the two controllers fixed and repeats each case with ten rider policies. The passive joint is present in every run. The controller can observe only its usual delayed sensor inputs. The rider parameters are sensitivity tests with no human calibration.

| Profile | Change from the original rider |
|---|---|
| Original | The same delayed feedback and step request as the paired comparison |
| OpenLoop | Keep the request but remove the delayed lean and rate corrections |
| Reduced | Divide only those two corrections by the moving deck's torque leverage |
| AllReduced | Divide the request and both feedback terms by the same leverage |
| InertiaMatched | Scale all three terms as in AllReduced, then multiply by the ratio of free-axle to fixed-axle rider inertia |
| Ramp | Spread the onset and release over 150 ms each and raise the plateau to preserve the 700 ms request's angular impulse |
| Lag | Apply a 30 ms first-order response to the requested active joint torque after the sensory delay |
| Capped | Limit active torque to rider weight times a 5 cm moment arm |
| Combined | Apply the ramp, cap and lag in that order |
| CombinedReduced | Add the feedback reduction to Combined |

With the deck held level, the motor counters joint torque and accelerates the wheel under the rider. Near upright this multiplies the joint's effect on rider angular acceleration by 1 + mh / (r(M + J/r²)), where m is rider mass, h is center-of-mass height, r is wheel radius, M is total mass and J is wheel inertia. Reduced tests the inverse of this factor while keeping the requested torque fixed. This changes the equilibrium lean. AllReduced also scales the request. InertiaMatched uses a further factor of 1 − (mh)² / ((M + J/r²)C), where C is rider inertia about the axle. Compare achieved motion along with the smaller request. A free deck can rotate, so the approximation cannot predict recovery on its own.

The extra `Probe` maneuver runs for 12.5 s. It applies one percent of the bump force for the same 100 ms without a lean request. This can expose motion that grows slowly inside the deck settling tolerance. The other maneuvers still run for 2.5 s.

- `release_dv_mps` and `release_com_dv_mps` measure the change in axle and combined center-of-mass speed along the initial travel direction at release. Braking should give a negative change. Check these alongside settling so a weaker response cannot pass for better recovery.
- `release_com_impulse_ns` sums the absolute changes in combined horizontal momentum over the next second. Compare it with `release_impulse_ns`, which uses axle acceleration. The wheel can move under the rider while the combined center of mass moves much less.
- `transition_com_impulse_ns` starts 150 ms before release to include the ramp down. `full_com_impulse_ns` starts at stimulus onset. Both end one second after release. These wider windows include intentional motion and reveal whether a change shifted motion outside the release window.
- `early_deg` and `late_deg` give the larger absolute angle of rider or deck, maximized over the first 500 ms after release and the final 500 ms. `angle_trend` compares those peaks independently of deck settling. Two windows cannot prove stability. An exit keeps the failure time and any speed measurement already taken. It leaves final and recovery metrics blank.

## What happens on slopes and curved ground?

`--terrain` starts the original rider at ±7 m/s with no lean request. It compares six controllers for five seconds with 4 ms measurements on level ground, constant 5% climbs and descents, a 3 cm rise, a 3 cm dip and a 10 cm crest. The slopes begin at the initial position. The other features start 1.4 m along the ride and span 4 m of axle travel. Each controller reaches them at its own speed.

The features describe the axle path of a rigid wheel. Height varies as H cos⁴(πx/L), where x is signed arc length from the center and L is the feature length. The local slope and curvature change continuously. Curvature adds normal acceleration proportional to speed squared, affecting rider motion, tire load and the accelerometer. Controllers receive no terrain geometry. The separate `Bump` in the flat trials applies a force with no change in elevation.

- `clear_ms` records the first sample beyond the feature. A later exit still counts as a failure. Slopes and level ground have no clearance time.
- `min_normal_weight` and `max_normal_weight` give contact force divided by total weight. An exit includes the sample that exceeded a limit. The simulation stops at slip or lift. It cannot predict motion in flight, tire deformation or landing.
- `final_deck_in_band` requires a complete run with the deck within 1° and 5°/s for the final 500 ms. Rider motion can persist inside this band.

## How does the predictive experiment choose current?

Every 2 ms, Predictive receives a synchronized sample taken 4 ms earlier. It uses the change in gyro rate and the measured interval current to estimate the torque acting on the deck. Relative rotor speed plus gyro rate gives axle speed under the rolling assumption.

The controller predicts what the deck and wheel will be doing when the next command takes effect. It accounts for commands already in flight, then searches over four current commands spanning 100 ms. Longer blocks farther into the future keep the search small. The cost penalizes pitch, large pitch excursions, angular rate, changes in travel speed, current and abrupt changes in current. Each command is limited to ±60 A. The controller sends only the first move and repeats the calculation at the next sample.

The prediction uses fixed nominal inertia, ankle compliance and mass. The simulated plant integrates rider motion independently. Estimated torque can include rider input or an external disturbance. The experiment cannot identify which one the rider intended. The solver has a fixed iteration budget and runs on the host.

### How does rider motion change the forecast?

Predictive divides the rim force by a fixed effective mass. Coupled allows the rider to rotate as the axle accelerates. Both use the same measurements, motor model and horizon. Coupled scales the penalty on transient axle speed by the ratio of effective masses to keep the cost per joule of transient kinetic energy fixed.

For an upright rider, horizontal momentum gives M a + B p″ = T/r and the rider equation gives B a + C p″ = J. Here M includes wheel inertia, B is rider mass times height, C is rider inertia about the axle, p is rider lean, T is motor torque and J is the ankle moment acting on the rider. Eliminating p″ gives an acceleration of (T/r − BJ/C) / (M − B²/C).

Coupled infers J from measured motor current and the change in deck rate. It filters the force needed to explain the remaining difference from measured acceleration over 25 ms. The estimate decays with that same time constant over the forecast. Grade, rider lean, slip and calibration errors can all affect it. The optimizer recomputes how a candidate current changes acceleration under this model. Compare the two forecasts using `--impedance`, including the runs that exceed the model limits.

A separate diagnostic feeds each controller a constant 1° pitch, zero gyro rate and zero wheel speed for ten seconds. Only delayed motor current changes. With no simulated rider or mechanics, this test isolates whether a controller amplifies its own current estimate. An early Coupled forecast held the inferred force constant across the horizon and reached the 60 A limit. Refloat accumulates integral torque under persistent error, so the test checks its configured steady value. These results never enter the ride comparison.

## Can Keel hold an established climb and enter the same grade?

`--climbs` runs Predictive alone. `--climbs compare` runs both Predictive and Coupled and prepends the controller name. Each controller gets its own equilibrium deck angle and ankle moment. The fixture chooses a steady posture for ±5% grades, a speed of ±7 m/s and each simulated mass. At constant speed the wheel supplies torque T = Mgr sin(grade). To balance gravity the rider leans by asin(T/(mgh)), with total mass M, rider mass m, height h and wheel radius r. The active ankle moment equals passive stiffness times the difference between lean and deck pitch, minus T.

To find steady deck pitch, the fixture replays constant observations at trial pitches until the controller requests the required current. It fills the motor delay line and sensor histories before the first scored sample. The controller receives pitch, angular rate, relative rotor speed and delivered mean current. The fixture keeps the grade and rider posture private.

- **Established** starts on the grade with this posture and torque.
- **Entry** starts level. The path reaches the same grade over 7 m of travel. The synthetic rider anticipates the change over one second at nominal speed. If speed changes, posture and slope can get out of sync.

Both rider profiles correct deviations from the prescribed lean. At 1.2 s the rider requests acceleration or braking, the axle receives the resisting pulse, or the trial continues without a disturbance. Each run lasts five seconds unless the rolling model exits. Compare the mean and range of deck pitch over the last half-second with acceleration and speed drift.

`paired_axle_dv_mps` measures the effect of the request at release relative to a separate unperturbed run with the same approach. `ankle_rms_above_trim_nm` measures active torque relative to the steady requirement over the stimulus. `ankle_work_above_trim_j` integrates the absolute power of that torque difference through one second after release. Compare effort only for similar achieved motion. The posture is a synthetic test condition.

## Can the deck yield on impact and still support a climb?

`--impedance` compares Predictive and Coupled with the Refloat level profile, Fixed, Rotor and six variations of the deck torque law. Use the Original and Reduced rider results separately. Each runs with paired 4 ms measurements, a 6 ms command delay and a 2 ms motor time constant. Runs last 5 s except for the 12.5 s Probe.

| Variation | Change from Fixed (512 Nm/rad and 27.2 Nm s/rad) |
| --- | --- |
| Yield | Reduce stiffness to 120 Nm/rad and keep the rate gain |
| Lagged | Apply 120 Nm/rad immediately and the other 392 Nm/rad through a 500 ms pitch filter |
| Short | Use a 40 ms pitch filter in the same arrangement |
| Inertia | Add 0.25 kg m² times angular acceleration estimated by filtering gyro rate with a 20 ms time constant |
| Damping | Add 12.5 Nm s/rad of rate damping to match the initial Inertia response to a rate step |
| Support | Start with Yield and add 75% of a filtered wheel torque residual clipped to ±15 Nm |

Support subtracts the torque needed to accelerate the nominal translating mass and wheel inertia from measured wheel torque. It uses the same 500 ms filter and paired measurements as Linear. It interprets the residual as resistance. A rider shifting weight or a miscalibrated wheel can produce the same signal. Stale data immediately drops the extra torque.

The delayed spring can supply energy during a slow rocking cycle. The tests check the work of the commanded deck reaction and separately exercise the delayed motor. Those tests prescribe a deck motion. They cannot establish stability of the coupled rider and wheel.

For acceleration, braking and the two force pulses, compare each run with an independent coast on the same slope. For geometric features the reference is level coasting and release occurs at the first sample past the feature. A coast without a feature has no release. The controller receives no reference trajectory.

- `paired_com_dv_mps` is the difference in along-track center-of-mass speed at release, signed in the initial travel direction. Check achieved motion before comparing effort.
- `paired_ankle_rms_nm` measures the RMS difference in active joint torque from 200 ms to release. `ankle_abs_work_j` integrates absolute active joint power over the full run. Both describe the synthetic rider.
- `paired_signed_ns` and `paired_abs_ns` integrate the difference in axle acceleration multiplied by total mass for one second after release. The signed value follows the travel direction. The absolute value counts opposite impulses separately.
- `final_mean_deg`, `final_range_deg` and `final_peak_rate_deg_s` separate steady pitch offset from motion during the last half-second. Check `final_axle_dv_mps` for speed change since the start and `final_mean_accel_mps2` for average acceleration over the same final half-second. Both use the initial travel direction. A quiet deck can still be accelerating. Settling still uses the level deck band. A failed run retains its exit and any release time already observed. Paired measures require both runs to complete.

## Can wheel motion help stabilize the rider?

`--momentum` uses the original rider on flat ground for five seconds, or 12.5 seconds for `Probe`. It pairs the gyro and rotor at the same acquisition time with the mean current delivered over the preceding interval. The IMU and motor channels share the delay in `imu_ms`. A stale packet drops the estimate until two consecutive samples arrive. The estimator always assumes the nominal 85 kg model.

| Controller | Torque request before the current limit |
| --- | --- |
| Fixed, Soft | Pitch and pitch rate with gains of 512 and 27.2, or 120 and 18, in Nm/rad and Nm s/rad |
| Linear, FixedLinear | Add 250 Nm s/rad times the filtered rate estimate from horizontal momentum to Soft or Fixed |
| Angular, FixedAngular | Use the sum of deck and rider moment balances instead. The estimate reverses the sign of slow motion |
| Rotor | Subtract 5 Nm s/rad times high-pass filtered rotor rate from Fixed |
| KnownForce | Give Linear the exact external force during drag as a diagnostic control only |

`Drag` imposes a sustained opposing load of 0.20 N/kg. `Bias` adds 0.5 A to measured current. `Noise` adds separate deterministic oscillations to rotor, gyro and current readings. Wheel radius varies by ±5% in the geometry cases. During a bump, `Stale` holds old motor data for 30 ms and `Spin` adds 50 rad/s to the encoder for the same interval. Spin is a sensor fault injection. The wheel still rolls in the mechanical model. For sustained stresses, the coast scoring time is a fixed reference at 900 ms even though the stress continues.

## Can the observer distinguish a bump from rider motion?

`--loads` replays each controller's history through two passive force estimators. Neither sends commands. Both reconstruct axle speed from rotor speed and gyro rate, use delivered mean current over the same interval, and apply identical exponential filters. The replay waits for the slower of the IMU and the 4 ms motor channel. Only the scorer sees the applied disturbance.

* **Rigid** uses Trail Feel's difference between predicted and measured acceleration, expressed as force on a lossless, level surface. For wheel torque T, radius r, total mass M and axle acceleration a, the result is T/r − Ma. This isolates one equation from Trail Feel. It omits the rest of its observer and controller.
* **Coupled** accounts for how the deck and rider rotate. Let B be rider mass times center-of-mass height h, C the rider inertia about the axle, D the deck inertia, J the wheel inertia and q the deck angular acceleration. Eliminating the internal joint torque and rider angular acceleration at upright gives T/r + (B/C)(T + Dq) − (M + J/r² − B²/C)a. At small rider lean p, gravity still contributes approximately (B²/C)gp. Either estimator can report a load on flat ground.

The sweep crosses assumed total mass (55, 85, 115 kg) with filter time constant (10, 30, 120 ms) and clean or perturbed measurements. For the perturbed replay, deterministic errors reach up to 0.01 m/s at the wheel, 0.5°/s at the gyro and 0.5 A in current. These are sensitivity assumptions. All replays share the physical model's geometry, inertia and motor constant.

Each row covers the stimulus or the first second after release. Force RMSE in newtons compares the available estimate to the resisting force **at that time**, so delay counts as error. Positive ankle work adds mechanical energy through the active joint. Negative motor work on the deck removes energy from deck rotation. These quantities exclude passive joint losses and wheel work. They cannot establish rider effort or total power consumption.

Keep exits visible. Check `samples` against `expected_samples` before comparing windows. Blank measurements indicate that no interval was available. For matched comparisons, join to `pairs.csv` on the first six columns and select cases where both controllers completed. Changing the estimator or filter reuses the same ride.

## Check the Refloat adapter

The reference is [lukash/refloat on main](https://github.com/lukash/refloat/commit/e96ddab412de8877c79242260a925b3832b95813) at `e96ddab412de8877c79242260a925b3832b95813`. The level loop uses the upstream integral limit of 30 and a fixed 500 Hz IMU rate for this experiment. Refloat tracks the IMU rate at runtime. Its default ATR and torque tilt can change the setpoint during a ride, so this comparison isolates only level stabilization.

Rust tests use recorded vectors. To replay the full simulation against upstream C on macOS, set `REFLOAT` to a local Git repository containing the pinned commit. Run from the workspace root with Git, Clang and Python 3.12 or newer.

```sh
set -o pipefail
cargo run -q -p keel-sim --release --example compare -- --trace |
  python3 crates/keel-sim/examples/compare/refloat/verify.py "$REFLOAT"
```

The script extracts the pinned sources into a temporary directory and compiles the upstream `pid_control` function with its dependencies. The harness supplies converted IMU fields and the simulated motor configuration. Each history starts with fresh PID and filter state. The script checks recorded vectors, a sustained input followed by release, and every Refloat command in the trace to within 0.00001 A. It does not exercise attitude estimation, hardware timing or the motor.
