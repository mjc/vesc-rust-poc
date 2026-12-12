# Keel host experiments

Run the same synthetic rider and disturbance on two independent simulated boards. Each controller receives delayed measurements from its own board. Neither experiment changes the firmware package.

```sh
cargo test -p keel-sim --lib --example compare
cargo run -p keel-sim --release --example compare > pairs.csv
cargo run -p keel-sim --release --example compare -- --runs > runs.csv
cargo run -p keel-sim --release --example compare -- --trace > trace.csv
```

The default CSV reports Keel minus Refloat for each matched pair. Use `--runs` for absolute measurements and `--trace` for individual time steps. The full trace can occupy hundreds of megabytes.

## What the comparison measures

* **Refloat** uses the normal level balance loop at zero setpoint. The adapter implements proportional, integral and rate feedback, torque conversion, current limiting and the output EMA. It assumes unity braking multipliers and a completed soft start. It excludes the attitude filter, ATR, torque tilt, brake tilt, booster, traction, pushback and other operating modes.
* **Keel** tests a pitch and rate controller on the host. Given deck inertia D, natural frequency w and damping ratio z, the wheel torque request is D(w² × pitch + 2zw × pitch rate). Motor reaction applies the opposite torque to the deck. The experiment fixes D at 0.5 kg m², w at 32 rad/s and z at 0.85. These values describe the unloaded linear design. The coupled system has additional dynamics. This first hypothesis has no integral, terrain inference or command filter.
* Both use SI units internally. Positive pitch means nose down. The adapter converts to Refloat's degree convention. The motor generates 0.62775 N·m/A and the rotor has 15 pole pairs. The current limit is ±60 A, with 6 ms command delay and 2 ms first-order lag. The mechanical integrator holds the exact interval mean current for each 2 ms step. No voltage, thermal or battery model is active.

Each 2.5 s run starts level at ±7 m/s on flat ground with no rolling losses. At 200 ms the bump case applies a resisting force equal to total mass times 1 m/s² for 100 ms. The acceleration and braking cases bias the rider's lean target by ±3° for 700 ms. These names describe the stimulus. Check the trace for achieved motion. Coasting is a zero-input control.

The synthetic rider applies an active moment of m g l (0.35 × target − 1.25 × lean − rate gain × lean rate) on top of the passive joint. The delayed feedback represents a sensitivity assumption. The rider does not command motor torque or expose target lean to either controller. Each board has 15 kg of hardware. The sweep varies total mass (55, 85, 115 kg), IMU delay (2, 4, 8 ms), rider feedback delay (0, 20, 40, 80 ms) and rider rate gain (0.05, 0.1, 0.2, 0.4 s). Encoder delay is 4 ms. The two directions are symmetry checks. Cases share parameters and do not constitute independent rider trials.

## Reading results

An exit records the first sampled angle beyond 15° for rider or deck, lost contact, excess friction demand (coefficient 0.8) or invalid calculation. Peak excursion includes the crossing. A completed run stayed inside the model. Settling requires the deck to stay within 1° and 5°/s from the reported time after release until the end, with at least 250 ms of observation. A blank settling time means that condition was not established.

RMS current uses per-step mean Iq. The release impulse sums mass times absolute axle acceleration over one second after release, relative to undisturbed coasting. This includes intentional changes in motion. Limit time counts intervals where either the controller or actuator reaches its bound. On exit, the run retains partial metrics and leaves release impulse blank. The paired report withholds performance differences for incomplete pairs. Inspect both exit columns before summarizing the differences.

## Check the Refloat adapter

The reference vectors use Refloat commit `cebf15336b9a77e9e99d020e4664c4575fa77a77`. The small C harness links its PID, EMA and torque conversion functions. It supplies the level-mode clamp and settings from the surrounding runtime. The Rust tests reuse the recorded currents without requiring a Refloat checkout.

To reproduce on macOS, set `REFLOAT` to a clean checkout of that commit. Run from this workspace root.

```sh
base=crates/keel-sim/examples/compare/refloat
out=$(mktemp -d)
clang -DIS_VESC_LIB -O2 -ffp-contract=off -Wl,-dead_strip \
  -I"$REFLOAT/src" -I"$REFLOAT/vesc_pkg_lib" "$base/oracle.c" \
  "$REFLOAT/src/pid.c" "$REFLOAT/src/filters/ema.c" "$REFLOAT/src/motor_data.c" \
  -o "$out/oracle"
"$out/oracle" < "$base/inputs.txt" > "$out/currents.txt"
diff -u "$base/currents.txt" "$out/currents.txt"
```

Input columns are nose-down radians, nose-down radians per second, forward ERPM and timestep in seconds. Each process starts with empty PID and filter history. A match verifies the selected control path for those inputs. Ride quality, hardware timing and safe operation require separate evidence.
