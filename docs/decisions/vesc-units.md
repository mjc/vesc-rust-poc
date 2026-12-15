# vescpkg-rs-units decision

## Decision

Keep `vescpkg-rs-units` as the generic embedded units layer for the current
package-author API work.

The crate owns reusable physical-ish quantities such as voltage, current,
power, temperature, speed, distance, GNSS coordinates, and VESC system ticks.
It does not own VESC-domain meaning. Domain-specific names such as motor
current, battery current, FOC motor resistance, and GNSS speed live in the
domain types re-exported at the `vescpkg_rs` crate root.

Raw ABI values still belong in `vescpkg-rs-sys`, and raw protocol byte
conversion belongs in `vesc-protocol`.

## Recommended direction

| Option | When |
|--------|------|
| `vescpkg-rs-units` | Generic reusable no_std unit newtypes and obvious dimensional arithmetic |
| `vescpkg-rs` domain types | VESC-specific semantic wrappers over units and raw typed tokens |
| Project-specific crate (e.g. `cutout-units`) | Product semantics tied to one firmware/product line |

## Constraints

- `no_std`, no `alloc` unless proven necessary
- Default features do not enable `std`, `alloc`, or `uom`
- Use `fugit` for `TickDuration`. Keep `SystemInstant` unordered because its counter wraps.
- Use explicit named accessors; do not add `From<Unit> for f32`
- No dependency on host-only `cargo-vescpkg`
- Keep VESC-specific meaning out of the units crate

## Time boundaries

Use `vescpkg_rs::time` for firmware timing. Store a `SystemInstant` to start
or restart a timer. Compare the elapsed `TickDuration` directly to a budget.
For a known start, `now.wrapping_duration_since(start)` covers one wrap.
For events that may arrive out of order, `now.checked_duration_since(start)`
accepts forward differences shorter than half the counter range.

`Duration::from(ticks)` is exact. `TickDuration::checked_from_duration` rejects
partial ticks and overflow. Firmware timeout fields use `VescSeconds` and
explicitly truncate to ticks when compared with a system clock interval.
High-resolution elapsed time comes from the firmware timer. Host deadlines
use `std::time::Instant`, and the simulator integrates with `mechanics::Seconds`
to retain double precision.

## Status

Implemented for VESCR-46/VESCR-47. The current crate is intentionally small,
`no_std`, `fugit`-backed for system time, and consumed by `vescpkg_rs`'s domain types.
