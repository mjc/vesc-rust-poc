# vescpkg-rs-sys testing

Strategy for the `vescpkg-rs-sys` crate: a `no_std` firmware ABI layer generated from the pinned VESC package header with bindgen. Tests focus on **layout contracts**, **dispatch behavior** through injectable mock tables, and **guardrails** — not firmware HIL.

## Test pyramid

| Tier | What | Where |
|------|------|--------|
| Compile-fail | `unsafe` required, no `std` leak, crate-internal test harness | rustdoc contracts in `src/compile_fail_contracts.md` |
| Layout / ABI pins | `LibInfo`, `VescIf` size/offsets, newtypes | `src/tests.rs` |
| Raw dispatch | mock `VescIf` + stub call recording | `src/raw/dispatch_tests.rs` |
| Header parity | libclang layout audit + bindgen token parity | `src/raw/abi_audit.rs`, `tests/bindings.rs` |
| Thumb/asm smoke | `ldr` offsets, optional branch, and indirect call vs generated manifest | `cargo xtask thumb-dispatch-smoke` |
| Manifest gate | callable/scalar presence semantics and raw-shim reachability | `src/tests.rs`, `raw.rs` |

## Public export inventory

| Export | Kind | `VescIfAbi` slot | Dispatch tests |
|--------|------|------------------|----------------|
| `raw::lbm_add_extension` | fn | `LBM_ADD_EXTENSION` | yes |
| `raw::lbm_add_extension_with_table_base` | fn | `LBM_ADD_EXTENSION` | yes |
| `raw::lbm_dec_as_i32` | fn | `LBM_DEC_AS_I32` | yes |
| `raw::lbm_enc_i` | fn | `LBM_ENC_I` | yes |
| `raw::lbm_is_number` | fn | `LBM_IS_NUMBER` | yes |
| `raw::lbm_enc_sym_eerror` | fn | `LBM_ENC_SYM_EERROR` (usize field) | yes |
| `raw::set_app_data_handler` | fn | `SET_APP_DATA_HANDLER` | yes |
| `raw::send_app_data` | fn | `SEND_APP_DATA` | yes |
| `raw::system_time_ticks` | fn | `SYSTEM_TIME_TICKS` | yes |
| `raw::io_set_mode` | fn | `IO_SET_MODE` | yes |
| `raw::io_write` | fn | `IO_WRITE` | yes |
| `raw::io_read` | fn | `IO_READ` | yes |
| `raw::resolve_<slot>()` | generated fn | all 249 callable slots (`VescIfAbi::RAW_SHIM_SLOTS`) | yes |
| `VescIfAbi` / `VescIfSlot` / `VescIfManifestEntry` | types | all `ALL_SLOTS` / `ALL_ENTRIES` | offset + parity tests |
| `VescIfPresence` / `Stm32AbiRevision` | types | observed table presence & revision profiles | yes |
| `LibInfo` / `LibInfoAbi` | types | loader header | yes |
| `NativeImage` | type | rebasing | yes |
| `views::MutablePacket` | newtype | — | size tests |
| `types::*` | newtypes | — | size tests |
| `express::*` | raw Express ABI | separate 80-slot ESP32 table/validators (safe facades live in `vescpkg-rs::express`) | yes |

## Mock-table harness

Host tests must not dereference `VescIfAbi::BASE_ADDR`. The harness installs a stack/static mock table:

```rust
use vescpkg_rs_sys::test_support::{empty_table, with_table};

let mut table = empty_table();
table.lbm_enc_i = Some(my_stub);
with_table(&table, || unsafe {
    // raw::* calls use `table` via `vesc_if()` / BASE_ADDR routing
});
```

Implementation: `crates/vescpkg-rs-sys/src/test_support.rs`, compiled only for `vescpkg-rs-sys`'s own tests with `#[cfg(test)]`.
It is not a downstream feature surface; the compile-fail tests intentionally prove external crates cannot import it.

Production ARM and host/test dispatch both preserve the header's nullable
function pointers. Required raw wrappers fail through one checked boundary;
optional capabilities propagate absence or use their documented fallback.

## Generated header inventory

Normal builds compile the checked-in `vendor/vesc_pkg_lib/bindings.rs`, generated
from the vendored `vesc_c_if.h` with the firmware's `arm-none-eabi` target
configuration. `build.rs` classifies that Rust binding to generate the semantic
slot manifest. A workspace build verifies the vendored header against the
pinned `vesc_pkg_lib` submodule; vendored sources keep `cargo package` and
relocated builds self-contained. Consumers do not need bindgen or libclang.

Callable/scalar classification follows the generated Rust type rather than a
typedef-name allowlist. Bare function types, `Option<fn(...)>` entries, and
aliases (including aliases of aliases) are callable; `Option<T>` remains a
scalar unless its inner type is itself a function. The build script checks this
distinction with a small synthetic fixture so a future bindgen shape change
cannot silently turn a data slot into a raw-callable shim.

The test-only parity check regenerates bindings from the pinned header and
compares parsed Rust tokens, ignoring formatting. The independent layout audit
also uses libclang, so those tests need access to libclang. Set `LIBCLANG_PATH` if the
library is outside the default search paths.

After updating the pinned header, regenerate the checked-in bindings.

```bash
UPDATE_VESC_BINDINGS=1 cargo test -p vescpkg-rs-sys --test bindings checked_in_bindgen_output_matches_the_pinned_header
```

Review the generated diff, then run the sys crate test gate. To confirm the
consumer dependency graph stays free of bindgen and libclang, run the following command.

```bash
cargo tree -p vescpkg-rs-sys -e normal,build
```

Run the full host suite in a single test thread.

```bash
cargo test -p vescpkg-rs-sys -- --test-threads=1
```

The serial flag keeps the process-global libclang fixture deterministic when
using Cargo's in-process test runner. `cargo nextest` remains the workspace
default because each test binary runs in its own process.

## Boundary: what not to test here

| Layer | Role |
|-------|------|
| `vescpkg-rs-sys` | Layout + raw dispatch |
| `vescpkg-rs` | Safe bindings, lifecycle, extension semantics |
| `cargo-vescpkg` | Cargo artifacts, native link, package pipeline |
| HIL / real VESC | Manual `cargo-vescpkg` profiles |

## CI commands

| Command | Scope |
|---------|--------|
| `cargo xtask check` | fmt, clippy, default nextest (includes vescpkg-rs-sys unit + dispatch) |
| `cargo xtask vescpkg-rs-sys-target-check` | no normal deps + `thumbv7em-none-eabihf` check |
| `cargo xtask thumb-dispatch-smoke` | compile, lower, and inspect representative Thumb dispatch from the generated manifest |
| `cargo xtask check-full` | check + ARM/package build gates |

## Adding a new `raw::*` wrapper

1. Update the pinned header and regenerate the bindings using the command above.
2. Add the raw wrapper and choose explicit required or optional behavior.
3. Add present/absent dispatch tests using `test_support`.
4. Update this inventory table.

The generated manifest also emits `raw::resolve_<slot>()` functions for every
callable slot and enforces coverage via `assert_raw_callable_shims!` in `raw.rs`
plus `VescIfAbi::RAW_SHIM_COUNT`; adding a callable manifest entry without a
matching raw shim fails the `vescpkg-rs-sys` build before dispatch tests run.

## Miri (optional)

Host dispatch tests can be run under Miri to exercise the crate-internal mock-table harness:

```bash
cargo +nightly miri test -p vescpkg-rs-sys
```

When a nightly Miri toolchain is available, use the command above with
`-- --test-threads=1` so the host mock table and libclang fixtures remain
isolated.

Miri covers host mock-table construction, function-pointer storage/loading,
union/layout helpers, and callback test support. It does not cover the ARM
`asm!` dispatch path (`cfg(all(target_arch = "arm", not(test)))`) or fixed
firmware-address loads; the Thumb smoke gate and ARM no-std check are the
alternative proofs for those paths. Treat Miri as a harness sanity check, not
firmware validation.
