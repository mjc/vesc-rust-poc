# Package UI and asset authoring

Package interfaces in this workspace use one of two authoring paths:

- **Hand-written package-owned QML (`package/ui.qml`)**, used by custom
  packages such as Float Out Boy and Keel that manage their own layouts,
  scripts, and host protocol handling directly.
- **Opt-in generated QML UI crates**, which derive packed wire schemas and
  declaratively generate `ui.qml`, `protocol.js`, reusable QML components,
  `README.md`, and `ui-manifest.json` into the build script's `OUT_DIR` asset
  directory.

In both paths, `vescpkg-build-support` and `cargo-vescpkg` copy or stage the
asset tree and embed the selected top-level files alongside the native Rust
payload.

## Minimal package setup

A package that owns assets uses this shape:

```text
my-package/
├── Cargo.toml
├── build.rs
├── src/
└── package/
    ├── README.md
    ├── code.lisp
    ├── ui.qml
    └── pkgdesc.qml
```

`Cargo.toml` and exactly one Rust binary or static-library target are required.
Use `build.rs` when the package owns assets or relies on the shared binary-link
configuration. Every file under `package/` is optional.

Declare the package-facing metadata in `Cargo.toml`:

```toml
[package.metadata.vescpkg]
name = "Example package"
version = "0.1.0"
qml-fullscreen = false
```

`name` defaults to the Cargo package name, `version` defaults to the Cargo
package version, and `qml-fullscreen` defaults to `false`.

Use the shared build-script helper:

```rust
fn main() {
    vescpkg_build_support::build_package(
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")),
    );
}
```

Add `vescpkg-build-support` under `[build-dependencies]`. The helper watches
`package/`, clears its generated asset directory on every build, copies regular
files and nested directories, and configures the package linker for the ARM
target.

## Asset behavior

| Path | When present | When absent |
| --- | --- | --- |
| `package/README.md` | Becomes the package Markdown description; HTML is rendered from it for the archive | A description containing the display name and version is generated |
| `package/code.lisp` | Becomes the package loader and supplies top-level Lisp import declarations | A loader that imports `src/package_lib.bin` and calls `load-native-lib` is generated |
| `package/ui.qml` | Is embedded as the package AppUI source | No QML AppUI is embedded |
| `package/pkgdesc.qml` | Supplies a custom package descriptor after validation | A descriptor matching the staged files and Cargo metadata is generated |
| Other regular files | Are available while staging and can be included by a top-level `code.lisp` import | Nothing is added |

`src/package_lib.bin` is reserved for the linked Rust payload. A static or
generated asset at that path fails the build instead of replacing the native
image. Symlinks and other non-regular asset entries are also rejected.

Lisp imports are resolved relative to the staged package root. For example:

```lisp
(import "src/package_lib.bin" 'package-lib)
(import "bms.lisp" 'bms)
```

The builder packs imports declared directly in `code.lisp`, rejects absolute
paths and parent-directory traversal, aligns their payloads, and enforces the
firmware upload envelope. It does not recursively discover imports inside an
already imported Lisp file.

## Adding a QML interface

Create `package/ui.qml` with the imports and root item required by the intended
host. A minimal source is:

```qml
import QtQuick 2.15

Item {
    property string tabTitle: "Example"
}
```

Omit `pkgdesc.qml` unless the package needs descriptor-specific behavior such
as a compatibility function. The generated descriptor automatically names
`ui.qml` and uses `qml-fullscreen` from Cargo metadata.

When a custom descriptor is present, `cargo-vescpkg` requires string-literal
values matching the staged artifact:

- `pkgDescriptionMd` must be `README.md`;
- `pkgLisp` must be `code.lisp`;
- `pkgQml` must be `ui.qml`, or empty when there is no UI; and
- `pkgOutput` must be the generated artifact filename.

If the descriptor declares `pkgQmlIsFullscreen`, it must be a Boolean literal
matching `qml-fullscreen`. The descriptor can contain additional properties
and functions; Float Out Boy's
[`pkgdesc.qml`](../examples/float-out-boy/package/pkgdesc.qml) uses this for a
compatibility check.

To remove the UI, delete `package/ui.qml` and either delete the custom
descriptor or change its `pkgQml` property to the empty string. The clean asset
staging step prevents a deleted QML file from surviving a rebuild.

## Generated QML UI crates (opt-in)

Packages that do not need bespoke QML layouts can opt into a four-crate
host-side pipeline instead of maintaining `package/ui.qml` by hand:

| Crate | Role |
| --- | --- |
| `vesc-ui-schema` | Typed declarative schema (`UiPackage`, `UiScreen`, `UiSection`, `UiWidget`, `ConfigProtocol`, `RealtimeProtocol`, `ValidatedUiPackage`) with strict upfront validation of ASCII identifiers, wire offsets, numeric bounds, and widget-to-field bindings. |
| `qml-components` | Seven stable QtQuick 2.15 / QtQuick.Controls 2.15 / QtQuick.Layouts 1.15 presentation components (`VescSectionCard`, `VescSliderRow`, `VescToggleRow`, `VescChoiceRow`, `VescReadoutTile`, `VescBarGauge`, `VescStatusBanner`) with structural contract checks. |
| `vesc-ui-macros` | `#[derive(ConfigUi)]` and `#[derive(RealtimeUi)]` procedural macros emitting packed wire schemas aligned with `vesc-protocol`. |
| `vesc-ui-codegen` | Re-exports the derives and schema, adds the declarative `vesc_ui!` layout macro, deterministically generates `ui.qml`, `protocol.js`, `components/*.qml`, `README.md`, and `ui-manifest.json` (`GeneratedUiBundle`), and stages them via `stage_generated_bundle`. |

In a package's `build.rs`, `stage_generated_bundle` writes the generated
`GeneratedUiBundle` files into `vescpkg-build-support`'s `OUT_DIR` asset tree
without adding a second package builder or mutating the package's source tree.
`cargo-vescpkg` then packages those staged assets into the `.vescpkg` archive
through the standard build path.

## QML-to-Rust boundary

QML communicates through interfaces supplied by its host and through the
package's custom-config and app-data protocols. In hand-written package UIs,
wire fields and QML bindings are maintained alongside the Rust protocol crate:

1. define the field's typed representation and wire behavior in Rust;
2. add encoder/decoder tests at that protocol boundary;
3. update the QML request or response handling; and
4. update the package's protocol reference when the field is public.

The [Float Out Boy protocol](float-out-boy-protocol.md) is the complete example
of keeping typed Rust commands, hand-written QML behavior, response semantics,
and a checked wire reference aligned. Packages using the opt-in generated UI
crates derive `ConfigProtocol` and `RealtimeProtocol` directly from Rust types
so `protocol.js` codecs and widget bindings are emitted from the same schema.

QML syntax, runtime Qt imports, widgets, and host APIs are not executed or
validated against a live Qt engine by `cargo-vescpkg`. They depend on the
client that loads the package. A successful Rust and package build proves asset
assembly rather than runtime behavior in every client.

## Build boundary

Build a package from the workspace root:

```console
cargo run -p cargo-vescpkg -- build -p my-package
```

The command stages the native payload and assets below
`target/vescpkg/<display-name-slug>-<version>/`, assembles the `.vescpkg`, and
decodes the result through the package reader. Automated workspace tests verify
schema validation, Rust-to-JS wire parity, deterministic generation, and
`.vescpkg` archive assembly and decoding; live Qt or VESC Tool UI rendering and
controller interaction remain separate manual client and device validation
steps.
