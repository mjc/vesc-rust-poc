{pkgs, inputs, config, ...}: let
  armEmbedded =
    if builtins.hasAttr "gcc-arm-embedded-13" pkgs
    then pkgs."gcc-arm-embedded-13"
    else pkgs.gcc-arm-embedded;
  system = pkgs.stdenv.hostPlatform.system;
  rustPkgs = import inputs.nixpkgs {
    inherit system;
    overlays = [(import inputs.rust-overlay)];
  };
  rustToolchain = rustPkgs.rust-bin.stable."1.100.1".default.override {
    targets = ["thumbv7em-none-eabihf"];
    extensions = ["llvm-tools-preview" "rust-src"];
  };
  xtasks = {
    check = "Run formatting, Clippy, workspace tests, and doc tests";
    check-full = "Run the full verification gate including ARM checks and package builds";
    fmt = "Check Rust formatting across the workspace";
    clippy = "Run pedantic, target, ARM, and workspace Clippy checks";
    clippy-pedantic = "Run clippy::pedantic across core crates and packages";
    vescpkg-rs-sys-target-check = "Verify vescpkg-rs-sys zero normal deps and thumbv7em check";
    thumb-dispatch-smoke = "Lower thumbv7em bitcode and verify VescIf dispatch offsets";
    arm-gates = "Run ARM target checks, Thumb smoke, and representative package builds";
    safe-package-check = "Verify safe packages forbid/deny unsafe and avoid vescpkg-rs-sys";
    safe-example-check = "Alias for safe-package-check";
    fob-elf-audit = "Run pure-Rust Float Out Boy ARM ELF section and builtin audit";
    test = "Run workspace nextest suite with test-support";
    doc-test = "Run workspace doc tests";
    doc-all = "Build workspace documentation with all features";
    package = "Run checks and build Float-Out-Boy .vescpkg";
    package-only = "Build and audit Float-Out-Boy .vescpkg without running checks";
    package-examples = "Build representative workspace packages";
    fob-production-loc = "Count Float Out Boy production Rust LOC";
    clean = "Clean Cargo build artifacts";
  };
in {
  languages.rust.enable = false;

  packages = with pkgs; [
    armEmbedded
    cargo-binutils
    cargo-nextest
    coreutils
    gcc
    git
    libclang.lib
    pkg-config
  ] ++ [rustToolchain];

  env.CARGO_TARGET_DIR = "${config.devenv.root}/target/devenv-rust-1.100.1";
  env.LIBCLANG_PATH = "${pkgs.libclang.lib}/lib";
  # The host Cargo config can point at a cross-worktree cache with incompatible rustc metadata.
  env.RUSTC_WRAPPER = "";

  tasks = pkgs.lib.mapAttrs' (name: description:
    pkgs.lib.nameValuePair "repo:${name}" {
      inherit description;
      cwd = config.devenv.root;
      exec = "exec cargo xtask ${name}";
    })
  xtasks;
}
