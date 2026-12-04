{pkgs, inputs, ...}: let
  armEmbedded =
    if builtins.hasAttr "gcc-arm-embedded-13" pkgs
    then pkgs."gcc-arm-embedded-13"
    else pkgs.gcc-arm-embedded;
  system = pkgs.stdenv.hostPlatform.system;
  rustPkgs = import inputs.nixpkgs {
    inherit system;
    overlays = [(import inputs.rust-overlay)];
  };
  rustToolchain = rustPkgs.rust-bin.stable."1.100.0".default.override {
    targets = ["thumbv7em-none-eabihf"];
    extensions = ["llvm-tools-preview" "rust-src"];
  };
  makeTask = target: description: {
    exec = ''
      set -eu
      : "''${DEVENV_ROOT:?devenv task must provide DEVENV_ROOT}"
      export CARGO_TARGET_DIR="$DEVENV_ROOT/target/devenv-rust-1.100.0"
      test -z "''${RUSTC_WRAPPER-}"
      : "''${LIBCLANG_PATH:?devenv must provide LIBCLANG_PATH}"
      command -v cargo >/dev/null
      cd "$DEVENV_ROOT"
      exec make ${target}
    '';
    inherit description;
  };
in {
  languages.rust.enable = false;

  packages = with pkgs; [
    armEmbedded
    cargo-binutils
    cargo-nextest
    coreutils
    gcc
    gnumake
    gnugrep
    gnused
    git
    libclang.lib
    pkg-config
  ] ++ [rustToolchain];

  env.LIBCLANG_PATH = "${pkgs.libclang.lib}/lib";
  # The host Cargo config can point at a cross-worktree cache with incompatible rustc metadata.
  env.RUSTC_WRAPPER = "";
  enterShell = ''
    export CARGO_TARGET_DIR="$DEVENV_ROOT/target/devenv-rust-1.100.0"
  '';

  tasks."repo:check" = makeTask "check" "Run formatting, Clippy, workspace tests, and doc tests";
  tasks."repo:check-full" = makeTask "check-full" "Run the full verification gate including ARM checks and package builds";
  tasks."repo:package" = makeTask "package" "Run checks and build Float-Out-Boy .vescpkg";
}
