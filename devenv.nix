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
}
