#!/usr/bin/env bash
set -euo pipefail

# Audit the release ARM Float Out Boy ELF for forbidden soft-float, 64-bit
# integer division, memmove, replaced libm math, unwind, and vtable symbols.

if [ -n "${1-}" ]; then
  bin="$1"
elif [ -n "${CARGO_TARGET_DIR-}" ]; then
  bin="${CARGO_TARGET_DIR}/thumbv7em-none-eabihf/release/vesc-example-float-out-boy"
elif [ -f "target/devenv-rust-1.100.0/thumbv7em-none-eabihf/release/vesc-example-float-out-boy" ]; then
  bin="target/devenv-rust-1.100.0/thumbv7em-none-eabihf/release/vesc-example-float-out-boy"
else
  bin="target/thumbv7em-none-eabihf/release/vesc-example-float-out-boy"
fi

test -f "$bin"

for section in .data .bss .got; do
  size=$(llvm-size -A "$bin" | awk -v sec="$section" '$1 == sec { print $2 }')
  if [ -n "$size" ] && [ "$size" -gt 0 ] 2>/dev/null; then
    printf '%s has non-zero section %s: %s\n' "$bin" "$section" "$size" >&2
    exit 1
  fi
done

raw_syms=$(mktemp "${TMPDIR:-/tmp}/fob-elf-raw.XXXXXX")
demangled_syms=$(mktemp "${TMPDIR:-/tmp}/fob-elf-demangled.XXXXXX")
trap 'rm -f -- "$raw_syms" "$demangled_syms"' EXIT

llvm-nm --defined-only "$bin" \
  | sed -E 's/^[0-9a-fA-F]+[[:space:]]+[[:alpha:]][[:space:]]+//' > "$raw_syms"

llvm-nm --defined-only --demangle "$bin" \
  | sed -E 's/^[0-9a-fA-F]+[[:space:]]+[[:alpha:]][[:space:]]+//; s/::h[0-9a-f]{16}$//' > "$demangled_syms"

forbidden_regex='^(__aeabi_(d[[:alnum:]_]*|f2d|memmove[0-9]*|[ul]?ldivmod)|_*(add|sub|mul|div|neg|cmp|eq|ne|lt|le|gt|ge|unord)df3|_*(fix|float|trunc|extend)[[:alnum:]_]*df[[:alnum:]_]*|_*udivmoddi4)$|(^|::)(memmove|u64_div_rem|sqrtf|powf|fmodf|RSQRT_TAB)$|compiler_builtins::mem::memmove|^vescpkg_rs::math::(pow|sin|cos|tan)$|libm::math::(sqrtf|powf|fmodf|rem_pio2)|(^|[^[:alnum:]_])vtable([^[:alnum:]_]|$)|rust_begin_unwind|__aeabi_unwind'

hits=$(cat "$raw_syms" "$demangled_syms" | sort -u | grep -E "$forbidden_regex" || true)
if [ -n "$hits" ]; then
  printf 'forbidden native ELF symbols in %s:\n%s\n' "$bin" "$hits" >&2
  exit 1
fi

printf 'fob-elf-audit: ok (%s)\n' "$bin"
