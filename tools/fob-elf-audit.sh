#!/usr/bin/env bash
set -euo pipefail

# Audit the release ARM Float Out Boy ELF for forbidden writable/unwind
# sections and builtin, soft-float, 64-bit divmod, memmove, replaced libm
# math, vtable, core::fmt, or unexpected panic/unwind symbols.
#
# core::panicking::panic_fmt is the single accepted abort sink; any other
# panicking, unwind, or core::fmt symbol fails the check.
# (cargo-vescpkg validates flat-image relocations against .vescpkg builds.)

resolve_target_dir() {
  if [ -n "${CARGO_TARGET_DIR-}" ]; then
    printf '%s\n' "$CARGO_TARGET_DIR"
    return
  fi

  local meta target_dir=""
  if meta=$("${CARGO:-cargo}" metadata --no-deps --format-version 1 2>/dev/null); then
    target_dir=$(printf '%s' "$meta" | sed -nE 's/.*"target_directory":"([^"]+)".*/\1/p')
  fi
  printf '%s\n' "${target_dir:-target}"
}

if [ -n "${1-}" ]; then
  bin="$1"
else
  target_dir=$(resolve_target_dir)
  bin="${target_dir}/thumbv7em-none-eabihf/release/vesc-example-float-out-boy"
fi

if [ ! -f "$bin" ]; then
  printf 'fob-elf-audit: missing ELF %s\n' "$bin" >&2
  exit 1
fi

rust_host=$(rustc -vV | sed -n 's/^host: //p')
if [ -z "$rust_host" ]; then
  printf 'fob-elf-audit: failed to resolve rustc host tuple\n' >&2
  exit 1
fi
llvm_dir="$(rustc --print sysroot)/lib/rustlib/$rust_host/bin"
llvm_size="${llvm_dir}/llvm-size"
llvm_nm="${llvm_dir}/llvm-nm"
for tool in "$llvm_size" "$llvm_nm"; do
  if [ ! -x "$tool" ]; then
    printf 'fob-elf-audit: missing LLVM tool %s (install llvm-tools-preview)\n' "$tool" >&2
    exit 1
  fi
done

section_sizes=$("$llvm_size" -A -d "$bin")
bad_sections=$(printf '%s\n' "$section_sizes" | awk '
  $1 == ".data" || $1 == ".bss" || $1 == ".got" || $1 == ".data.rel.ro" || $1 == ".ARM.exidx" || $1 == ".ARM.extab" || $1 == ".eh_frame" {
    if ($2 !~ /^[0-9]+$/ || ($2 + 0) > 0) {
      printf "%s=%s\n", $1, $2
    }
  }
')
if [ -n "$bad_sections" ]; then
  printf 'fob-elf-audit: %s has forbidden non-zero or unparseable sections:\n%s\n' "$bin" "$bad_sections" >&2
  exit 1
fi

work_dir=$(mktemp -d "${TMPDIR:-/tmp}/fob-elf-audit.XXXXXX")
trap 'rm -rf -- "$work_dir"' EXIT

"$llvm_nm" --defined-only --format=just-symbols "$bin" \
  | sed -E 's/::h[0-9a-f]{16}$//' > "$work_dir/raw.all"
"$llvm_nm" --defined-only --demangle --format=just-symbols "$bin" \
  | sed -E 's/::h[0-9a-f]{16}$//' > "$work_dir/demangled.all"

if [ ! -s "$work_dir/raw.all" ]; then
  printf 'fob-elf-audit: %s has no defined symbols (stripped ELF?)\n' "$bin" >&2
  exit 1
fi

set +e
grep -vE '^_R[[:alnum:]_]+4core9panicking9panic_fmt$' "$work_dir/raw.all" > "$work_dir/raw.syms"
rc_raw=$?
grep -vxF 'core::panicking::panic_fmt' "$work_dir/demangled.all" > "$work_dir/demangled.syms"
rc_demangled=$?
set -e
if [ "$rc_raw" -gt 1 ] || [ "$rc_demangled" -gt 1 ]; then
  printf 'fob-elf-audit: symbol filter failed\n' >&2
  exit 1
fi

forbidden_patterns=(
  '(^|::)__aeabi_(d[[:alnum:]_]*|cd[[:alnum:]_]*|f2d|u?[il]2d|memmove[0-9]*|[ul]?ldivmod)$'
  '(^|::)_*(add|sub|mul|div|neg|cmp|eq|ne|lt|le|gt|ge|unord)df[23][[:alnum:]_]*$'
  '(^|::)_*(fix|float|trunc|extend)[[:alnum:]_]*df[[:alnum:]_]*$'
  '(^|::)_*powidf2[[:alnum:]_]*$'
  '(^|::)_*u?divmoddi4$'
  '(^|::)_*u?(div|mod)di3$'
  '(^|::)(memmove[0-9]*|u64_div_rem|sqrtf|powf|fmodf|sinf|cosf|tanf|k_sinf|k_cosf|k_tanf|RSQRT_TAB)($|::)'
  'compiler_builtins::mem::memmove'
  '^vescpkg_rs::math::(pow|sin|cos|tan)($|::)'
  'libm::math::(sqrt|powf?|fmod|sinf|cosf|tanf|k_sinf|k_cosf|k_tanf|rem_pio2)'
  '(^|[^[:alnum:]_])vtable([^[:alnum:]_]|$)'
  'core::fmt::'
  '::panicking::'
  '4core9panicking'
  'rust_begin_unwind'
  '__aeabi_unwind'
)
forbidden_regex=$(IFS='|'; printf '%s' "${forbidden_patterns[*]}")

set +e
hits=$(sort -u "$work_dir/raw.syms" "$work_dir/demangled.syms" | grep -E "$forbidden_regex")
grep_rc=$?
set -e
if [ "$grep_rc" -gt 1 ]; then
  printf 'fob-elf-audit: symbol grep failed with status %d\n' "$grep_rc" >&2
  exit "$grep_rc"
fi
if [ -n "$hits" ]; then
  printf 'forbidden native ELF symbols in %s:\n%s\n' "$bin" "$hits" >&2
  exit 1
fi

printf 'fob-elf-audit: ok (%s)\n' "$bin"
