#!/usr/bin/env bash
set -euo pipefail
unset CDPATH

# Audit the release ARM Float Out Boy ELF as an elf32-littlearm executable
# with required non-writable loader sections, zero writable/unwind sections,
# and no forbidden builtin, soft-float, 64-bit divmod, memmove, replaced libm
# math, vtable, core::fmt, or unexpected panic/unwind symbols.
#
# core::panicking::panic_fmt is the single accepted abort sink; any other
# panicking, unwind, or core::fmt symbol fails the check.
# (cargo-vescpkg validates flat-image relocations against .vescpkg builds.)

resolve_target_dir() {
  if [ -n "${CARGO_TARGET_DIR-}" ]; then
    RESOLVED_TARGET_DIR="$CARGO_TARGET_DIR"
    return
  fi

  local meta raw_target_dir
  # Match cargo-vescpkg (Command::new("cargo")) so outer CARGO flags cannot diverge.
  if ! meta=$(cargo metadata --no-deps --format-version 1); then
    printf 'fob-elf-audit: cargo metadata failed\n' >&2
    return 1
  fi

  raw_target_dir=$(printf '%s\n' "$meta" | LC_ALL=C awk '
    function hex4(s,    i, ch, idx, val) {
      val = 0
      for (i = 1; i <= 4; i++) {
        ch = substr(s, i, 1)
        idx = index("0123456789abcdef", tolower(ch))
        if (idx == 0) return -1
        val = val * 16 + (idx - 1)
      }
      return val
    }
    function utf8_cp(cp) {
      if (cp <= 0) return ""
      if (cp < 128) return sprintf("%c", cp)
      if (cp < 2048) return sprintf("%c%c", 192 + int(cp / 64), 128 + (cp % 64))
      if (cp < 65536) return sprintf("%c%c%c", 224 + int(cp / 4096), 128 + (int(cp / 64) % 64), 128 + (cp % 64))
      return sprintf("%c%c%c%c", 240 + int(cp / 262144), 128 + (int(cp / 4096) % 64), 128 + (int(cp / 64) % 64), 128 + (cp % 64))
    }
    function read_json_string(src, pos, decode,    n, out, c, esc, cp, lo, ch_u) {
      n = length(src)
      out = ""
      pos++
      while (pos <= n) {
        c = substr(src, pos, 1)
        if (c == "\"") {
          STR_VAL = out
          NEXT_POS = pos
          return 1
        }
        if (c == "\\") {
          pos++
          if (pos > n) return 0
          esc = substr(src, pos, 1)
          if (esc == "\"" || esc == "\\" || esc == "/") { if (decode) out = out esc }
          else if (esc == "t") { if (decode) out = out "\t" }
          else if (esc == "n") { if (decode) out = out "\n" }
          else if (esc == "r") { if (decode) out = out "\r" }
          else if (esc == "b") { if (decode) out = out "\b" }
          else if (esc == "f") { if (decode) out = out "\f" }
          else if (esc == "u") {
            if (pos + 4 > n) return 0
            cp = hex4(substr(src, pos + 1, 4))
            if (cp < 0) return 0
            pos += 4
            if (decode) {
              if (cp == 0) return 0
              if (cp >= 55296 && cp <= 56319) {
                if (pos + 6 > n || substr(src, pos + 1, 2) != "\\u") return 0
                lo = hex4(substr(src, pos + 3, 4))
                if (lo < 56320 || lo > 57343) return 0
                pos += 6
                cp = 65536 + ((cp - 55296) * 1024) + (lo - 56320)
              } else if (cp >= 56320 && cp <= 57343) {
                return 0
              }
              ch_u = utf8_cp(cp)
              if (ch_u == "") return 0
              out = out ch_u
            }
          } else {
            return 0
          }
        } else if (decode) {
          out = out c
        }
        pos++
      }
      return 0
    }
    { doc = (doc == "" ? $0 : doc "\n" $0) }
    END {
      n = length(doc)
      depth = 0
      expect_key = 0
      pending_target = 0
      for (i = 1; i <= n; i++) {
        c = substr(doc, i, 1)
        if (c ~ /[[:space:]]/) continue
        if (c == "\"") {
          if (!read_json_string(doc, i, depth == 1 && (expect_key || pending_target))) exit 1
          i = NEXT_POS
          if (depth == 1 && expect_key) {
            last_key = STR_VAL
            expect_key = 0
          } else if (depth == 1 && pending_target) {
            printf "%s.", STR_VAL
            found = 1
            exit 0
          } else if (depth == 1) {
            pending_target = 0
          }
        } else if (c == "{" || c == "[") {
          depth++
          expect_key = (depth == 1 && c == "{")
          pending_target = 0
        } else if (c == "}" || c == "]") {
          depth--
          expect_key = 0
          pending_target = 0
        } else if (c == "," && depth == 1) {
          expect_key = 1
          pending_target = 0
        } else if (c == ":" && depth == 1) {
          pending_target = (last_key == "target_directory")
        } else if (depth == 1) {
          pending_target = 0
        }
      }
      if (!found) exit 1
    }
  ') || {
    printf 'fob-elf-audit: failed to parse top-level cargo metadata target_directory\n' >&2
    return 1
  }

  RESOLVED_TARGET_DIR="${raw_target_dir%.}"
  if [ -z "$RESOLVED_TARGET_DIR" ]; then
    printf 'fob-elf-audit: empty cargo metadata target_directory\n' >&2
    return 1
  fi
}

if [ -n "${1-}" ]; then
  bin="$1"
else
  resolve_target_dir
  bin="${RESOLVED_TARGET_DIR}/thumbv7em-none-eabihf/release/vesc-example-float-out-boy"
fi

case "$bin" in
  -*|@*) bin="./$bin" ;;
esac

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
llvm_readobj="${llvm_dir}/llvm-readobj"
llvm_nm="${llvm_dir}/llvm-nm"
for tool in "$llvm_readobj" "$llvm_nm"; do
  if [ ! -x "$tool" ]; then
    printf 'fob-elf-audit: missing LLVM tool %s (install llvm-tools-preview)\n' "$tool" >&2
    exit 1
  fi
done

tmp_root="${TMPDIR:-/tmp}"
tmp_root="${tmp_root%/}"
case "$tmp_root" in
  "") tmp_prefix="/fob-elf-audit.XXXXXX" ;;
  /*) tmp_prefix="${tmp_root}/fob-elf-audit.XXXXXX" ;;
  *) tmp_prefix="./${tmp_root}/fob-elf-audit.XXXXXX" ;;
esac
work_dir=$(mktemp -d "$tmp_prefix")
trap 'rm -rf -- "$work_dir"' EXIT
audit_bin="$work_dir/audit.elf"
cp -- "$bin" "$audit_bin"

file_headers=$(CDPATH= cd -- "$work_dir" && "$llvm_readobj" --file-headers audit.elf)
if ! expected_shcount=$(LC_ALL=C awk '
  seen_hdr_close > 0 {
    if ($0 ~ /[^[:space:]]/) bad = 1
    next
  }
  hdr_depth == 0 {
    if ($0 == "" && seen_file == 0) next
    if ($0 == "File: audit.elf") { seen_file++; next }
    if ($0 == "Format: elf32-littlearm") { seen_fmt++; next }
    if ($0 == "Arch: arm") { seen_arch++; next }
    if ($0 == "AddressSize: 32bit") { seen_addr32++; next }
    if ($0 == "LoadName: <Not found>") { seen_load_none++; next }
    if ($0 == "ElfHeader {") { all_hdr++; hdr_depth = 1; next }
    bad = 1
    next
  }
  hdr_depth > 0 && /\{$/ { hdr_depth++; next }
  hdr_depth > 0 && /^[[:space:]]*\}$/ {
    hdr_depth--
    if (hdr_depth == 0) seen_hdr_close++
    next
  }
  hdr_depth == 1 && /^  Type: / {
    all_type++
    if ($0 == "  Type: Executable (0x2)") seen_type++
    next
  }
  hdr_depth == 1 && /^  Machine: / {
    all_mach++
    if ($0 == "  Machine: EM_ARM (0x28)") seen_mach++
    next
  }
  hdr_depth == 1 && /^  SectionHeaderCount: [0-9]+$/ {
    all_shc++
    shc = $2
    next
  }
  END {
    if (!bad && seen_file == 1 && seen_fmt == 1 && seen_arch == 1 && seen_addr32 == 1 \
        && seen_load_none == 1 && all_hdr == 1 && seen_hdr_close == 1 && hdr_depth == 0 \
        && all_type == 1 && seen_type == 1 && all_mach == 1 && seen_mach == 1 \
        && all_shc == 1 && shc ~ /^[0-9]+$/) {
      print shc
      exit 0
    }
    exit 1
  }
' <<< "$file_headers"); then
  printf 'fob-elf-audit: %s is not an elf32-littlearm EM_ARM executable\n' "$bin" >&2
  exit 1
fi

sections_report=$(CDPATH= cd -- "$work_dir" && "$llvm_readobj" --sections audit.elf)
section_errors=$(LC_ALL=C awk -v expected_sections="$expected_shcount" '
  function reset_sec() {
    in_sec = 0; idx = -1; name = ""; sec_type = ""; size = ""; in_flags = 0; has_alloc = 0; has_write = 0
    has_index = 0; has_name = 0; has_type = 0; has_flags = 0; has_addr = 0; has_off = 0
    has_size = 0; has_link = 0; has_info = 0; has_align = 0; has_entsize = 0
  }
  function check_sec() {
    if (in_flags || has_index != 1 || has_name != 1 || has_type != 1 || has_flags != 1 \
        || has_addr != 1 || has_off != 1 || has_size != 1 || has_link != 1 || has_info != 1 \
        || has_align != 1 || has_entsize != 1 || (idx + 0) != parsed_sections || size !~ /^[0-9]+$/) {
      bad = bad "\nmalformed section=" name
      parsed_sections += 1
      return
    }
    parsed_sections += 1
    if (name == ".program_ptr" || name == ".init_fun" || name == ".text") {
      if (name == ".program_ptr") seen_program_ptr += 1
      if (name == ".init_fun") seen_init_fun += 1
      if (name == ".text") seen_text += 1
      if (sec_type != "SHT_PROGBITS" || has_write || !has_alloc || (size + 0) <= 0) {
        bad = bad "\n" name " type=" sec_type " size=" size " alloc=" has_alloc " write=" has_write
      }
    }
    if (has_write && (size + 0) > 0) {
      bad = bad "\nwritable section " name "=" size
    }
    if ((sec_type == "SHT_ARM_EXIDX" || name ~ /^\.(ARM\.exidx|ARM\.extab|eh_frame(_hdr)?)(\.|$)/) && (size + 0) > 0) {
      bad = bad "\nunwind section " name "=" size
    }
  }
  BEGIN { reset_sec() }
  seen_sections_close > 0 {
    if ($0 ~ /[^[:space:]]/) bad = bad "\nunexpected trailing line=" $0
    next
  }
  !in_sections {
    if ($0 == "" && seen_file == 0) next
    if ($0 == "File: audit.elf") { seen_file++; next }
    if ($0 == "Format: elf32-littlearm") { seen_fmt++; next }
    if ($0 == "Arch: arm") { seen_arch++; next }
    if ($0 == "AddressSize: 32bit") { seen_addr32++; next }
    if ($0 == "LoadName: <Not found>") { seen_load_none++; next }
    if ($0 == "Sections [") { in_sections = 1; seen_sections_open++; next }
    bad = bad "\nunexpected section preamble line=" $0
    next
  }
  /^\]$/ && !in_sec { in_sections = 0; seen_sections_close++; next }
  /^  Section \{$/ && !in_sec { reset_sec(); in_sec = 1; next }
  !in_sec {
    if ($0 ~ /[^[:space:]]/) bad = bad "\nunexpected section wrapper line=" $0
    next
  }
  /^    Index: [0-9]+$/ { has_index++; idx = $2; next }
  /^    Name: .* \([0-9]+\)$/ {
    has_name++
    name = $0
    sub(/^    Name: /, "", name)
    sub(/ \([0-9]+\)$/, "", name)
    next
  }
  /^    Type: [^[:space:]]+ \(0x[0-9a-fA-F]+\)$/ { has_type++; sec_type = $2; next }
  /^    Flags \[ \(0x[0-9a-fA-F]+\)$/ { has_flags++; in_flags = 1; next }
  in_flags && /^    \]$/ { in_flags = 0; next }
  in_flags && /^      ([^[:space:]]+ \(0x[0-9a-fA-F]+\)|0x[0-9a-fA-F]+)$/ {
    if ($1 == "SHF_ALLOC") has_alloc = 1
    if ($1 == "SHF_WRITE") has_write = 1
    next
  }
  /^    Address: 0x[0-9a-fA-F]+$/ { has_addr++; next }
  /^    Offset: 0x[0-9a-fA-F]+$/ { has_off++; next }
  /^    Size: [0-9]+$/ { has_size++; size = $2; next }
  /^    Link: [0-9]+$/ { has_link++; next }
  /^    Info: [0-9]+$/ { has_info++; next }
  /^    AddressAlignment: [0-9]+$/ { has_align++; next }
  /^    EntrySize: [0-9]+$/ { has_entsize++; next }
  /^  \}$/ { check_sec(); reset_sec(); next }
  { bad = bad "\nunexpected section field=" $0 }
  END {
    if (seen_file != 1 || seen_fmt != 1 || seen_arch != 1 || seen_addr32 != 1 || seen_load_none != 1) {
      bad = bad "\ninvalid section report header"
    }
    if (seen_sections_open != 1 || seen_sections_close != 1 || in_sections) bad = bad "\nunterminated Sections block"
    if (in_sec) bad = bad "\nunterminated section block"
    if (parsed_sections != (expected_sections + 0)) bad = bad "\nsection count mismatch=" parsed_sections "!=" expected_sections
    if (seen_program_ptr != 1) bad = bad "\nmissing .program_ptr"
    if (seen_init_fun != 1) bad = bad "\nmissing .init_fun"
    if (seen_text != 1) bad = bad "\nmissing .text"
    sub(/^\n/, "", bad)
    if (length(bad) > 0) print bad
  }
' <<< "$sections_report")
if [ -n "$section_errors" ]; then
  printf 'fob-elf-audit: %s failed section checks:\n%s\n' "$bin" "$section_errors" >&2
  exit 1
fi

"$llvm_nm" --defined-only --format=just-symbols "$audit_bin" \
  | sed -E 's/\.llvm\.[[:alnum:]_]+$//; s/::h[0-9a-f]{16}$//' > "$work_dir/raw.all"
"$llvm_nm" --defined-only --demangle --format=just-symbols "$audit_bin" \
  | sed -E 's/( \(\.llvm\.[[:alnum:]_]+\)|\.llvm\.[[:alnum:]_]+)$//; s/::h[0-9a-f]{16}$//' > "$work_dir/demangled.all"

if [ ! -s "$work_dir/raw.all" ]; then
  printf 'fob-elf-audit: %s has no defined symbols (stripped ELF?)\n' "$bin" >&2
  exit 1
fi

set +e
grep -vE '^(_R[[:alnum:]_]+4core9panicking9panic_fmt|_ZN4core9panicking9panic_fmt17h[0-9a-f]{16}E)$' "$work_dir/raw.all" > "$work_dir/raw.syms"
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
  '(^|::)_Unwind_[[:alnum:]_]+'
)
forbidden_regex=$(IFS='|'; printf '%s' "${forbidden_patterns[*]}")

sort -u "$work_dir/raw.syms" "$work_dir/demangled.syms" > "$work_dir/all.syms"

set +e
hits=$(grep -E "$forbidden_regex" "$work_dir/all.syms")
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
