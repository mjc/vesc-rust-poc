#!/usr/bin/env sh
set -eu

repo_root=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
cd "$repo_root"
tmp_dir=$(mktemp -d "${TMPDIR:-/tmp}/vesc-pre-commit-test.XXXXXX")
trap 'rm -rf "$tmp_dir"' EXIT HUP INT TERM

mkdir "$tmp_dir/bin"
cat >"$tmp_dir/bin/cargo" <<'EOF'
#!/usr/bin/env sh
printf '%s\n' "check output"
exit "${CHECK_STATUS:-0}"
EOF
chmod +x "$tmp_dir/bin/cargo"

run_hook() {
	status=0
	PATH="$tmp_dir/bin:$PATH" TMPDIR="$tmp_dir" DEVENV_ROOT="$repo_root" CHECK_STATUS="$1" \
		XTASK_VERBOSE="$2" "$repo_root/.githooks/pre-commit" >"$tmp_dir/stdout" 2>"$tmp_dir/stderr" || status=$?
	[ "$status" -eq "$3" ] || {
		cat "$tmp_dir/stdout" "$tmp_dir/stderr" >&2
		printf 'expected exit %s, got %s\n' "$3" "$status" >&2
		exit 1
	}
}

run_hook 42 0 42
log_file=$(sed -n 's/.*full log: //p' "$tmp_dir/stderr" | sed 's/)$//')
[ -n "$log_file" ] && [ -f "$log_file" ]
grep -q 'check output' "$log_file"
rm -f "$log_file"

run_hook 0 0 0
if grep -q 'check output' "$tmp_dir/stdout"; then
	exit 1
fi
if grep -q 'full log:' "$tmp_dir/stdout"; then
	exit 1
fi
[ -z "$(find "$tmp_dir" -name 'vesc-pre-commit.*.log' -print -quit)" ]

run_hook 42 1 42
grep -q 'check output' "$tmp_dir/stdout"
run_hook 0 1 0
grep -q 'check output' "$tmp_dir/stdout"

printf '%s\n' 'pre-commit hook regression checks passed'
