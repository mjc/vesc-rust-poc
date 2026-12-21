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
		"$repo_root/.githooks/pre-commit" >"$tmp_dir/stdout" 2>"$tmp_dir/stderr" || status=$?
	[ "$status" -eq "$2" ] || {
		cat "$tmp_dir/stdout" "$tmp_dir/stderr" >&2
		printf 'expected exit %s, got %s\n' "$2" "$status" >&2
		exit 1
	}
}

run_hook 42 42
grep -q 'check output' "$tmp_dir/stdout"
[ -z "$(find "$tmp_dir" -mindepth 1 -name 'vesc-pre-commit*' -print -quit)" ]

run_hook 0 0
grep -q 'check output' "$tmp_dir/stdout"
[ -z "$(find "$tmp_dir" -mindepth 1 -name 'vesc-pre-commit*' -print -quit)" ]

cat >"$tmp_dir/bin/devenv" <<'EOF'
#!/usr/bin/env sh
printf '%s\n' "devenv args: $*"
exit "${DEVENV_STATUS:-0}"
EOF
chmod +x "$tmp_dir/bin/devenv"

status=0
PATH="$tmp_dir/bin:$PATH" TMPDIR="$tmp_dir" DEVENV_ROOT="" DEVENV_STATUS=17 \
	"$repo_root/.githooks/pre-commit" >"$tmp_dir/stdout" 2>"$tmp_dir/stderr" || status=$?
[ "$status" -eq 17 ]
grep -q 'devenv args: tasks run --show-output repo:check-full' "$tmp_dir/stdout"

printf '%s\n' 'pre-commit hook regression checks passed'
