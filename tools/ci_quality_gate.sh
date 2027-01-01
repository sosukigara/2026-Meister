#!/usr/bin/env bash
# Meister integrated quality gate (see docs/superpowers/plans/2026-12-21-quality-100x/04-TRACK-ECOSYSTEM.md T4.4)
# Usage:
#   tools/ci_quality_gate.sh [--fast] [--with-sim-bench]
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

FAST=0
WITH_SIM_BENCH=0
for arg in "$@"; do
  case "$arg" in
    --fast) FAST=1 ;;
    --with-sim-bench) WITH_SIM_BENCH=1 ;;
    -h|--help)
      sed -n '2,7p' "$0"
      exit 0
      ;;
    *)
      echo "unknown argument: $arg" >&2
      exit 2
      ;;
  esac
done

step() { printf '\n==> %s\n' "$*"; }
fail() { printf 'FAIL: %s\n' "$*" >&2; exit 1; }

step "1/6 config single source of truth (R2)"
python3 tools/gen_config.py --check

step "2/6 mojibake scan (P11 patterns only, changed files)"
SCAN_BASE=origin/main
if ! git rev-parse --verify "$SCAN_BASE" >/dev/null 2>&1; then
  SCAN_BASE=HEAD
fi
CHANGED_FOR_SCAN="$( { git diff --name-only "$SCAN_BASE"...HEAD 2>/dev/null || true; \
  git diff --name-only 2>/dev/null || true; \
  git ls-files --others --exclude-standard 2>/dev/null || true; } | sort -u )"
export CHANGED_FOR_SCAN
python3 - <<'PY'
import re
import subprocess
import sys
from pathlib import Path

patterns = [
    # P11: kana/kanji immediately followed by 3+ ASCII letters (punctuation is not a match).
    re.compile(r'[\u3041-\u3096\u30A1-\u30FA\u4E00-\u9FFF][A-Za-z]{3,}'),
    re.compile(r'[\uAC00-\uD7AF]'),
    re.compile(r'\uFFFD'),
]
skip_parts = {'.git', 'build', 'install', 'log', '.worktrees', '.pio', 'node_modules',
              '__pycache__', '.pytest_cache', '.serde', '.codegraph'}
text_exts = {'.md', '.py', '.cpp', '.hpp', '.h', '.c', '.cc', '.sh', '.yaml', '.yml',
             '.xml', '.txt', '.js', '.mjs', '.kt', '.java', '.json', '.ini', '.sdf', '.urdf'}
hits = []

def check(rel: str, lineno: int, line: str) -> None:
    for pat in patterns:
        if pat.search(line):
            hits.append(f'{rel}:{lineno}: {line.strip()[:120]}')
            return

# Only newly added lines are checked so pre-existing legitimate mixed Japanese text does not fail CI.
diff = subprocess.run(
    ['git', 'diff', '--unified=0', '--no-color', '--'] +
    [f'*.{e.lstrip(".")}' for e in sorted(text_exts)],
    capture_output=True, text=True)
rel = ''
lineno = 0
for line in diff.stdout.splitlines():
    if line.startswith('+++ b/'):
        rel = line[6:]
    elif line.startswith('@@'):
        m = re.search(r'\+(\d+)', line)
        lineno = int(m.group(1)) - 1 if m else 0
    elif line.startswith('+') and not line.startswith('+++'):
        lineno += 1
        p = Path(rel)
        if any(part in skip_parts or part.startswith('.') for part in p.parts):
            continue
        check(rel, lineno, line[1:])
    elif not line.startswith('-'):
        lineno += 1

untracked = subprocess.run(
    ['git', 'ls-files', '--others', '--exclude-standard'],
    capture_output=True, text=True).stdout.splitlines()
for rel in untracked:
    p = Path(rel)
    if p.suffix.lower() not in text_exts:
        continue
    if any(part in skip_parts or part.startswith('.') for part in p.parts):
        continue
    try:
        text = p.read_text(encoding='utf-8')
    except (UnicodeDecodeError, OSError):
        continue
    for lineno, line in enumerate(text.splitlines(), 1):
        check(rel, lineno, line)

if hits:
    print('\n'.join(hits[:40]))
    print(f'mojibake hits: {len(hits)}', file=sys.stderr)
    sys.exit(1)
print('mojibake scan: clean')
PY

step "3/6 huge-file guard (R1)"
BASE=origin/main
if ! git rev-parse --verify "$BASE" >/dev/null 2>&1; then
  BASE=HEAD
fi
CHANGED="$(git diff --name-only "$BASE"...HEAD 2>/dev/null || git diff --name-only "$BASE" 2>/dev/null || true)"
WARN_COUNT=0
while IFS= read -r file; do
  [ -z "$file" ] && continue
  [ -f "$file" ] || continue
  case "$file" in
    *.cpp|*.hpp|*.h|*.c|*.cc|*.py|*.js|*.mjs|*.kt|*.java) ;;
    *) continue ;;
  esac
  lines="$(wc -l < "$file")"
  if [ "$lines" -gt 450 ]; then
    if git ls-tree -r --name-only "$BASE" -- "$file" | grep -q .; then
      printf 'WARN: modified file exceeds 450 lines (%s lines): %s\n' "$lines" "$file" >&2
      WARN_COUNT=$((WARN_COUNT + 1))
    else
      fail "new file exceeds 450 lines ($lines): $file"
    fi
  fi
done <<< "$CHANGED"
printf 'large-file guard: %d pre-existing large file warning(s)\n' "$WARN_COUNT"

if [ "$FAST" -eq 0 ]; then
  step "4/6 firmware builds + Unity tests"
  (cd firmware/main_board && pio run -e esp32dev -e esp32dev_usbuart -e esp32s3dev_usbuart && pio test -e native)
  (cd firmware/foc_sensorless && pio run -e openloop_m0 -e sensorless_m0 -e openloop_front -e sensorless_front && pio test -e native)
  (cd firmware/foc_rover && pio test -e native)
  (cd firmware/m5stack_imu && pio test -e native)

  step "5/6 ROS 2 + tools + WebUI tests"
  BUILD_TESTING=ON ./build
  (cd ros && ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST colcon test && colcon test-result --verbose)
  pytest tools/tests
  NODE_BIN="$(command -v node 2>/dev/null || true)"
  if [ -z "$NODE_BIN" ]; then
    NVM_ROOT="${NVM_DIR:-$HOME/.nvm}"
    NODE_BIN="$(ls -1v "$NVM_ROOT"/versions/node/*/bin/node 2>/dev/null | tail -n 1 || true)"
  fi
  [ -n "$NODE_BIN" ] || fail "node not found in PATH or \$NVM_DIR/versions/node"
  "$NODE_BIN" --test ros/src/umeonigiri_webnav/test/test_webui_unit.mjs \
    ros/src/umeonigiri_webnav/test/test_nlu_eval.mjs
else
  step "4-5/6 skipped firmware/ROS builds (--fast)"
fi

if [ "$WITH_SIM_BENCH" -eq 1 ]; then
  step "6/6 headless autonomy benchmark"
  if [ -x tools/run_autonomy_bench.sh ]; then
    tools/run_autonomy_bench.sh --all
  else
    fail "--with-sim-bench requested but tools/run_autonomy_bench.sh is not implemented yet (Track 1 T1.4)"
  fi
else
  step "6/6 sim benchmark skipped (pass --with-sim-bench to enable)"
fi

echo "quality gate: PASS"
