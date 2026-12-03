#!/bin/bash
# Run a drone-robot Python script in Apple Terminal (macOS).
#
# Robot traffic goes to local-network addresses (192.168.8.x on the travel router,
# 192.168.10.1 on the drone's own Wi-Fi). macOS only lets apps with the Local Network
# permission reach those; Apple Terminal has it, Ghostty here does not, and the packets
# are dropped silently (ping still works). This opens a Terminal window that runs the
# script from the repo's .venv, so prompts (Ctrl+C, 'yes', 'go') work as usual, and
# saves the output to a log file. The exit code lands in <log>.exit when it finishes.
#
#   scripts/in_terminal.sh scripts/comm_check.py
#   scripts/in_terminal.sh scripts/up_down.py --check
#   scripts/in_terminal.sh tello_camera_stream.py
set -euo pipefail

if [[ "$(uname)" != Darwin ]]; then
    echo "macOS only: elsewhere just run .venv/bin/python $*" >&2
    exit 1
fi
if [[ $# -lt 1 ]]; then
    echo "usage: $0 <script.py> [args...]" >&2
    exit 2
fi

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
LOG_DIR="${TMPDIR:-/tmp}/drone-robot-logs"
mkdir -p "$LOG_DIR"
STAMP="$(date +%Y%m%d-%H%M%S)"
LOG="$LOG_DIR/$(basename "$1" .py)-$STAMP.log"
RUN="$LOG_DIR/run-$STAMP.command"
printf -v ARGS '%q ' "$@"

cat > "$RUN" <<EOF
#!/bin/bash
cd $(printf %q "$ROOT")
echo "drone-robot: $ARGS (log: $LOG)"
.venv/bin/python -u $ARGS 2>&1 | tee $(printf %q "$LOG")
code=\${PIPESTATUS[0]}
echo \$code > $(printf %q "$LOG.exit")
echo
echo "[exit \$code] log: $LOG"
EOF
chmod +x "$RUN"
open -a Terminal "$RUN"
echo "Running in Apple Terminal. Log: $LOG (exit code in $LOG.exit when done)"
