#!/usr/bin/env bash
# The B1 app's own DimOS Desktop for testing on a shared machine (a separate home, plain processes, no systemd unit).
#   desktop/run.sh start | stop | status
# Never touches ~/.dimos or another Desktop. Defaults: home ../desktop-home next to the app, port 5605, hub 7507,
# DimOS checkout ../dimos (with this package installed in its .venv), private scout group 224.0.0.231:7491.
# The agent's OpenAI key: from the keyring if B1_KEYRING=1, else whatever OPENAI_API_KEY / DimOS's .env holds.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../../../../.." 2>/dev/null && pwd)"   # the worktree lives in app/.claude/worktrees/<name>
[ -d "$ROOT/dimos" ] || ROOT="$(cd "$HERE/../.." && pwd)"
HOME_DIR="${B1_DESKTOP_HOME:-$ROOT/desktop-home}"
DIMOS_DIR="${B1_DIMOS_DIR:-$ROOT/dimos}"
BIN="${B1_DESKTOP_BIN:-$HOME_DIR/desktop/bin/dimos-desktop}"
SCOUT="${B1_SCOUT_ADDR:-224.0.0.231:7491}"
PORT="${B1_PORT:-5605}"
HUB_PORT="${B1_HUB_PORT:-7507}"
PY="$DIMOS_DIR/.venv/bin/python"
pid_alive() { [ -f "$1" ] && kill -0 "$(cat "$1")" 2>/dev/null; }
namespace() { grep -E '^\s+namespace:' "$HOME_DIR/config.yaml" 2>/dev/null | head -1 | awk '{print $2}'; }
case "${1:-status}" in
  start)
    mkdir -p "$HOME_DIR/desktop/logs" "$HOME_DIR/apps" "$HOME_DIR/recordings"
    [ -x "$BIN" ] || { echo "no Desktop binary at $BIN (copy dimos-desktop 0.2.279 there)" >&2; exit 2; }
    if [ ! -f "$HOME_DIR/config.yaml" ]; then
      cat > "$HOME_DIR/config.yaml" <<EOF
desktop:
  host: 127.0.0.1
  port: $PORT
  shell_port: $((PORT + 1))
  start_on_boot: false
  catalog: builtin
zenoh:
  connect: tcp/127.0.0.1:$HUB_PORT
  gossip: false
dimos:
  dir: $DIMOS_DIR
zenoh_gateway:
  enabled: true
  external_port: 7488
recordings:
  dir: $HOME_DIR/recordings
EOF
    fi
    ln -sfn "$(cd "$HERE/.." && pwd)" "$HOME_DIR/apps/unitree-b1"
    if ! pid_alive "$HOME_DIR/hub.pid"; then
      setsid nohup "$PY" -I "$HERE/zenoh_hub.py" "$HUB_PORT" "$SCOUT" "$(namespace)" >> "$HOME_DIR/desktop/logs/hub.log" 2>&1 < /dev/null &
      echo $! > "$HOME_DIR/hub.pid"
    fi
    if ! pid_alive "$HOME_DIR/desktop.pid"; then
      cd "$HOME_DIR"
      if [ "${B1_KEYRING:-0}" = "1" ]; then OPENAI_API_KEY="$(secret-tool lookup service openai key OPENAI_API_KEY || true)"; export OPENAI_API_KEY; fi
      # ZENOH_SCOUT_ADDR is inherited by the dimos gateway and every blueprint it launches.
      ZENOH_SCOUT_ADDR="$SCOUT" setsid nohup "$BIN" serve --home "$HOME_DIR" --no-service >> "$HOME_DIR/desktop/logs/service.log" 2>&1 < /dev/null &
      unset OPENAI_API_KEY
      for _ in $(seq 1 40); do
        pid="$(ss -ltnpH "sport = :$PORT" 2>/dev/null | grep -o 'pid=[0-9]*' | head -1 | cut -d= -f2 || true)"
        [ -n "$pid" ] && break; sleep 0.5
      done
      echo "${pid:?Desktop did not start, see $HOME_DIR/desktop/logs/service.log}" > "$HOME_DIR/desktop.pid"
    fi
    # the hub forwards the gateway's events only once it knows Desktop's namespace (written at Desktop's first start)
    if [ -n "$(namespace)" ] && ! grep -q "namespace $(namespace)" "$HOME_DIR/desktop/logs/hub.log" 2>/dev/null; then
      kill -TERM "$(cat "$HOME_DIR/hub.pid")" 2>/dev/null || true; sleep 1
      setsid nohup "$PY" -I "$HERE/zenoh_hub.py" "$HUB_PORT" "$SCOUT" "$(namespace)" >> "$HOME_DIR/desktop/logs/hub.log" 2>&1 < /dev/null &
      echo $! > "$HOME_DIR/hub.pid"
    fi
    echo "Desktop http://127.0.0.1:$PORT/apps/unitree-b1/ (pid $(cat "$HOME_DIR/desktop.pid")), hub pid $(cat "$HOME_DIR/hub.pid")"
    ;;
  stop)
    curl -s -m 20 -X POST "http://127.0.0.1:$PORT/gateways/dimos/active/stop" -H 'content-type: application/json' -d '{}' >/dev/null || true
    for f in desktop.pid hub.pid; do
      if pid_alive "$HOME_DIR/$f"; then kill -TERM "$(cat "$HOME_DIR/$f")" 2>/dev/null || true; fi
      rm -f "$HOME_DIR/$f"
    done
    # Desktop leaves its dimos gateway running (a separate process): stop this home's, by its own config
    for pid in $(pgrep -f "experimental.gateway --dimos-dir $DIMOS_DIR" || true); do
      if tr '\0' '\n' < "/proc/$pid/environ" 2>/dev/null | grep -qx "ZENOH_SCOUT_ADDR=$SCOUT"; then kill -TERM "$pid" 2>/dev/null || true; fi
    done
    ;;
  status)
    for f in desktop.pid hub.pid; do if pid_alive "$HOME_DIR/$f"; then echo "$f $(cat "$HOME_DIR/$f") running"; else echo "$f not running"; fi; done
    ;;
esac
