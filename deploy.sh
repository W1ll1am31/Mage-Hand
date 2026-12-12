#!/usr/bin/env bash
# Deploy Mage Hand to the Pi.
#
#   ./deploy.sh <[user@]host> [--no-restart] [--nginx]
#
#   --no-restart  copy files but don't restart Klipper, even if the module changed
#   --nginx       also install/refresh the nginx site (first-time setup; uses sudo)
#
# What it does:
#   * copies klipper/ and web/ to ~/mage-hand/ on the Pi and fixes permissions
#   * installs the module into Klipper's klippy/extras/ (as a copy) and keeps
#     Klipper's git checkout clean
#   * installs mage_hand.cfg into the config folder ONLY if there isn't one yet,
#     so your own settings are never overwritten
#   * if the module changed: parks the arm (joint move to 0/0), then restarts
#     Klipper via Moonraker and waits for it to come back
#
# Settings (environment variables, all optional):
#   MAGE_HAND_PI    default target if none is given on the command line
#   KLIPPER_DIR     Klipper checkout on the Pi        (default ~/klipper)
#   CONFIG_DIR      Klipper config folder on the Pi   (default ~/printer_data/config)
#   MOONRAKER_PORT  Moonraker port on the Pi          (default 7125)
set -euo pipefail

usage() { sed -n '2,8p' "$0" | sed 's/^# \{0,1\}//'; exit 1; }

TARGET="${MAGE_HAND_PI:-}"
RESTART=1
NGINX=0
for arg in "$@"; do
  case "$arg" in
    --no-restart) RESTART=0 ;;
    --nginx) NGINX=1 ;;
    -h|--help) usage ;;
    -*) echo "Unknown option: $arg" >&2; usage ;;
    *) TARGET="$arg" ;;
  esac
done
[ -n "$TARGET" ] || usage
case "$TARGET" in *@*) ;; *) TARGET="pi@$TARGET" ;; esac

HERE="$(cd "$(dirname "$0")" && pwd)"
for f in klipper/mage_hand.py klipper/mage_hand.cfg web/index.html web/mage-hand.nginx.conf; do
  [ -f "$HERE/$f" ] || { echo "Missing $HERE/$f" >&2; exit 1; }
done

# One SSH connection for the whole run (one password prompt at most).
SOCK="$(mktemp -u "${TMPDIR:-/tmp}/mage-hand-ssh.XXXXXX")"
SSH_OPTS=(-o ControlMaster=auto -o "ControlPath=$SOCK" -o ControlPersist=120)
REMOTE_SCRIPT="$(mktemp "${TMPDIR:-/tmp}/mage-hand-remote.XXXXXX")"
cleanup() {
  ssh "${SSH_OPTS[@]}" -O exit "$TARGET" >/dev/null 2>&1 || true
  rm -f "$REMOTE_SCRIPT"
}
trap cleanup EXIT

cat > "$REMOTE_SCRIPT" <<'REMOTE'
#!/usr/bin/env bash
# Runs on the Pi. Args: <restart 0|1> <nginx 0|1>
set -euo pipefail
RESTART="$1"; NGINX="$2"
KLIPPER_DIR="${KLIPPER_DIR:-$HOME/klipper}"
CONFIG_DIR="${CONFIG_DIR:-$HOME/printer_data/config}"
MR="http://127.0.0.1:${MOONRAKER_PORT:-7125}"
SRC="$HOME/mage-hand"
EXTRAS="$KLIPPER_DIR/klippy/extras"

say()  { printf '==> %s\n' "$*"; }
warn() { printf '!!  %s\n' "$*"; }

# --- permissions (nginx needs to read the web page) -------------------------
chmod 755 "$SRC" "$SRC/klipper" "$SRC/web"
chmod 644 "$SRC"/klipper/* "$SRC"/web/*
chmod o+x "$HOME"

# --- Klipper module -----------------------------------------------------------
[ -d "$EXTRAS" ] || { warn "$EXTRAS not found - set KLIPPER_DIR"; exit 1; }
# Which module version Klipper was last restarted with (so a skipped restart is
# offered again next time).
LOADED_MARKER="$SRC/.loaded-module.sha256"
NEW_SHA="$(sha256sum < "$SRC/klipper/mage_hand.py" | cut -d' ' -f1)"
LOADED_SHA="$(cat "$LOADED_MARKER" 2>/dev/null || echo none)"
rm -f "$EXTRAS/mage_hand.py"                     # also replaces an old symlink
cp "$SRC/klipper/mage_hand.py" "$EXTRAS/mage_hand.py"
if [ -d "$KLIPPER_DIR/.git/info" ]; then
  grep -qxF "klippy/extras/mage_hand.py" "$KLIPPER_DIR/.git/info/exclude" 2>/dev/null ||
    echo "klippy/extras/mage_hand.py" >> "$KLIPPER_DIR/.git/info/exclude"
fi
if [ "$NEW_SHA" = "$LOADED_SHA" ]; then
  say "Klipper module unchanged"
  MODULE_CHANGED=0
else
  say "Klipper module updated (Klipper needs a restart to load it)"
  MODULE_CHANGED=1
fi

# --- config (never overwrite) -------------------------------------------------
if [ -f "$CONFIG_DIR/mage_hand.cfg" ]; then
  say "Keeping your existing $CONFIG_DIR/mage_hand.cfg"
  # The old PARK_ARM macro moved to J1=0 J2=0, which is no longer the rest pose.
  if grep -q '^  MOVE_JOINTS J1=0 J2=0 MODE=joint' "$CONFIG_DIR/mage_hand.cfg"; then
    BACKUP="$CONFIG_DIR/mage_hand.cfg.bak-$(date +%Y%m%d-%H%M%S)"
    cp "$CONFIG_DIR/mage_hand.cfg" "$BACKUP"
    sed -i -e 's/^  MOVE_JOINTS J1=0 J2=0 MODE=joint/  MAGE_HAND_PARK/' \
           -e 's/^description: Move the arm to its zero pose (straight along +X)/description: Move the arm to its rest pose/' \
           "$CONFIG_DIR/mage_hand.cfg"
    say "Updated the PARK_ARM macro to use MAGE_HAND_PARK (backup: $(basename "$BACKUP"))"
  fi
else
  cp "$SRC/klipper/mage_hand.cfg" "$CONFIG_DIR/mage_hand.cfg"
  say "Installed $CONFIG_DIR/mage_hand.cfg - check its settings in Fluidd"
fi
if ! grep -qE '^\[include mage_hand\.cfg\]' "$CONFIG_DIR/printer.cfg" 2>/dev/null; then
  warn "printer.cfg has no [include mage_hand.cfg] line - add it, then restart Klipper"
fi

# --- nginx (optional) ---------------------------------------------------------
if [ "$NGINX" = 1 ]; then
  say "Installing nginx site (sudo)"
  sed "s#root /home/pi/mage-hand/web;#root $SRC/web;#" "$SRC/web/mage-hand.nginx.conf" > /tmp/mage-hand.nginx
  sudo cp /tmp/mage-hand.nginx /etc/nginx/sites-available/mage-hand
  sudo ln -sf /etc/nginx/sites-available/mage-hand /etc/nginx/sites-enabled/mage-hand
  rm -f /tmp/mage-hand.nginx
  sudo nginx -t
  sudo systemctl reload-or-restart nginx 2>/dev/null || sudo nginx -s reload 2>/dev/null || sudo nginx
fi

# --- restart Klipper if the module changed ------------------------------------
klipper_state() {
  curl -s --max-time 5 "$MR/printer/info" |
    python3 -c 'import sys, json; print(json.load(sys.stdin)["result"]["state"])' 2>/dev/null ||
    echo "unreachable"
}

if [ "$MODULE_CHANGED" = 0 ]; then
  say "No Klipper restart needed"
elif [ "$RESTART" = 0 ]; then
  warn "Module changed but --no-restart given: park the arm and restart Klipper yourself"
else
  STATE="$(klipper_state)"
  if [ "$STATE" = "ready" ]; then
    # After the restart both motors read 0, which the new module takes as the
    # rest pose - so park there with whichever module is loaded right now.
    if curl -s "$MR/printer/objects/query?mage_hand=zero_joint2" | grep -q '"zero_joint2"'; then
      PARK_CMD="MAGE_HAND_PARK"
    else
      # Older module: motor positions are the joint angles, so go to the rest pose
      # the new module will use (zero_joint1/2 from mage_hand.cfg, default 0/180).
      cfgval() { sed -n "s/^$1:[[:space:]]*\([-0-9.]*\).*/\1/p" "$CONFIG_DIR/mage_hand.cfg" 2>/dev/null | head -1; }
      Z1="$(cfgval zero_joint1)"; Z2="$(cfgval zero_joint2)"
      # The folded pose is both +180 and -180: use whichever is nearer the current
      # joint 2, so link 2 doesn't swing the long way round.
      J2_NOW="$(curl -s "$MR/printer/objects/query?mage_hand=joints" |
        python3 -c 'import sys, json; print(json.load(sys.stdin)["result"]["status"]["mage_hand"]["joints"][1])' 2>/dev/null || echo 0)"
      J2_PARK="$(python3 -c "z, c = float('${Z2:-180}'), float('$J2_NOW')
print(min((z, z - 360, z + 360), key=lambda v: abs(v - c) if -180 <= v <= 180 else 1e9))")"
      PARK_CMD="MOVE_JOINTS J1=${Z1:-0} J2=$J2_PARK MODE=joint"
      REST_CHANGED=1
    fi
    say "Parking the arm before restarting ($PARK_CMD)"
    if ! curl -sf --max-time 120 -X POST -H 'Content-Type: application/json' \
         -d "{\"script\": \"$PARK_CMD\"}" "$MR/printer/gcode/script" >/dev/null; then
      warn "Couldn't park the arm. Park it, then restart Klipper yourself."
      exit 1
    fi
  else
    warn "Klipper is '$STATE', so the arm can't be parked automatically."
    warn "After the restart Klipper will assume the arm is at 0 deg / 0 deg."
    read -r -p "    Is the arm at its zero pose? Restart anyway? [y/N] " answer
    case "$answer" in y|Y|yes) ;; *) warn "Not restarting."; exit 0 ;; esac
  fi
  say "Restarting Klipper"
  curl -sf -X POST "$MR/machine/services/restart?service=klipper" >/dev/null ||
    { warn "Moonraker couldn't restart Klipper - try: sudo systemctl restart klipper"; exit 1; }
  sleep 2
  for _ in $(seq 1 60); do
    STATE="$(klipper_state)"
    [ "$STATE" = "ready" ] && break
    sleep 1
  done
  if [ "$STATE" != "ready" ]; then
    warn "Klipper is '$STATE' - check the Fluidd console for the error"
    exit 1
  fi
  echo "$NEW_SHA" > "$LOADED_MARKER"
  if [ "${REST_CHANGED:-0}" = 1 ]; then
    say "New rest pose: link 1 at 3 o'clock, link 2 folded back over the pivot. The arm was"
    say "parked there before the restart, so there's no need to set zero again."
  fi
  if curl -s "$MR/printer/objects/list" | grep -q '"mage_hand"'; then
    say "Klipper is ready with [mage_hand] loaded"
  else
    warn "Klipper is ready but [mage_hand] isn't loaded - is [include mage_hand.cfg] in printer.cfg?"
  fi
fi
REMOTE

echo "==> Connecting to $TARGET"
ssh -n "${SSH_OPTS[@]}" "$TARGET" 'mkdir -p ~/mage-hand/klipper ~/mage-hand/web' 

echo "==> Copying files"
scp -q "${SSH_OPTS[@]}" "$HERE/klipper/mage_hand.py" "$HERE/klipper/mage_hand.cfg" "$TARGET:mage-hand/klipper/"
scp -q "${SSH_OPTS[@]}" "$HERE/web/index.html" "$HERE/web/mage-hand.nginx.conf" "$TARGET:mage-hand/web/"
scp -q "${SSH_OPTS[@]}" "$REMOTE_SCRIPT" "$TARGET:mage-hand/.deploy-remote.sh"

TTY=-T; [ -t 0 ] && TTY=-t          # a terminal lets the restart prompt (and sudo) ask you
ssh "$TTY" "${SSH_OPTS[@]}" "$TARGET" \
  "KLIPPER_DIR='${KLIPPER_DIR:-}' CONFIG_DIR='${CONFIG_DIR:-}' MOONRAKER_PORT='${MOONRAKER_PORT:-}' \
   bash ~/mage-hand/.deploy-remote.sh $RESTART $NGINX; status=\$?; rm -f ~/mage-hand/.deploy-remote.sh; exit \$status"

HOST="${TARGET#*@}"
echo "==> Done. Web page: http://$HOST:8090/"
