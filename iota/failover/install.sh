#!/usr/bin/env bash
#
# install.sh: idempotent installer for the WiFi/LTE failover reconcile. Safe to re-run.
#
# Run on the IOTA:  sudo ./install.sh
set -euo pipefail

SRC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

SCRIPT=wifi-lte-failover-reconcile
SERVICE=wifi-lte-failover.service
TIMER=wifi-lte-failover.timer

if [ "$(id -u)" -ne 0 ]; then
  echo "install.sh must run as root (sudo ./install.sh)" >&2
  exit 1
fi

for f in "$SCRIPT" "$SERVICE" "$TIMER"; do
  [ -f "$SRC_DIR/$f" ] || { echo "missing source file: $SRC_DIR/$f" >&2; exit 1; }
done

echo "installing failover files from $SRC_DIR"
install -o root -g root -m 0755 "$SRC_DIR/$SCRIPT"  /usr/local/sbin/
install -o root -g root -m 0644 "$SRC_DIR/$SERVICE" /etc/systemd/system/
install -o root -g root -m 0644 "$SRC_DIR/$TIMER"   /etc/systemd/system/

systemctl daemon-reload
systemctl enable --now "$TIMER"
# Converge once now rather than waiting for the first interval.
systemctl start "$SERVICE"

echo "done. Timer status:"
systemctl --no-pager status "$TIMER" | sed -n '1,4p' || true
echo "Follow logs with:  journalctl -t wifi-lte-failover -f"
