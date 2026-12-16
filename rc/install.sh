#!/usr/bin/env bash
#
# install.sh: install or update the mower RC service on the IOTA. Safe to re-run;
# an existing /etc/mower-rc.toml (and its token) is kept.
#
# Run on the IOTA from this directory:  sudo ./install.sh
set -euo pipefail

SRC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
APP_DIR=/opt/mower-rc
CONFIG=/etc/mower-rc.toml

if [ "$(id -u)" -ne 0 ]; then
  echo "install.sh must run as root (sudo ./install.sh)" >&2
  exit 1
fi

echo "--- packages"
DEBIAN_FRONTEND=noninteractive apt-get install -y -q python3-aiohttp python3-serial >/dev/null

echo "--- service user"
id mower-rc >/dev/null 2>&1 || useradd --system --no-create-home --shell /usr/sbin/nologin mower-rc
usermod -aG dialout mower-rc

echo "--- app files -> $APP_DIR"
rm -rf "$APP_DIR/mower_rc"
mkdir -p "$APP_DIR"
cp -r "$SRC_DIR/mower_rc" "$APP_DIR/"
find "$APP_DIR" -name __pycache__ -prune -exec rm -rf {} +
chown -R root:root "$APP_DIR"
chmod -R u=rwX,go=rX "$APP_DIR"

echo "--- config"
if [ ! -f "$CONFIG" ]; then
  cp "$SRC_DIR/mower-rc.example.toml" "$CONFIG"
  echo "created $CONFIG"
else
  echo "keeping existing $CONFIG"
fi
chown root:mower-rc "$CONFIG"
chmod 0640 "$CONFIG"

echo "--- udev names for the bridge ports"
install -o root -g root -m 0644 "$SRC_DIR/99-mower-bridge.rules" /etc/udev/rules.d/
udevadm control --reload
udevadm trigger --subsystem-match=tty

echo "--- systemd"
install -o root -g root -m 0644 "$SRC_DIR/mower-rc.service" /etc/systemd/system/
systemctl daemon-reload
systemctl enable mower-rc.service >/dev/null
systemctl restart mower-rc.service
sleep 2
systemctl --no-pager --lines=5 status mower-rc.service | sed -n '1,8p' || true
echo "done. Page: http://<this host>:8080/"
