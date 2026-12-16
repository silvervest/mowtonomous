# WiFi/LTE failover on the IOTA

WiFi is the mower's normal link. LTE (ALDImobile on Telstra, APN `mdata.net.au`) is the fallback, for when the mower is out of WiFi range.

## Network layout

- **WiFi** (`wlp1s0`) runs on ifupdown + wpa_supplicant + dhcpcd. NetworkManager leaves it alone.
- **LTE** (`wwp0s20f0u4i4`, a Quectel EM05) runs on NetworkManager + ModemManager, which manage only the modem. Its connection is `lte-mdata`:
  - `gsm.apn mdata.net.au`
  - `ipv4.method disabled`: the carrier is **IPv6-only** and rejects IPv4 bearers.
  - `ipv6.method auto`, `ipv6.never-default yes`, `ipv6.route-metric 700`
  - `connection.autoconnect yes`, `connection.autoconnect-retries 0`

  The home WiFi has no global IPv6. An LTE IPv6 default route would therefore pull every dual-stack connection onto LTE, even with WiFi up. So the connection never installs a default route, and the reconcile script adds one only while WiFi is down.
- **Tailscale** with MagicDNS (`--accept-dns`, the default), which writes `/etc/resolv.conf`. DNS goes through `100.100.100.100` in both states.

## What the reconcile does (every 15 s)

| WiFi | Action |
|---|---|
| **Up** (State A) | Direct WiFi. Remove the LTE v6 default. Clear the Tailscale exit node. |
| **Down** for 2 cycles (State B) | Add the LTE v6 default (gateway from ModemManager's IPv6 bearer). Set the `ucg-ultra` Tailscale exit node, with LAN access. All traffic then goes through home, which is fail-closed and also gives IPv4 over the IPv6-only carrier. |

WiFi counts as up only with carrier **and** a v4 default route.

## Bring-up

```sh
# LTE (NetworkManager + ModemManager installed; WiFi stays on ifupdown)
sudo nmcli connection add type gsm ifname '*' con-name lte-mdata \
  gsm.apn mdata.net.au ipv4.method disabled ipv6.method auto \
  ipv6.never-default yes ipv6.route-metric 700 \
  connection.autoconnect yes connection.autoconnect-retries 0

# Tailscale: official Debian repo, then log in with the printed URL
sudo tailscale up

# Failover
sudo ./install.sh
journalctl -t wifi-lte-failover -f
```

## Disable / roll back

```sh
sudo systemctl disable --now wifi-lte-failover.timer
sudo tailscale set --exit-node=
sudo ip -6 route del default dev wwp0s20f0u4i4 2>/dev/null || true
```

This leaves the clean WiFi-only state: LTE connected, no LTE default route, no exit node.
