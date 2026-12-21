#!/usr/bin/env bash
# One-time setup of the Raspberry Pi companion computer (Raspberry Pi OS Bookworm, 64-bit).
#
#   git clone https://github.com/Bharathtammi/sar-drone.git ~/sar-drone
#   cd ~/sar-drone && sudo HOTSPOT_PASSWORD='choose-a-strong-one' bash deploy/pi/setup.sh
#
# What it does:
#   1. installs system packages and a Python venv with the project requirements + YOLO
#   2. enables the hardware UART on GPIO14/15 for the Pixhawk (and frees it from Bluetooth / the console)
#   3. creates the drone's Wi-Fi hotspot "sar-drone" (Pi = 10.42.0.1) for the ESP32-CAM and the laptop
#   4. installs the sar-mission service (it WAITS for the pilot's GUIDED switch; it never self-launches)
set -euo pipefail

if [[ $EUID -ne 0 ]]; then echo "run with sudo"; exit 1; fi
: "${HOTSPOT_PASSWORD:?set HOTSPOT_PASSWORD (8+ chars) - the ESP32-CAM secrets.h must use the same}"
HOTSPOT_SSID="${HOTSPOT_SSID:-sar-drone}"
USER_NAME="${SUDO_USER:-pi}"
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
CONFIG_TXT=/boot/firmware/config.txt
MODEL="$(tr -d '\0' </proc/device-tree/model)"
echo "== $MODEL, repo at $REPO, user $USER_NAME"

echo "== 1/4 packages"
apt-get update
apt-get install -y python3-venv python3-dev git avahi-daemon libnss-mdns libgl1
sudo -u "$USER_NAME" python3 -m venv "$REPO/.venv"
sudo -u "$USER_NAME" "$REPO/.venv/bin/pip" install --upgrade pip
sudo -u "$USER_NAME" "$REPO/.venv/bin/pip" install -r "$REPO/requirements.txt" ultralytics opencv-python-headless
sudo -u "$USER_NAME" mkdir -p "$REPO/logs" "$REPO/models"
usermod -aG dialout "$USER_NAME"      # access to /dev/serial0 and /dev/ttyUSB0

echo "== 2/4 UART for the Pixhawk"
raspi-config nonint do_serial_cons 1   # no login console on the UART
raspi-config nonint do_serial_hw 0     # enable the UART hardware
add_line() { grep -qxF "$1" "$CONFIG_TXT" || echo "$1" >>"$CONFIG_TXT"; }
add_line "enable_uart=1"
if [[ "$MODEL" == *"Raspberry Pi 4"* || "$MODEL" == *"Raspberry Pi 3"* ]]; then
  add_line "dtoverlay=disable-bt"      # give the full PL011 UART to GPIO14/15 instead of Bluetooth
  systemctl disable --now hciuart 2>/dev/null || true
fi

echo "== 3/4 Wi-Fi hotspot $HOTSPOT_SSID"
nmcli connection delete sar-hotspot 2>/dev/null || true
nmcli connection add type wifi ifname wlan0 con-name sar-hotspot autoconnect yes ssid "$HOTSPOT_SSID" \
  802-11-wireless.mode ap 802-11-wireless.band bg ipv4.method shared \
  wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$HOTSPOT_PASSWORD"
nmcli connection modify sar-hotspot connection.autoconnect-priority 100
hostnamectl set-hostname sar-drone

echo "== 4/4 mission service"
sed -e "s|@USER@|$USER_NAME|g" -e "s|@REPO@|$REPO|g" "$REPO/deploy/pi/sar-mission.service" \
  >/etc/systemd/system/sar-mission.service
systemctl daemon-reload
systemctl enable sar-mission.service

cat <<EOF

Done. Next:
  * copy the trained model to $REPO/models/person.pt
  * ESP32-CAM secrets.h: WIFI_SSID "$HOTSPOT_SSID", WIFI_PASSWORD = the hotspot password
  * reboot:  sudo reboot     (the hotspot and UART need it)
  * after reboot:  journalctl -u sar-mission -f     (should say READY, waiting for the pilot)
The service never takes off by itself: the pilot must switch the RC mode switch to GUIDED.
EOF
