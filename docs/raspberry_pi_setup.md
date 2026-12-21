# Raspberry Pi companion computer: wiring, setup, bench test

## Parts
| Part | Notes |
|---|---|
| Raspberry Pi 4 (4 GB+) or Pi 5 | Pi 5 is ~2–3x faster for YOLO |
| 5 V BEC, **5 A** (Pi 5) / 3 A (Pi 4) | powered from the flight battery; do not power the Pi from the Pixhawk |
| ESP32-CAM (AI-Thinker) | powered from the same 5 V BEC, needs a stable 5 V / 500 mA |
| DFPlayer Mini + 3 W speaker + micro-SD | `0001.mp3` = "I'm here to rescue you…" |
| USB-to-serial adapter (CP2102 / CH340, 3.3 V) | for the DFPlayer; the Pi's UART is used by the Pixhawk |
| 1 kΩ resistor | in series on the DFPlayer RX line |

## Wiring
```
                 Flight battery ──▶ Power module ──▶ Pixhawk POWER
                        │
                        └──▶ 5 V BEC ──┬──▶ Pi 5V (pin 2) + GND (pin 6)
                                       ├──▶ ESP32-CAM 5V + GND
                                       └──▶ DFPlayer VCC + GND

 Pixhawk TELEM2                    Raspberry Pi GPIO header
   TX  (pin 2) ─────────────────▶  GPIO15 / RXD  (pin 10)
   RX  (pin 3) ◀─────────────────  GPIO14 / TXD  (pin 8)
   GND (pin 6) ──────────────────  GND           (pin 14)
   5V  (pin 1)    NOT CONNECTED     (the Pi has its own BEC)

 USB-serial adapter (in a Pi USB port → /dev/ttyUSB0)
   TX ──[1 kΩ]──▶ DFPlayer RX
   RX ◀────────── DFPlayer TX
   GND ────────── DFPlayer GND           DFPlayer SPK1/SPK2 ──▶ speaker

 ESP32-CAM ── Wi-Fi ──▶ Pi hotspot "sar-drone" (no data wires)
```
All signals are 3.3 V logic on both sides (Pixhawk TELEM and Pi GPIO). Always connect GND first.

## Setup
1. Flash **Raspberry Pi OS Lite (64-bit, Bookworm)** with Raspberry Pi Imager; enable SSH and set a user.
2. Connect the Pi to the internet once (Ethernet or Wi-Fi), then:
   ```bash
   git clone https://github.com/Bharathtammi/sar-drone.git ~/sar-drone
   cd ~/sar-drone
   sudo HOTSPOT_PASSWORD='your-strong-password' bash deploy/pi/setup.sh
   ```
3. Copy the trained detector to `~/sar-drone/models/person.pt`.
4. ESP32-CAM: in `firmware/esp32cam/include/secrets.h` set `WIFI_SSID "sar-drone"` and the hotspot password; flash it.
5. Pixhawk: load `deploy/pixhawk/sar_drone.param` in Mission Planner, set your battery voltages, reboot.
   Put **GUIDED** on one position of the RC flight-mode switch (e.g. Loiter / AltHold / Guided).
6. `sudo reboot`. The Pi now starts its hotspot (`10.42.0.1`) and the mission service.

## Bench test (PROPELLERS OFF)
1. Power everything. On the laptop, join Wi-Fi `sar-drone`, run the ground station
   (`python groundstation/server.py`) and open http://127.0.0.1:8080.
2. On the Pi: `journalctl -u sar-mission -f` should show the heartbeat, GPS and then
   **READY. Waiting for the pilot…**
3. Camera: open http://sarcam.local:81/stream from the laptop; check `/status` for fps.
4. Voice: `~/sar-drone/.venv/bin/python -c "from sar.config import VoiceCfg; from sar.outputs import DFPlayerVoice; DFPlayerVoice(VoiceCfg()).announce()"`
5. With props OFF, flip the RC switch to GUIDED: the motors arm and spin up (takeoff command).
   Flip back to Loiter: the log must say *mode changed … mission stops commanding*. Disarm.

## Pre-flight checklist
- [ ] Props on correctly; battery charged; GPS ≥ 10 satellites, HDOP < 1.0
- [ ] Geofence enabled (Mission Planner shows the fence), RTL altitude clears trees
- [ ] Ground station shows live telemetry; camera stream works
- [ ] Pilot holds the transmitter, mode switch in Loiter; take off manually first if unsure
- [ ] Search area fits one battery (`run_mission.py` warns if not)
- [ ] Legal: FAA Part 107 (USA) or local rules; visual line of sight; permission to fly the site

## If the Pi crashes in flight
In GUIDED the Pixhawk holds its last position target. The pilot takes over by switching to Loiter
(or RTL). The service restarts but will **not** restart the mission until the switch goes
out of GUIDED and back in.
