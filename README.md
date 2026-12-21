# Search & Rescue Drone

Autonomous search for missing people: fly a search grid at 50 m, detect a person, confirm at 15 m,
send their GPS position to the ground station, descend to hover height and play a voice message.

## Hardware
| Part | Role |
|---|---|
| Pixhawk (ArduCopter) + GPS | Flight control, failsafes (geofence, low battery, RC loss) |
| Raspberry Pi 4/5 | Companion computer: runs this code, person detection |
| ESP32-CAM | Camera, streams MJPEG over Wi-Fi to the Pi (Pi acts as hotspot) |
| DFPlayer Mini + speaker | "I'm here to rescue you" message (0001.mp3 on SD card) |

Pixhawk TELEM2 -> Pi UART (`/dev/serial0`), set `SERIAL2_PROTOCOL=2`, `SERIAL2_BAUD=921`.

## Mission flow
```
TAKEOFF -> SEARCH @50m -> INVESTIGATE (descend to 15m) -> CONFIRM (>=3 hits, >=40% of frames)
        -> RESCUE (report GPS, hover 3.5m, voice) -> RESUME (climb straight up) -> SEARCH ... -> RTL
```
Every tick: if the pilot leaves GUIDED mode the mission stops commanding; low battery -> RTL.

## Run
```powershell
python -m venv .venv
.\.venv\Scripts\python -m pip install -r requirements.txt
.\.venv\Scripts\python -m pytest                 # tests
.\.venv\Scripts\python run_mission.py            # built-in simulator (instant)
.\.venv\Scripts\python run_mission.py -c config/sitl.yaml   # ArduPilot SITL
```
SITL on Windows: Mission Planner -> Simulation -> Multirotor, then run with `config/sitl.yaml`
and watch the drone fly in Mission Planner's map.

Found victims are written to `victims.jsonl` (with a Google Maps link) and optionally sent via UDP.

## Roadmap
1. [x] Mission state machine + built-in simulator + tests
2. [ ] Fly it in ArduPilot SITL
3. [ ] ESP32-CAM firmware (MJPEG stream), test YOLO on aerial footage (SARD / HERIDAL / VisDrone)
4. [ ] Ground station: live map of drone + victims
5. [ ] Bench test on hardware (props off), then tethered / low-altitude field tests

## Safety
* Configure the Pixhawk geofence (`FENCE_ENABLE`, `FENCE_ALT_MAX=60`) and battery failsafe — don't rely only on this code.
* Always have a pilot with an RC transmitter ready to switch to LOITER/STABILIZE.
* Follow local rules (USA: FAA Part 107, max 400 ft AGL, visual line of sight).
