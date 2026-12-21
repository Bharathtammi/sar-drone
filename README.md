# Search & Rescue Drone

Autonomous search for missing people: fly a search grid at 30 m, detect a person, confirm at 15 m,
send their GPS position to the ground station, descend to hover height and play a voice message.

![Ground station during a simulated mission](docs/demo.gif)

*Ground station during a simulated mission (5x speed): search pattern, drone trail and camera footprint,
two victims confirmed and reported, false alarms rejected, return home.*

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
TAKEOFF -> SEARCH @30m -> INVESTIGATE (descend to 15m) -> CONFIRM (>=3 hits, >=40% of frames)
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

Found victims are written to `victims.jsonl` (with a Google Maps link) and sent to the ground station.

## Ground station
Live map (satellite view) of the drone, its camera footprint, trail, search pattern, victims and event log.
```powershell
.\.venv\Scripts\python groundstation\server.py                         # then open http://127.0.0.1:8080
.\.venv\Scripts\python run_mission.py --speed 5 --gcs 127.0.0.1        # demo: sim at 5x real time
```
The drone sends JSON over UDP (port 5005): `plan`, `telemetry` (1 Hz), `event`, `victim`.

## Roadmap
1. [x] Mission state machine + built-in simulator + tests
2. [x] Fly it in ArduPilot SITL (found victim, rejected 3 false alarms, battery RTL + landing worked)
3. [x] ESP32-CAM firmware (MJPEG stream) - written, not yet flashed
4. [x] Detection size study: search altitude lowered to 30 m ([results](docs/detection_results.md))
5. [ ] Train aerial person detector on Colab: [open notebook](https://colab.research.google.com/github/Bharathtammi/sar-drone/blob/main/training/train_person_colab.ipynb)
6. [x] Ground station: live map of drone + victims
7. [ ] Bench test on hardware (props off), then tethered / low-altitude field tests

## Safety
* Configure the Pixhawk geofence (`FENCE_ENABLE`, `FENCE_ALT_MAX=60`) and battery failsafe — don't rely only on this code.
* Always have a pilot with an RC transmitter ready to switch to LOITER/STABILIZE.
* Follow local rules (USA: FAA Part 107, max 400 ft AGL, visual line of sight).
