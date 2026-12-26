# Search & Rescue Drone

[![tests](https://github.com/Bharathtammi/sar-drone/actions/workflows/tests.yml/badge.svg)](https://github.com/Bharathtammi/sar-drone/actions/workflows/tests.yml)

Autonomous search for missing people: fly a search grid at 30 m, detect a person, confirm at 15 m,
send their GPS position to the ground station, descend to hover height and play a voice message.

![Ground station during a simulated mission](docs/demo.gif)

*Ground station during a simulated mission (5x speed): search pattern, drone trail and camera footprint,
two victims confirmed and reported, false alarms rejected, return home.*

## System
```
ESP32-CAM ──MJPEG over Wi-Fi──▶ Raspberry Pi (companion computer)
                                 ├─ person detection (YOLO, aerial-trained)
                                 ├─ mission state machine (this repo, Python)
                                 ├─ voice: DFPlayer Mini + speaker
                                 └─ MAVLink ──▶ Pixhawk (ArduCopter) + GPS
                                 │              geofence, battery and RC-loss failsafes
                                 └─ UDP JSON ──▶ Ground station (laptop): live map + victim alerts
```

| Part | Role |
|---|---|
| Pixhawk (ArduCopter) + GPS | Flight control and failsafes |
| Raspberry Pi 4/5 | Runs the mission code and person detection |
| ESP32-CAM (AI-Thinker, OV2640) | Camera, streams MJPEG to the Pi (Pi acts as Wi-Fi hotspot) |
| DFPlayer Mini + speaker | "I'm here to rescue you" message (`0001.mp3` on the SD card) |

Wiring, Pi setup script, Pixhawk parameters and bench-test procedure: **[docs/raspberry_pi_setup.md](docs/raspberry_pi_setup.md)**.

## Mission flow
```
TAKEOFF → SEARCH @30 m → INVESTIGATE (fly over, descend to 15 m) → CONFIRM (≥3 hits in ≥40 % of frames)
        → REVIEW (hold; operator confirms on the ground station, 30 s)
        → RESCUE (report GPS, hover 3.5 m, voice) → RESUME (climb straight up) → SEARCH … → RTL
```
On the real drone the mission **never starts by itself**: it waits until the pilot flips the RC mode switch into GUIDED.
Checked every 0.2 s, before anything else:
* the pilot switches out of GUIDED → the mission stops commanding immediately (pilot has control)
* battery below 30 % → return to launch

## Design decisions and findings
| Decision | Why |
|---|---|
| Detect **people**, not faces | At search altitude a face is a few pixels, and casualties are often lying down or face-away. |
| Search at **30 m**, not 50 m | [Detection study](docs/detection_results.md) on 13k labelled people in real drone images: a stock model needs a person ≥ ~35 px. With the ESP32-CAM that means ≤ 30 m. |
| **Aerial-trained** detector | Stock COCO models miss small people; fine-tuning on VisDrone ([notebook](training/train_person_colab.ipynb)) targets 10–15 px people. |
| **Two-stage confirmation** (15 m, ≥40 % of frames) | In simulation, three random false hits were enough to "confirm" a victim. Real people are seen in most frames, noise is not. |
| **Operator confirms** before the drone descends | The replay test showed one look-alike object passing the automatic check. The drone now holds and sends the operator a close-up (native resolution: at 15 m a person is only ~20 × 70 px) plus the whole view; one click confirms or rejects. No answer in 30 s → it still goes to the person, because missing someone costs more than a wasted hover. |
| Report GPS **before** descending | The position reaches the ground station even if something goes wrong lower down. |
| Hover at **3.5 m** (configurable, min 1.5 m) | Rotor downwash and debris at 1.5 m can hurt an injured person. |
| False alarms block only **5 m**, victims 15 m | The [replay test](docs/detection_results.md#replay-test-full-mission-over-real-drone-photos) (real photos, real YOLO) showed a 15 m block around rejected false alarms hid ~40 % of the area; fixing it found more people and reported no false victims in that run. |
| **Battery-endurance check** on the plan | In ArduPilot SITL a 200 × 200 m search ran the battery to 29 % before finishing. The planner now warns when a pattern exceeds one battery. |
| Camera streams raw JPEG, **no on-chip AI** | The original on-ESP32 face-recognition firmware streamed ~10–14 KB/s; streaming JPEG frames directly is several times faster. |

## Run
```powershell
python -m venv .venv
.\.venv\Scripts\python -m pip install -r requirements.txt
.\.venv\Scripts\python -m pytest                              # 29 tests (also run on GitHub, with a firmware build)
.\.venv\Scripts\python run_mission.py                         # built-in simulator (runs instantly)
```
Found victims are written to `victims.jsonl` (with a Google Maps link) and sent to the ground station.

### ArduPilot SITL (real flight-control software)
Download the Windows SITL build (`ArduCopter.elf` + `cyg*.dll`, rename to `ArduCopter.exe`) from
[firmware.ardupilot.org/Tools/MissionPlanner/sitl/CopterStable](https://firmware.ardupilot.org/Tools/MissionPlanner/sitl/CopterStable/)
and [`copter.parm`](https://github.com/ArduPilot/ardupilot/blob/master/Tools/autotest/default_params/copter.parm), then:
```powershell
.\ArduCopter.exe --model quad --home 30.6187,-96.3365,100,0 --defaults copter.parm -I0   # in the SITL folder
.\.venv\Scripts\python run_mission.py -c config/sitl.yaml                                  # in this repo
```
Or use Mission Planner → Simulation → Multirotor and set `vehicle.connection: tcp:127.0.0.1:5762`.

## Ground station
Live satellite map of the drone, camera footprint, trail, search pattern, victims and event log,
with an alert and beep when a victim is confirmed. Python standard library only.
```powershell
.\.venv\Scripts\python groundstation\server.py                     # then open http://127.0.0.1:8080
.\.venv\Scripts\python run_mission.py --speed 5 --gcs 127.0.0.1    # demo mission at 5x real time
```
The drone sends JSON over UDP port 5005: `plan`, `telemetry` (1 Hz), `event`, `victim`, `review`.

**Operator check.** When the drone is sure enough, it holds at 15 m and the ground station shows the snapshot:

![Operator check: close-up of a possible person, whole camera view, confirm or reject](docs/operator_check.jpg)

The answer goes back over the same UDP link (no extra port on the drone); requests and answers are repeated
until acknowledged, because radio links drop packets. Tested end to end in a real browser over the replay
world of real drone photos with real YOLO (`tools/replay_test.py ... --gcs 127.0.0.1 --operator --speed 20`):
every check was answered and acknowledged; with nobody answering, each check fell back to rescue after 30 s.
A 16-check run (simulated detector) also tested rejection: the rejected detection was not reported.
The decision endpoint only accepts JSON from the ground station's own page.
On the real drone this needs a radio link from the Pi to the laptop (Wi-Fi for short range;
a long-range telemetry radio or 4G modem for real searches).

Re-record the README demo (ground station running, uses the installed Edge browser):
`pip install playwright pillow`, then `.\.venv\Scripts\python tools\record_demo.py`.

## Project layout
```
sar/            mission state machine, vehicle (MAVLink + simulator), perception, outputs, geometry
config/         sim.yaml (built-in simulator), sitl.yaml (ArduPilot SITL), drone.yaml (real drone)
groundstation/  ground station server + map page
firmware/       ESP32-CAM streaming firmware (PlatformIO)
deploy/         Raspberry Pi setup script + systemd service, Pixhawk parameter file
training/       Colab notebook: aerial person detector
tools/          detection size study, replay test (real photos + real YOLO), demo recorder
docs/           results and demo
tests/          unit + full-mission simulation tests
```

## Roadmap
1. [x] Mission state machine, built-in simulator, tests
2. [x] Flown in ArduPilot SITL: victim found, 3 false alarms rejected, battery RTL and landing worked
3. [x] ESP32-CAM streaming firmware (written, not yet flashed)
4. [x] Detection size study → search altitude 30 m
5. [ ] Train aerial person detector on Colab — [open in Colab](https://colab.research.google.com/github/Bharathtammi/sar-drone/blob/main/training/train_person_colab.ipynb)
6. [x] Ground station: live map and victim alerts
7. [x] Raspberry Pi setup kit: wiring, setup script, service, Pixhawk params; pilot-switch start tested in SITL
8. [x] Replay test: full mission over real labelled drone photos with real YOLO
9. [x] Operator check: snapshot to the ground station, confirm/reject before descending
10. [ ] Bench test on hardware (props off)
11. [ ] Tethered / low-altitude field tests

## Safety
* Configure the Pixhawk geofence (`FENCE_ENABLE`, `FENCE_ALT_MAX=60`) and battery failsafe — don't rely only on this code.
* Always have a pilot with an RC transmitter ready to switch to LOITER / STABILIZE.
* Follow local rules (USA: FAA Part 107, max 400 ft AGL, visual line of sight).
