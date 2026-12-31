*launchsim · [Contents](../README.md#contents) · [← 20. Seeing it: replay in FlightGear (step 16)](20-seeing-it-replay-in-flightgear-step.md) · [22. A waverider instead of a lifting body? (step 18) →](22-a-waverider-instead-of-a-lifting.md)*

## 21. Seeing it on the globe: a CesiumJS viewer (step 17)

FlightGear (chapter 20) is a flight simulator, and it shows it: above about 30 km its world fades to sky. The
launch's climb to orbit and the return's entry happen at 50–200 km, over thousands of kilometres, and seeing them
needs a globe. [Cesium](https://cesium.com) is built for exactly that: the whole Earth with real terrain and aerial
imagery streamed from its ion service, a time-tagged scene, and models moving on it. Its browser library,
CesiumJS, runs on any machine with a web browser, with nothing to install.

*Why not Unreal Engine?* The plan was Cesium for Unreal on the Mac host, for cinematic rendering. The Epic
launcher refuses to run on the host (an Intel MacBook Pro: "not supported on this Mac"), and an Intel laptop GPU
would struggle with Unreal and streamed terrain anyway. CesiumJS gives the same globe, terrain and imagery in a
browser page. `lv/ue_export.py` (the models as glTF parts with their hinge axes, the flights as CSVs with
attitude quaternions in Unreal's East-South-Up convention) stays in the repository for when an Unreal-capable
machine is available.

![The CesiumJS viewer](../docs/cesium_view.jpg)

*Left to right, top to bottom: lift-off at Mahia (T+6 s); fairing jettison at 115 km over New Zealand, the
spaceplane folded on stage 2 (T+3:12); the launch track at stage-2 separation, 210 km (T+7:20); the first bank
reversal at Mach 17, 65 km over South Australia; the final approach to Woomera at 1.1 km; the stop on Woomera's
runway, gear down. Screenshots from the viewer itself (headless Chrome, the timeline hidden).*

### 21.1 How it works

`lv/cesium_view.py` builds a small web site from the replay logs of chapter 20 (`replay.npz`, recorded with
`--replay`) and serves it:

| Piece | What it does |
|---|---|
| `launcher.glb`, `spaceplane.glb`, `waverider.glb` | **The models**, from the same geometry as the FlightGear package (`lv/fg_models.py`: the launcher's stations, the spaceplane's mesh) and, for the waverider, from `lv/wr_vehicle.py`'s own surfaces (26). Each part is a node of one glTF file; the surfaces (the spaceplane's seven, the waverider's two elevons, body flap and two rudders) are nodes with their pivot on the real hinge line, so the page can rotate them about it |
| `flights.json` | **The flights**: time from lift-off, position, an attitude quaternion and the parts' state (stages attached, thrust, CG station; surface deflections, gear, weight on wheels), sampled at 30 Hz below 30 km, 10 Hz to 100 km and 1 Hz above (6,848 samples for the launch, 37,269 for the return, 39,308 for the waverider's flight of 21.4; 12.1 MB). The flight events come from the logs: stage cut-offs and separations, fairing jettison, the deorbit burn, entry interface (120 km), peak heating, the bank reversals, the TAEM interface, gear down, touchdown |
| `index.html` (`lv/cesium_view.html`) | **The page**: turns the samples into Cesium's time-sampled properties (position, orientation, and per-node scale and rotation), draws the ground track, a head-up readout (UTC, time from lift-off, height, airspeed, Mach, last event), event buttons, playback speeds and three cameras (chase, far, free) |

A few details carry the physics into the picture:

- **One timeline, real time.** The launch's epoch is the simulation's (lift-off at 2027-03-20 22:00 UTC, which
  also sets the Sun: 11:00 local time at Mahia, and the landing at Woomera at 10:35 local). The return starts where
  `sp_mission.py` started it, 15 minutes before the deorbit burn on the chosen pass, so the gap between the two
  flights on the timeline is the time spent in orbit.
- **Attitude.** The log's Euler angles (body to North-East-Down) become a quaternion from the glTF model frame to
  local East-North-Up; the page multiplies it by the East-North-Up frame at each position to get Cesium's
  Earth-fixed orientation. Cesium interpolates between samples on the unit sphere; the quaternions are normalised
  exactly, because a component a hair over 1 after rounding makes the interpolation return NaN and stops the
  renderer (this happened on the first try).
- **Parts.** Stages, the fairing and the plumes are shown or hidden by scaling their nodes, keyed only where the
  state changes; the launcher is drawn from its nose, so the whole model shifts with the CG station as propellant
  burns. The spaceplane's surfaces turn about their hinge axes with the logged deflections, and its gear appears
  when it is lowered.
- **Heights.** Cesium's terrain is not the simulation's ground: the pad is 30 m in the simulation and 122 m in
  Cesium's terrain model, and Cesium's runway at Woomera is not as flat as FlightGear's surveyed profile. The page
  samples Cesium's terrain at the pad and at the runway threshold and shifts each flight by the difference. Below
  100 m above the ground it uses the local difference instead, sampled under every point, so the wheels follow
  Cesium's runway: at touchdown and at the stop the CG is drawn 0.40 m above Cesium's terrain, as in the
  simulation (0.4 m); the launcher on the pad 18.0 m, as in the simulation.
- **The Cesium ion token** (for terrain and imagery) is never written into the built files. The server reads it
  from a token file when the page asks for `/config.js`. Without a token the page still works, on a plain globe
  without terrain.

### 21.2 Running it

```
python3 lv/cesium_view.py                            # build build/viewer from the replay logs, serve it on http://127.0.0.1:8770/
python3 lv/cesium_view.py --host 10.211.55.3         # serve on the VM's address, to open it from the Mac host
python3 lv/cesium_view.py --no-serve                 # build only
python3 lv/cesium_view.py --launch L.npz --ret R.npz # other replay logs
python3 lv/cesium_view.py --wr W.npz                 # the waverider's flight (default results/wr_ent/replay.npz, from lv/wr_ent.py --replay)
```

CesiumJS is served from a local copy (`CESIUM_DIR`, default the astrogator viewer's copy) and the token from
`CESIUM_TOKEN_FILE`. Anyone who can reach the server can read the token, so serve it only on an address the host
alone can reach (Parallels' shared network). On macOS, a browser needs the **Local Network** permission (System
Settings, Privacy & Security) to open a page on the VM's address; without it Chrome reports
`ERR_ADDRESS_UNREACHABLE` while `curl` from a terminal works. The page is light enough for an Intel MacBook's GPU.

In the page: the flight buttons jump to the start of the launch or the return, the event buttons to 10 s before
each event, the speeds run from 1× to 200×, and the timeline at the bottom scrubs. *Chase* follows the vehicle
from close behind, *Far* from about 800 km (the whole track), *Free* leaves the camera to the mouse.

### 21.3 Limits

- **The orbit between the two flights is not shown.** The launch log ends after the circularisation burn and the
  return log starts 42 minutes later; the readout says "in orbit (between the logs)". Propagating the orbit from
  the launch's final state would fill the gap.
- **One vehicle per flight**, as in FlightGear: separated stages and the fairing disappear rather than fall away.
- **The plumes are fixed cones**, as in chapter 20; at 115 km a real plume would be far wider.
- **Imagery and terrain resolution** are Cesium's: good for the coast at Mahia and the desert around Woomera, coarse
  at metre scale. The runway in the imagery and the simulation's runway agree to the survey of 20.2 (heading
  6.10°, threshold position), not to the metre.

### 21.4 The waverider (step 22)

The waverider's flight from orbit (chapter 26) is a third flight on the same timeline. It is not part of the launch
(the waverider has no launch of its own yet), so it starts ten minutes after the HL-20's stop. `lv/wr_ent.py
--replay` records it with the same recorder (`lv/replay.py`, kind `waverider`: two elevons, body flap, two rudders,
gear, weight on wheels, jets firing), from the entry interface to the stop. Its events come from the entry and
terminal logs next to the replay log: peak heating, peak dynamic pressure, the bank reversals, the TAEM interface,
the heading-alignment circle, the glideslope, pre-flare, flare, gear down and touchdown. Its path is drawn in yellow.

![The waverider's flight in the viewer](../docs/cesium_view_wr.jpg)

*The waverider from orbit to the stop. Left to right, top to bottom: peak heating at 80.6 km and Mach 26.4; the first
bank reversal (Mach 23); the track across the Great Australian Bight (Mach 3.8); the transition (Mach 3.0); TAEM
(Mach 0.81); the heading-alignment circle (4 km); the outer glideslope with the speedbrake out (1.8 km); touchdown.
Each is shown full size in its chapter: 24 (glideslope, touchdown), 25 (the circle), 26 (the rest).*

---

*[Contents](../README.md#contents) · [← 20. Seeing it: replay in FlightGear (step 16)](20-seeing-it-replay-in-flightgear-step.md) · [22. A waverider instead of a lifting body? (step 18) →](22-a-waverider-instead-of-a-lifting.md)*
