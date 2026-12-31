*launchsim · [Contents](../README.md#contents) · [← 19. Processor in the loop: the flight software on an emulated LEON3 (step 15)](19-processor-in-the-loop-the-flight.md) · [21. Seeing it on the globe: a CesiumJS viewer (step 17) →](21-seeing-it-on-the-globe-a.md)*

## 20. Seeing it: replay in FlightGear (step 16)

Every result so far is a log and a plot. [FlightGear](https://www.flightgear.org), the open-source flight
simulator, can turn a log back into a flight to watch: the launcher climbing out of Mahia and dropping its
stages, the spaceplane gliding in over the South Australian desert and touching down at Woomera. It helps
intuition, it shows things a plot hides (how violent the bank reversals look, what 40° of angle of attack means),
and it is a good way to show the work. The autoland project built the same thing for its airliner and drone (its
chapter 12); launchsim reuses its approach, adapted and credited in each file.

### 20.1 How it works

FlightGear can run **without its own flight model** (`--fdm=null`) and take the vehicle's state from outside, over
UDP, in its *native FDM* format: one C structure, `FGNetFDM` (version 24, 408 bytes, big-endian), carrying position,
attitude, rates, speeds, engine data, gear and control surfaces. FlightGear moves the 3D model, animates it from
those fields and draws the world around it. Three pieces make it work here:

| Piece | What it does |
|---|---|
| `lv/replay.py` | A **recorder** that wraps the JSBSim object: the simulators use it as before (`f[...]`, `f.run()`), and it records a row every 1/30 s of simulated time, straight from JSBSim's properties: geodetic position, Euler angles, airspeed, the stages still attached (the point masses of 4.1), each engine's thrust and the CG station for the launcher; the seven surfaces, the gear and the jets for the spaceplane. `fly.py --replay` and `sp_mission.py --replay` write `replay.npz`. The flight is unchanged: with the recorder, the return's logs are byte-identical to the reference |
| `lv/fg_models.py` | **The 3D models**, generated from the geometry the simulation itself uses: the launcher from the stations of 4.7 (`docs/structure.py`), the spaceplane from `lv/spaceplane.py` (body, canted fins, the seven surfaces hinged on their real hinge lines, the gear). One FlightGear aircraft package, `fg/LaunchSim`, holds both, so one FlightGear session replays the launch and then the return |
| `lv/fg_replay.py` | **The stream:** packs one `FGNetFDM` per logged frame and sends it at the logged pace (real time, or `--speed`), with an automatic speed-up (`--warp`, ×20) above 130 km, where long coasts show little |

![The FlightGear models](../docs/fg_models.png)

*The generated models, drawn from the AC3D file FlightGear loads: the launcher at lift-off (in a replay, the plumes,
the fairing and the stages appear and disappear as they do in flight); the top of stage 2 after the fairing has gone,
with the spaceplane folded on it; the spaceplane, gear down.*

**The payload.** In the simulation of the spaceplane's launch (13), the spaceplane is represented by the masses of
the old payload and kick stage (210 kg together), and the kick stage's 150 N engine plays the spaceplane's own
engine for the circularisation. The picture follows the mission, not the stand-in: the launcher carries the
spaceplane folded in its fairing (fins flat over its back, rudder folded sideways, as in 13's fairing sketch), and
the circularisation plume comes from the spaceplane's base. The replay chooses the payload by itself (the spaceplane
when a spaceplane log is played too, or when the launch went to 45°; otherwise the 500 km launch's satellite on its
kick stage), and `--payload` overrides it.

**One model, many states.** The native-FDM structure was made for aeroplanes: it has no field for "stage 1 has
separated". It does have fields that FlightGear writes into properties a model can animate on, so the replay uses
them as carriers, and the model's animations read them back:

| Field (FlightGear property) | Carries |
|---|---|
| fuel tank 3 (`/consumables/fuel/tank[3]/level-lbs`) | which vehicle: 0 the launcher, 1 the spaceplane. FlightGear takes the tank fields as gallons of fuel and stores their weight, so a 1 arrives as 6.3 lb: found on the first replay, by reading FlightGear's properties back over its web interface |
| fuel tanks 0, 1, 2 | launcher: stage 1, stage 2, the fairing: 1 while attached |
| engines 0, 1, 2, rpm | launcher: thrust of stage 1, stage 2 and the kick stage [kN]: each plume shows while its engine burns |
| engine 3, exhaust-gas temperature | launcher: the CG station [m from the nose] |
| engine 0, cylinder-head temperature | launcher: the payload, 0 a satellite on its kick stage (the 500 km launch), 1 the spaceplane folded in the fairing (the 400 km launch of chapter 13) |
| surface positions (elevator, trim tab, flaps, ailerons, rudder) | spaceplane: the upper and lower body flaps, the elevons and the rudder, in degrees |
| gear position, weight on wheels | spaceplane: the landing gear |

The CG needs the extra field because FlightGear places a model by its origin, and JSBSim's position is the CG's.
In a launcher the CG travels: from 10 m behind the nose at lift-off to near the kick stage at orbit. The model is
drawn from the nose and slid by the CG station every frame (a `translate` animation), so the vehicle sits where
JSBSim says while its parts come and go.

### 20.2 Places

**The pad is real.** Launch Complex 1 at Mahia, New Zealand (fly.py's `PAD`): the log's latitude and longitude are
used as they are. FlightGear's ground at the pad is at 85.2 m (read over its web interface with the rocket parked
there), against the 30 m the simulation assumes, so the replay raises the launch by 55.2 m (`--pad-dh`, the
default): the rocket's base stands on FlightGear's ground.

**The runway is moved onto a real one.** launchsim's runway (land.py) is a generic 2.5 km strip at 31.0° S,
136.8° E, heading 000°, at sea level: a sensible spot for a return site, in the South Australian desert, but in
FlightGear's scenery just ground. 17 km to the south is a real runway of the same kind: **Woomera's 18/36**,
2372 m by 45 m, 006° true (from the public OurAirports data). Its elevation came from FlightGear itself: on the
first replay the spaceplane rolled out 2.9 m under the runway, because the published 548 ft (167.0 m) is not what
FlightGear's scenery has. Reading `/position/ground-elev-m` back over FlightGear's web interface while the
spaceplane rolled out gave 169.06 m at the threshold and 168.93 m at 1034 m. The wheels still dipped into the
surface by up to 0.25 m: FlightGear's runway is not straight but has a 0.35 m hump 400 m in. A survey taken the same
way through a whole touchdown and rollout (every 0.25 s) is now the profile the replay follows
(`fg/terrain_YPWR36.csv`). The replay places
launchsim's runway frame on runway 36: within 50 km of it, moved and turned by 6°; beyond 300 km only moved (17 km
makes no visible difference to an entry from orbit); in between, blended. The logged touchdown lands 164 m past
the threshold of Woomera's 36, 0.08 m off its centreline. As in autoland, only the picture moves; the flight is
what was logged.

### 20.3 Running it

On the simulation side:

```bash
python3 lv/fg_models.py                                                        # the model package (also in the repo: fg/LaunchSim)
PYTHONPATH=.pylib python3 lv/fly.py --alt 400 --incl 45 --replay --out results/replay_launch    # the launch
PYTHONPATH=.pylib python3 lv/sp_mission.py --replay --out results/replay_ret                    # the return
python3 lv/fg_replay.py results/replay_launch/replay.npz results/replay_ret/replay.npz          # both, in order
python3 lv/fg_replay.py results/replay_ret/replay.npz --start 4800    # the last nine minutes: TAEM, approach, landing
python3 lv/fg_replay.py results/replay_ret/replay.npz --start 2700 --speed 4                     # entry, 4x
```

On FlightGear's side (here on the Mac host; the VM reaches it at 10.211.55.2, Parallels' default host address,
the replay's default; `FG_HOST` or `--host` changes it), copy `fg/LaunchSim` into a folder and start FlightGear
with (in the launcher: Settings, Additional settings):

```
--aircraft=LaunchSim --fg-aircraft=<the folder holding LaunchSim/> --fdm=null
--native-fdm=socket,in,30,,5500,udp --lat=-31.156 --lon=136.811 --altitude=3000
--timeofday=noon --disable-real-weather-fetch
```

The chase view (`v` cycles the views) is set 30 m behind the vehicle; `x` and `X` zoom, which the 2 m spaceplane
needs. The replay holds the first frame for 8 s at each log's start while FlightGear loads the scenery around it.

### 20.4 Limits

- **FlightGear is a flight simulator, and it shows below about 30 km.** Watched in the replay, the entry (120 to
  28 km) came out as sky and atmospheric glow without terrain. FlightGear's weather had the visibility at altitude
  at 16 km, and it draws terrain only out to 30 km (its "bare" level of detail). Both can be raised: through its web
  interface during the replay, visibility 300 km and terrain to 160 km brought some ground back from 60 km, but
  low-detail and at a high cost on the Mac's GPU, so they went back to their defaults. FlightGear is the tool for
  the low and slow parts: TAEM, the approach and landing, the launch's first minutes. For the high parts (the
  orbit, the entry seen from afar, the ground track), the CesiumJS viewer of chapter 21 is the better
  tool; the replay logs are its input too.
- **One vehicle at a time.** Separated stages, the fairing halves and the spent kick stage simply disappear: the
  native-FDM stream carries one vehicle. Showing them tumble away would need FlightGear's multiplayer or AI objects,
  fed with their own trajectories (which launchsim does not compute yet).
- **The plumes are simple cones** with a fixed shape: a real plume widens enormously with altitude as the outside
  pressure drops.

---

*[Contents](../README.md#contents) · [← 19. Processor in the loop: the flight software on an emulated LEON3 (step 15)](19-processor-in-the-loop-the-flight.md) · [21. Seeing it on the globe: a CesiumJS viewer (step 17) →](21-seeing-it-on-the-globe-a.md)*
