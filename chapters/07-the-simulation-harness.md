*launchsim · [Contents](../README.md#contents) · [← 6. Avionics: sensors, navigation, FDIR and reaction jets](06-avionics-sensors-navigation-fdir-and-reaction.md) · [8. Results of the reference mission →](08-results-of-the-reference-mission.md)*

## 7. The simulation harness

File: `lv/fly.py` (with `lv/fsw.py` for the binding).

**Loop.** JSBSim integrates at 120 Hz. Every second step (60 Hz) the harness does the following:
1. builds the sensor structure from JSBSim's state (converting feet, pounds and slugs to SI, and NED angles to the
   ECI attitude matrix; the propellant gauge sums each stage's fuel and oxidizer tanks). With `--nav inertial` or
   `stellar` it also produces the raw IMU and star-tracker messages (class `Devices`, chapter 6). The IMU's true
   increments are accumulated over every 120 Hz plant step;
2. calls `LV_Step`;
3. applies the commands:
   - throttles;
   - gimbal angles through the actuator model;
   - reaction jets: on stage 1 the ideal moments; afterwards each jet's force for this plant step, from its
     commanded on-time, its own thrust, its pod's latch valve and any injected fault (class `Jets`, 6.13);
   - discrete events, by zeroing point masses and tanks, or releasing the hold-down.

**Binding.** The C structures are mirrored as ctypes structures. At load time their sizes are compared with
`LV_*Size()` functions exported by the library. A mismatch, for example after editing the header without updating
Python, stops the run instead of silently corrupting data.

**Stop.** The run ends at ground impact, at `--tmax`, or `--coast` seconds after the final burn.

**Outputs** in `--out`:
- `trajectory.csv`: every 0.5 s, SI units (km, m/s, kPa, deg, N·m, kg, kN). Columns:

| Column | Meaning |
|---|---|
| `t_s`, `mode` | Time since ignition; flight mode number (5.2) |
| `alt_km` | Altitude above the WGS84 ellipsoid (geodetic) |
| `r_alt_km` | Distance from the Earth's centre minus 6378.137 km: the "altitude" orbits are quoted in |
| `downrange_km` | Great-circle distance from the pad (it folds back after half a revolution) |
| `v_inertial_mps`, `v_air_mps`, `mach`, `qbar_kpa` | Speeds, Mach, dynamic pressure |
| `alpha_deg`, `beta_deg`, `theta_deg` | Angle of attack, sideslip, pitch attitude above the local horizontal |
| `att_err_deg` | Angle between the nose and the commanded direction |
| `gimbal_pitch_deg`, `gimbal_yaw_deg` | Actual gimbal angles of the burning stage-1 or stage-2 engine |
| `rcs_roll_nm`, `rcs_pitch_nm`, `rcs_yaw_nm` | Reaction-jet moment demanded by attitude control (the jets' pulses deliver it on average) |
| `roll_rate_dps`, `mass_kg`, `thrust_kn`, `accel_g` | Roll rate, mass, total thrust, total specific force |
| `tgo_s` | Time to go: PEG cutoff, kick ignition (during the coast), or burn end (during the kick burn) |
| `vn_mps` | Out-of-plane inertial speed |
| `perigee_km`, `apogee_km`, `sma_alt_km`, `incl_deg` | Osculating orbit (sphere formulas, altitudes above 6378.137 km) |
| `throttle` | Throttle command of the burning stage-1 or stage-2 engine |
| `blend`, `peg_limited` | 1 while stage 1 blends toward stage 2's command; 1 while PEG finds the target out of reach |
| `nav_pos_err_m`, `nav_vel_err_mps`, `nav_att_err_deg` | Navigation error, estimate − truth (empty with `--nav truth`) |
| `nav_sig_pos_m`, `nav_sig_vel_mps`, `nav_sig_att_deg` | The filter's own 1σ for the same (RSS of three axes): compare with the actual errors to judge its consistency |
| `st_status`, `nav_fixes` | Star-tracker message status on the frames one arrived (−1: no message), fixes used so far |

- `summary.txt`: events, final orbit, propellant left, max q.
- The printed report adds: peak acceleration, lowest throttle, the attitude error over the first 20 s of stage-2
  guidance (the hand-over transient), and the propellant-limited warning when the flag is still set at cutoff.
- `lv/plot.py <folder>` → `overview.png` (the figure at the top of this README).
- `docs/sketches.py [trajectory.csv]` → the 3D sketches in `docs/` (vehicle and avionics bay, mission in space,
  tracker exclusions). The mission sketch is drawn from the trajectory given (default `results/electron`).

---

*[Contents](../README.md#contents) · [← 6. Avionics: sensors, navigation, FDIR and reaction jets](06-avionics-sensors-navigation-fdir-and-reaction.md) · [8. Results of the reference mission →](08-results-of-the-reference-mission.md)*
