#!/usr/bin/env python3
"""Replay launchsim runs in FlightGear, in real time or faster (README chapter 20).

FlightGear runs with its own flight model switched off (--fdm=null) and takes the vehicle's state from a UDP stream
in its "native FDM" format (FGNetFDM, version 24, 408 bytes, big-endian). The stream comes from the replay logs the
simulators write with --replay (lv/replay.py): position, attitude, stages, plumes, surfaces and gear at 30 Hz.
Several logs play one after the other, e.g. the launch and then the return:

  python3 lv/fly.py --alt 400 --incl 45 --replay --out results/sp_chain/launch
  python3 lv/sp_mission.py --replay --out results/replay_ret
  python3 lv/fg_replay.py results/sp_chain/launch/replay.npz results/replay_ret/replay.npz
  python3 lv/fg_replay.py results/replay_ret/replay.npz --start 4800        # TAEM, approach, landing
  python3 lv/fg_replay.py results/replay_ret/replay.npz --start 2700 --speed 4

Above --warp-km (default 130 km), where nothing visible happens for long stretches (the launch's coast to apogee,
the hour in orbit before the burn), the replay runs --warp times faster (default 20).

Places. The launch pad (Mahia, New Zealand) is real, and the log's latitude and longitude are used as they are.
The spaceplane's runway is launchsim's generic strip at 31.0 S, 136.8 E, heading 000, at sea level (land.RUNWAY).
For the picture it is moved onto the nearest real runway of the same kind, Woomera's 18/36 (2372 m x 45 m, 006
true; coordinates from the public OurAirports data, elevation as measured in FlightGear's scenery), 17 km to the south: within 50 km
of the runway the runway frame is placed on runway 36 exactly (moved and turned by 6 deg); beyond 300 km only moved;
in between, blended. Nothing about the flight changes, only where it is drawn.

FlightGear (on the Mac host here; the VM reaches it at 10.211.55.2, Parallels' default), with the package from
lv/fg_models.py in a folder given to --fg-aircraft:

  --aircraft=LaunchSim --fg-aircraft=<folder holding LaunchSim/> --fdm=null --native-fdm=socket,in,30,,5500,udp
  --lat=-31.156 --lon=136.811 --altitude=3000 --timeofday=noon --disable-real-weather-fetch

The stream format, the pacing and the runway placement follow the autoland project's viz/fg_replay.py.
"""
import argparse
import math
import os
import socket
import struct
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import replay  # noqa: E402

FT, KT = 0.3048, 0.514444
RE = 6378137.0
D2R = math.pi / 180.0
SIM_RUNWAY = {"lat": -31.0, "lon": 136.8, "elev": 0.0, "heading": 0.0}           # land.RUNWAY (launchsim's own)
# Woomera (YPWR) runway 36: threshold and the far (18) end (OurAirports runways.csv), and the runway surface's
# elevation at both ends [m] in FlightGear's scenery, measured on the first replay over FlightGear's web interface
# (/position/ground-elev-m: 169.06 m at the threshold, 168.93 m at 1034 m). OurAirports' 548 ft (167.0 m) left the
# spaceplane rolling out 2.9 m under the runway.
YPWR36 = (-31.156375, 136.81134, -31.135099, 136.813995, 169.06, 168.76)
BLEND_KM = (50.0, 300.0)
# FlightGear's runway is not straight: a 0.35 m hump 400 m in. Where surveyed (fg/terrain_YPWR36.csv, from a replay),
# the profile is used; elsewhere the straight line between the two ends.
PROFILE = os.path.join(HERE, "..", "fg", "terrain_YPWR36.csv")

# FGNetFDM v24, network byte order (autoland's viz/fg_replay.py, from FlightGear's net_fdm.hxx)
FMT = (">II ddd" "6f" "5f" "3f" "3f" "3f" "2f"     # version, padding, lon lat alt, agl phi theta psi alpha beta, rates..
       "I 4I" "36f"                                 # engines: number, state, then 9 arrays of 4 floats
       "I 4f"                                       # tanks
       "I 3I 9f"                                    # wheels: wow, gear position, steer, compression
       "I i f" "10f")                               # time, warp, visibility, surfaces
assert struct.calcsize(FMT) == 408


class Placement:
	"""launchsim's runway -> Woomera 36, blended out with distance (see the module docstring)"""

	def __init__(self, target=YPWR36, sim=SIM_RUNWAY):
		lat0, lon0, lat1, lon1, e0, e1 = target
		self.sim, self.lat0, self.lon0 = sim, lat0, lon0
		self.k_e = RE * math.cos(lat0 * D2R)
		dn, de = (lat1 - lat0) * D2R * RE, (lon1 - lon0) * D2R * self.k_e
		self.length = math.hypot(dn, de)
		self.dcourse = math.atan2(de, dn) - sim["heading"] * D2R
		self.e0, self.e1 = e0, e1
		self.dlat, self.dlon = lat0 - sim["lat"], lon0 - sim["lon"]
		self.prof = np.loadtxt(PROFILE, delimiter=",", skiprows=3).T if os.path.exists(PROFILE) else None

	def elev(self, x):
		if self.prof is not None and self.prof[0][0] <= x <= self.prof[0][-1]:
			return float(np.interp(x, self.prof[0], self.prof[1]))
		return self.e0 + (self.e1 - self.e0) * min(max(x / self.length, 0.0), 1.0)

	def place(self, lat, lon, h, psi, vn, ve):
		n = (lat - self.sim["lat"]) * D2R * RE
		e = (lon - self.sim["lon"]) * D2R * RE * math.cos(self.sim["lat"] * D2R)
		d = math.hypot(n, e) / 1e3
		w = min(max((BLEND_KM[1] - d) / (BLEND_KM[1] - BLEND_KM[0]), 0.0), 1.0)
		la, lo = lat + self.dlat, lon + self.dlon
		elev = self.e0
		if w > 0:
			a = w * self.dcourse
			c, s = math.cos(a), math.sin(a)
			n2, e2 = n * c - e * s, n * s + e * c
			la += (n2 - n) / RE / D2R
			lo += (e2 - e) / self.k_e / D2R
			psi += a
			vn, ve = vn * c - ve * s, vn * s + ve * c
			x = n2 * math.cos(self.dcourse) + e2 * math.sin(self.dcourse)    # along runway 36 from its threshold
			elev = self.elev(x)
		return la, lo, h - self.sim["elev"] + elev, psi, vn, ve, elev


def packets(d, pl, pad_dh=0.0, payload=0.0):
	"""yield (t, h, packet) for every frame of a replay log"""
	sp = d["kind"] == "spaceplane"
	n = len(d["t"])
	for i in range(n):
		g = lambda k: float(d[k][i])
		lat, lon, h, psi, vn, ve = g("lat"), g("lon"), g("h"), g("psi"), g("vn"), g("ve")
		if sp:
			lat, lon, alt, psi, vn, ve, elev = pl.place(lat, lon, h, psi, vn, ve)
			agl = alt - elev if g("agl") < 1000.0 else g("agl")
		else:
			alt, agl = h + pad_dh, g("agl")
		vt = g("vt")
		vals = [24, 0, lon * D2R, lat * D2R, alt,
		        agl, g("phi"), g("theta"), psi % (2 * math.pi), g("alpha"), g("beta"),
		        g("p"), g("q"), g("r"), vt / KT, -g("vd") / FT,
		        vn / FT, ve / FT, g("vd") / FT,
		        vt / FT, 0.0, 0.0,
		        0.0, 0.0, 0.0,
		        0.0, math.degrees(g("beta"))]
		vals += [4, 0, 0, 0, 0]                                       # four "engines" (the launcher's three, and a carrier)
		if sp:
			rpm, egt, tanks = [0.0, 0.0, 0.0, g("jets")], [0.0] * 4, [0.0, 0.0, 0.0, 1.0]
		else:
			rpm = [g("thr0"), g("thr1"), g("thr2"), 0.0]
			egt, tanks = [0.0, 0.0, 0.0, g("cg")], [g("s1"), g("s2"), g("fairing"), 0.0]
		cht = [0.0 if sp else payload, 0.0, 0.0, 0.0]
		vals += rpm + [0.0] * 8 + egt + cht + [0.0] * 16              # rpm, fuel flow, fuel px, egt, cht, then mp..oil px
		vals += [4] + tanks
		wow = int(sp and g("wow") > 0.5)
		gear = g("gear") if sp else 0.0
		vals += [3, wow, wow, wow, gear, gear, gear, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
		vals += [int(time.time()), 0, 60000.0]
		if sp:   # elevator, trim tab, left flap, right flap, left aileron, right aileron, rudder, nose wheel, speedbrake, spoilers
			vals += [g("bful"), g("bfur"), g("bfll"), g("bflr"), g("wfl"), g("wfr"), g("rud"), 0.0, 0.0, 0.0]
		else:
			vals += [0.0] * 10
		yield g("t"), h, struct.pack(FMT, *vals)


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("logs", nargs="+", help="replay logs (replay.npz), played in this order")
	ap.add_argument("--host", default=os.environ.get("FG_HOST", "10.211.55.2"),
	                help="where FlightGear runs (default: $FG_HOST, else 10.211.55.2, the Parallels host)")
	ap.add_argument("--port", type=int, default=5500)
	ap.add_argument("--speed", type=float, default=1.0, help="replay speed (1 = real time)")
	ap.add_argument("--start", type=float, default=None, help="start at this time of the first log [s]")
	ap.add_argument("--end", type=float, default=None, help="stop at this time of the last log [s]")
	ap.add_argument("--warp", type=float, default=20.0, help="extra speed-up above --warp-km")
	ap.add_argument("--warp-km", type=float, default=130.0)
	ap.add_argument("--hold", type=float, default=8.0, help="hold the first frame this long [s] (FlightGear loads scenery)")
	ap.add_argument("--pad-dh", type=float, default=55.2,
	                help="raise the launch log by this much [m] to stand on FlightGear's pad (default: FlightGear's ground at Mahia "
	                     "LC-1, 85.2 m as measured over its web interface, less the simulation's 30 m)")
	ap.add_argument("--rate", type=float, default=30.0, help="most packets per second of wall time")
	ap.add_argument("--payload", choices=("auto", "spaceplane", "satellite"), default="auto",
	                help="what the launcher carries: the spaceplane folded in the fairing (the 400 km launch of chapter 13) or a "
	                     "satellite on a kick stage (the 500 km launch); auto: the spaceplane if a spaceplane log is also given, "
	                     "or if the launch went to 45 deg")
	ap.add_argument("--loop", action="store_true")
	a = ap.parse_args()
	pl = Placement()
	seq = []
	logs = [replay.load(p) for p in a.logs]
	if a.payload == "auto":
		sp_given = any(d["kind"] == "spaceplane" for d in logs)
		incl45 = any(d["kind"] == "launcher" and 40.0 < abs(float(d["lat"].min())) < 50.0 for d in logs)   # reaches 45 deg S
		a.payload = "spaceplane" if sp_given or incl45 else "satellite"
	print("launcher payload: %s" % a.payload, flush=True)
	for k, (path, d) in enumerate(zip(a.logs, logs)):
		frames = list(packets(d, pl, a.pad_dh, 1.0 if a.payload == "spaceplane" else 0.0))
		if k == 0 and a.start is not None:
			frames = [x for x in frames if x[0] >= a.start]
		if k == len(a.logs) - 1 and a.end is not None:
			frames = [x for x in frames if x[0] <= a.end]
		print("%s: %s, %d frames, t = %.1f..%.1f s" % (path, d["kind"], len(frames), frames[0][0], frames[-1][0]), flush=True)
		seq.append(frames)
	sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
	dst = (a.host, a.port)
	print("-> FlightGear at %s:%d, speed x%g (x%g more above %.0f km)" % (a.host, a.port, a.speed, a.warp, a.warp_km), flush=True)
	while True:
		for frames in seq:
			t_end = time.monotonic() + a.hold
			while time.monotonic() < t_end:                 # park on the first frame while FlightGear loads scenery
				sock.sendto(frames[0][2], dst)
				time.sleep(0.05)
			w, last_sent, last_print = time.monotonic(), 0.0, -1e9
			for j, (t, h, p) in enumerate(frames):
				if j:
					dt = t - frames[j - 1][0]
					w += dt / (a.speed * (a.warp if h > a.warp_km * 1e3 else 1.0))
				now = time.monotonic()
				if w > now:
					time.sleep(w - now)
				elif now - last_sent < 1.0 / a.rate:
					continue                                    # behind (fast replay): skip this frame
				sock.sendto(p, dst)
				last_sent = time.monotonic()
				if t - last_print >= 30.0:
					print("  t = %7.1f s  h = %7.1f km" % (t, h / 1e3), flush=True)
					last_print = t
		if not a.loop:
			break


if __name__ == "__main__":
	main()
