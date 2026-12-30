#!/usr/bin/env python3
"""A CesiumJS viewer for launchsim's flights, in the browser (README chapter 21).

The launch from Mahia and the return to Woomera on Cesium's globe (terrain and imagery from Cesium ion when a token
is available), on one timeline in real time (UTC): the vehicles as 3D models generated from the simulation's
geometry, with their parts animated from the logs (stages and the fairing separating, plumes, the spaceplane's seven
surfaces and its gear), the ground track, a head-up readout, and the flight's events to jump to.

  python3 lv/cesium_view.py                    # build build/viewer from the replay logs and serve it on this machine
  python3 lv/cesium_view.py --host 0.0.0.0     # ... reachable from the Mac host (http://<VM address>:8770/)
  python3 lv/cesium_view.py --no-serve         # build only

Inputs: the replay logs (lv/replay.py; fly.py --replay and sp_mission.py --replay). CesiumJS is served from a
local copy (default: astrogator's viz/vendor), and the Cesium ion token, if a token file exists, is handed to the
page at /config.js when it is served: it is never written into the built files. Anyone who can reach the server
can read the token, so serve on an address only the Mac can reach.

Frames: each model is a glTF (+Y up, +Z forward, +X left), which CesiumJS turns into its model frame (X forward,
Y left, Z up). The attitude is exported as a quaternion from that model frame to local East-North-Up; the page
turns it into the Earth-fixed frame at each sample. Heights: the page samples Cesium's terrain at the pad and at
the runway and shifts each flight so the pad and the runway sit on it (the simulation's ground is at 30 m at the
pad, and FlightGear's runway profile at Woomera, lv/fg_replay.py).
"""
import argparse
import datetime as dt
import functools
import http.server
import json
import math
import os
import shutil
import struct
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
import fg_models as fm  # noqa: E402
import replay  # noqa: E402
from fg_replay import Placement, YPWR36  # noqa: E402
from ue_export import quat_from_matrix  # noqa: E402

OUT = os.path.join(ROOT, "build", "viewer")
CESIUM = os.environ.get("CESIUM_DIR", os.path.expanduser("~/astrogator/viz/vendor/cesium-1.121.0"))
TOKEN = os.environ.get("CESIUM_TOKEN_FILE", os.path.expanduser("~/astrogator/viz/.cesium_token"))
LAUNCH_UTC = "2027-03-20T22:00:00Z"                  # fly.py --utc (default)
PAD = (-39.2615, 177.8649, 30.0)                     # fly.PAD: lat, lon, the simulation's ground height [m]


# ------------------------------------------------------------------------------------------------ models
def to_gltf(p):
	x, y, z = p
	return (-y, z, -x)


def glb(parts, root_name):
	"""several parts as one binary glTF: a root node whose children are the parts, each a node at its pivot with its
	mesh relative to the pivot. parts: list of (name, Obj, pivot (structural frame))."""
	buf = bytearray()
	views, accessors, meshes, nodes, mats, mat_index = [], [], [], [], [], {}

	def add_view(data):
		while len(buf) % 4:
			buf.append(0)
		views.append(dict(buffer=0, byteOffset=len(buf), byteLength=len(data), target=34962))
		buf.extend(data)
		return len(views) - 1

	def material(mat):
		if mat not in mat_index:
			name, (r, g, b), em, tr = fm.MATERIALS[mat]
			m = dict(name=name, doubleSided=True,
			         pbrMetallicRoughness=dict(baseColorFactor=[r, g, b, 1.0 - tr], metallicFactor=0.1, roughnessFactor=0.6))
			if any(em):
				m["emissiveFactor"] = list(em)
			if tr > 0:
				m["alphaMode"] = "BLEND"
			mat_index[mat] = len(mats)
			mats.append(m)
		return mat_index[mat]
	for name, obj, piv in parts:
		v = np.array([to_gltf(np.array(p) - piv) for p in obj.v], dtype=np.float64)
		by_mat = {}
		for mat, idx in obj.f:
			for k in range(1, len(idx) - 1):
				by_mat.setdefault(mat, []).append((idx[0], idx[k], idx[k + 1]))
		prims = []
		for mat in sorted(by_mat):
			pos = v[np.array(by_mat[mat]).ravel()].reshape(-1, 3)
			a, b, c = pos[0::3], pos[1::3], pos[2::3]
			n = np.cross(b - a, c - a)
			ln = np.linalg.norm(n, axis=1, keepdims=True)
			n = np.repeat(np.where(ln > 1e-12, n / np.where(ln > 1e-12, ln, 1), [0.0, 1.0, 0.0]), 3, axis=0)
			p32, n32 = pos.astype(np.float32), n.astype(np.float32)
			vp = add_view(p32.tobytes())
			accessors.append(dict(bufferView=vp, componentType=5126, count=len(p32), type="VEC3",
			                      min=p32.min(axis=0).tolist(), max=p32.max(axis=0).tolist()))
			vn = add_view(n32.tobytes())
			accessors.append(dict(bufferView=vn, componentType=5126, count=len(n32), type="VEC3"))
			prims.append(dict(attributes=dict(POSITION=len(accessors) - 2, NORMAL=len(accessors) - 1), material=material(mat)))
		meshes.append(dict(name=name, primitives=prims))
		nodes.append(dict(name=name, mesh=len(meshes) - 1, translation=list(map(float, to_gltf(piv)))))
	nodes.append(dict(name=root_name, children=list(range(len(nodes)))))
	gl = dict(asset=dict(version="2.0", generator="launchsim lv/cesium_view.py"), scene=0, scenes=[dict(nodes=[len(nodes) - 1])],
	          nodes=nodes, meshes=meshes, materials=mats, accessors=accessors, bufferViews=views, buffers=[dict(byteLength=0)])
	while len(buf) % 4:
		buf.append(0)
	gl["buffers"][0]["byteLength"] = len(buf)
	js = json.dumps(gl, separators=(",", ":")).encode()
	js += b" " * ((4 - len(js) % 4) % 4)
	return (struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(buf)) + struct.pack("<II", len(js), 0x4E4F534A) + js
	        + struct.pack("<II", len(buf), 0x004E4942) + bytes(buf))


def build_models(out):
	m = fm.Model()
	m.launcher()
	hinges = m.spaceplane()                  # key -> (object name, a, b, sign), spaceplane frame (from the CG)
	objs = {o.name: o for o in m.objs}
	lv = [(n, o, np.zeros(3)) for n, o in objs.items() if n.startswith("LV_")]
	spp, surf = [], {}
	for n, o in objs.items():
		if not n.startswith("SP_"):
			continue
		h = next((h for h in hinges.values() if h[0] == n), None)
		if h:
			_, a, b, sg = h
			a, b = np.array(a, float), np.array(b, float)
			ax = (b - a) / np.linalg.norm(b - a)
			surf[n] = {"axis": list(map(float, to_gltf(ax))), "sign": float(sg)}       # right-handed, glTF frame
			spp.append((n, o, a))
		else:
			spp.append((n, o, np.zeros(3)))
	with open(os.path.join(out, "launcher.glb"), "wb") as f:
		f.write(glb(lv, "LV_Root"))
	with open(os.path.join(out, "spaceplane.glb"), "wb") as f:
		f.write(glb(spp, "SP_Root"))
	# the waverider (step 22): its own model, the parts hinged the same way
	w = fm.Model()
	wh = w.waverider()
	wsurf, wparts = {}, []
	for o in w.objs:
		h = next((h for h in wh.values() if h[0] == o.name), None)
		if h:
			_, a, b, sg = h
			a, b = np.array(a, float), np.array(b, float)
			ax = (b - a) / np.linalg.norm(b - a)
			wsurf[o.name] = {"axis": list(map(float, to_gltf(ax))), "sign": float(sg)}
			wparts.append((o.name, o, a))
		else:
			wparts.append((o.name, o, np.zeros(3)))
	with open(os.path.join(out, "waverider.glb"), "wb") as f:
		f.write(glb(wparts, "WR_Root"))
	return surf, wsurf


# ------------------------------------------------------------------------------------------------ flights
def model_to_enu(phi, theta, psi):
	"""rotation matrix from CesiumJS's model frame (X forward, Y left, Z up) to East-North-Up"""
	cf, sf, ct, st, cp, sp_ = math.cos(phi), math.sin(phi), math.cos(theta), math.sin(theta), math.cos(psi), math.sin(psi)
	C = np.array([[ct * cp, sf * st * cp - cf * sp_, cf * st * cp + sf * sp_],      # body (x fwd, y right, z down) -> NED
	              [ct * sp_, sf * st * sp_ + cf * cp, cf * st * sp_ - sf * cp],
	              [-st, sf * ct, cf * ct]])
	ned_to_enu = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
	model_to_body = np.diag([1.0, -1.0, -1.0])            # forward = x, left = -y, up = -z
	return ned_to_enu @ C @ model_to_body


def pick(t, h):
	"""adaptive sampling: 30 Hz below 30 km, 10 Hz to 100 km, 1 Hz above; always the last sample"""
	keep, nxt = [], -1e9
	for i in range(len(t)):
		hz = 30.0 if h[i] < 30e3 else (10.0 if h[i] < 100e3 else 1.0)
		if t[i] >= nxt - 1e-9:
			keep.append(i)
			nxt = t[i] + 1.0 / hz
	if keep[-1] != len(t) - 1:
		keep.append(len(t) - 1)
	return np.array(keep)


def flight(d, t_offset, pl):
	"""a replay log as the page's samples: times from lift-off [s], positions, ENU quaternions, the parts' state"""
	sp = d["kind"] in ("spaceplane", "waverider")
	k = pick(d["t"], d["h"])
	lat, lon, h, psi = d["lat"][k].astype(float), d["lon"][k].astype(float), d["h"][k].astype(float), d["psi"][k].astype(float)
	if sp:
		for j in range(len(k)):
			lat[j], lon[j], h[j], psi[j], _, _, _ = pl.place(lat[j], lon[j], h[j], psi[j], 0.0, 0.0)
	q = np.array([quat_from_matrix(model_to_enu(float(d["phi"][i]), float(d["theta"][i]), float(p))) for i, p in zip(k, psi)])
	r = lambda a, n=3: [round(float(x), n) for x in a]
	f = {"kind": d["kind"], "t": r(d["t"][k] + t_offset, 3), "lon": r(lon, 7), "lat": r(lat, 7), "h": r(h, 2), "q": r(q.ravel(), 7),
	     "vt": r(d["vt"][k], 1), "mach": r(d["mach"][k], 2), "agl": r(d["agl"][k], 1)}
	keys = {"spaceplane": ["wfl", "wfr", "bful", "bfur", "bfll", "bflr", "rud", "gear", "wow", "jets"],
	        "waverider": ["ell", "elr", "bf", "rul", "rur", "gear", "wow", "jets"]}.get(d["kind"], ["cg", "s1", "s2", "fairing", "thr0", "thr1", "thr2"])
	for c in keys:
		f[c] = r(d[c][k], 2)
	return f


def events(f, names):
	"""times where a state column changes, as (label, time)"""
	out = []
	for col, on, off in names:
		a = np.array(f[col])
		for i in np.where(np.diff((a > 0.5).astype(int)) != 0)[0]:
			lab = on if a[i + 1] > 0.5 else off
			if lab:
				out.append([lab, f["t"][i + 1]])
	return out


def dedupe(ev):
	"""events in time order, each label once (the first: e.g. a touchdown's weight-on-wheels bouncing)"""
	out, seen = [], set()
	for lab, t in sorted(ev, key=lambda e: e[1]):
		if lab not in seen:
			out.append([lab, t])
			seen.add(lab)
	return out


def wr_events(f, run_dir):
	"""the waverider's events, from the entry and terminal logs next to its replay log (lv/wr_ent.py --out)"""
	t0 = f["t"][0]
	ev = [["entry interface (120 km)", t0]]
	ec = os.path.join(run_dir, "wr_entry.csv")
	t_if = None
	if os.path.exists(ec):
		E = np.genfromtxt(ec, delimiter=",", names=True)
		ev.append(["peak heating", float(E["t"][np.argmax(E["heat"])]) + t0])
		ev.append(["peak dynamic pressure", float(E["t"][np.argmax(E["qbar"])]) + t0])
		for i in np.where(np.diff(E["reversals"]) > 0)[0]:
			ev.append(["bank reversal %d" % int(E["reversals"][i + 1]), float(E["t"][i + 1]) + t0])
		t_if = float(E["t"][-1]) + t0
		ev.append(["TAEM interface (Mach 2.5)", t_if])
	tc = os.path.join(run_dir, "wr_terminal.csv")
	if os.path.exists(tc) and t_if is not None:
		import wrfsw
		L = np.genfromtxt(tc, delimiter=",", names=True)
		for m in ("HAC", "OGS", "PREFLARE", "FLARE"):
			k = np.where(L["mode"] == wrfsw.MODES.index(m))[0]
			if len(k):
				lab = {"HAC": "heading-alignment circle", "OGS": "outer glideslope", "PREFLARE": "pre-flare", "FLARE": "flare"}[m]
				ev.append([lab, float(L["t"][k[0]]) + t_if])
	ev += events(f, [("gear", "gear down", ""), ("wow", "touchdown", "")])
	ev.append(["stop", f["t"][-1]])
	return dedupe(ev)


def build(launch, ret, out=OUT, wr=None):
	os.makedirs(out, exist_ok=True)
	surf, wsurf = build_models(out)
	pl = Placement()
	data = {"epoch": LAUNCH_UTC, "payload": "spaceplane", "surfaces": surf, "wr_surfaces": wsurf, "pad": PAD, "runway": {"lat": YPWR36[0], "lon": YPWR36[1], "lat1": YPWR36[2], "lon1": YPWR36[3],
	        "elev": [pl.e0, pl.e1]}, "flights": []}
	if launch and os.path.exists(launch):
		d = replay.load(launch)
		f = flight(d, 0.0, pl)
		f["name"] = "Launch (Mahia)"
		f["events"] = [["lift-off", f["t"][0]]] + events(f, [("thr0", "", "stage 1 cutoff"), ("s1", "", "stage separation"),
		                                                     ("thr1", "stage 2 ignition", "stage 2 cutoff"), ("fairing", "", "fairing jettison"),
		                                                     ("s2", "", "stage 2 separation"), ("thr2", "circularisation burn", "orbit")])
		f["events"] = dedupe(f["events"])
		data["flights"].append(f)
	if ret and os.path.exists(ret):
		d = replay.load(ret)
		t0 = 0.0
		pj = os.path.join(os.path.dirname(ret), "plan.json")
		if os.path.exists(pj) and launch:
			fs = json.load(open(os.path.join(os.path.dirname(launch), "final_state.json")))
			t0 = fs["t"] + json.load(open(pj))["t_ho"]            # sp_mission: lift-off -> the start of the return
		f = flight(d, t0, pl)
		f["name"] = "Return (to Woomera)"
		ev = [["start (in orbit)", f["t"][0]]]
		mc = os.path.join(os.path.dirname(ret), "mission.csv")
		if os.path.exists(mc):
			M = np.genfromtxt(mc, delimiter=",", names=True)
			on = np.where(np.diff((M["engine_on"] > 0).astype(int)) != 0)[0]
			for i in on:
				ev.append(["deorbit burn " + ("ignition" if M["engine_on"][i + 1] > 0 else "cutoff"), float(M["t"][i + 1]) + t0])
			ei = np.argmax(M["h"] < 120e3)
			ev.append(["entry interface (120 km)", float(M["t"][ei]) + t0])
			ev.append(["peak heating", float(M["t"][np.argmax(M["heat"])]) + t0])
			for i in np.where(np.diff(M["reversals"]) > 0)[0]:
				ev.append(["bank reversal %d" % int(M["reversals"][i + 1]), float(M["t"][i + 1]) + t0])
			ev.append(["TAEM interface", float(M["t"][-1]) + t0])
		ev += events(f, [("gear", "gear down", ""), ("wow", "touchdown", "")])
		ev.append(["stop", f["t"][-1]])
		f["events"] = dedupe(ev)
		data["flights"].append(f)
	if wr and os.path.exists(wr):
		d = replay.load(wr)
		# on the shared timeline after the other flights (its own entry is not one the launch put it on)
		t0 = (data["flights"][-1]["t"][-1] + 600.0) if data["flights"] else 0.0
		f = flight(d, t0 - float(d["t"][0]), pl)
		f["name"] = "Waverider (entry to stop)"
		f["events"] = wr_events(f, os.path.dirname(wr))
		data["flights"].append(f)
	with open(os.path.join(out, "flights.json"), "w") as fh:
		json.dump(data, fh, separators=(",", ":"))
	shutil.copy(os.path.join(HERE, "cesium_view.html"), os.path.join(out, "index.html"))
	for f in data["flights"]:
		print("%s: %d samples, %s .. %s" % (f["name"], len(f["t"]), utc(f["t"][0]), utc(f["t"][-1])))
	print("built %s (%.1f MB of flight data)" % (out, os.path.getsize(os.path.join(out, "flights.json")) / 1e6))


def utc(t):
	t0 = dt.datetime.strptime(LAUNCH_UTC, "%Y-%m-%dT%H:%M:%SZ")
	return (t0 + dt.timedelta(seconds=t)).strftime("%H:%M:%S UTC")


# ------------------------------------------------------------------------------------------------ serving
class Handler(http.server.SimpleHTTPRequestHandler):
	"""the built viewer, /cesium/ from the local CesiumJS copy, /config.js with the ion token (read at request time)"""

	def translate_path(self, path):
		clean = path.split("?", 1)[0].split("#", 1)[0]
		if clean.startswith("/cesium/"):
			rel = os.path.normpath(clean[len("/cesium/"):]).lstrip("/")
			if not rel.startswith(".."):
				return os.path.join(CESIUM, rel)
		return super().translate_path(path)

	def end_headers(self):
		self.send_header("Cache-Control", "no-cache")
		super().end_headers()

	def do_GET(self):
		if self.path.split("?")[0] == "/config.js":
			tok = open(TOKEN).read().strip() if os.path.exists(TOKEN) else ""
			body = ("window.CESIUM_ION_TOKEN = %s;\n" % json.dumps(tok)).encode()
			self.send_response(200)
			self.send_header("Content-Type", "application/javascript")
			self.send_header("Content-Length", str(len(body)))
			self.end_headers()
			self.wfile.write(body)
			return
		super().do_GET()

	def log_message(self, fmt, *args):
		if os.environ.get("LSV_LOG"):
			sys.stderr.write("%s %s\n" % (self.client_address[0], fmt % args))
			sys.stderr.flush()


def serve(host, port, out=OUT):
	if not os.path.isdir(CESIUM):
		raise SystemExit("no CesiumJS at %s (set CESIUM_DIR)" % CESIUM)
	srv = http.server.ThreadingHTTPServer((host, port), functools.partial(Handler, directory=out))
	print("serving %s at http://%s:%d/ (Ctrl-C to stop)%s" % (out, host, srv.server_address[1],
	      "" if os.path.exists(TOKEN) else "; no Cesium ion token: plain globe, no terrain"), flush=True)
	try:
		srv.serve_forever()
	except KeyboardInterrupt:
		pass
	finally:
		srv.server_close()


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--launch", default=os.path.join(ROOT, "results", "replay_launch", "replay.npz"))
	ap.add_argument("--ret", default=os.path.join(ROOT, "results", "replay_ret", "replay.npz"))
	ap.add_argument("--wr", default=os.path.join(ROOT, "results", "wr_ent", "replay.npz"), help="the waverider's replay log (lv/wr_ent.py --replay)")
	ap.add_argument("--host", default="127.0.0.1", help="address to serve on (0.0.0.0 or the VM's address: reachable from the Mac)")
	ap.add_argument("--port", type=int, default=8770)
	ap.add_argument("--no-serve", action="store_true")
	ap.add_argument("--no-build", action="store_true")
	a = ap.parse_args()
	if not a.no_build:
		build(a.launch, a.ret, wr=a.wr)
	if not a.no_serve:
		serve(a.host, a.port)


if __name__ == "__main__":
	main()
