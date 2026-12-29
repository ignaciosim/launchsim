#!/usr/bin/env python3
"""Export launchsim runs for Unreal Engine with Cesium for Unreal (README chapter 21).

Writes a folder the Unreal project imports (ue/build_sequence.py, run inside the Unreal editor, does the import):

  models/*.glb     one binary glTF per part: the launcher's stages, fairing, payloads and plumes (drawn from the
                   nose), the spaceplane's body, fins, seven surfaces and gear (drawn from its CG). Every control
                   surface is its own mesh with its pivot on its hinge line.
  parts.json       per part: which vehicle, its pivot in the vehicle's frame, and for the surfaces the hinge axis
                   and the sign that turns a logged deflection into a rotation; all in Unreal's frame (cm; X forward,
                   Y right, Z up, left-handed).
  launch.csv, return.csv   the flights, from the replay logs (lv/replay.py): time, longitude, latitude, height, the
                   attitude as a quaternion from the vehicle's Unreal frame to local East-South-Up (Cesium for
                   Unreal's local frame), and the vehicle's state (stages, plumes, CG, surfaces, gear).

Frames. The models are written in glTF's convention (+Y up, +Z forward, +X left; metres), which Unreal's glTF
importer turns into its own (X forward, Y right, Z up; centimetres). From launchsim's structural frame (x aft,
y right, z up): glTF (X, Y, Z) = (-y, z, -x); Unreal (X, Y, Z) = (-x, y, z) x 100.

Places: the pad (Mahia) as logged; the spaceplane's runway moved onto Woomera's runway 36 (lv/fg_replay.py's
Placement, the same as for FlightGear, heights included: FlightGear's runway at about 169 m). Cesium's terrain has
its own heights (above the WGS84 ellipsoid); the Unreal script shifts each flight to match.

  python3 lv/ue_export.py --launch results/replay_launch/replay.npz --ret results/replay_ret/replay.npz \
                          --out /media/psf/Home/launchsim_ue

The glTF writer follows the autoland project's viz/gltf_jd150.py.
"""
import argparse
import csv
import json
import math
import os
import struct
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fg_models as fm  # noqa: E402
import replay  # noqa: E402
import spaceplane as sp  # noqa: E402
from fg_replay import Placement  # noqa: E402

D2R = math.pi / 180.0


# ------------------------------------------------------------------------------------------------ models
def to_gltf(p):
	x, y, z = p
	return (-y, z, -x)


def to_ue(p):
	"""structural frame (x aft, y right, z up) [m] -> Unreal (X fwd, Y right, Z up) [cm]"""
	x, y, z = p
	return [round(-100.0 * x, 3), round(100.0 * y, 3), round(100.0 * z, 3)]


def glb(obj, pivot=(0.0, 0.0, 0.0)):
	"""one part as a binary glTF (flat-shaded, double-sided, one material per colour), geometry relative to pivot"""
	buf = bytearray()
	views, accessors, prims = [], [], []
	v = np.array([to_gltf(np.array(p) - pivot) for p in obj.v], dtype=np.float64)

	def add_view(data):
		while len(buf) % 4:
			buf.append(0)
		views.append(dict(buffer=0, byteOffset=len(buf), byteLength=len(data), target=34962))
		buf.extend(data)
		return len(views) - 1
	by_mat = {}
	for mat, idx in obj.f:
		for k in range(1, len(idx) - 1):
			by_mat.setdefault(mat, []).append((idx[0], idx[k], idx[k + 1]))
	used = sorted(by_mat)
	for mi, mat in enumerate(used):
		pos = v[np.array(by_mat[mat]).ravel()].reshape(-1, 3)
		a, b, c = pos[0::3], pos[1::3], pos[2::3]
		n = np.cross(b - a, c - a)
		ln = np.linalg.norm(n, axis=1, keepdims=True)
		n = np.where(ln > 1e-12, n / np.where(ln > 1e-12, ln, 1), [0.0, 1.0, 0.0])
		n = np.repeat(n, 3, axis=0)
		p32, n32 = pos.astype(np.float32), n.astype(np.float32)
		vp = add_view(p32.tobytes())
		accessors.append(dict(bufferView=vp, componentType=5126, count=len(p32), type="VEC3",
		                      min=p32.min(axis=0).tolist(), max=p32.max(axis=0).tolist()))
		vn = add_view(n32.tobytes())
		accessors.append(dict(bufferView=vn, componentType=5126, count=len(n32), type="VEC3"))
		prims.append(dict(attributes=dict(POSITION=len(accessors) - 2, NORMAL=len(accessors) - 1), material=mi))
	mats = []
	for mat in used:
		name, (r, g, b), em, tr = fm.MATERIALS[mat]
		m = dict(name="M_" + name, doubleSided=True,
		         pbrMetallicRoughness=dict(baseColorFactor=[r, g, b, 1.0 - tr], metallicFactor=0.0, roughnessFactor=0.7))
		if any(em):
			m["emissiveFactor"] = list(em)
		if tr > 0:
			m["alphaMode"] = "BLEND"
		mats.append(m)
	gl = dict(asset=dict(version="2.0", generator="launchsim lv/ue_export.py"), scene=0,
	          scenes=[dict(nodes=[0])], nodes=[dict(name=obj.name, mesh=0)], meshes=[dict(name=obj.name, primitives=prims)],
	          materials=mats, accessors=accessors, bufferViews=views, buffers=[dict(byteLength=len(buf))])
	while len(buf) % 4:
		buf.append(0)
	gl["buffers"][0]["byteLength"] = len(buf)
	js = json.dumps(gl, separators=(",", ":")).encode()
	js += b" " * ((4 - len(js) % 4) % 4)
	out = struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(buf))
	out += struct.pack("<II", len(js), 0x4E4F534A) + js + struct.pack("<II", len(buf), 0x004E4942) + bytes(buf)
	return out


def export_models(out):
	m = fm.Model()
	m.launcher()
	hinges = m.spaceplane()                  # key -> (object name, a, b, sign), in the spaceplane's frame (from the CG)
	by_obj = {h[0]: (k, h) for k, h in hinges.items()}
	os.makedirs(os.path.join(out, "models"), exist_ok=True)
	parts = {}
	for o in m.objs:
		veh = "launcher" if o.name.startswith("LV_") else "spaceplane"
		piv = np.zeros(3)
		info = {"vehicle": veh, "file": "models/%s.glb" % o.name}
		if o.name in by_obj:
			key, (_, a, b, sg) = by_obj[o.name]
			piv = np.array(a, float)
			ax = (np.array(b) - np.array(a)) / np.linalg.norm(np.array(b) - np.array(a))
			# a right-handed rotation by sg*delta about ax in the structural frame is, in Unreal's (mirrored) frame, a
			# Rodrigues rotation by -sg*delta about the mirrored axis (M R(a, t) M = R(M a, -t) for M = diag(-1, 1, 1))
			info.update({"surface": key, "axis": [-ax[0], ax[1], ax[2]], "deg_factor": -sg})
		info["pivot"] = to_ue(piv)
		with open(os.path.join(out, info["file"]), "wb") as f:
			f.write(glb(o, piv))
		parts[o.name] = info
	meta = {"frame": "Unreal: cm, X forward, Y right, Z up (left-handed). Spaceplane parts are drawn from its CG, the "
	                 "vehicle's origin. Launcher parts are drawn from the nose; the logged position is the CG's, which "
	                 "lies cg metres behind the nose, so the launcher's parts sit at X = +100 * cg relative to the vehicle's "
	                 "origin (the CG moves forward as propellant burns and stages go).",
	        "parts": parts,
	        "launcher_select": {"LV_Stage1": "s1", "LV_Plume1": "thr0", "LV_Stage2": "s2", "LV_Plume2": "thr1", "LV_Fairing": "fairing",
	                            "LV_Plume3": "thr2", "LV_SP_Plume": "thr2"},
	        "payload_parts": {"satellite": ["LV_Payload", "LV_Kick", "LV_Plume3"], "spaceplane": ["LV_SP_Body", "LV_SP_Surf", "LV_SP_Plume"]}}
	with open(os.path.join(out, "parts.json"), "w") as f:
		json.dump(meta, f, indent=1)
	return parts


# ------------------------------------------------------------------------------------------------ trajectories
def quat_from_matrix(R):
	"""unit quaternion (x, y, z, w) of a proper rotation matrix (column vectors: v_world = R v_body)"""
	t = np.trace(R)
	if t > 0:
		s = math.sqrt(t + 1.0) * 2
		w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
	elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
		s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
		w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
	elif R[1, 1] > R[2, 2]:
		s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
		w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
	else:
		s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
		w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
	q = np.array([x, y, z, w])
	return q / np.linalg.norm(q)


def body_to_esu(phi, theta, psi):
	"""rotation matrix from the vehicle's Unreal frame (X forward, Y right, Z up) to East-South-Up, from JSBSim's
	Euler angles (body x forward, y right, z down, relative to north-east-down)"""
	cf, sf, ct, st, cp, spp = math.cos(phi), math.sin(phi), math.cos(theta), math.sin(theta), math.cos(psi), math.sin(psi)
	C = np.array([[ct * cp, sf * st * cp - cf * spp, cf * st * cp + sf * spp],      # body -> NED (columns: body axes)
	              [ct * spp, sf * st * spp + cf * cp, cf * st * spp - sf * cp],
	              [-st, sf * ct, cf * ct]])
	ned_to_esu = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
	ue_to_body = np.diag([1.0, 1.0, -1.0])                 # Unreal Z up = -body z
	return ned_to_esu @ C @ ue_to_body


def pick(t, h, hz_low=30.0, hz_mid=10.0, hz_high=2.0):
	"""indices for an adaptive sampling: 30 Hz below 30 km, 10 Hz to 100 km, 2 Hz above, and always the last"""
	keep, nxt = [], -1e9
	for i in range(len(t)):
		hz = hz_low if h[i] < 30e3 else (hz_mid if h[i] < 100e3 else hz_high)
		if t[i] >= nxt - 1e-9:
			keep.append(i)
			nxt = t[i] + 1.0 / hz
	if keep[-1] != len(t) - 1:
		keep.append(len(t) - 1)
	return keep


def export_flight(d, path, payload, pl):
	sp_ = d["kind"] == "spaceplane"
	idx = pick(d["t"], d["h"])
	cols = ["t", "lon", "lat", "h", "qx", "qy", "qz", "qw", "vt", "mach", "agl"]
	cols += ["wfl", "wfr", "bful", "bfur", "bfll", "bflr", "rud", "gear", "wow", "jets"] if sp_ else ["cg", "s1", "s2", "fairing", "thr0", "thr1", "thr2"]
	with open(path, "w", newline="") as fh:
		w = csv.writer(fh)
		w.writerow(cols)
		for i in idx:
			g = lambda k: float(d[k][i])
			lat, lon, h, psi = g("lat"), g("lon"), g("h"), g("psi")
			if sp_:
				lat, lon, h, psi, _, _, _ = pl.place(lat, lon, h, psi, g("vn"), g("ve"))
			q = quat_from_matrix(body_to_esu(g("phi"), g("theta"), psi))
			row = [g("t"), lon, lat, h, *q, g("vt"), g("mach"), g("agl")]
			row += [g(k) for k in cols[11:]]
			w.writerow(["%.4f" % row[0], "%.8f" % row[1], "%.8f" % row[2], "%.3f" % row[3]] + ["%.6f" % x for x in row[4:8]]
			           + ["%.4g" % x for x in row[8:]])
	return len(idx)


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--launch", default="results/replay_launch/replay.npz")
	ap.add_argument("--ret", default="results/replay_ret/replay.npz")
	ap.add_argument("--payload", choices=("spaceplane", "satellite"), default="spaceplane")
	ap.add_argument("--out", default="build/ue_export")
	a = ap.parse_args()
	os.makedirs(a.out, exist_ok=True)
	parts = export_models(a.out)
	pl = Placement()
	info = {"payload": a.payload}
	for name, path in (("launch", a.launch), ("return", a.ret)):
		if path and os.path.exists(path):
			d = replay.load(path)
			n = export_flight(d, os.path.join(a.out, name + ".csv"), a.payload, pl)
			info[name] = {"kind": d["kind"], "rows": n, "t0": float(d["t"][0]), "t1": float(d["t"][-1])}
			print("%s.csv: %d rows (t %.0f..%.0f s) from %s" % (name, n, d["t"][0], d["t"][-1], path))
	info["runway"] = {"note": "Woomera (YPWR) runway 36: threshold, far end (lat, lon); the spaceplane's log is placed on it",
	                  "threshold": [Placement().lat0, Placement().lon0]}
	with open(os.path.join(a.out, "flights.json"), "w") as f:
		json.dump(info, f, indent=1)
	print("wrote %d parts and the flights to %s" % (len(parts), a.out))


if __name__ == "__main__":
	main()
