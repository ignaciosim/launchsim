#!/usr/bin/env python3
"""Chapter 29.7-29.10: the waverider's data interfaces. An Ethernet backbone with RS-422, RS-485 and CAN at the edge.

  - the interface list: every unit, its link, its rate, its messages (ASSUMED, typical of the equipment class);
  - timing of each link: UART frames on RS-422/485, CAN frames with bit stuffing and a worst-case response-time
    analysis of the actuator bus, Ethernet frames through a store-and-forward switch under a time-triggered schedule
    (IEEE 802.1Qbv windows, 802.1AS time);
  - one 16.7 ms flight-software frame as a timeline; the pitch loop's transport delay for three ways of sequencing it,
    against the delay margin of lv/wr_control.py;
  - landings flown with that delay added (lv/wr_land.py), up to where the loop fails.

  python3 lv/wr_icd.py [--no-sim]     # tables; docs/wr_icd_*.png
"""
import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
DOCS = os.path.join(ROOT, "docs")
FRAME = 1.0 / 60.0                               # flight-software frame [s]

# ------------------------------------------------------------------------------------------------ the interfaces
# (unit, link, rate [Hz], bytes per message (payload), direction, note). Links: ETH (backbone, both planes), R422 (point to
# point, full duplex, baud), R485 (multidrop, half duplex), CAN-A/CAN-B (1 Mbit/s), DISC (discrete), PYRO
BAUD_IMU, BAUD_ST, BAUD_485 = 921_600, 460_800, 460_800
ICD = [
	("IMU 1-3 (one box, three channels)", "R422 x3 to the aft RIU", 400, 48, "in", "rates, delta-velocities, status; a sync line from the RIU starts each sample"),
	("star tracker 1, 2", "R422 to the aft RIU", 10, 64, "in", "quaternion, time tag, status"),
	("air-data electronics (flush ports)", "R485 aft bus", 50, 32, "in", "alpha, beta, qbar, Mach; polled"),
	("radar altimeters 1, 2", "R485 aft bus", 50, 16, "in", "height, validity; polled"),
	("landing-aid receiver", "R485 aft bus", 20, 24, "in", "angle and range to the runway; polled"),
	("EMAs (elevons, body flap, rudders)", "CAN-A and CAN-B", 60, 8, "out", "position command (CANopen RPDO), one frame per EMA per frame"),
	("EMAs, status", "CAN-A and CAN-B", 60, 8, "in", "position, current, temperature, fault (TPDO)"),
	("battery monitor (two half-packs)", "CAN-A and CAN-B", 1, 8, "in", "cell voltages (several frames), temperatures, state of charge"),
	("jet valves (12), engine valves (2)", "DISC from the aft RIU's valve drivers", 60, 0, "out", "on-times within the frame (pulse-width commands)"),
	("gear uplocks (3), downlock and uplock switches", "DISC from the aft RIU", 0, 0, "both", "release commands; lock states"),
	("gear pyro backups, door actuators", "PYRO via the aft RIU's pyro controller", 0, 0, "out", "arm, fire; continuity monitoring"),
	("PDU", "ETH", 10, 128, "both", "LCL commands; currents, states, trips"),
	("S-band radio", "ETH", 10, 1024, "both", "telemetry down, commands up"),
	("recorder", "ETH", 60, 1400, "in", "everything the computers log (best effort, outside the control windows)"),
	("flight computers A, B", "ETH", 60, 256, "both", "cross-channel data: each other's state and votes"),
]

# ------------------------------------------------------------------------------------------------ link timing
def uart_time(nbytes, baud, overhead=6):
	"""an RS-422/485 message: 8N1 (10 bits per byte), with a sync word, length and CRC (overhead bytes)"""
	return (nbytes + overhead) * 10.0 / baud


def can_frame_bits(nbytes):
	"""CAN 2.0A worst case: 47 fixed bits + 8 per data byte + stuff bits (one per 4 of the 34 + 8n stuffable bits)"""
	return 47 + 8 * nbytes + (34 + 8 * nbytes - 1) // 4


CAN_BPS = 1_000_000


def can_response(msgs, bps=CAN_BPS):
	"""worst-case response times on one CAN bus (fixed priority, non-preemptive): msgs = (name, period [s], bytes) in
	priority order, highest first. Returns name -> (transmission time, worst response) [s]"""
	tau = 1.0 / bps
	C = [can_frame_bits(b) * tau for _, _, b in msgs]
	out = {}
	for k, (name, T, b) in enumerate(msgs):
		B = max(C[k + 1:], default=0.0)                    # a lower-priority frame already on the wire
		w = B
		for _ in range(100):
			w_new = B + sum(math.ceil((w + tau) / msgs[j][1]) * C[j] for j in range(k))
			if abs(w_new - w) < 1e-12:
				break
			w = w_new
		out[name] = (C[k], w + C[k])
	return out


ETH_BPS = 100e6
SW_PROC = 3e-6                                    # switch processing per hop [s] (ASSUMED)
RIU_GW = 0.2e-3                                   # remote interface unit: a complete edge message to an Ethernet frame [s] (ASSUMED)


def eth_frame_time(payload):
	"""on the wire: payload (UDP/IP headers included, min 46) + 18 (MAC header, FCS) + 8 preamble + 12 interframe gap"""
	return (max(payload + 28, 46) + 18 + 8 + 12) * 8.0 / ETH_BPS


def eth_latency(payload, hops=1):
	"""through hops store-and-forward switches in a reserved window: the frame is received whole at each hop"""
	return (hops + 1) * eth_frame_time(payload) + hops * SW_PROC


GUARD = eth_frame_time(1472)                      # guard band before a protected window: the longest frame [s]

# ------------------------------------------------------------------------------------------------ the pitch loop's chain
IMU_GROUP = 1.0e-3                                # IMU internal filtering, group delay [s] (ASSUMED)
FC_NAV_CTRL = 1.6e-3                              # navigation and control on the LEON3, an ordinary frame (19.7)
EMA_LOOP = 1.0e-3                                 # the EMA's position loop picks the command up at its next 1 kHz tick


def chain(seq):
	"""the pitch loop's transport delay, sensor sample to the EMA acting on the command [s], for three sequencings:
	'asap': sensors synchronised to the frame, the command sent as soon as it is computed;
	'next frame': synchronised sensors, commands released at the next frame boundary (a fixed, common pattern);
	'double-buffered': inputs gathered by an I/O task during one frame and used in the next, outputs released at the
	frame boundary after that (a classic, very deterministic pattern). A free-running 400 Hz IMU instead of a
	synchronised one adds at most 2.5 ms of sample age and that much jitter."""
	imu = uart_time(48, BAUD_IMU)
	up = RIU_GW + eth_latency(48, 1)
	dn = eth_latency(5 * 8 + 16, 1) + RIU_GW
	cr = can_response(can_messages())
	can = max(cr[n][1] for n in cr if n.startswith("cmd"))
	items = [("IMU filtering (group delay)", IMU_GROUP), ("IMU message on RS-422 (54 bytes at 921.6 kbit/s)", imu),
	         ("aft RIU to Ethernet, one switch, to the computer", up), ("navigation and control on the computer", FC_NAV_CTRL)]
	if seq in ("next frame", "double-buffered"):
		t_so_far = sum(v for _, v in items)
		items.append(("waiting for the next frame boundary", FRAME - t_so_far))
	items += [("command frame, Ethernet to the aft RIU", dn), ("CAN: five commands, worst case for the last", can),
	          ("the EMA's position loop picks it up", EMA_LOOP)]
	if seq == "double-buffered":
		items.insert(0, ("inputs held over: gathered in one frame, used in the next", FRAME))
	return items


def can_messages():
	"""the actuator bus: five command frames (highest priority), five status frames, the battery monitor's frames.
	Periods: one frame; the battery monitor 12 frames a second split across its messages"""
	m = [("cmd %s" % s, FRAME, 8) for s in ("ell", "elr", "bf", "rul", "rur")]
	m += [("status %s" % s, FRAME, 8) for s in ("ell", "elr", "bf", "rul", "rur")]
	m += [("battery %d" % k, 1.0 / 12.0, 8) for k in range(4)]
	m += [("EMA heartbeat %d" % k, 0.1, 1) for k in range(5)]
	return m


# ------------------------------------------------------------------------------------------------ simulation check
def fly_delay(frames, tau_qc=0.0):
	"""the nominal landing (lv/wr_land.py) with the surface commands held back by whole flight-software frames;
	tau_qc: the pitch-rate command's prefilter (fsw/wr_alg.c)"""
	import wr_land as WL
	return WL.run(quiet=True, delay=frames, fsw_set={"tau_qc": tau_qc}, t_max=95.0 if frames else 200.0)


def plot_pio(runs, fn):
	"""the pre-flare with one frame of delay, with and without the prefilter"""
	import matplotlib
	matplotlib.use("Agg")
	import matplotlib.pyplot as plt
	import wr_land as WL
	fig, axs = plt.subplots(3, 1, figsize=(11.0, 8.0), sharex=True)
	for (lab, c, A) in runs:
		C = {n: A[:, k] for k, n in enumerate(WL.COLS)}
		t0 = C["t"][np.where(C["mode"] >= WL.MODES.index("PREFLARE"))[0][0]]
		t = C["t"] - t0
		axs[0].plot(t, C["q"], color=c, lw=1.6, label=lab)
		axs[1].plot(t, C["pos_ell"], color=c, lw=1.6)
		axs[2].plot(t, C["alpha"], color=c, lw=1.6)
	axs[0].set_ylabel("pitch rate [deg/s]")
	axs[1].set_ylabel("left elevon [deg]\n(+: trailing edge down)")
	axs[2].set_ylabel("angle of attack [deg]")
	axs[0].set_ylim(-40, 60)
	axs[2].set_ylim(-5, 20)
	axs[2].set_xlim(-1, 6)
	axs[2].set_xlabel("seconds from the start of the pre-flare (the path turns from the 18 deg glideslope onto a 2 km circle)")
	axs[0].legend(fontsize=8.5, loc="upper right")
	for a in axs:
		a.grid(color="0.92")
	fig.suptitle("One frame (16.7 ms) of transport delay at the pre-flare: the step in the command saturates the elevons' rate, "
	             "and the loop diverges", fontsize=10)
	fig.tight_layout()
	fig.savefig(fn, dpi=110)
	plt.close(fig)


def describe(r):
	if r.get("crash") or "td" not in r:
		return "lost control (%s)" % ", ".join(sorted(r["events"]))
	td = r["td"]
	return ("touchdown at %.0f m, sink %.2f m/s, pitch %.1f deg; peak alpha %.1f deg, peak nz %.2f g, elevons to %.1f deg at up to %.0f deg/s, "
	        "saturated %.0f %% of the flight; stop at %.0f m" % (td["x"], td["sink"], td["theta"], r["alpha_max"], r["nz_max"], r["elevon_max"],
	                                                       r["elevon_rate_max"], 100 * r["alloc_sat_frac"], r["rollout"]["x_stop"]))


# ------------------------------------------------------------------------------------------------ figures
def plot_architecture(fn):
	import matplotlib
	matplotlib.use("Agg")
	import matplotlib.pyplot as plt
	from matplotlib.patches import FancyBboxPatch
	fig, ax = plt.subplots(figsize=(13.0, 8.0))
	W, H = 1.7, 0.8

	def box(x, y, t, c="white", w=W, h=H):
		ax.add_patch(FancyBboxPatch((x - w / 2, y - h / 2), w, h, boxstyle="round,pad=0.02", fc=c, ec="0.25", lw=1.0, zorder=3))
		ax.text(x, y, t, ha="center", va="center", fontsize=8.5, zorder=4)

	def line(xs, ys, c, lw=1.8, ls="-"):
		ax.plot(xs, ys, color=c, lw=lw, ls=ls, solid_capstyle="round", zorder=2)
	ETHA, ETHB, R422, R485, CAN, DISC = "#1f5f9e", "#8cbde6", "#c0392b", "#e67e22", "#3c8d5a", "#7f8c8d"
	SA, SB = (6.5, 5.9), (6.5, 3.9)
	nodes = {"flight\ncomputer A": (1.4, 6.2), "flight\ncomputer B": (1.4, 4.7), "PDU\n(22 LCLs)": (11.6, 7.0), "S-band\nradio": (11.6, 5.8),
	         "recorder": (11.6, 4.6), "forward RIU": (3.2, 2.2), "aft RIU": (9.0, 2.2)}
	for t, (x, y) in nodes.items():                       # a star: every node has its own cable to each switch
		line([x, SA[0]], [y + 0.06, SA[1]], ETHA)
		line([x, SB[0]], [y - 0.06, SB[1]], ETHB, 1.8, (0, (4, 2)))
		box(x, y, t)
	box(*SA, "Ethernet switch\nplane A", "#d6e6f5", 2.0)
	box(*SB, "Ethernet switch\nplane B", "#eaf3fb", 2.0)
	edge = [(6.6, "IMU box\n(3 channels)", R422), (8.15, "star\ntrackers (2)", R422), (9.7, "air data,\nradar alt. (2),\nlanding aid", R485),
	        (11.25, "EMAs (5),\nbattery monitor", CAN), (12.8, "valves (14),\ngear locks,\npyros", DISC)]
	for k, (x, t, c) in enumerate(edge):
		line([9.0, x], [2.2 - H / 2, 0.55 + 0.45], c, 2.0)
		box(x, 0.55, t, "#fbfbfb", 1.4, 0.9)
	line([3.2, 2.4], [2.2 - H / 2, 1.0], R422, 2.0)
	box(2.4, 0.55, "nose-area units:\nspare RS-422", "#fbfbfb", 1.6, 0.9)
	line([3.2, 4.1], [2.2 - H / 2, 1.0], DISC, 2.0)
	box(4.2, 0.55, "thermocouples,\nheater drives", "#fbfbfb", 1.6, 0.9)
	for k, (c, lab, ls) in enumerate(((ETHA, "Ethernet plane A: 100BASE-T1, time-triggered (802.1AS time, 802.1Qbv windows)", "-"),
	                                  (ETHB, "Ethernet plane B: the same traffic through an independent switch", (0, (4, 2))),
	                                  (R422, "RS-422 point to point", "-"), (R485, "RS-485 multidrop, polled", "-"),
	                                  (CAN, "CAN A and B, 1 Mbit/s (CANopen)", "-"), (DISC, "discrete and pyro lines", "-"))):
		y = 8.35 - 0.24 * k
		line([0.3, 0.8], [y, y], c, 3, ls)
		ax.text(0.9, y, lab, fontsize=8, va="center")
	ax.set_xlim(0, 13.7)
	ax.set_ylim(0, 8.6)
	ax.set_axis_off()
	ax.set_title("The waverider's data architecture: a dual-plane switched Ethernet backbone; RS-422, RS-485 and CAN at the edge "
	             "through two remote interface units (RIUs)", fontsize=10)
	fig.tight_layout()
	fig.savefig(fn, dpi=110)
	plt.close(fig)


def plot_frame(fn):
	"""one 16.7 ms frame: what is on each link when"""
	import matplotlib
	matplotlib.use("Agg")
	import matplotlib.pyplot as plt
	ms = 1e3
	rows = []
	t = 0.0
	rows.append(("IMU (sync at 0)", 0.0, IMU_GROUP, "#c0392b", "filter"))
	t = IMU_GROUP
	ti = uart_time(48, BAUD_IMU)
	rows.append(("RS-422 IMU", t, ti, "#c0392b", "message"))
	t += ti
	rows.append(("aft RIU", t, RIU_GW, "#7f8c8d", "gateway"))
	t += RIU_GW
	te = eth_latency(48, 1)
	rows.append(("Ethernet (window 1)", t, te, "#2a6fb0", "sensors up"))
	t += te
	rows.append(("flight computer", t, FC_NAV_CTRL, "#333333", "nav + control"))
	t_c = t + FC_NAV_CTRL
	td = eth_latency(56, 1)
	rows.append(("Ethernet (window 2)", t_c, td, "#2a6fb0", "commands down"))
	rows.append(("aft RIU", t_c + td, RIU_GW, "#7f8c8d", "gateway"))
	cr = can_response(can_messages())
	t_can = t_c + td + RIU_GW
	for k, s in enumerate(("ell", "elr", "bf", "rul", "rur")):
		c = cr["cmd " + s][0]
		rows.append(("CAN A", t_can + k * c, c, "#3c8d5a", s if k == 0 else ""))
	t_end = t_can + 5 * cr["cmd rur"][0]
	for k, s in enumerate(("ell", "elr", "bf", "rul", "rur")):
		c = cr["status " + s][0]
		rows.append(("CAN A", t_end + 0.3e-3 + k * c, c, "#8fd19e", "status" if k == 0 else ""))
	rows.append(("flight computer", 4.5e-3, 9.0e-3, "#bbbbbb", "guidance, FDIR, telemetry (lower priority)"))
	rows.append(("Ethernet (best effort)", 5.0e-3, 10.5e-3, "#d6e6f5", "recorder, radio, PDU, cross-channel"))
	lanes = []
	for r in rows:
		if r[0] not in lanes:
			lanes.append(r[0])
	fig, ax = plt.subplots(figsize=(13.0, 4.6))
	for name, t0, d, c, lab in rows:
		y = lanes.index(name)
		ax.barh(y, d * ms, left=t0 * ms, color=c, height=0.6)
		if lab:
			ax.text(t0 * ms + d * ms + 0.08, y, lab, fontsize=7.5, va="center")
	ax.axvline(FRAME * ms, color="0.3", ls="--")
	ax.text(FRAME * ms - 0.1, -0.35, "next frame", ha="right", fontsize=8)
	ax.set_yticks(range(len(lanes)))
	ax.set_yticklabels(lanes, fontsize=8)
	ax.invert_yaxis()
	ax.set_xlim(0, FRAME * ms + 0.3)
	ax.set_xlabel("ms from the frame's start (the sync pulse to the IMUs)")
	ax.set_title("One 60 Hz frame, synchronised and sent as soon as computed: the pitch loop's chain takes %.1f ms of the 16.7" % (
		sum(v for _, v in chain("asap")) * ms), fontsize=10)
	ax.grid(axis="x", color="0.92")
	fig.tight_layout()
	fig.savefig(fn, dpi=110)
	plt.close(fig)


def main():
	ap = argparse.ArgumentParser()
	ap.add_argument("--no-sim", action="store_true")
	a = ap.parse_args()
	print("LINKS")
	print("  RS-422 IMU message (48 + 6 bytes at 921.6 kbit/s): %.3f ms; at 400 Hz the line is %.0f %% busy"
	      % (1e3 * uart_time(48, BAUD_IMU), 100 * 400 * uart_time(48, BAUD_IMU)))
	print("  RS-422 star tracker (64 + 6 at 460.8 kbit/s): %.3f ms" % (1e3 * uart_time(64, BAUD_ST)))
	t485 = 50 * (uart_time(32, BAUD_485) + 2 * uart_time(2, BAUD_485, 2) + uart_time(16, BAUD_485) * 2) + 20 * uart_time(24, BAUD_485)
	print("  RS-485 aft bus (polls and replies, 50 Hz air data and 2 radar altimeters, 20 Hz landing aid): %.0f %% busy" % (100 * t485))
	msgs = can_messages()
	cr = can_response(msgs)
	util = sum(cr[n][0] / T for n, T, b in msgs)
	print("  CAN, one bus (the other is its mirror): %d messages, utilisation %.1f %%; frame 8 bytes %d bits = %.0f us" % (
		len(msgs), 100 * util, can_frame_bits(8), 1e6 * can_frame_bits(8) / CAN_BPS))
	for n in ("cmd ell", "cmd rur", "status rur", "battery 3", "EMA heartbeat 4"):
		print("    %-16s worst-case response %.3f ms" % (n, 1e3 * cr[n][1]))
	print("  Ethernet: 48-byte frame %.1f us on the wire, through one switch %.1f us; a guard band (longest frame) %.0f us"
	      % (1e6 * eth_frame_time(48), 1e6 * eth_latency(48, 1), 1e6 * GUARD))
	rec = 60 * 1400 * 8 * 2 / ETH_BPS
	print("  recorder traffic (two computers, 1400 bytes per frame each): %.2f %% of a plane" % (100 * rec))
	print("PITCH LOOP TRANSPORT DELAY (delay margin of the rebuilt vehicle: 57-62 ms, lv/wr_control.py; crossover 13.6-14.4 rad/s)")
	res = {}
	for seq in ("asap", "next frame", "double-buffered"):
		items = chain(seq)
		tot = sum(v for _, v in items)
		res[seq] = tot
		print("  %-15s %5.1f ms = %2.0f %% of a 57 ms margin; %4.1f deg of phase at 14.4 rad/s" % (seq, 1e3 * tot, 100 * tot / 0.057, math.degrees(14.4 * tot)))
		for n, v in items:
			print("      %6.2f ms  %s" % (1e3 * v, n))
	plot_architecture(os.path.join(DOCS, "wr_icd_architecture.png"))
	plot_frame(os.path.join(DOCS, "wr_icd_frame.png"))
	if not a.no_sim:
		print("LANDINGS with the commands held back (whole 60 Hz frames), actuator rate limit 60 deg/s:")
		keep = {}
		for tau in (0.0, 0.15, 0.3):
			for fr in (0, 1, 2, 3, 4):
				r, A = fly_delay(fr, tau)
				print("  prefilter %.2f s, %d frames (%4.1f ms): %s" % (tau, fr, 1e3 * fr * FRAME, describe(r)), flush=True)
				keep[(tau, fr)] = A
		plot_pio([("no delay, no prefilter (as flown so far)", "0.55", keep[(0.0, 0)]),
		          ("one frame of delay, no prefilter: lost", "#c0392b", keep[(0.0, 1)]),
		          ("one frame of delay, prefilter 0.15 s", "#1f5f9e", keep[(0.15, 1)]),
		          ("three frames of delay, prefilter 0.15 s", "#3c8d5a", keep[(0.15, 3)])], os.path.join(DOCS, "wr_icd_pio.png"))
	return res


if __name__ == "__main__":
	main()
