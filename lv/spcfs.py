"""The spaceplane's deorbit and entry flight software running under cFS (README chapter 18), seen from the simulator.

CfsEntrySoftware is a drop-in replacement for spfsw.EntrySoftware: same parameters (p), sensors (s), commands (c),
same step(). Instead of calling the C library in this process, it
  - starts the cFS executive (build/cfs/exe/cpu1/core-cpu1; ./build_cfs.sh builds it) as a separate process, and
    stops it at the end;
  - uploads the parameter structure as the SP_GNC.PARAMS table image whenever it has changed since the last upload
    (the I-loads before flight; the uplinked burn later): SP_GNC validates and loads it, and acknowledges;
  - sends the sensors of each cycle to SP_IO over UDP and waits for the commands (lock-step, sp_icd.h).
The ground tools (range prediction, the on-board planner for now) still run here, from the same C library.

The wire carries the flight computer's own structures in its own byte order: native here (x86); for a big-endian
target (the LEON3, chapter 19) the same ctypes layouts are sent as big-endian structures.
"""
import atexit
import ctypes
import os
import signal
import socket
import struct
import subprocess
import time

from spfsw import EntrySoftware, EntryCommands, EntryParams

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EXE_DIR = os.path.join(ROOT, "build", "cfs", "exe", "cpu1")
MAGIC, SENS, CMDS, PARAMS, ACK, RESET = 0x53505731, 1, 2, 3, 4, 5
PORT_FSW, PORT_BRIDGE = 50200, 50201
HDR = struct.Struct("<IIII")          # magic, type, seq, len (native little-endian on x86)
ACKS = struct.Struct("<iI")           # status, size


class CfsEntrySoftware(EntrySoftware):
	def __init__(self, host="127.0.0.1", start=True, log=os.path.join(ROOT, "build", "cfs", "run.log"), timeout=10.0):
		super().__init__()
		self.addr, self.seq, self.proc, self.sent_p = (host, PORT_FSW), 0, None, None
		self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
		self.sock.bind(("0.0.0.0", PORT_BRIDGE))
		self.sock.settimeout(timeout)
		self.cycles, self.loads, self.wall = 0, 0, 0.0
		if start:
			if not os.path.exists(os.path.join(EXE_DIR, "core-cpu1")):
				raise SystemExit("cFS flight software missing: run ./build_cfs.sh")
			self.log = log
			self.proc = subprocess.Popen(["./core-cpu1"], cwd=EXE_DIR, stdout=open(log, "w"), stderr=subprocess.STDOUT)
			atexit.register(self.close)
			t0 = time.time()
			while "SP_IO initialized" not in open(log).read():
				if self.proc.poll() is not None or time.time() - t0 > 15.0:
					raise SystemExit("cFS did not start (see %s)" % log)
				time.sleep(0.1)
		self._ack(self._xfer(RESET, b"", ACK), "reset")

	def _xfer(self, typ, payload, want):
		self.seq += 1
		self.sock.sendto(HDR.pack(MAGIC, typ, self.seq, len(payload)) + payload, self.addr)
		while True:
			try:
				data, _ = self.sock.recvfrom(8192)
			except socket.timeout:
				raise SystemExit("no reply from the flight software (type %d, seq %d)" % (typ, self.seq))
			magic, rtyp, seq, n = HDR.unpack_from(data)
			if magic == MAGIC and seq == self.seq:
				if rtyp != want and rtyp == ACK:
					st, size = ACKS.unpack_from(data, HDR.size)
					raise SystemExit("flight software refused packet type %d (status %d, it expects %d bytes)" % (typ, st, size))
				return data[HDR.size:HDR.size + n]

	def _ack(self, payload, what):
		st, size = ACKS.unpack_from(payload)
		if st != 0:
			raise SystemExit("flight software: %s failed, status 0x%08x (see %s)" % (what, st & 0xFFFFFFFF, getattr(self, "log", "")))
		return size

	def step(self):
		t0 = time.perf_counter()
		pb = bytes(self.p)
		if pb != self.sent_p:                         # a parameter changed: upload the table image
			size = self._ack(self._xfer(PARAMS, pb, ACK), "parameter load")
			if size != ctypes.sizeof(EntryParams):
				raise SystemExit("SeParams: flight software %d bytes, here %d" % (size, ctypes.sizeof(EntryParams)))
			self.sent_p = pb
			self.loads += 1
		r = self._xfer(SENS, bytes(self.s), CMDS)
		ctypes.memmove(ctypes.byref(self.c), r, ctypes.sizeof(EntryCommands))
		self.cycles += 1
		self.wall += time.perf_counter() - t0
		return self.c

	def close(self):
		if self.proc and self.proc.poll() is None:
			self.proc.send_signal(signal.SIGINT)      # cFS shuts down on SIGINT
			try:
				self.proc.wait(5.0)
			except subprocess.TimeoutExpired:
				self.proc.kill()
		self.proc = None

