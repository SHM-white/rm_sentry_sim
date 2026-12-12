"""Advance both unmodified native_sim programs on the plant's clock."""
import os
from pathlib import Path
import socket
import struct
import subprocess
import time


class NativeClock:
    def __init__(self):
        source = Path(__file__).with_suffix(".c")
        library = source.parent / "__pycache__" / "native_clock.so"
        library.parent.mkdir(exist_ok=True)
        if not library.exists() or library.stat().st_mtime < source.stat().st_mtime:
            # This builds ONLY the simulation host adapter, never build_fw.
            subprocess.run(["cc", "-shared", "-fPIC", "-O2", "-Wall", "-Wextra",
                            str(source), "-o", str(library)], check=True)
        self.library = library
        self.sockets = []
        self.wait_ms = 0.0

    def launch(self, executable, **kwargs):
        parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        parent.settimeout(5.0)
        env = os.environ.copy()
        env["SENTRY_SIM_CLOCK_FD"] = str(child.fileno())
        env["LD_PRELOAD"] = str(self.library) + (" " + env["LD_PRELOAD"] if env.get("LD_PRELOAD") else "")
        proc = subprocess.Popen([str(executable)], env=env, pass_fds=(child.fileno(),), **kwargs)
        child.close()
        self.sockets.append(parent)
        return proc

    def wait_ready(self):
        for sock in self.sockets:
            if len(sock.recv(8)) != 8:
                raise RuntimeError("native_sim clock disconnected")

    def start_step(self, time_s):
        packet = struct.pack("=Q", 1_000_000_000 + round(time_s * 1_000_000_000))
        for sock in self.sockets:
            sock.sendall(packet)

    def finish_step(self):
        started = time.monotonic()
        self.wait_ready()
        self.wait_ms = (time.monotonic() - started) * 1000

    def close(self):
        for sock in self.sockets:
            sock.close()
