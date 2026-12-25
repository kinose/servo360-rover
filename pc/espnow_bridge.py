"""AtomS3U ESP-NOW bridge client (PC / CardputerZero).

The adapter is a plain radio: one line on the USB serial port = one ESP-NOW packet, payload as hex.
Which robot to talk to and what the bytes mean is decided here, on the host.

    from espnow_bridge import Bridge, BROADCAST
    with Bridge("COM9") as br:          # /dev/ttyACM0 on Linux
        br.send(BROADCAST, b"...")
        pkt = br.recv(timeout=1.0)      # Packet(mac, rssi, data) or None

Requires pyserial.
"""
from __future__ import annotations

import queue
import threading
import time
from dataclasses import dataclass

import serial

BROADCAST = "ff:ff:ff:ff:ff:ff"


@dataclass
class Packet:
    mac: str
    rssi: int
    data: bytes


class Bridge:
    def __init__(self, port: str, baud: int = 115200):
        s = serial.Serial()
        s.port = port
        s.baudrate = baud   # ignored over native USB CDC
        s.timeout = 0.1
        s.dtr = False       # DTR/RTS would reset the ESP32-S3 into download mode
        s.rts = False
        s.open()
        self._ser = s
        self._rx: queue.Queue[Packet] = queue.Queue()
        self._ctl: queue.Queue[str] = queue.Queue()     # M / I / T / E / # lines
        self._lock = threading.Lock()
        self._stop = False
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    # ── sending ──────────────────────────────────────────
    def _write(self, line: str) -> None:
        with self._lock:
            self._ser.write(line.encode("ascii") + b"\n")

    def send(self, mac: str, data: bytes) -> None:
        if not 1 <= len(data) <= 250:
            raise ValueError("ESP-NOW payload must be 1..250 bytes")
        self._write(f"S {mac.lower()} {data.hex()}")

    def set_channel(self, ch: int) -> None:
        self._write(f"C {ch}")

    def set_tx_power(self, dbm: float) -> None:
        self._write(f"P {dbm}")

    def set_rate(self, mbps: int) -> None:
        self._write(f"B {mbps}")

    # ── receiving ────────────────────────────────────────
    def recv(self, timeout: float | None = None) -> Packet | None:
        try:
            return self._rx.get(timeout=timeout)
        except queue.Empty:
            return None

    def _query(self, cmd: str, prefix: str, timeout: float = 1.0) -> str | None:
        self._write(cmd)
        end = time.time() + timeout
        while time.time() < end:
            try:
                line = self._ctl.get(timeout=end - time.time())
            except queue.Empty:
                break
            if line.startswith(prefix):
                return line
        return None

    def my_mac(self) -> str | None:
        line = self._query("M", "M ")
        return line.split()[1] if line else None

    def info(self) -> dict[str, str] | None:
        line = self._query("I", "I ")
        if not line:
            return None
        return dict(kv.split("=", 1) for kv in line.split()[1:] if "=" in kv)

    def control_lines(self):
        """Drain T / E / # lines received so far (for logging)."""
        out = []
        while True:
            try:
                out.append(self._ctl.get_nowait())
            except queue.Empty:
                return out

    def _reader(self) -> None:
        buf = b""
        while not self._stop:
            try:
                chunk = self._ser.read(4096)
            except serial.SerialException:
                break
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("ascii", "replace").strip()
                if line.startswith("R "):
                    parts = line.split(" ", 3)
                    if len(parts) == 4:
                        try:
                            self._rx.put(Packet(parts[1], int(parts[2]), bytes.fromhex(parts[3])))
                        except ValueError:
                            pass
                elif line:
                    self._ctl.put(line)

    def close(self) -> None:
        self._stop = True
        self._thread.join(timeout=1)
        self._ser.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
