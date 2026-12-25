"""Servo360 rover: drive it from a PC window through the AtomS3U ESP-NOW adapter.

    python rover_ui.py COM9              # finds the rover by itself (it broadcasts #d every 100 ms)
    python rover_ui.py COM9 xx:xx:xx:xx:xx:xx
    python rover_ui.py COM9 --check 10   # no window: receive video for 10 s and print fps (nothing moves)

Keys: Up/W forward, Down/S back, Left/A Right/D turn (with forward = curve), Shift = slow,
      Space = stop, V = video on/off, Esc = quit.
Needs pyserial and Pillow.
"""
from __future__ import annotations

import io
import struct
import sys
import time

from PIL import Image

from espnow_bridge import Bridge

FAST = dict(fwd=80, spin=50, curve=30)   # % (the rover clamps each wheel at 100 %)
SLOW = dict(fwd=40, spin=30, curve=15)
SEND_S = 0.2        # resend #v while a key is held (the rover stops after 0.5 s without it)
PING_S = 3.0        # #? + battery
ONLINE_S = 2.0      # offline when nothing arrived for this long
SCALE = 2           # QVGA 320x240 -> 640x480


def struct_message(cmd: str, values=()) -> bytes:
    v = list(values) + [0] * (8 - len(values))
    return struct.pack("<2s2x8i", ("#" + cmd).encode(), *v)


class Rover:
    """Talks to one rover: finds it, keeps the link, collects video frames."""

    def __init__(self, br: Bridge, mac: str | None = None):
        self.br, self.mac = br, mac
        self.last_seen = 0.0
        self.batt = ""
        self.jpeg: bytearray | None = None
        self.frame: Image.Image | None = None
        self.frames = 0
        self.ping_t = 0.0

    def online(self) -> bool:
        return time.time() - self.last_seen < ONLINE_S

    def find(self, timeout: float = 3.0) -> str | None:
        end = time.time() + timeout
        while time.time() < end and not self.mac:
            p = self.br.recv(timeout=0.1)
            if p and len(p.data) >= 36 and p.data[:2] == b"#d":   # rover status (also the ToF tank's form)
                self.mac = p.mac
        return self.mac

    def send_text(self, s: str) -> None:
        self.br.send(self.mac, s.encode() + b"\x00")

    def drive(self, fwd: int, turn: int) -> None:
        self.br.send(self.mac, struct_message("v", [fwd, 0, turn]))

    def stop(self) -> None:
        self.br.send(self.mac, struct_message("s"))

    def poll(self) -> bool:
        """Read what arrived. Returns True when a new video frame is ready."""
        new = False
        now = time.time()
        if now - self.ping_t >= PING_S:   # also makes this PC the rover's video receiver
            self.br.send(self.mac, struct_message("?"))
            self.send_text("b")
            self.ping_t = now
        for _ in range(500):
            p = self.br.recv(timeout=0)
            if not p:
                break
            if p.mac != self.mac or not p.data:
                continue
            self.last_seen = now
            d = p.data
            if d[:1] == b"V" and len(d) < 8:
                self.batt = d.rstrip(b"\x00").decode(errors="replace")
            elif d[:1] == b"#":
                if len(d) >= 36 and d[1:2] in (b"d", b"i"):
                    b = struct.unpack_from("<8i", d, 4)[3]
                    if b > 0:
                        self.batt = f"{b / 100:.1f}V"
            elif d[0] == 0x01:
                self.jpeg = bytearray(d[2:2 + d[1]])
            elif d[0] == 0x00 and self.jpeg is not None:
                self.jpeg += d[2:2 + d[1]]
            elif d[0] == 0xFF and self.jpeg is not None:
                size = struct.unpack_from("<I", d, 2)[0] if len(d) >= 6 else len(self.jpeg)
                if size == len(self.jpeg) and self.jpeg[:2] == b"\xff\xd8":   # drop frames with missing chunks
                    try:
                        img = Image.open(io.BytesIO(bytes(self.jpeg)))
                        img.load()
                        self.frame = img.convert("RGB")
                        self.frames += 1
                        new = True
                    except OSError:
                        pass
                self.jpeg = None
        return new


class Window:
    KEYS = {"Up": "f", "w": "f", "Down": "b", "s": "b", "Left": "l", "a": "l", "Right": "r", "d": "r",
            "Shift_L": "slow", "Shift_R": "slow"}

    def __init__(self, rv: Rover):
        import tkinter as tk
        from PIL import ImageTk
        self.tk, self.ImageTk, self.rv = tk, ImageTk, rv
        self.root = tk.Tk()
        self.root.title("Servo360 Rover")
        self.root.configure(bg="black")
        self.video = tk.Label(self.root, bg="black", width=320 * SCALE, height=240 * SCALE)
        self.video.pack()
        self.status = tk.Label(self.root, bg="black", fg="white", font=("Consolas", 12), anchor="w")
        self.status.pack(fill="x")
        self.help = tk.Label(self.root, bg="black", fg="gray", font=("Consolas", 10), anchor="w",
                             text="Up/W Down/S Left/A Right/D: drive   Shift: slow   Space: stop   V: video   Esc: quit")
        self.help.pack(fill="x")
        self.held: set[str] = set()
        self._jobs: dict[str, str] = {}
        self.video_on = True
        self.sent = (0, 0)
        self.sent_t = 0.0
        self.fps, self.fps_t, self.fps_n = 0.0, time.time(), 0
        self.closed = False
        self.root.bind("<KeyPress>", self._down)
        self.root.bind("<KeyRelease>", self._up)
        self.root.protocol("WM_DELETE_WINDOW", self.close)

    def _name(self, ev):
        return self.KEYS.get(ev.keysym) or self.KEYS.get(ev.keysym.lower())

    def _down(self, ev):
        k = ev.keysym.lower()
        if k == "escape":
            return self.close()
        if k == "space":
            self.rv.stop()
            return
        if k == "v":
            self.video_on = not self.video_on
            self.rv.send_text("stream" if self.video_on else "stop")
            return
        n = self._name(ev)
        if n:
            job = self._jobs.pop(n, None)
            if job:
                self.root.after_cancel(job)   # key auto-repeat: still held
            self.held.add(n)

    def _up(self, ev):
        n = self._name(ev)
        if n:   # wait a moment: auto-repeat sends release + press pairs
            self._jobs[n] = self.root.after(40, lambda: (self.held.discard(n), self._jobs.pop(n, None)))

    def command(self) -> tuple[int, int]:
        sp = SLOW if "slow" in self.held else FAST
        fwd = sp["fwd"] if "f" in self.held else (-sp["fwd"] if "b" in self.held else 0)
        side = 1 if "l" in self.held else (-1 if "r" in self.held else 0)   # left turn is +
        turn = side * (sp["curve"] if fwd else sp["spin"])
        return fwd, turn

    def close(self):
        self.closed = True

    def run(self):
        self.rv.send_text("stream")
        while not self.closed:
            self.root.update()
            if self.rv.poll() and self.video_on:
                self._photo = self.ImageTk.PhotoImage(self.rv.frame.resize((320 * SCALE, 240 * SCALE)))
                self.video.configure(image=self._photo, width=0, height=0)
                self.fps_n += 1
            cmd = self.command()
            now = time.time()
            if cmd != self.sent or (cmd != (0, 0) and now - self.sent_t >= SEND_S):
                self.rv.drive(*cmd)
                self.sent, self.sent_t = cmd, now
            if now - self.fps_t >= 1.0:
                self.fps, self.fps_n, self.fps_t = self.fps_n / (now - self.fps_t), 0, now
            on = self.rv.online()
            self.status.configure(fg="white" if on else "red", text=(
                f" {self.rv.mac}  {'online' if on else 'OFFLINE'}  batt {self.rv.batt or '---'}  "
                f"{self.fps:.1f} fps  drive {cmd[0]:+d} / {cmd[1]:+d}"))
            time.sleep(0.01)
        self.rv.stop()
        self.rv.send_text("stop")
        self.root.destroy()


def main() -> None:
    argv = sys.argv[1:]
    secs = None
    if "--check" in argv:
        i = argv.index("--check")
        secs = float(argv[i + 1])
        del argv[i:i + 2]
    args = [a for a in argv if not a.startswith("--")]
    if not args:
        raise SystemExit(__doc__)
    with Bridge(args[0]) as br:
        rv = Rover(br, args[1].lower() if len(args) > 1 else None)
        if not rv.find():
            raise SystemExit("rover not found (is it on? same channel 1?)")
        print("rover", rv.mac)
        if secs is not None:
            rv.send_text("stream")
            t0 = time.time()
            while time.time() - t0 < secs:
                rv.poll()
                time.sleep(0.01)
            rv.send_text("stop")
            print(f"frames {rv.frames} in {secs:.0f}s ({rv.frames / secs:.1f} fps)  batt {rv.batt}  online {rv.online()}")
            return
        Window(rv).run()


if __name__ == "__main__":
    main()
