"""Gladiolus stream viewer: both cameras and live audio in a native window.
No SLAM and no browser: each frame is drawn as soon as it arrives.

    uv run firmware/receiver/viewer.py 14:B5:CD:EA:D6:2D                      # live from the UNO Q
    uv run firmware/receiver/viewer.py 14:B5:CD:EA:D6:2D --record recordings  # live, and record
    uv run firmware/receiver/viewer.py --replay recordings/<dir> --loop        # replay a recording

Keys: M mute · + / - volume · S save a snapshot of both cameras · Q or Esc quit.

Under each camera: frames per second received, against the rate the UNO Q is
set to send (its hello "fps"), and how many times the gap between frames was
more than twice the expected one. If frames are missing here too, they were
lost before this PC: the UNO Q keeps only the newest frame per camera when
Bluetooth falls behind (its log shows images_dropped), or the cameras
delivered fewer frames.
"""
from __future__ import annotations

import argparse
import collections
import logging
import os
import socket
import threading
import time

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import pygame  # noqa: E402

from receiver import Receiver, Recorder, require_bluetooth  # noqa: E402  (also puts protocol.py on the path)

import protocol  # noqa: E402

log = logging.getLogger("viewer")

FPS_WINDOW_S = 2.0


# ---------------------------------------------------------------- the data ----


class CamState:
    def __init__(self):
        self.jpeg: bytes | None = None
        self.new = False
        self.arrivals: collections.deque = collections.deque(maxlen=500)
        self.received = 0
        self.gaps = 0
        self.last = None


class Stream:
    """Everything the source thread receives, for the GUI thread."""

    def __init__(self):
        self.lock = threading.Lock()
        self.hello: dict = {}
        self.cams: dict[int, CamState] = {}
        self.audio = bytearray()  # int16 interleaved, not yet played
        self.audio_rate: int | None = None
        self.audio_ch: int | None = None
        self.audio_level = [0.0, 0.0]
        self.audio_lost_frames = 0
        self._audio_next = None
        self.pose: protocol.Pose | None = None
        self.link = "starting"
        self.traffic: collections.deque = collections.deque()  # (time, bytes)
        self.recording: str | None = None
        self.sock: socket.socket | None = None

    def on_message(self, kind, obj):
        now = time.monotonic()
        with self.lock:
            if kind == "hello":
                self.hello = obj
            elif kind == "image":
                self.traffic.append((now, len(obj.jpeg)))
                c = self.cams.setdefault(obj.cam, CamState())
                c.jpeg, c.new = obj.jpeg, True
                c.received += 1
                c.arrivals.append(now)
                fps = self.hello.get("fps")
                if fps and c.last is not None and now - c.last > 2.0 / fps:
                    c.gaps += 1
                c.last = now
            elif kind == "audio":
                self._on_audio(obj, now)
            elif kind == "pose":
                self.traffic.append((now, 64))
                self.pose = obj

    def _on_audio(self, a: protocol.Audio, now):
        self.traffic.append((now, len(a.pcm)))
        if (a.rate_hz, a.channels) != (self.audio_rate, self.audio_ch):
            self.audio_rate, self.audio_ch = a.rate_hz, a.channels
            self.audio.clear()
            self._audio_next = None
        n = len(a.pcm) // (2 * a.channels)
        if self._audio_next is not None:
            gap = (a.frame_idx - self._audio_next) & 0xFFFFFFFF
            if 0 < gap < a.rate_hz * 5:
                self.audio_lost_frames += gap
        self._audio_next = (a.frame_idx + n) & 0xFFFFFFFF
        self.audio += a.pcm
        cap = a.rate_hz * a.channels * 2  # keep at most 1 s waiting
        if len(self.audio) > cap:
            del self.audio[: len(self.audio) - cap]
        x = np.frombuffer(a.pcm, "<i2").reshape(-1, a.channels).astype(np.float32) / 32768
        rms = np.sqrt(np.mean(x * x, axis=0)) if len(x) else np.zeros(a.channels)
        self.audio_level = [float(rms[0]), float(rms[-1])]

    def kbps(self):
        now = time.monotonic()
        with self.lock:
            while self.traffic and now - self.traffic[0][0] > FPS_WINDOW_S:
                self.traffic.popleft()
            return sum(n for _, n in self.traffic) / FPS_WINDOW_S / 1024


# --------------------------------------------------------------- sources ----


def bluetooth_source(address, channel, stream: Stream, record_dir, stop: threading.Event):
    while not stop.is_set():
        stream.link = "connecting"
        rec = None
        try:
            sock = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
            with sock:
                stream.sock = sock
                sock.settimeout(10)  # for connecting only
                sock.connect((address, channel))
                # Once connected, wait for data however long it takes: a stall
                # is not a reason to drop the link, and reconnecting makes
                # Windows reconnect the board's audio profiles too. If the link
                # really goes, the Bluetooth stack ends the connection itself.
                sock.settimeout(None)
                stream.link = "connected"
                log.info("connected to %s", address)
                if record_dir:
                    rec = Recorder(record_dir)
                    stream.recording = rec.dir
                for kind, seq, t, obj in Receiver(sock).messages():
                    if rec:
                        rec.handle(kind, seq, t, obj)
                    stream.on_message(kind, obj)
        except (OSError, ConnectionError, protocol.ProtocolError) as e:
            if stop.is_set():
                break
            stream.link = f"link lost ({e}); retrying"
            log.warning("link lost: %s; retrying in 3 s", e)
            stop.wait(3)
        finally:
            stream.sock = None
            if rec:
                rec.close()
                stream.recording = None


def replay_source(rec_dir, speed, loop_forever, stream: Stream, stop: threading.Event):
    from live import load_replay

    hello, events = load_replay(rec_dir)
    log.info("replaying %s: %d messages", rec_dir, len(events))
    while not stop.is_set():
        stream.link = "replay"
        stream.on_message("hello", hello)
        if events:
            t0, wall0 = events[0][0], time.monotonic()
            for t, kind, obj in events:
                delay = (t - t0) / speed - (time.monotonic() - wall0)
                if delay > 0 and stop.wait(delay):
                    return
                if kind == "image":
                    cam, path = obj
                    with open(path, "rb") as f:
                        obj = protocol.Image(cam, 0, 0, f.read())
                stream.on_message(kind, obj)
        if not loop_forever:
            stream.link = "replay finished"
            return


# ----------------------------------------------------------------- audio ----


class AudioOut:
    """Plays the received PCM through pygame's mixer, in short chunks with a
    small jitter buffer. Rebuffers after an underrun and drops audio if the
    buffer grows, so the delay stays about 0.1-0.2 s."""

    CHUNK_S, TARGET_S, MAX_S = 0.06, 0.12, 0.5

    def __init__(self, enabled=True):
        self.enabled = enabled
        self.src = None    # (rate, channels) of the stream
        self.mix = None    # (rate, size, channels) of the mixer
        self.channel = None
        self.primed = False
        self.muted = False
        self.volume = 0.8
        self.error = None

    def _open(self, rate, ch):
        self.src = (rate, ch)
        try:
            if pygame.mixer.get_init():
                pygame.mixer.quit()
            pygame.mixer.init(frequency=rate, size=-16, channels=ch, buffer=512, allowedchanges=0)
            self.mix = pygame.mixer.get_init()
            self.channel = pygame.mixer.Channel(0)
            self.error = None
        except pygame.error as e:
            self.mix, self.error = None, f"no audio output: {e}"
            log.warning(self.error)

    def _convert(self, pcm):
        rate, ch = self.src
        mrate, _, mch = self.mix
        if (rate, ch) == (mrate, mch):
            return pcm
        x = np.frombuffer(pcm, "<i2").reshape(-1, ch).astype(np.float32)
        if mch != ch:
            x = x.mean(axis=1, keepdims=True) if mch == 1 else np.repeat(x[:, :1], mch, axis=1) if ch == 1 else x[:, :mch]
        if mrate != rate and len(x) > 1:
            t = np.linspace(0, len(x) - 1, max(1, round(len(x) * mrate / rate)))
            x = np.stack([np.interp(t, np.arange(len(x)), x[:, c]) for c in range(x.shape[1])], axis=1)
        return np.clip(x, -32768, 32767).astype("<i2").tobytes()

    def buffered_s(self, stream: Stream):
        if not stream.audio_rate:
            return 0.0
        return len(stream.audio) / (2 * stream.audio_ch * stream.audio_rate)

    def pump(self, stream: Stream):
        with stream.lock:
            rate, ch = stream.audio_rate, stream.audio_ch
            if not rate:
                return
            if not self.enabled:
                stream.audio.clear()
                return
            if (rate, ch) != self.src:
                self._open(rate, ch)
            if self.mix is None:
                stream.audio.clear()
                return
            bpf = 2 * ch
            avail = len(stream.audio)
            if avail > self.MAX_S * rate * bpf:  # too far behind: skip ahead
                cut = (avail - int(self.TARGET_S * rate) * bpf) // bpf * bpf
                del stream.audio[:cut]
                avail -= cut
            if not self.primed:
                if avail < self.TARGET_S * rate * bpf:
                    return
                self.primed = True
            if self.channel.get_queue() is not None:
                return  # a chunk is already waiting in the mixer
            n = int(self.CHUNK_S * rate) * bpf
            if avail < n:
                self.primed = False  # underrun: wait for the buffer to refill
                return
            pcm = bytes(stream.audio[:n])
            del stream.audio[:n]
        snd = pygame.mixer.Sound(buffer=self._convert(pcm))
        snd.set_volume(0.0 if self.muted else self.volume)
        if self.channel.get_busy():
            self.channel.queue(snd)
        else:
            self.channel.play(snd)


# ------------------------------------------------------------------- GUI ----

BG, PANEL, TEXT, MUTED, OK, WARN, BAD = (14, 17, 21), (26, 31, 38), (220, 226, 232), (130, 140, 150), \
    (63, 224, 141), (240, 200, 60), (240, 90, 80)


class Gui:
    def __init__(self, stream: Stream, args):
        self.stream = stream
        self.args = args
        self.audio = AudioOut(enabled=not args.no_audio)
        self.slot = (320 * args.scale, 240 * args.scale)
        self.surfaces: dict[int, pygame.Surface] = {}
        self.frames: dict[int, np.ndarray] = {}
        self.decode_errors = 0

    def _layout(self, size):
        self.slot = (size[0] * self.args.scale, size[1] * self.args.scale)
        w = 2 * self.slot[0] + 3 * 12
        h = self.slot[1] + 12 + 44 + 96
        self.screen = pygame.display.set_mode((w, h))

    def _update_frames(self):
        with self.stream.lock:
            new = {cid: c.jpeg for cid, c in self.stream.cams.items() if c.new}
            for cid in new:
                self.stream.cams[cid].new = False
        for cid, jpeg in new.items():
            img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                self.decode_errors += 1
                continue
            h, w = img.shape[:2]
            if (w * self.args.scale, h * self.args.scale) != self.slot:
                self._layout((w, h))
            self.frames[cid] = img
            rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
            surf = pygame.image.frombuffer(rgb.tobytes(), (w, h), "RGB")
            self.surfaces[cid] = pygame.transform.scale(surf, self.slot)

    def _text(self, s, pos, color=TEXT, font=None):
        self.screen.blit((font or self.font).render(s, True, color), pos)

    def _draw(self):
        st, scr = self.stream, self.screen
        scr.fill(BG)
        now = time.monotonic()
        target = st.hello.get("fps")
        names = {c.get("id"): c.get("name", "") for c in st.hello.get("cameras", [])}
        for cid in (0, 1):
            x = 12 + cid * (self.slot[0] + 12)
            rect = pygame.Rect(x, 12, *self.slot)
            if cid in self.surfaces:
                scr.blit(self.surfaces[cid], rect)
            else:
                pygame.draw.rect(scr, PANEL, rect)
                self._text("waiting for frames", (x + 12, 24), MUTED)
            with st.lock:
                c = st.cams.get(cid)
                fps = sum(1 for t in c.arrivals if now - t <= FPS_WINDOW_S) / FPS_WINDOW_S if c else 0.0
                age = now - c.last if c and c.last else None
                received, gaps = (c.received, c.gaps) if c else (0, 0)
            color = OK if target and fps >= 0.9 * target else WARN if fps > 0 else BAD
            label = f"cam{cid} {names.get(cid, '')}".strip()
            line = f"{label}   {fps:4.1f}" + (f" / {target}" if target else "") + " fps"
            self._text(line, (x, 12 + self.slot[1] + 6), color, self.big)
            stale = f"   no frame for {age:.1f} s" if age is not None and target and age > 3.0 / target else ""
            self._text(f"{received} frames · {gaps} long gaps{stale}", (x, 12 + self.slot[1] + 30),
                       BAD if stale else MUTED)

        y = 12 + self.slot[1] + 56
        pygame.draw.rect(scr, PANEL, (0, y - 6, scr.get_width(), scr.get_height() - y + 6))
        link_color = OK if st.link in ("connected", "replay") else WARN
        self._text(f"link: {st.link}   {st.kbps():5.1f} KB/s", (12, y), link_color)
        if st.recording:
            self._text(f"recording to {st.recording}", (12, y + 24), BAD)
        # audio meters
        ax = scr.get_width() // 2
        for i, (name, level) in enumerate(zip(("L", "R"), st.audio_level)):
            yy = y + i * 20
            self._text(name, (ax, yy))
            pygame.draw.rect(scr, BG, (ax + 20, yy + 3, 200, 12))
            pygame.draw.rect(scr, OK, (ax + 20, yy + 3, min(200, int(level * 800)), 12))
        if st.audio_rate:
            lost = st.audio_lost_frames / st.audio_rate
            state = self.audio.error or ("muted" if self.audio.muted else f"volume {round(self.audio.volume * 100)} %")
            self._text(f"{st.audio_rate / 1000:g} kHz · buffer {round(self.audio.buffered_s(st) * 1000)} ms · "
                       f"lost {lost:.1f} s · {state}", (ax + 232, y), MUTED)
        else:
            self._text("no audio yet", (ax + 232, y), MUTED)
        p = st.pose
        if p is not None:
            self._text(f"yaw {p.yaw:7.1f}°  pitch {p.pitch:6.1f}°  roll {p.roll:6.1f}°", (ax, y + 44))
        self._text("M mute · +/- volume · S snapshot · Q quit", (12, scr.get_height() - 24), MUTED)
        pygame.display.flip()

    def _snapshot(self):
        stamp = time.strftime("%Y%m%d-%H%M%S")
        for cid, img in self.frames.items():
            path = f"snapshot-{stamp}-cam{cid}.png"
            cv2.imwrite(path, img)
            log.info("saved %s", os.path.abspath(path))

    def run(self):
        pygame.display.init()
        pygame.font.init()
        pygame.display.set_caption("Gladiolus stream")
        self.font = pygame.font.Font(None, 22)
        self.big = pygame.font.Font(None, 28)
        self._layout((320, 240))
        clock = pygame.time.Clock()
        t_end = time.monotonic() + self.args.run_for if self.args.run_for else None
        while t_end is None or time.monotonic() < t_end:
            for ev in pygame.event.get():
                if ev.type == pygame.QUIT:
                    return
                if ev.type == pygame.KEYDOWN:
                    if ev.key in (pygame.K_q, pygame.K_ESCAPE):
                        return
                    if ev.key == pygame.K_m:
                        self.audio.muted = not self.audio.muted
                    elif ev.key in (pygame.K_PLUS, pygame.K_EQUALS, pygame.K_KP_PLUS):
                        self.audio.volume = min(1.0, self.audio.volume + 0.1)
                    elif ev.key in (pygame.K_MINUS, pygame.K_KP_MINUS):
                        self.audio.volume = max(0.0, self.audio.volume - 0.1)
                    elif ev.key == pygame.K_s:
                        self._snapshot()
            self._update_frames()
            self.audio.pump(self.stream)
            self._draw()
            clock.tick(60)
        if self.args.save_frame:
            pygame.image.save(self.screen, self.args.save_frame)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("address", nargs="?", help="UNO Q Bluetooth MAC address")
    ap.add_argument("--channel", type=int, default=1)
    ap.add_argument("--replay", metavar="DIR", help="replay a recording instead of connecting")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed")
    ap.add_argument("--loop", action="store_true", help="replay forever")
    ap.add_argument("--record", metavar="DIR", help="also record live sessions here")
    ap.add_argument("--scale", type=int, default=2, help="window pixels per camera pixel")
    ap.add_argument("--no-audio", action="store_true", help="don't play audio")
    ap.add_argument("--run-for", type=float, help=argparse.SUPPRESS)  # for tests
    ap.add_argument("--save-frame", help=argparse.SUPPRESS)  # for tests: window screenshot at exit
    args = ap.parse_args()
    if not args.address and not args.replay:
        ap.error("give the UNO Q's Bluetooth address, or --replay DIR")
    if not args.replay:
        require_bluetooth()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(levelname)s %(message)s")

    stream, stop = Stream(), threading.Event()
    if args.replay:
        src = threading.Thread(target=replay_source, args=(args.replay, args.speed, args.loop, stream, stop), daemon=True)
    else:
        src = threading.Thread(target=bluetooth_source, args=(args.address, args.channel, stream, args.record, stop),
                               daemon=True)
    src.start()
    try:
        Gui(stream, args).run()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        sock = stream.sock
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)  # wakes the source thread so the recording is closed
            except OSError:
                pass
        src.join(timeout=3)
        pygame.quit()


if __name__ == "__main__":
    main()
