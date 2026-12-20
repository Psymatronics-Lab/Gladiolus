"""Bluetooth Classic RFCOMM server that streams packed messages to one receiver.

Pose/audio go through a bounded FIFO (oldest dropped if the link stalls, and
anything older than STALE_S is dropped rather than sent late);
images keep only the latest frame per camera, so video degrades gracefully
when bandwidth is short instead of adding latency.
"""
from __future__ import annotations

import collections
import json
import logging
import socket
import threading
import time

import protocol

log = logging.getLogger("bt")

# Pose/audio that has waited longer than this is thrown away instead of sent:
# it is no use live, and sending it first would hold back every image.
STALE_S = 0.3

# Messages waiting together go out in one write of up to this many bytes. The
# link manages only about 70 writes a second however small they are (RFCOMM
# flow control counts frames, not bytes), so 100 pose messages a second sent
# one by one would use up the whole link.
BATCH_BYTES = 16 * 1024


class Outbox:
    def __init__(self, stream_maxlen: int = 2000):
        self.cv = threading.Condition()
        self.stream = collections.deque(maxlen=stream_maxlen)  # (type, t, payload)
        self.images: dict[int, tuple] = {}
        self.active = False  # a receiver is connected: only then do drops count
        self.dropped_images = 0
        self.dropped_audio = 0
        self.dropped_pose = 0
        self.sent_bytes = 0
        self.sent_writes = 0

    def put_stream(self, mtype: int, payload: bytes) -> None:
        with self.cv:
            self.stream.append((mtype, time.time(), payload))
            self.cv.notify()

    def put_image(self, cam: int, payload: bytes) -> None:
        with self.cv:
            if cam in self.images and self.active:
                self.dropped_images += 1
            self.images[cam] = (protocol.IMAGE, time.time(), payload)
            self.cv.notify()

    def take_stats(self) -> tuple[int, int, int, int, int]:
        """(images dropped, audio dropped, pose dropped, bytes sent, writes) since the last call."""
        with self.cv:
            stats = (self.dropped_images, self.dropped_audio, self.dropped_pose, self.sent_bytes, self.sent_writes)
            self.dropped_images = self.dropped_audio = self.dropped_pose = self.sent_bytes = self.sent_writes = 0
            return stats

    def clear(self) -> None:
        with self.cv:
            self.stream.clear()
            self.images.clear()

    def get(self, timeout: float = 1.0):
        """Next message: pose/audio first, then the oldest pending image."""
        with self.cv:
            if not self.cv.wait_for(lambda: self.stream or self.images, timeout):
                return None
            now = time.time()
            while self.stream:
                msg = self.stream.popleft()
                if now - msg[1] > STALE_S:
                    if msg[0] == protocol.AUDIO:
                        self.dropped_audio += 1
                    else:
                        self.dropped_pose += 1
                    continue
                return msg
            if not self.images:
                return None  # everything waiting was stale
            cam = min(self.images, key=lambda c: self.images[c][1])
            return self.images.pop(cam)


def serve_client(sock: socket.socket, outbox: Outbox, hello: dict, stop: threading.Event) -> None:
    """Send HELLO then stream messages until the socket fails or stop is set."""
    seq = 0
    sock.sendall(protocol.pack_message(protocol.HELLO, seq, time.time(), json.dumps(hello).encode()))
    while not stop.is_set():
        msg = outbox.get()
        batch = bytearray()
        while msg is not None:  # take whatever else is waiting, up to BATCH_BYTES
            seq += 1
            mtype, t, payload = msg
            batch += protocol.pack_message(mtype, seq, t, payload)
            if len(batch) >= BATCH_BYTES:
                break
            msg = outbox.get(timeout=0)
        if not batch:
            continue
        sock.sendall(batch)
        with outbox.cv:
            outbox.sent_bytes += len(batch)
            outbox.sent_writes += 1


class BtServer(threading.Thread):
    def __init__(self, outbox: Outbox, channel: int, hello: dict):
        super().__init__(daemon=True, name="bt")
        self.outbox = outbox
        self.channel = channel
        self.hello = hello
        self.stop_event = threading.Event()
        self.connected = threading.Event()

    def run(self) -> None:
        while not self.stop_event.is_set():
            try:
                srv = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
                srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                srv.bind((socket.BDADDR_ANY, self.channel))
                srv.listen(1)
            except OSError as e:
                log.error("cannot open RFCOMM channel %d: %s", self.channel, e)
                time.sleep(5)
                continue
            log.info("waiting for receiver on RFCOMM channel %d", self.channel)
            with srv:
                while not self.stop_event.is_set():
                    client, addr = srv.accept()
                    log.info("receiver connected: %s", addr[0])
                    self.outbox.clear()  # don't flush a stale backlog
                    self.outbox.active = True
                    self.connected.set()
                    try:
                        with client:
                            serve_client(client, self.outbox, self.hello, self.stop_event)
                    except OSError as e:
                        log.info("receiver disconnected: %s", e)
                    finally:
                        self.outbox.active = False
                        self.connected.clear()

    def stop(self) -> None:
        self.stop_event.set()
