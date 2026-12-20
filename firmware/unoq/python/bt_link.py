"""Bluetooth Classic RFCOMM server that streams packed messages to one receiver.

Pose/audio go through a bounded FIFO (oldest dropped if the link stalls);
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


class Outbox:
    def __init__(self, stream_maxlen: int = 2000):
        self.cv = threading.Condition()
        self.stream = collections.deque(maxlen=stream_maxlen)  # (type, t, payload)
        self.images: dict[int, tuple] = {}
        self.dropped_images = 0

    def put_stream(self, mtype: int, payload: bytes) -> None:
        with self.cv:
            self.stream.append((mtype, time.time(), payload))
            self.cv.notify()

    def put_image(self, cam: int, payload: bytes) -> None:
        with self.cv:
            if cam in self.images:
                self.dropped_images += 1
            self.images[cam] = (protocol.IMAGE, time.time(), payload)
            self.cv.notify()

    def clear(self) -> None:
        with self.cv:
            self.stream.clear()
            self.images.clear()

    def get(self, timeout: float = 1.0):
        """Next message: pose/audio first, then the oldest pending image."""
        with self.cv:
            if not self.cv.wait_for(lambda: self.stream or self.images, timeout):
                return None
            if self.stream:
                return self.stream.popleft()
            cam = min(self.images, key=lambda c: self.images[c][1])
            return self.images.pop(cam)


def serve_client(sock: socket.socket, outbox: Outbox, hello: dict, stop: threading.Event) -> None:
    """Send HELLO then stream messages until the socket fails or stop is set."""
    seq = 0
    sock.sendall(protocol.pack_message(protocol.HELLO, seq, time.time(), json.dumps(hello).encode()))
    while not stop.is_set():
        msg = outbox.get()
        if msg is None:
            continue
        seq += 1
        mtype, t, payload = msg
        sock.sendall(protocol.pack_message(mtype, seq, t, payload))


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
                    self.connected.set()
                    try:
                        with client:
                            serve_client(client, self.outbox, self.hello, self.stop_event)
                    except OSError as e:
                        log.info("receiver disconnected: %s", e)
                    finally:
                        self.connected.clear()

    def stop(self) -> None:
        self.stop_event.set()
