"""Reads pose and audio packets from the Nano 33 BLE over USB serial."""
from __future__ import annotations

import logging
import threading
import time

import serial
from serial.tools import list_ports

import protocol

log = logging.getLogger("nano")

ARDUINO_VID = 0x2341
NANO33BLE_PIDS = {0x805A, 0x005A}


def find_nano_port() -> str | None:
    for p in list_ports.comports():
        if p.vid == ARDUINO_VID and (p.pid in NANO33BLE_PIDS or "Nano 33 BLE" in (p.product or "")):
            return p.device
    return None


class NanoLink(threading.Thread):
    """Background thread: calls on_packet(type, payload) for each valid packet.

    Reconnects automatically if the Nano is unplugged or resets.
    """

    def __init__(self, on_packet, port: str | None = None):
        super().__init__(daemon=True, name="nano")
        self.on_packet = on_packet
        self.port = port
        self.stop_event = threading.Event()

    def run(self) -> None:
        while not self.stop_event.is_set():
            port = self.port or find_nano_port()
            if not port:
                log.warning("Nano not found, retrying")
                time.sleep(2)
                continue
            try:
                with serial.Serial(port, 115200, timeout=0.1) as ser:
                    ser.dtr = True  # the Nano only transmits while DTR is set
                    log.info("connected to Nano on %s", port)
                    parser = protocol.NanoParser()
                    while not self.stop_event.is_set():
                        data = ser.read(ser.in_waiting or 1)
                        for ptype, payload in parser.feed(data):
                            self.on_packet(ptype, payload)
            except (serial.SerialException, OSError) as e:
                log.warning("Nano link error: %s", e)
                time.sleep(1)

    def stop(self) -> None:
        self.stop_event.set()
