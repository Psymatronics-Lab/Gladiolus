"""Wire formats shared by the UNO Q app and the receiver.

Two links:
  * Nano -> UNO Q (USB serial): 0xA5 0x5A | type:u8 | len:u16 | payload | crc16:u16
  * UNO Q -> receiver (Bluetooth RFCOMM): Message frames, see pack_message().

All integers are little-endian.
"""
from __future__ import annotations

import binascii
import struct
import zlib
from dataclasses import dataclass

# --------------------------------------------------------------------------
# Message types (same ids on both links for pose/audio).
POSE = 0x01    # payload: t_us:u32, yaw,pitch,roll:f32 deg, ax,ay,az:f32 m/s^2,
               #          qw,qx,qy,qz:f32, gx,gy,gz:f32 rad/s, accuracy:f32 rad
AUDIO = 0x02   # payload: t_us:u32, frame_idx:u32, rate:u16, ch:u8, pad:u8, int16[]
IMAGE = 0x10   # payload: cam:u8, width:u16, height:u16, jpeg bytes
HELLO = 0x20   # payload: UTF-8 JSON with stream config

NAMES = {POSE: "pose", AUDIO: "audio", IMAGE: "image", HELLO: "hello"}

POSE_FMT = struct.Struct("<I14f")
AUDIO_HDR = struct.Struct("<IIHBx")
IMAGE_HDR = struct.Struct("<BHH")


@dataclass
class Pose:
    t_us: int
    yaw: float
    pitch: float
    roll: float
    ax: float
    ay: float
    az: float
    qw: float
    qx: float
    qy: float
    qz: float
    gx: float
    gy: float
    gz: float
    accuracy: float


@dataclass
class Audio:
    t_us: int
    frame_idx: int
    rate_hz: int
    channels: int
    pcm: bytes  # int16 interleaved


@dataclass
class Image:
    cam: int
    width: int
    height: int
    jpeg: bytes


def decode_pose(p: bytes) -> Pose:
    return Pose(*POSE_FMT.unpack(p))


def decode_audio(p: bytes) -> Audio:
    t, idx, rate, ch = AUDIO_HDR.unpack_from(p)
    return Audio(t, idx, rate, ch, p[AUDIO_HDR.size:])


def encode_audio(a: Audio) -> bytes:
    return AUDIO_HDR.pack(a.t_us, a.frame_idx, a.rate_hz, a.channels) + a.pcm


def downmix_audio(p: bytes) -> bytes:
    """Averages the channels of an AUDIO payload into one (halves its size)."""
    import numpy as np

    a = decode_audio(p)
    if a.channels <= 1:
        return p
    x = np.frombuffer(a.pcm, "<i2").reshape(-1, a.channels).astype(np.int32)
    mono = (x.sum(axis=1) // a.channels).astype("<i2").tobytes()
    return encode_audio(Audio(a.t_us, a.frame_idx, a.rate_hz, 1, mono))


def encode_image(cam: int, width: int, height: int, jpeg: bytes) -> bytes:
    return IMAGE_HDR.pack(cam, width, height) + jpeg


def decode_image(p: bytes) -> Image:
    cam, w, h = IMAGE_HDR.unpack_from(p)
    return Image(cam, w, h, p[IMAGE_HDR.size:])


# --------------------------------------------------------------------------
# Nano serial framing.
NANO_SYNC = b"\xA5\x5A"


def nano_crc(data: bytes) -> int:
    """CRC-16/CCITT-FALSE, matching the Nano firmware."""
    return binascii.crc_hqx(data, 0xFFFF)


def pack_nano(ptype: int, payload: bytes) -> bytes:
    """Build a Nano-style frame (used for tests/simulation)."""
    body = struct.pack("<BH", ptype, len(payload)) + payload
    return NANO_SYNC + body + struct.pack("<H", nano_crc(body))


class NanoParser:
    """Incremental parser for the Nano serial stream; resyncs on corruption."""

    MAX_LEN = 4096

    def __init__(self) -> None:
        self.buf = bytearray()
        self.crc_errors = 0

    def feed(self, data: bytes):
        """Yield (type, payload) for every complete, valid frame."""
        self.buf += data
        while True:
            start = self.buf.find(NANO_SYNC)
            if start < 0:
                del self.buf[:-1]  # keep a possible half sync byte
                return
            del self.buf[:start]
            if len(self.buf) < 5:
                return
            ptype, length = struct.unpack_from("<BH", self.buf, 2)
            if length > self.MAX_LEN:
                del self.buf[:2]
                continue
            end = 5 + length + 2
            if len(self.buf) < end:
                return
            body = bytes(self.buf[2:5 + length])
            (crc,) = struct.unpack_from("<H", self.buf, 5 + length)
            if crc != nano_crc(body):
                self.crc_errors += 1
                del self.buf[:2]
                continue
            del self.buf[:end]
            yield ptype, body[3:]


# --------------------------------------------------------------------------
# Bluetooth message framing.
#   magic "GL" | version:u8 | type:u8 | seq:u32 | t_host:f64 | len:u32
#   payload[len] | crc32:u32 (zlib, over header+payload)
MAGIC = b"GL"
VERSION = 2  # 2: POSE gained quaternion, gyro and accuracy
MSG_HDR = struct.Struct("<2sBBIdI")
MAX_PAYLOAD = 8 * 1024 * 1024


def pack_message(mtype: int, seq: int, t_host: float, payload: bytes) -> bytes:
    hdr = MSG_HDR.pack(MAGIC, VERSION, mtype, seq & 0xFFFFFFFF, t_host, len(payload))
    return hdr + payload + struct.pack("<I", zlib.crc32(payload, zlib.crc32(hdr)))


class ProtocolError(Exception):
    pass


def read_message(read_exact):
    """Read one message using read_exact(n) -> bytes. Returns (type, seq, t_host, payload)."""
    hdr = read_exact(MSG_HDR.size)
    magic, ver, mtype, seq, t_host, length = MSG_HDR.unpack(hdr)
    if magic != MAGIC or ver != VERSION or length > MAX_PAYLOAD:
        raise ProtocolError(f"bad header {hdr!r}")
    payload = read_exact(length)
    (crc,) = struct.unpack("<I", read_exact(4))
    if crc != zlib.crc32(payload, zlib.crc32(hdr)):
        raise ProtocolError("crc mismatch")
    return mtype, seq, t_host, payload
