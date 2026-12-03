"""
The replay file: one run (or one campaign) as a single binary file that the
3D viewer reads, and that carries everything needed to reproduce it.

Layout, little-endian, the whole file compressed with gzip:

    offset 0    magic, the 8 bytes b"IOSRPLY1"
    offset 8    uint32, version of the format
    offset 12   uint32, length H of the header in bytes
    offset 16   header: UTF-8 JSON, padded with spaces to a multiple of 8
    16 + H      data: the arrays of the channels, one after the other,
                each starting at a multiple of 8 bytes

The header describes the run (scenario, provenance, summary, geometry,
phases, events) and lists the channels, each with its name, data type,
shape, unit and the offset of its bytes from the start of the data. A
channel is a plain array in C order: time histories have one row per
sample. Data types are limited to those a browser reads without
conversion: float32, float64, uint8, int16, uint16, int32 and uint32.

Readers must ignore header entries and channels they do not know, which
lets the format grow without breaking older viewers; a change that an
older reader would misinterpret increments the version.
"""

import gzip
import io
import json
import struct
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

MAGIC = b"IOSRPLY1"
FORMAT_VERSION = 1
FORMAT_NAME = "ios-replay"
EXTENSION = ".iosr"

_DTYPES = {
    "f4": np.float32, "f8": np.float64, "u1": np.uint8, "i2": np.int16,
    "u2": np.uint16, "i4": np.int32, "u4": np.uint32,
}
_CODES = {np.dtype(v): k for k, v in _DTYPES.items()}


@dataclass
class Channel:
    """A named array of the replay, with its unit and a short description."""

    data: np.ndarray
    unit: str = ""
    description: str = ""


@dataclass
class Replay:
    """
    A replay in memory: the header, a JSON-compatible dictionary, and the
    channels, by name.

    Author: Giovanni Facchinetti, 2026
    """

    header: dict
    channels: dict = field(default_factory=dict)

    def __getitem__(self, name):
        return self.channels[name].data

    def __contains__(self, name):
        return name in self.channels

    @property
    def kind(self):
        return self.header.get("kind")

    @property
    def summary(self):
        return self.header.get("summary", {})

    def to_bytes(self):
        return encode_replay(self.header, self.channels)

    def save(self, path):
        """Write the replay to a file, conventionally with the .iosr extension."""

        path = Path(path)
        path.write_bytes(self.to_bytes())
        return path


def _pad(length, alignment=8):
    return (-length) % alignment


def encode_replay(header, channels):
    """
    Bytes of a replay file.

    Parameters
    ----------
    header : dict
        JSON-compatible metadata. Its "format", "version" and "channels"
        entries are written by this function.
    channels : dict of str to Channel or numpy.ndarray

    Returns
    -------
    bytes
        The gzip-compressed file.

    Author: Giovanni Facchinetti, 2026
    """

    table, blobs, offset = [], [], 0
    for name, channel in channels.items():
        if not isinstance(channel, Channel):
            channel = Channel(np.asarray(channel))
        data = np.ascontiguousarray(channel.data)
        if data.dtype == np.bool_:
            data = data.astype(np.uint8)
        if data.dtype == np.int64:
            data = data.astype(np.int32)
        code = _CODES.get(np.dtype(data.dtype.name))
        if code is None:
            raise TypeError(f"channel {name}: data type {data.dtype} cannot be stored")
        raw = data.astype(data.dtype.newbyteorder("<"), copy=False).tobytes()
        table.append({
            "name": name, "dtype": code,
            "shape": list(data.shape), "offset": offset, "nbytes": len(raw),
            "unit": channel.unit, "description": channel.description,
        })
        blobs.append(raw + b"\0" * _pad(len(raw)))
        offset += len(raw) + _pad(len(raw))

    full = dict(header)
    full["format"] = FORMAT_NAME
    full["version"] = FORMAT_VERSION
    full["channels"] = table
    text = json.dumps(full, separators=(",", ":"), allow_nan=False).encode("utf-8")
    text += b" " * _pad(len(text))

    buffer = io.BytesIO()
    buffer.write(MAGIC)
    buffer.write(struct.pack("<II", FORMAT_VERSION, len(text)))
    buffer.write(text)
    for blob in blobs:
        buffer.write(blob)

    # mtime=0 keeps the compressed bytes identical for identical content
    return gzip.compress(buffer.getvalue(), compresslevel=9, mtime=0)


def decode_replay(data):
    """
    Header and channels of a replay file, compressed or not.

    Returns
    -------
    Replay

    Author: Giovanni Facchinetti, 2026
    """

    if data[:2] == b"\x1f\x8b":
        data = gzip.decompress(data)
    if data[:8] != MAGIC:
        raise ValueError("not a replay file")
    version, length = struct.unpack("<II", data[8:16])
    if version > FORMAT_VERSION:
        raise ValueError(f"replay format version {version} is newer than this reader ({FORMAT_VERSION})")

    header = json.loads(data[16:16 + length].decode("utf-8"))
    start = 16 + length
    channels = {}
    for entry in header.get("channels", []):
        dtype = np.dtype(_DTYPES[entry["dtype"]]).newbyteorder("<")
        begin = start + entry["offset"]
        array = np.frombuffer(data, dtype=dtype, count=int(np.prod(entry["shape"], dtype=int)), offset=begin)
        channels[entry["name"]] = Channel(array.reshape(entry["shape"]).copy(), entry.get("unit", ""),
                                          entry.get("description", ""))

    return Replay(header=header, channels=channels)


def read_replay(path):
    """Read a replay file. See decode_replay."""

    return decode_replay(Path(path).read_bytes())
