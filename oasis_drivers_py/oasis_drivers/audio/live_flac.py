################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Independent 20 ms FLAC streams. No subprocess or file per audio block."""

from __future__ import annotations

import ctypes as ct
import ctypes.util
import sys
from array import array
from functools import lru_cache
from typing import Any


# Native mono S16_LE at 48 kHz in independent 20 ms packets
RATE: int = 48000
WIDTH: int = 2
FRAMES: int = RATE // 50


# FLAC stream callbacks use an opaque codec handle and client pointer
_P = ct.c_void_p
_U = ct.c_uint
_Write = ct.CFUNCTYPE(ct.c_int, _P, _P, ct.c_size_t, _U, _U, _P)
_Read = ct.CFUNCTYPE(ct.c_int, _P, _P, ct.POINTER(ct.c_size_t), _P)
_Output = ct.CFUNCTYPE(ct.c_int, _P, _P, ct.POINTER(_P), _P)
_Error = ct.CFUNCTYPE(None, _P, ct.c_int, _P)


@lru_cache(maxsize=1)
def _library() -> Any:
    """Only load the optional native library for actual FLAC subscribers."""
    name: str | None = ctypes.util.find_library("FLAC")
    if not name:
        raise RuntimeError("Live FLAC requires the libFLAC runtime")
    lib: Any = ct.CDLL(name)
    for codec in ("encoder", "decoder"):
        prefix: str = f"FLAC__stream_{codec}_"
        getattr(lib, prefix + "new").restype = _P
        getattr(lib, prefix + "delete").argtypes = [_P]
        getattr(lib, prefix + "delete").restype = None
        getattr(lib, prefix + "finish").argtypes = [_P]
    for key in ("channels", "bits_per_sample", "sample_rate", "compression_level"):
        getattr(lib, "FLAC__stream_encoder_set_" + key).argtypes = [_P, _U]
    lib.FLAC__stream_encoder_set_total_samples_estimate.argtypes = [_P, ct.c_uint64]
    lib.FLAC__stream_encoder_init_stream.argtypes = [_P, _Write, _P, _P, _P, _P]
    lib.FLAC__stream_encoder_process_interleaved.argtypes = [_P, _P, _U]
    for key in ("channels", "bits_per_sample", "sample_rate", "blocksize"):
        getattr(lib, "FLAC__stream_decoder_get_" + key).argtypes = [_P]
    lib.FLAC__stream_decoder_init_stream.argtypes = [
        _P,
        _Read,
        _P,
        _P,
        _P,
        _P,
        _Output,
        _P,
        _Error,
        _P,
    ]
    lib.FLAC__stream_decoder_process_until_end_of_stream.argtypes = [_P]
    return lib


def encode(pcm: bytes) -> bytes:
    """Compress a single block of native mono S16_LE into a FLAC stream."""
    count: int = len(pcm) // WIDTH
    if not 0 < count <= FRAMES or len(pcm) != count * WIDTH:
        raise ValueError("Invalid microphone block length")
    lib: Any = _library()
    result: bytearray = bytearray()

    @_Write
    def write(_: int, data: int, size: int, samples: int, frame: int, arg: Any) -> int:
        result.extend(ct.string_at(data, size))
        return 0

    source: array[int] = array("h", pcm)
    if sys.byteorder != "little":
        source.byteswap()
    values: array[int] = array("i", source)
    enc: int = lib.FLAC__stream_encoder_new()
    if not enc:
        raise MemoryError
    try:
        # Level 1 bounds predictor search for 50 independent streams per second
        if not (
            lib.FLAC__stream_encoder_set_compression_level(enc, 1)
            and lib.FLAC__stream_encoder_set_channels(enc, 1)
            and lib.FLAC__stream_encoder_set_bits_per_sample(enc, 16)
            and lib.FLAC__stream_encoder_set_sample_rate(enc, RATE)
            and lib.FLAC__stream_encoder_set_total_samples_estimate(enc, count)
            and lib.FLAC__stream_encoder_init_stream(enc, write, None, None, None, None)
            == 0
            and lib.FLAC__stream_encoder_process_interleaved(
                enc, values.buffer_info()[0], count
            )
            and lib.FLAC__stream_encoder_finish(enc)
        ):
            raise ValueError("Live FLAC encoding failed")
        return bytes(result)
    finally:
        lib.FLAC__stream_encoder_delete(enc)


def decode(flac: bytes, sample_count: int) -> bytes:
    """Validate frame CRCs, native format and sample count, then return S16_LE."""
    if (
        not 0 < sample_count <= FRAMES
        or len(flac) > 4096
        or not flac.startswith(b"fLaC")
    ):
        raise ValueError("Invalid live FLAC envelope")
    lib: Any = _library()
    result: bytes = b""
    offset: int = 0
    damaged: bool = False

    @_Read
    def read(_: int, target: int, size: Any, arg: Any) -> int:
        nonlocal offset
        chunk: bytes = flac[offset : offset + size[0]]
        size[0] = len(chunk)
        if not chunk:
            return 1
        ct.memmove(target, chunk, len(chunk))
        offset += len(chunk)
        return 0

    @_Output
    def output(dec: int, frame: int, channels: Any, arg: Any) -> int:
        nonlocal result
        if (
            result
            or lib.FLAC__stream_decoder_get_channels(dec) != 1
            or lib.FLAC__stream_decoder_get_sample_rate(dec) != RATE
            or lib.FLAC__stream_decoder_get_bits_per_sample(dec) != 16
            or lib.FLAC__stream_decoder_get_blocksize(dec) != sample_count
        ):
            return 1
        values: array[int] = array("i", ct.string_at(channels[0], sample_count * 4))
        samples: array[int] = array("h", values)
        if sys.byteorder != "little":
            samples.byteswap()
        result = samples.tobytes()
        return 0

    @_Error
    def error(_: int, status: int, arg: Any) -> None:
        nonlocal damaged
        damaged = True

    dec: int = lib.FLAC__stream_decoder_new()
    if not dec:
        raise MemoryError
    try:
        if (
            lib.FLAC__stream_decoder_init_stream(
                dec, read, None, None, None, None, output, None, error, None
            )
            != 0
            or not lib.FLAC__stream_decoder_process_until_end_of_stream(dec)
            or not lib.FLAC__stream_decoder_finish(dec)
            or damaged
            or len(result) != sample_count * WIDTH
        ):
            raise ValueError("Invalid microphone FLAC stream")
        return result
    finally:
        lib.FLAC__stream_decoder_delete(dec)
