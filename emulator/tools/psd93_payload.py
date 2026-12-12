#!/usr/bin/env python3
"""Build raw PSD 9.3 payload bytes for emulator tests (no disk header)."""
import struct

# HALT extension word; keep in sync with cpu_extension_word() in src/cpu.c.
def halt_word():
    return ((0xFE >> 1 & 0x7F) << 25) | (3 << 23) | (0 << 21) | (1 << 18)


CODE_OFFSET = 0x20
SSR_RAM = 1 << 30
LST_REGION_BASE = 0x01000000
LST_IDENTITY_SEGMENTS = 64
STBR_LIMIT_MASK = 0x0FFFFFFC
STBR_BASE_MASK = 0x1FFFFF8  # bits 3-28: double-word-aligned byte address


def build_payload(real=False):
    """Return 64 real words in big-endian byte order, optionally real-addressed."""
    words = [0] * 64
    words[CODE_OFFSET // 4] = halt_word()
    words[32] = 0x00003000
    words[33] = (1 << 18) | (0xFF << 8) | 1
    words[34] = CODE_OFFSET
    words[35] = SSR_RAM if real else 0
    words[36] = 0x00003000
    if not real:
        limit = ((LST_IDENTITY_SEGMENTS - 1) << 18) & STBR_LIMIT_MASK
        base = LST_REGION_BASE & STBR_BASE_MASK
        words[48:52] = [limit, base, limit, base]
    return b''.join(struct.pack('>I', word) for word in words)
