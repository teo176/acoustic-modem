#!/usr/bin/env python3
"""Acoustic modem WAV uretici (karttaki modem.c ile ayni format)."""
import argparse
import wave
import numpy as np

FS = 48000
F0, F1 = 1200.0, 2200.0          # modem.h ile ayni olmali
PREAMBLE = [0xAA] * 4
SYNC = [0x2D, 0xD4]


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def ham_enc(n: int) -> int:
    d1, d2, d3, d4 = n & 1, (n >> 1) & 1, (n >> 2) & 1, (n >> 3) & 1
    p1, p2, p3 = d1 ^ d2 ^ d4, d1 ^ d3 ^ d4, d2 ^ d3 ^ d4
    c = p1 | (p2 << 1) | (d1 << 2) | (p3 << 3) | (d2 << 4) | (d3 << 5) | (d4 << 6)
    if bin(c).count("1") & 1:
        c |= 0x80
    return c


def interleave8(cw):
    out = [0] * 8
    for i in range(8):
        for j in range(8):
            out[i] |= ((cw[j] >> i) & 1) << (7 - j)
    return out


def build_packet(msg: bytes) -> bytes:
    if not 1 <= len(msg) <= 48:
        raise ValueError("Mesaj 1..48 bayt olmali")
    body = bytes([len(msg)]) + msg
    crc = crc16_ccitt(body)
    raw = body + bytes([crc >> 8, crc & 0xFF])
    raw += bytes((-len(raw)) % 4)                    # 4 bayta tamamla
    coded = []
    for b in range(0, len(raw), 4):
        cw = []
        for by in raw[b:b + 4]:
            cw += [ham_enc(by >> 4), ham_enc(by & 0x0F)]
        coded += interleave8(cw)
    return bytes(PREAMBLE + SYNC) + bytes(coded)


def modulate(pkt: bytes, baud: int, volume: float) -> np.ndarray:
    bits = np.unpackbits(np.frombuffer(pkt, dtype=np.uint8))   # MSB ilk
    spb = FS // baud
    freqs = np.repeat(np.where(bits == 1, F1, F0), spb)
    phase = 2.0 * np.pi * np.cumsum(freqs) / FS                # surekli faz (CPFSK)
    sig = np.sin(phase)
    ramp = int(0.005 * FS)                                     # 5 ms yumusak acilis/kapanis
    env = np.ones_like(sig)
    env[:ramp] = np.linspace(0, 1, ramp)
    env[-ramp:] = np.linspace(1, 0, ramp)
    return sig * env * volume


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("message")
    ap.add_argument("-o", "--out", default="modem.wav")
    ap.add_argument("--baud", type=int, default=50, help="karttaki MODEM_BAUD ile ayni")
    ap.add_argument("--volume", type=float, default=0.8, help="0..1")
    ap.add_argument("--repeat", type=int, default=3, help="mesaj kac kez calinsin")
    ap.add_argument("--gap", type=float, default=2.0, help="tekrarlar arasi sessizlik (sn)")
    args = ap.parse_args()

    pkt = build_packet(args.message.encode("ascii"))
    burst = modulate(pkt, args.baud, args.volume)
    gap = np.zeros(int(args.gap * FS))

    parts = [gap]
    for _ in range(args.repeat):
        parts += [burst, gap]
    audio = np.concatenate(parts)

    pcm = (audio * 32767).astype("<i2")
    with wave.open(args.out, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(FS)
        w.writeframes(pcm.tobytes())

    print(f"Paket: {pkt.hex(' ').upper()}")
    print(f"{args.out}: {len(audio)/FS:.1f} sn, {args.repeat} tekrar")


if __name__ == "__main__":
    main()