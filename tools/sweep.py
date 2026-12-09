#!/usr/bin/env python3
"""Otomatik olcum: ses seviyesini kademeli dusurur, basari oranini CSV + grafik yapar."""
import argparse
import csv
import re
import time

import numpy as np
import serial
import sounddevice as sd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from make_wav import build_packet, modulate, FS

STAT_RE = re.compile(r"STAT: sync (\d+), OK (\d+), CRC hata (\d+)")
FIX_RE = re.compile(r"RX OK .*duzeltilen (\d+)")


def send(ser, cmd):
    ser.write((cmd + "\r").encode())


def drain(ser, secs):
    """secs saniye boyunca gelen her seyi oku."""
    end = time.time() + secs
    buf = b""
    while time.time() < end:
        buf += ser.read(ser.in_waiting or 1)
    return buf.decode(errors="ignore")


def get_stat(ser):
    send(ser, "stat")
    text = drain(ser, 1.0)
    m = STAT_RE.findall(text)
    return tuple(map(int, m[-1])) if m else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", help="ornek: COM3")
    ap.add_argument("--msg", default="merhaba")
    ap.add_argument("--n", type=int, default=30, help="seviye basina paket")
    ap.add_argument("--baud", type=int, default=100)
    ap.add_argument("--levels", default="0,-6,-12,-18,-24,-30",
                    help="dB, 0 = referans seviye")
    ap.add_argument("--ref", type=float, default=0.8, help="0 dB genlik (0..1)")
    ap.add_argument("--gap", type=float, default=3.0)
    ap.add_argument("--out", default="sweep")
    args = ap.parse_args()

    levels = [float(x) for x in args.levels.split(",")]
    pkt = build_packet(args.msg.encode("ascii"))
    gap = np.zeros(int(args.gap * FS))

    ser = serial.Serial(args.port, 115200, timeout=0.05)
    time.sleep(0.5)
    send(ser, "mic")
    drain(ser, 0.5)

    rows = []
    for db in levels:
        vol = args.ref * 10 ** (db / 20.0)
        burst = modulate(pkt, args.baud, vol)
        parts = [gap]
        for _ in range(args.n):
            parts += [burst, gap]
        audio = np.concatenate(parts).astype(np.float32)

        send(ser, "clr")
        drain(ser, 0.5)
        ser.reset_input_buffer()

        print(f"[{db:+.0f} dB] {len(audio)/FS:.0f} sn caliniyor...")
        sd.play(audio, FS, blocking=True)
        rx_text = drain(ser, 3.0)

        st = get_stat(ser)
        if st is None:
            print("  stat okunamadi, atlandi")
            continue
        sync, ok, crc = st
        fixed = sum(int(x) for x in FIX_RE.findall(rx_text))
        pct = 100.0 * ok / args.n
        rows.append((db, args.n, sync, ok, crc, fixed, pct))
        print(f"  sync {sync}, OK {ok}/{args.n} (%{pct:.0f}), CRC hata {crc}, duzeltilen bit {fixed}")

    with open(args.out + ".csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["db", "paket", "sync", "ok", "crc_hata", "duzeltilen_bit", "basari_yuzde"])
        w.writerows(rows)

    if rows:
        d = [r[0] for r in rows]
        p = [r[6] for r in rows]
        fig, ax = plt.subplots(figsize=(7, 4))
        ax.plot(d, p, "o-")
        for r in rows:
            ax.annotate(f"{r[3]}/{r[1]}", (r[0], r[6]), textcoords="offset points",
                        xytext=(0, 8), ha="center", fontsize=8)
        ax.set_xlabel("Sinyal seviyesi (dB, 0 = referans)")
        ax.set_ylabel("Cozulen paket (%)")
        ax.set_ylim(0, 105)
        ax.invert_xaxis()
        ax.grid(True, alpha=0.3)
        ax.set_title(f"Akustik modem, {args.baud} baud, {args.n} paket/seviye")
        fig.tight_layout()
        fig.savefig(args.out + ".png", dpi=150)
        print(f"Kaydedildi: {args.out}.csv, {args.out}.png")

    ser.close()


if __name__ == "__main__":
    main()