import csv
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

rows = {}
for f in ("sweep.csv", "sweep_low.csv"):
    for r in csv.DictReader(open(f)):
        rows[float(r["db"])] = (int(r["ok"]), int(r["paket"]))   # çakışmada ikinci dosya geçerli

d = sorted(rows, reverse=True)
p = [100.0 * rows[x][0] / rows[x][1] for x in d]

fig, ax = plt.subplots(figsize=(7, 4))
ax.plot(d, p, "o-")
ax.axhline(50, color="gray", ls="--", lw=0.8)
ax.set_xlabel("Sinyal seviyesi (dB, 0 = referans)")
ax.set_ylabel("Cozulen paket (%)")
ax.set_ylim(-3, 105)
ax.invert_xaxis()
ax.grid(True, alpha=0.3)
ax.set_title("Akustik modem, 100 baud, Hamming(8,4)")
fig.tight_layout()
fig.savefig("sweep_full.png", dpi=150)
print("sweep_full.png yazildi")