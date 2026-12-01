import sys, numpy as np
BAND, TAPER, SKIP = (3.0, 300.0), 0.2, 300

def baca(path):
    out, esp, kini = [], {}, None
    for s in map(str.strip, open(path, errors="ignore")):
        p = s.split(",")
        if p[0] == "CSV" and len(p) >= 4 and p[2] == "1":
            esp[p[1]] = float(p[3])
        elif p[0] == "RAW_BEGIN":
            h = dict(q.split("=") for q in p[1:] if "=" in q)
            kini = [float(h["fs"]), float(h["lsb_per_g"]), []]
        elif p[0] == "RAW" and kini and len(p) == 5:
            try:
                kini[2].append([int(v) for v in p[2:5]])
            except ValueError:
                pass
        elif p[0] == "RAW_END" and kini:
            out.append((kini[0], kini[1], np.array(kini[2], float), esp))
            esp, kini = {}, None
    return out

def puncak(x, fs, taper=True):                       # sama dengan firmware: buang rata-rata, taper, FFT, interpolasi
    n = len(x); x = x - x.mean(); i0 = int(n * (1 - TAPER)); w = np.ones(n)
    if taper: w[i0:] = 0.5 * (1 + np.cos(np.pi * np.arange(n - i0) / (n - i0)))
    m = np.abs(np.fft.fft(x * w))[: n // 2]; df = fs / n
    k = np.arange(int(np.ceil(BAND[0] / df)), int(np.floor(BAND[1] / df)) + 1)
    kp = k[np.argmax(m[k])]; a, b, c = m[kp - 1], m[kp], m[kp + 1]
    return kp * df, (kp + 0.5 * (a - c) / (a - 2 * b + c)) * df, b

if __name__ == "__main__":                           # python uji.py uji.log diam | fft [f_ref_Hz]
    path, mode = sys.argv[1], sys.argv[2]; ref = float(sys.argv[3]) if len(sys.argv) > 3 else None
    for j, (fs, lsb, d, esp) in enumerate(baca(path), 1):
        if mode == "diam":
            r = (d[SKIP:] / lsb * 1000).std(axis=0)  # RMS (mg) setelah rata-rata dibuang
            print(f"#{j} RMS mg X/Y/Z = {r.round(3)} | 100/RMS_maks = {100 / r.max():.1f}")
        else:
            hs = [puncak(d[:, a], fs) for a in range(3)]; a = int(np.argmax([h[2] for h in hs]))
            nt = puncak(d[:, a], fs, taper=False); s = "XYZ"[a]
            e = f"{100 * (hs[a][1] - ref) / ref:+.2f}%" if ref else "-"
            print(f"#{j} {s} | bin {hs[a][0]:.3f} | interp PC {hs[a][1]:.3f} | ESP32 {esp.get(s, float('nan')):.3f} | "
                  f"tanpa taper {nt[1]:.3f} (rasio amp {hs[a][2] / nt[2]:.2f}) | galat {e}")