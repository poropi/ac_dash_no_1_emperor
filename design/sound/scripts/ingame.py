"""試走の録音（tools/ac/record.sh）と試走の記録（log-<tag>.csv）を合わせ、回転数ごとに鳴っている音の高さと音量を測る。

使い方: python3 -B design/sound/scripts/ingame.py <録音.wav> <log-<tag>.csv> [出力フォルダ]
  1. 録音の時刻と試走の時刻の差は、録音から測った燃焼の周波数の流れと、CSV の rpm ÷ 40（3 気筒）の流れが最もよく重なる差にする
     （録音には時計の印が無く、CSV の t はゲームの中の秒なので）。
  2. 合わせた後、0.1 秒ごとに「CSV の rpm から予想した燃焼の周波数」の ±12% の中で一番強い線を測り、予想との比と RMS を出す。
  3. 視点はカメラと車の距離で分ける（1.5 m 未満 = 運転席 = engine_int、それ以外 = 車外 = engine_ext）。
     負荷は CSV の gas（0.5 以上 = load、未満 = coast）。
  4. 視点ごとに、録音の区間を WAV に切り出す（試聴用）。
"""
import csv
import math
import sys
from pathlib import Path

import numpy as np
from scipy import signal
from scipy.io import wavfile

RPM_PER_HZ = 40
COCKPIT_M = 1.5


def load_csv(path):
    rows = [r for r in csv.DictReader(open(path)) if not r["t"].startswith("err")]
    t = np.array([float(r["t"]) for r in rows])
    rpm = np.array([float(r["rpm"]) for r in rows])
    gas = np.array([float(r["gas"]) for r in rows])
    cam = np.array([math.dist([float(r[k]) for k in ("cam_x", "cam_y", "cam_z")], [float(r[k]) for k in ("x", "y", "z")]) for r in rows])
    return t, rpm, gas, cam


def blind_track(x, sr, hop=0.1, win=0.2):
    """録音だけから燃焼の周波数を追う（倍音の和が最大の f、25〜260 Hz）。"""
    n, nf = int(win * sr), 1 << 15
    fr = np.fft.rfftfreq(nf, 1 / sr)
    cands = np.arange(25, 260, 0.25)
    out = []
    for s in range(0, len(x) - n, int(hop * sr)):
        sp = np.abs(np.fft.rfft(x[s:s + n] * np.hanning(n), nf))
        L = np.log1p(sp / (np.median(sp) + 1e-12))
        sc = sum(0.8 ** k * np.interp(cands * k, fr, L) for k in range(1, 6))
        out.append(cands[np.argmax(sc)])
    return np.array(out)


def find_offset(track, hop, t, rpm):
    """録音の時刻 = CSV の t + offset。CSV の rpm/40 と録音の追跡が ±3% で合う割合が最大の offset。"""
    rt = np.arange(len(track)) * hop + 0.1
    best = (-1, 0.0)
    for off in np.arange(0, rt[-1] - t[-1], 0.1):
        exp = np.interp(t + off, rt, track)
        frac = np.mean(np.abs(exp / (rpm / RPM_PER_HZ) - 1) < 0.03)
        if frac > best[0]:
            best = (frac, off)
    # 0.1 秒刻みの最良の周りを 0.01 秒で詰める
    frac0, off0 = best
    for off in np.arange(off0 - 0.1, off0 + 0.1, 0.01):
        exp = np.interp(t + off, rt, track)
        frac = np.mean(np.abs(exp / (rpm / RPM_PER_HZ) - 1) < 0.03)
        if frac > best[0]:
            best = (frac, off)
    return best


def measure(x, sr, t, rpm, off, win=0.2):
    n, nf = int(win * sr), 1 << 16
    fr = np.fft.rfftfreq(nf, 1 / sr)
    res = []
    for ti, r in zip(t, rpm):
        s = int((ti + off - win / 2) * sr)
        if s < 0 or s + n > len(x):
            res.append((np.nan, np.nan))
            continue
        seg = x[s:s + n]
        sp = np.abs(np.fft.rfft(seg * np.hanning(n), nf))
        f = r / RPM_PER_HZ
        k = (fr > f * 0.88) & (fr < f * 1.12)
        res.append((fr[k][np.argmax(sp[k])], 20 * np.log10(np.sqrt(np.mean(seg ** 2)) + 1e-12)))
    return np.array(res)


def main():
    wav, csvp = Path(sys.argv[1]), Path(sys.argv[2])
    out = Path(sys.argv[3]) if len(sys.argv) > 3 else wav.parent
    sr, x = wavfile.read(wav)
    x = x.astype(float)
    t, rpm, gas, cam = load_csv(csvp)
    hop = 0.1
    track = blind_track(x, sr, hop)
    frac, off = find_offset(track, hop, t, rpm)
    print("時刻合わせ: 録音の秒 = CSV の t + %.2f（録音から追った周波数が rpm/40 の ±3%% に入る割合 %.1f%%）" % (off, frac * 100))
    m = measure(x, sr, t, rpm, off)
    f_meas, level = m[:, 0], m[:, 1]
    ratio = f_meas / (rpm / RPM_PER_HZ)
    view = np.where(cam < COCKPIT_M, "int", "ext")
    load = np.where(gas >= 0.5, "load", "coast")
    print("\n視点 負荷   rpm の帯      件数  測った÷予想（中央値・10〜90%）  RMS dBFS（中央値）")
    edges = [1100, 1500, 2100, 2900, 4000, 5600, 7400, 8600, 9100]
    for v in ("ext", "int"):
        for l in ("load", "coast"):
            for a, b in zip(edges, edges[1:]):
                k = (view == v) & (load == l) & (rpm >= a) & (rpm < b) & np.isfinite(ratio)
                if k.sum() < 3:
                    continue
                q = np.percentile(ratio[k], [10, 50, 90])
                print("%s  %-5s %5d–%-5d %5d  %.4f（%.4f〜%.4f）  %7.2f" % (v, l, a, b, k.sum(), q[1], q[0], q[2], np.median(level[k])))
    # 視点ごとの試聴用の切り出し（その視点が続いた一番長い区間）
    for v in ("ext", "int"):
        k = view == v
        best, cur, start = (0, 0, 0), 0, 0
        for i, on in enumerate(k):
            if on:
                if cur == 0:
                    start = i
                cur += 1
                if cur > best[0]:
                    best = (cur, start, i)
            else:
                cur = 0
        if best[0] < 10:
            continue
        a, b = t[best[1]] + off, t[best[2]] + off
        clip = x[int(a * sr):int(b * sr)]
        clip = clip / max(1e-9, np.max(np.abs(clip))) * 0.9
        p = out / ("ingame_%s.wav" % v)
        wavfile.write(p, sr, np.rint(clip * 32767).astype("<i2"))
        print("%s: %s（CSV の t %.1f〜%.1f 秒、rpm %.0f〜%.0f、ピークを -0.9 dBFS に揃えた）" % (v, p, t[best[1]], t[best[2]], rpm[best[1]:best[2] + 1].min(), rpm[best[1]:best[2] + 1].max()))
    np.savetxt(out / "ingame_measure.csv", np.c_[t, rpm, gas, cam, f_meas, ratio, level], delimiter=",",
               header="t,rpm,gas,cam_dist,f_meas,ratio,rms_dbfs", comments="", fmt="%.4f")


if __name__ == "__main__":
    main()
