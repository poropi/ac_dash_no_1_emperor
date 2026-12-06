"""試聴用: FMOD の engine_ext / engine_int の鳴り方を Mac でまねて、回転を上げ下げした WAV を作り、回転数ごとの高さと音量を測る。

まねる所（tools/fmod_build.py の event と同じ配置）:
  - 各サンプルは rpms 軸の layout() の区間で鳴り、隣どうしは幾何平均を中心に ±10% で交差する。
  - 速さ（autopitch）= 回転数 ÷ 自然回転数（samples.md の測り直しの値）。サンプルはループして読む。
  - load / coast は throttle で入れ替わる（load は踏むと出て、coast は離すと出る）。
まねられない所（近似）: FMOD の交差の曲線（curveShape ±0.2547）と throttle の音量曲線の正確な形は分からないので、
交差は等パワー（sin / cos）、throttle は 0.05〜0.85 の間の等パワーにした。3D の距離・向き、ミキサーの音量、AC の他の音は入れない。

出力: design/sound/audition/sweep_ext.wav・sweep_int.wav（git に入れない）。走り方: アイドル 1.5 秒 → 6 秒で 9,000 rpm へ
（踏んだまま）→ 9,000 rpm で 1 秒 → 離して 6 秒で 1,200 rpm へ → アイドル 1.5 秒。
"""
import sys
from pathlib import Path

import numpy as np
from scipy.io import wavfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "tools"))
import fmod_build  # noqa: E402

SR = 48000
ENGINE = HERE.parent / "engine"
OUT = HERE.parent / "audition"
RPM_PER_HZ = 40   # 3 気筒（build_samples.py と同じ。測るときの目安にだけ使う）


def drive():
    segs = [(1.5, 1200, 1200, 1.0), (6.0, 1200, 9000, 1.0), (1.0, 9000, 9000, 1.0), (6.0, 9000, 1200, 0.0), (1.5, 1200, 1200, 0.0)]
    rpm, thr = [], []
    for sec, a, b, t in segs:
        n = int(sec * SR)
        rpm.append(np.exp(np.linspace(np.log(a), np.log(b), n, endpoint=False)))
        thr.append(np.full(n, t))
    thr = np.concatenate(thr)
    thr[:int(1.5 * SR)] = 0.0   # アイドルは離した状態
    return np.concatenate(rpm), thr


def gains(rpm, spec):
    g = np.where((rpm >= spec["start"]) & (rpm < spec["start"] + spec["length"]), 1.0, 0.0)
    if spec["fade_in"]:
        a, b = spec["fade_in"]
        k = (rpm >= a) & (rpm < b)
        g[k] = np.sin(np.pi / 2 * (rpm[k] - a) / (b - a))
    if spec["fade_out"]:
        a, b = spec["fade_out"]
        k = (rpm >= a) & (rpm < b)
        g[k] = np.cos(np.pi / 2 * (rpm[k] - a) / (b - a))
    return g


def render(view, rpm, thr, natural):
    out = np.zeros(len(rpm))
    u = np.clip((thr - 0.05) / 0.8, 0, 1)
    track_gain = {"load": np.sin(np.pi / 2 * u), "coast": np.cos(np.pi / 2 * u)}
    for kind in ("load", "coast"):
        files = sorted(n for n in natural if n.startswith("engine_%s_%s_" % (view, kind)))
        lay = fmod_build.layout([natural[n] for n in files], fmod_build.RPM_MAX)
        for name, spec in zip(files, lay):
            _, pcm = wavfile.read(ENGINE / (name + ".wav"))
            x = pcm.astype(float) / 32768
            pos = np.cumsum(rpm / spec["root"]) % len(x)
            i = pos.astype(int)
            frac = pos - i
            y = x[i] * (1 - frac) + x[(i + 1) % len(x)] * frac
            out += y * gains(rpm, spec) * track_gain[kind]
    return out


def measure(y, rpm, thr, step=0.25, win=0.25):
    rows = []
    n = int(win * SR)
    for s in range(0, len(y) - n, int(step * SR)):
        seg = y[s:s + n]
        r = float(np.mean(rpm[s:s + n]))
        f = r / RPM_PER_HZ
        nf = 1 << 18
        sp = np.abs(np.fft.rfft(seg * np.hanning(n), nf))
        fr = np.fft.rfftfreq(nf, 1 / SR)
        k = (fr > f * 0.85) & (fr < f * 1.15)
        rows.append((s / SR + win / 2, r, float(fr[k][np.argmax(sp[k])]), 20 * np.log10(np.sqrt(np.mean(seg ** 2))), float(np.mean(thr[s:s + n]))))
    return rows


def main():
    OUT.mkdir(exist_ok=True)
    natural = fmod_build.natural_rpms((HERE.parent / "samples.md").read_text(encoding="utf8"))
    rpm, thr = drive()
    for view in ("ext", "int"):
        y = render(view, rpm, thr, natural)
        assert np.max(np.abs(y)) < 0.999
        path = OUT / ("sweep_%s.wav" % view)
        wavfile.write(path, SR, np.rint(y * 32767).astype("<i2"))
        rows = measure(y, rpm, thr)
        print("#", path.relative_to(ROOT), "%.1f 秒" % (len(y) / SR))
        print("時刻s  rpm   予想Hz  測定Hz  ずれ%%  RMS dBFS  throttle")
        for t, r, f, lv, th in rows[::2]:
            print("%5.2f %5.0f %7.1f %7.1f %+6.2f %8.2f %5.2f" % (t, r, r / RPM_PER_HZ, f, (f / (r / RPM_PER_HZ) - 1) * 100, lv, th))
        # 交差の所の音量: 上げの区間（1.5〜7.5 秒）で、1 秒の移動中央値からのずれの最大（交差での落ち込み・盛り上がりを見る）
        up = [(t, r, lv) for t, r, f, lv, th in rows if 1.6 < t < 7.4]
        lv = np.array([v for _, _, v in up])
        med = np.array([np.median(lv[max(0, i - 2):i + 3]) for i in range(len(lv))])
        i = int(np.argmax(np.abs(lv - med)))
        print("上げの区間: 0.25 秒ごとの RMS の、前後 1 秒の中央値からのずれの最大 %+.2f dB（%.0f rpm）" % ((lv - med)[i], up[i][1]))


if __name__ == "__main__":
    main()
