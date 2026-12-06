"""ダッシュ１号エンペラーの FMOD 用 WAV を原録音から作り、書き出した PCM を検査する。

出典: 神奈中バス MOD の design/sound/scripts/build_samples.py（4 気筒のバス用）。この車は 3 気筒（4 ストローク）なので、
燃焼の基本周波数 f [Hz] と回転数の関係は rpm = 40 × f（1 回転に 1.5 回燃焼）。この係数は RPM_PER_HZ の 1 か所だけに置く。
"""
from dataclasses import dataclass
from pathlib import Path
import subprocess

import numpy as np
from scipy import signal
from scipy.io import wavfile

OUT = Path(__file__).resolve().parents[1]
SRC = OUT.parents[1] / 'refs' / 'sound_src'
SR = 48000
LENGTH = SR * 3
RPM_PER_HZ = 40                      # 3 気筒 4 ストローク: 燃焼の基本周波数 f [Hz] × 40 = rpm
RPMS = (1200, 1700, 2400, 3400, 4800, 6600, 9000)   # アイドル〜リミッター。隣どうしの比 1.36〜1.42
ENGINE = OUT / 'engine'
CHECK = OUT / 'loopcheck'
SOURCE = 163936                      # Pixabay「Mt9」（Yamaha MT-09 の走行の録音、3 気筒）

# 素材の区間: 名前, 開始秒, 長さ秒, 燃焼の基本周波数の目安 Hz。区間は録音の中で回転が最も一定の 2.4 秒（design/sound/samples.md）
BEDS = [('S1', 208.9, 2.4, 60.52), ('S2', 22.3, 2.4, 82.61), ('S2b', 4.9, 2.4, 95.46),
        ('S3', 136.6, 2.4, 117.68), ('S4', 401.6, 2.4, 145.39), ('S5', 390.7, 2.4, 161.29)]
# 回転数ごとに混ぜる 2 区間と振幅の割合（等 RMS にしてから混ぜる）。どの WAV も 2 区間の合成にする
MIX = {1200: (('S1', .75), ('S2', .25)), 1700: (('S1', .70), ('S2', .30)), 2400: (('S1', .65), ('S2', .35)),
       3400: (('S2', .50), ('S2b', .50)), 4800: (('S3', .70), ('S4', .30)), 6600: (('S5', .70), ('S4', .30)),
       9000: (('S5', .75), ('S4', .25))}


def firing_hz(rpm):
    return rpm / RPM_PER_HZ


def decode(source, start, end):
    buf = subprocess.check_output([
        'ffmpeg', '-nostdin', '-v', 'error', '-i', str(SRC / f'{source}.mp3'),
        '-af', f'aresample={SR},atrim=start_sample={round(start*SR)}:end_sample={round(end*SR)}',
        '-ac', '1', '-f', 'f32le', '-'])
    return np.frombuffer(buf, '<f4').astype(float)


def rms(x):
    return np.sqrt(np.mean(np.square(x.astype(float))))


def db(x):
    return 20 * np.log10(np.maximum(x, 1e-12))


def unit(x):
    return x / rms(x)


def overlap_head(x, length, overlap):
    # 先頭を「末尾のすぐ次の波形」から始め、内部で元の先頭へ戻す。
    weight = (1 - np.cos(np.linspace(0, np.pi, overlap))) / 2
    out = x[:length].copy()
    out[:overlap] = x[length:length+overlap]*(1-weight) + x[:overlap]*weight
    return out


def strongest_line(x, expected):
    # 予測位置の近傍でピークを実測する。局所雑音床との比も返す。
    nfft = 2 ** (len(x).bit_length() + 1)
    spec = abs(np.fft.rfft((x-x.mean())*np.hanning(len(x)), nfft))
    step = SR / nfft
    radius = max(1., expected*.025)
    left = round((expected-radius)/step)
    peak = left + np.argmax(spec[left:round((expected+radius)/step)+1])
    floor = np.r_[spec[round((expected-3*radius)/step):left],
                  spec[round((expected+radius)/step):round((expected+3*radius)/step)]]
    return peak*step, db(spec[peak]/np.median(floor))


def half_orders(x, f):
    """燃焼の基本周波数 f の 1/3 刻み（半次）の線が床からどれだけ出ているか（m = 1..6 の dB）。3 気筒なら m = 3, 6 が強い。"""
    return [strongest_line(x, f*m/3)[1] for m in range(1, 7)]


@dataclass
class Bed:
    name: str
    start: float
    end: float
    cycles: int
    audio: np.ndarray
    peaks: list
    halves: list

    @property
    def frequency(self):
        return self.cycles * SR / len(self.audio)

    def at(self, f):
        cycle_length = round(self.cycles * SR / f)
        period = signal.resample(self.audio, cycle_length)
        # 燃焼次数の位相を合わせ、混合時の低域の打ち消しを抑える。
        t = np.arange(len(period))
        phase = np.angle(np.sum(period*np.exp(-2j*np.pi*self.cycles*t/len(period))))
        period = np.roll(period, round(phase*SR/(2*np.pi*f)))
        overlap = round(5*SR/f)
        return unit(overlap_head(np.resize(period, LENGTH+overlap), LENGTH, overlap))


def bed(name, start, seconds, approx_hz):
    raw = decode(SOURCE, start, start + seconds + .2)
    overlap = round(4 * SR / approx_hz)
    cycles = int((seconds - 4 / approx_hz) * approx_hz)
    nominal = round(cycles * SR / approx_hz)
    # 低域の周期とアタックの位置が合う一周分を探す。
    pad = round(SR/approx_hz*.48)
    window = np.hanning(overlap)
    lo, hi = nominal-pad, nominal+pad
    test = raw[lo:hi+overlap]
    ref = raw[:overlap]
    corr = signal.correlate(test, ref*window, mode='valid', method='fft')
    energy = signal.correlate(test**2, window, mode='valid', method='fft')
    length = lo + np.argmax(corr / np.sqrt(np.maximum(1e-12, energy)))
    cut = raw[:length+overlap]
    peaks = [strongest_line(cut, approx_hz*h)[0] for h in (1, 2, 3)]
    return Bed(name, start, start+len(cut)/SR, cycles, overlap_head(cut, length, overlap), peaks,
               half_orders(cut, approx_hz))


def eq(x, hp, lp, shelf=0, cabin=False):
    # 周波数領域で循環 EQ を適用し、ゼロ詰めによるフィルター端の過渡を避ける。
    f = np.fft.rfftfreq(len(x), 1/SR)
    curve = (f**2/np.sqrt(f**4+hp**4)) / np.sqrt(1+(f/lp)**4)
    curve *= 10**((shelf*f**2/(f**2+1000**2))/20)
    if cabin:
        # 運転席のすぐ後ろのエンジン: 床と座面に伝わる 60–250 Hz を持ち上げる
        curve *= 1 + .45*np.exp(-.5*(np.log2(np.maximum(f, 1)/130)/.7)**2)
    return np.fft.irfft(np.fft.rfft(x)*curve, n=len(x))


EQS = {('ext', 'load'): (20, 9000, 1.5), ('ext', 'coast'): (25, 4500, -4.5),
       ('int', 'load'): (20, 2600, -1.5), ('int', 'coast'): (25, 1400, -7.5)}


def make_engine(beds, index):
    rpm = RPMS[index]
    parts = MIX[rpm]
    layers = [(beds[n].at(firing_hz(rpm)), w) for n, w in parts]
    result = {}
    for mode in ('load', 'coast'):
        load = mode == 'load'
        base = sum(w*x for x, w in layers)
        for view in ('ext', 'int'):
            cabin = view == 'int'
            hp, lp, shelf = EQS[view, mode]
            y = unit(eq(base, hp, lp, shelf, cabin))
            level = (-19 if load else -22.5) + .5*index - int(cabin)
            result[view, mode] = (y*10**(level/20), parts, hp, lp, shelf)
    return result


def align_seams(result):
    # 同回転の4本を一緒に回して、アクセル開度や視点の切替の位相関係を保つ。
    waves = np.array([v[0] for v in result.values()])
    candidates = np.arange(SR//4, SR)
    step = abs(waves[:, candidates]-waves[:, candidates-1])
    seam = candidates[np.argmin(np.max(step, axis=0))]
    return {k: (np.roll(v[0], -seam), *v[1:]) for k, v in result.items()}


def smooth_adjacent(sets):
    # 同じ燃焼次数で帯域の強さを比べ、隣り合う層を広帯域 EQ でなじませる。
    orders = 2**np.arange(-1.5, 7.51, .25)
    pitch_axis = np.log2(np.array(RPMS)/RPMS[0])
    for key in sets[0]:
        envelopes = []
        for rpm, layers in zip(RPMS, sets):
            freq, power = signal.welch(layers[key][0], fs=SR, nperseg=32768)
            centers = orders*firing_hz(rpm)
            env = [power[(freq >= c*2**(-.42)) & (freq < c*2**.42)].sum() for c in centers]
            envelopes.append(10*np.log10(np.maximum(env, 1e-15)))
        slope, _ = np.polyfit(pitch_axis, envelopes, 1)
        slope = np.clip(slope, -5, 5)
        for i, (rpm, layers) in enumerate(zip(RPMS, sets)):
            wave, *settings = layers[key]
            target = np.mean(envelopes, axis=0) + slope*(pitch_axis[i]-pitch_axis.mean())
            correction = np.clip(target-envelopes[i], -7, 7)
            freq = np.fft.rfftfreq(len(wave), 1/SR)
            relative = np.log2(np.maximum(freq, 1)/firing_hz(rpm))
            gain = 10**(np.interp(relative, np.log2(orders), correction)/20)
            shaped = np.fft.irfft(np.fft.rfft(wave)*gain, n=len(wave))
            layers[key] = (unit(shaped)*rms(wave), *settings)


def save(path, x):
    assert np.max(abs(x)) < .999, f'波形の飽和 {path}'
    wavfile.write(path, SR, np.rint(x*32768).astype('<i2'))
    rate, data = wavfile.read(path)
    assert rate == SR and data.dtype == np.int16 and data.ndim == 1
    return data


def loop_stats(path, pcm):
    check = CHECK / f'loopcheck_{path.name}'
    wavfile.write(check, SR, np.tile(pcm, 3))
    rate, triple = wavfile.read(check)
    assert rate == SR and triple.dtype == np.int16
    assert np.array_equal(triple.reshape(3, -1), np.broadcast_to(pcm, (3, len(pcm))))
    data = triple.astype(int)
    width = round(.020*SR)
    results = []
    for cut in (len(pcm), 2*len(pcm)):
        left, right = data[cut-width:cut], data[cut:cut+width]
        jump = abs(right[0]-left[-1])
        local = np.abs(np.diff(np.r_[left, right]))
        assert jump <= np.percentile(local, 95)
        results.append((jump, max(local), db(rms(left)/32768), db(rms(right)/32768)))
    assert results[0] == results[1]
    # ファイルの中の継ぎ目（区間を敷き詰めた所）も含め、1 サンプルの段差の最大を、全体の 99.9 パーセンタイルと比べる
    steps = np.abs(np.diff(data[:len(pcm)+1]))
    return results[0] + (int(steps.max()), float(steps.max()/np.percentile(steps, 99.9)))


def bands(x, ratio):
    # FMOD が両素材を幾何平均回転に移調した場合のオクターブ帯域 RMS。
    f, power = signal.welch(x.astype(float), fs=SR, nperseg=32768)
    return np.array([10*np.log10(power[(f*ratio >= lo) & (f*ratio < lo*2)].sum()+1e-20)
                     for lo in (40, 80, 160, 320, 640, 1280)])


def main():
    for directory in (ENGINE, CHECK):
        directory.mkdir(exist_ok=True)
    beds = {n: bed(n, a, s, f) for n, a, s, f in BEDS}
    source_rows = []
    for b in beds.values():
        peaks = ' / '.join(f'{p:.2f}' for p in b.peaks)
        halves = ' / '.join(f'{h:+.0f}' for h in b.halves)
        source_rows.append(f'| {b.name} | {SOURCE} | {b.start:.4f}–{b.end:.4f} | {peaks} | {halves} | '
                           f'{b.frequency:.3f} | {b.frequency*RPM_PER_HZ:.0f} |')
    rows, checks, comparisons = [], [], []
    previous = {}
    rendered = [make_engine(beds, i) for i in range(len(RPMS))]
    smooth_adjacent(rendered)
    for rpm, layers in zip(RPMS, rendered):
        for (view, mode), (x, parts, hp, lp, shelf) in align_seams(layers).items():
            p = ENGINE / f'engine_{view}_{mode}_{rpm:04d}.wav'
            pcm = save(p, x)
            jump, maximum, pre, post, inner, inner_ratio = loop_stats(p, pcm)
            measurements = [strongest_line(pcm.astype(float), firing_hz(rpm)*h) for h in (1, 2, 3)]
            valid = [peak/h for h, (peak, snr) in enumerate(measurements, 1) if snr >= 8]
            assert len(valid) >= 2, (p, measurements)
            est = np.median(valid)*RPM_PER_HZ
            assert abs(est/rpm-1) < .02
            sources = '；'.join(f'{n} {beds[n].start:.4f}–{beds[n].end:.4f}' for n, _ in parts)
            ratios = ' / '.join(f'{firing_hz(rpm)/beds[n].frequency:.4f}' for n, _ in parts)
            weights = ' / '.join(f'{w:.2f}' for _, w in parts)
            peaks = ' / '.join(f'{f:.2f}' if snr >= 8 else '—' for f, snr in measurements)
            rows.append(f'| [{p.stem}](engine/{p.name}) | {mode} | {est:.0f} | {peaks} | {sources} | {ratios} | '
                        f'{weights} | {hp} / {lp} / {shelf:+g} | {db(rms(pcm)/32768):.2f} |')
            check = f'loopcheck_{p.name}'
            checks.append(f'| [{check}](loopcheck/{check}) | {jump} | {maximum} | {pre:.2f} | {post:.2f} | '
                          f'{post-pre:+.2f} | {inner} | {inner_ratio:.2f} |')
            key = (view, mode)
            if key in previous:
                old_rpm, old = previous[key]
                ratio = np.sqrt(rpm/old_rpm)
                diffs = bands(pcm, 1/ratio)-bands(old, ratio)
                comparisons.append(f'| {view} / {mode} | {old_rpm}–{rpm} | ' +
                                   ' / '.join(f'{d:+.1f}' for d in diffs)+' |')
            previous[key] = (rpm, pcm)
    speech = Path(__file__).with_name('speech_result.md')
    sections = dict(sources=source_rows, engines=rows, seams=checks, adjacent=comparisons,
                    speech=[speech.read_text(encoding='utf8').strip() if speech.exists() else '未実施（check_speech.py を流す）'])
    template = Path(__file__).with_name('samples_template.md').read_text(encoding='utf8')
    for name, table in sections.items():
        template = template.replace('{{'+name+'}}', '\n'.join(table))
    (OUT/'samples.md').write_text(template, encoding='utf8')


if __name__ == '__main__':
    main()
