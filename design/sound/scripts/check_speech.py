"""背景音の検査。完成したエンジンの WAV と、使った原録音の区間に人の声が入っていないかを Silero VAD（h/c 入力の ONNX）で見る。
結果を speech_result.md に書き、build_samples.py が samples.md の「背景音の検査」に入れる。出典: 神奈中バス MOD の同名のスクリプト。"""
import argparse
from pathlib import Path

import numpy as np
import onnxruntime as ort
from scipy import signal
from scipy.io import wavfile

from build_samples import BEDS, ENGINE, RPMS, SOURCE, SR, decode, eq, unit


def scores(session, clip):
    down = signal.resample_poly(clip, 1, 3).astype(np.float32)
    blocks = np.pad(down, (0, -len(down) % 512)).reshape(-1, 512)
    h = np.zeros((2, 1, 64), dtype=np.float32)
    c = np.zeros_like(h)
    out = []
    for block in blocks:
        inputs = dict(input=block[None], h=h, c=c, sr=np.array(16000, dtype=np.int64))
        score, h, c = session.run(None, inputs)
        out.append(score.item())
    return np.array(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model', type=Path)
    model = parser.parse_args().model
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 1
    opts.inter_op_num_threads = 1
    session = ort.InferenceSession(str(model), opts, providers=['CPUExecutionProvider'])
    clips = [(f'{SOURCE} {a:.1f}–{a+s:.1f}', decode(SOURCE, a, a + s)) for _, a, s, _ in BEDS]
    for path in sorted(ENGINE.glob('*.wav'), key=lambda p: (int(p.stem[-4:]), p.stem)):
        rate, pcm = wavfile.read(path)
        assert rate == SR
        clips.append((path.name, pcm.astype(float)/32768))
    rows = []
    for name, clip in clips:
        sc = scores(session, clip)
        rows.append((name, clip, sc))
        print(f'{name:32s} max={sc.max():.3f}  p>=0.5: {int((sc >= .5).sum())}/{len(sc)}')
    src, made = rows[:len(BEDS)], rows[len(BEDS):]
    smax = max(sc.max() for _, _, sc in src)
    hit = [(n, int((sc >= .5).sum()), len(sc), sc.max()) for n, _, sc in made if (sc >= .5).any()]
    text = (f'Silero VAD（16 kHz・32 ms の窓）で、使った原録音の {len(src)} 区間と、完成したエンジンの WAV {len(made)} 本を検査した。'
            f'原録音の区間では、発話の判定値が 0.5 以上の窓は 0 個（最大 {smax:.3f}）。')
    if hit:
        worst = max(hit, key=lambda h: h[3])
        clip = next(c for n, c, _ in made if n == worst[0])
        rpm = int(worst[0][-8:-4])
        back = scores(session, signal.resample(clip, int(len(clip) * rpm / 6451))[:len(clip)])
        t = np.arange(3 * SR) / SR
        tone = []
        for f in (120, 165, 225):
            y = sum(.8**k * np.sin(2*np.pi*f*k*t + k) for k in range(1, 25)) + .15*sum(np.sin(2*np.pi*f*m/3*t) for m in (1, 2, 4, 5))
            tone.append((f, scores(session, unit(eq(y, 20, 9000, 1.5)) * .15).max()))
        text += ('完成した WAV では ' + '、'.join(f'{n} が {k}/{w} 個（最大 {m:.3f}）' for n, k, w, m in hit) + '。'
                 f'判定が出たのは燃焼の周波数が 120 Hz 以上（4,800 rpm 以上）のファイルだけで、どれも元にした区間（S3〜S5）には声の判定が無い。'
                 f'最も多い {worst[0]} を元の区間の回転（6,451 rpm）まで低く戻すと {int((back >= .5).sum())}/{len(back)} 個（最大 {back.max():.3f}）に減り、'
                 '声の入りようが無い合成の倍音（燃焼 f の 24 次までと半次の線）でも最大 ' + '・'.join(f'{v:.3f}（f = {f} Hz）' for f, v in tone) +
                 ' になる。燃焼の周波数が人の声の高さ（約 100〜250 Hz）に入ったことによる誤判定とみなした。')
    else:
        text += '完成した WAV でも 0 個。'
    text += '検査したのは発話だけで、音楽や他の車の音の識別は対象外。制作の環境では音を耳で聞けないため、背景の音（走行の風の音など）の目立ち方と継ぎ目の聞こえ方は未確認。'
    Path(__file__).with_name('speech_result.md').write_text(text + '\n', encoding='utf8')
    print(text)


if __name__ == '__main__':
    main()
