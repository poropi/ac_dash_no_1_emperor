"""自作のエンジン音: design/sound/engine の WAV、samples.md の出典、audio/build の bank と GUIDs.txt。

燃焼の基本周波数は、作る側（design/sound/scripts/build_samples.py の RPM_PER_HZ）の定数を使わずに、
3 気筒 4 ストロークの式（1 回転に 1.5 回燃焼: f = rpm × 1.5 / 60）でここで別に計算して比べる。
"""
import re
import subprocess
import wave
from pathlib import Path

import numpy as np
import pytest

import paths

ROOT = Path(__file__).resolve().parent.parent
ENGINE = ROOT / "design" / "sound" / "engine"
SAMPLES_MD = ROOT / "design" / "sound" / "samples.md"
BANK = ROOT / "audio" / "build" / (paths.CAR_NAME + ".bank")
GUIDS = ROOT / "audio" / "build" / "GUIDs.txt"
RPMS = [1200, 1700, 2400, 3400, 4800, 6600, 9000]
IDLE, LIMITER = 1200, 9000   # tools/spec.json の仮定（設計書 §7）
NAMES = ["engine_%s_%s_%04d" % (v, l, r) for v in ("ext", "int") for l in ("load", "coast") for r in RPMS]
# WAV は Pixabay の録音から作ったもので、公開する git には入れない（.gitignore）。手元に無いときは WAV の検査を飛ばす
needs_wavs = pytest.mark.skipif(not any(ENGINE.glob("*.wav")),
                                reason="design/sound/engine の WAV が無い（公開版には入れていない）")


def firing_hz_three_cylinder(rpm):
    return rpm * 1.5 / 60


def read(path):
    with wave.open(str(path), "rb") as w:
        assert (w.getframerate(), w.getnchannels(), w.getsampwidth()) == (48000, 1, 2)
        return np.frombuffer(w.readframes(w.getnframes()), "<i2").astype(float) / 32768, w.getframerate()


def test_firing_formula():
    assert firing_hz_three_cylinder(1200) == 30 and firing_hz_three_cylinder(9000) == 225


@needs_wavs
def test_engine_wavs_are_the_28_loops():
    assert sorted(p.stem for p in ENGINE.glob("*.wav")) == sorted(NAMES)
    assert RPMS[0] == IDLE and RPMS[-1] == LIMITER
    assert max(b / a for a, b in zip(RPMS, RPMS[1:])) < 1.45   # 隣の段との比（移調の幅）を小さく保つ


@needs_wavs
@pytest.mark.parametrize("name", NAMES)
def test_engine_wav_pitch_level_and_seam(name):
    x, sr = read(ENGINE / (name + ".wav"))
    assert len(x) == 3 * sr
    rpm = int(name[-4:])
    f = firing_hz_three_cylinder(rpm)
    nf = 1 << 20
    spec = np.abs(np.fft.rfft(x * np.hanning(len(x)), nf))
    fr = np.fft.rfftfreq(nf, 1 / sr)
    # 燃焼の基本波と 2 次: 予想の ±10% の中で一番強い所が、予想の ±1% にある
    for h in (1, 2):
        k = (fr > f * h * 0.9) & (fr < f * h * 1.1)
        assert abs(fr[k][np.argmax(spec[k])] / (f * h) - 1) < 0.01, (name, h)
    level = 20 * np.log10(np.sqrt(np.mean(x ** 2)))
    assert -26 < level < -14 and np.max(np.abs(x)) < 0.999
    # ループの継ぎ目（末尾 → 先頭）の段差が、ファイルの中の 1 サンプルの段差の 99.9 パーセンタイル以下
    steps = np.abs(np.diff(x))
    assert abs(x[0] - x[-1]) <= np.percentile(steps, 99.9)


def test_samples_md_sources_and_composites():
    text = SAMPLES_MD.read_text(encoding="utf8")
    assert "https://pixabay.com/sound-effects/city-mt9-163936/" in text and "u_mhcrj9o8m3" in text
    assert "Pixabay Content License" in text
    rows = re.findall(r"^\| \[(engine_\w+)\]\(engine/[^)]*\) \|(.*)$", text, re.M)
    assert sorted(n for n, _ in rows) == sorted(NAMES)
    for name, rest in rows:
        sections = rest.split("|")[3]
        assert sections.count("；") == 1, name   # どの WAV も 2 区間の合成（元の区間の切り出しのままの物は無い）
    assert "{{" not in text


def test_raw_recordings_not_in_git():
    tracked = subprocess.run(["git", "ls-files", "refs/sound_src", "refs/borrowed", "design/sound"], cwd=ROOT,
                             capture_output=True, text=True).stdout.split()
    assert not [t for t in tracked if t.startswith("refs/") or t.endswith(".mp3") or "/loopcheck/" in t or "/audition/" in t]
    ignored = subprocess.run(["git", "check-ignore", "refs/sound_src/163936.mp3", "design/sound/loopcheck/x.wav"], cwd=ROOT,
                             capture_output=True, text=True).stdout.split()
    assert len(ignored) == 2


def test_bank_holds_only_our_sounds():
    if not BANK.exists():
        pytest.skip("audio/build の bank がまだない")
    data = BANK.read_bytes()
    for name in NAMES:
        assert name.encode() in data
    # 3 バイトほどの短い並びは 7 MB の音のデータに偶然入りうるので、名前は長いまま探す
    for bad in (b"tatuusfa1", b"ks_mazda", b"mx5_nd", b"kanachu_route"):
        assert bad not in data


def test_guids_only_our_car():
    if not GUIDS.exists():
        pytest.skip("audio/build/GUIDs.txt がまだない")
    names = [l.split(" ", 1)[1] for l in GUIDS.read_text(encoding="ascii").splitlines()]
    events = [n for n in names if n.startswith("event:")]
    assert len(events) == 19 and all(n.startswith("event:/cars/%s/" % paths.CAR_NAME) for n in events)
    banks = [n for n in names if n.startswith("bank:")]
    assert banks == ["bank:/" + paths.CAR_NAME, "bank:/common"]
    assert all(n.startswith(("bank:", "bus:", "vca:", "snapshot:", "event:")) for n in names)
