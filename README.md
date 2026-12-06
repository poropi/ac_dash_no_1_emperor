# Dash No01 Emperor（Assetto Corsa 用の車 MOD）

[English follows Japanese.](#english)

![Dash No01 Emperor](design/ui/preview.jpg)

ミニ四駆のバギーが実車だったら、という想定で作った 1 人乗りのフルサイズ 4WD バギーです。Assetto Corsa（PC 版）で走らせられます。

このリポジトリには、車の作り方一式が入っています。外装・運転席・運転手の Blender ファイルとスクリプト、kn5 への書き出しと組み立てのツール、物理の値、テスト、設計書と開発の記録です。

## 遊ぶだけなら

[Releases](https://github.com/poropi/ac_dash_no_1_emperor/releases/latest) から `dash_emperor.zip` をダウンロードしてください。

1. zip を開き、中の `content` フォルダを Assetto Corsa のフォルダ（例: `steamapps/common/assettocorsa`）に重ねて置きます。Content Manager を使っている場合は、zip を Content Manager の窓にドラッグしても入れられます。
2. 車の一覧で「Dash No01 Emperor」を選びます。

Custom Shaders Patch（CSP）の導入を推奨します。動作を確かめた版は 0.3.0-preview619 です。必要な物、遊び方、クレジットの詳細は zip に入っている `readme.txt` に書いてあります。

ダート（未舗装路）を走る前提の車ですが、ダートの路面での走りはまだ確かめていません（作者の環境にダートのコースが無いため）。舗装路では確かめています。

## 許諾

- 作者: poropi
- 許諾: [クリエイティブ・コモンズ 表示 - 非営利 4.0 国際（CC BY-NC 4.0）](https://creativecommons.org/licenses/by-nc/4.0/)。原文は [LICENSE](LICENSE) です。改変・再配布はできますが、営利目的では使えません。配るときは、作者（poropi）の表示とこの許諾を残してください。
- 例外:
  - 書体 Barlow のファイル（`design/cockpit/scripts/fonts/`）は SIL Open Font License 1.1 です（同じフォルダの `OFL.txt`）。
  - エンジン音の bank（`audio/build/dash_emperor.bank`）には Pixabay の素材「[Mt9](https://pixabay.com/sound-effects/city-mt9-163936/)」（ID 163936、作者 u_mhcrj9o8m3）を加工して組み込んでいます。CC BY-NC 4.0 とは別に [Pixabay Content License](https://pixabay.com/service/license-summary/) の条件がかかります。音だけを取り出して単体で配ることはできません。
- 非公式の MOD で、Kunos Simulazioni とは関係ありません。

## このリポジトリに入れていないファイル

次のファイルは、作者の手元にはありますが、許諾の都合で公開していません（`.gitignore` で除外）。MOD の zip で遊ぶ分には影響ありません。

| 除外したファイル | 除外した理由 | 影響 |
|---|---|---|
| エンジン音の WAV 28 本（`design/sound/engine/`）と、同じ WAV を FMOD プロジェクトに入れた写し（`audio/fmod_project/Assets/`） | Pixabay の録音から作った物です。Pixabay Content License は、音だけを単体で配ることを禁じています。 | 組み上げた音の bank（`audio/build/dash_emperor.bank`）は入っているので、車の音は鳴ります。WAV を検査するテスト（`tests/test_sound_samples.py` の 29 件）は、WAV が無いと skip されます。`design/sound/samples.md` の WAV へのリンクは開けません。 |
| FMOD プロジェクトの手本（`audio/fmod_template/`） | Kunos が MOD 作りのために配っている AC の音の SDK から写した物です。 | 音の bank を作り直すツール（`tools/fmod_build.py`）とそのテスト（`tests/test_fmod_build.py`）が使えません。テストは skip されます。 |
| 参照写真 2 枚（`refs/dash1_emperor_*.jpg`） | ネットから保存した、他の人が撮った写真です。 | 設計書や依頼文に名前が出てきますが、写真は見られません。 |

エンジン音を作り直したい場合は、次の手順で手元に用意してください。

1. Pixabay から「[Mt9](https://pixabay.com/sound-effects/city-mt9-163936/)」の MP3 をダウンロードし、`refs/sound_src/163936.mp3` に置きます。
2. `python3 design/sound/scripts/build_samples.py` を実行すると、`design/sound/engine/` に WAV 28 本ができます（ffmpeg・NumPy・SciPy が必要です）。
3. bank まで作る場合は、AC の音の SDK（`ac_fmod_sdk_1_9`）を `refs/audio_sdk/` に置き、`python3 tools/fmod_build.py template` で手本を取り出してから `python3 tools/fmod_build.py generate` を実行します。bank の書き出し（`build`）は、作者の環境ではゲーム PC 上の FMOD Studio で行っています。

## リポジトリの中身

| フォルダ | 中身 |
|---|---|
| `design/` | 外装・運転席・運転手の .blend とスクリプト、音・UI の素材、依頼文と報告書 |
| `blender/` | 当たり判定（collider）を作るスクリプトと、最初の確認用の箱の車 |
| `tools/` | kn5 への書き出し、物理の値、CSP の設定、組み立て（`assemble.py`）、検査 |
| `tools/ac/` | 作者のゲーム PC で試走して記録を取るためのスクリプト（ssh で別の PC を操作します。そのままでは動きません） |
| `audio/` | エンジン音の FMOD プロジェクトと、組み上げた bank |
| `tests/` | pytest のテスト |
| `docs/` | 設計書、調べた資料、各段階の報告と試走の画像 |

## 組み立てとテスト

- 組み立て: `python3 tools/assemble.py` を実行すると、`build/dash_emperor/` と `build/dash_emperor.zip` ができます。Blender が必要です（環境変数 `BLENDER` か `blender` コマンド、無ければ `/Applications/Blender.app`）。作者の環境での手順で、このリポジトリを clone した状態からの組み立ては試していません。
- テスト: `pip install numpy scipy Pillow matplotlib pytest` のあと `python3 -m pytest`。上の除外したファイルや、作者の手元にしか無い比較用のファイルが要るテストは skip されます。

---

<a id="english"></a>

# Dash No01 Emperor (a car mod for Assetto Corsa)

A full-size single-seat 4WD buggy, imagined as if a mini 4WD buggy were a real car. It runs in Assetto Corsa (PC).

This repository holds everything used to make the car: Blender files and scripts for the exterior, cockpit and driver, tools that export to kn5 and assemble the car, the physics values, tests, and the design documents and development records (mostly in Japanese).

## Just want to drive it?

Download `dash_emperor.zip` from [Releases](https://github.com/poropi/ac_dash_no_1_emperor/releases/latest).

1. Open the zip and copy its `content` folder onto your Assetto Corsa folder (for example `steamapps/common/assettocorsa`). With Content Manager you can also drag the zip onto its window.
2. Pick "Dash No01 Emperor" in the car list.

Custom Shaders Patch (CSP) is recommended; tested with 0.3.0-preview619. See `readme.txt` in the zip for requirements, driving notes and credits.

The car is set up for dirt roads, but driving on dirt is untested because the author has no dirt track. It was tested on paved roads.

## Licence

- Author: poropi
- Licence: [Creative Commons Attribution-NonCommercial 4.0 International (CC BY-NC 4.0)](https://creativecommons.org/licenses/by-nc/4.0/). Full text in [LICENSE](LICENSE). You may modify and redistribute it, but not for commercial purposes. Keep the author credit (poropi) and this licence when you share it.
- Exceptions:
  - The Barlow font files (`design/cockpit/scripts/fonts/`) are under the SIL Open Font License 1.1 (`OFL.txt` in the same folder).
  - The engine sound bank (`audio/build/dash_emperor.bank`) contains processed material from "[Mt9](https://pixabay.com/sound-effects/city-mt9-163936/)" on Pixabay (ID 163936, by u_mhcrj9o8m3). It is additionally under the [Pixabay Content License](https://pixabay.com/service/license-summary/). Do not extract and distribute the sound on its own.
- This is an unofficial mod, not affiliated with Kunos Simulazioni.

## Files not in this repository

The author has these files locally, but they are not published because of their licences (excluded in `.gitignore`). The mod zip works without them.

| Excluded files | Why | Effect |
|---|---|---|
| The 28 engine WAVs (`design/sound/engine/`) and their copies in the FMOD project (`audio/fmod_project/Assets/`) | Made from a Pixabay recording. The Pixabay Content License forbids distributing the sound on its own. | The built sound bank (`audio/build/dash_emperor.bank`) is included, so the car has sound. The 29 WAV checks in `tests/test_sound_samples.py` are skipped. The WAV links in `design/sound/samples.md` do not open. |
| The FMOD project template (`audio/fmod_template/`) | Copied from the AC audio SDK that Kunos provides for modders. | The bank rebuild tool (`tools/fmod_build.py`) cannot run; its tests (`tests/test_fmod_build.py`) are skipped. |
| Two reference photos (`refs/dash1_emperor_*.jpg`) | Downloaded from the web; taken by other people. | They are mentioned in the design documents but are not available. |

To rebuild the engine sound yourself:

1. Download the MP3 of "[Mt9](https://pixabay.com/sound-effects/city-mt9-163936/)" from Pixabay and save it as `refs/sound_src/163936.mp3`.
2. Run `python3 design/sound/scripts/build_samples.py` to create the 28 WAVs in `design/sound/engine/` (needs ffmpeg, NumPy and SciPy).
3. To build the bank as well, put the AC audio SDK (`ac_fmod_sdk_1_9`) in `refs/audio_sdk/`, run `python3 tools/fmod_build.py template`, then `python3 tools/fmod_build.py generate`. The author exports the bank (`build`) with FMOD Studio on a separate game PC.

## Build and test

- Build: `python3 tools/assemble.py` creates `build/dash_emperor/` and `build/dash_emperor.zip`. Requires Blender (the `BLENDER` environment variable, the `blender` command, or `/Applications/Blender.app`). This is the author's procedure; building from a fresh clone of this repository has not been tried.
- Test: `pip install numpy scipy Pillow matplotlib pytest`, then `python3 -m pytest`. Tests that need the excluded files, or comparison files only the author has, are skipped.
- `tools/ac/` holds scripts that drive the author's game PC over ssh for test runs; they will not work as-is.
