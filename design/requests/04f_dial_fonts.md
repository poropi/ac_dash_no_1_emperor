# 依頼 04f: 計器の文字盤を、配布してよい書体で描き直す

これまでの運転席をありがとうございます。車は完成し、ユーザーがこれを配布すると決めました。

調べたところ、計器の文字盤の絵（`interior_dial_print.png`）は、macOS に付いている書体で描かれていました（`design/cockpit/scripts/print_dials.py`）。

- 細い数字: `Arial Narrow Bold`
- そのほか: `DIN Alternate Bold`

この 2 つは、描いた絵を配ってよいかの許諾を確かめられていません。そこで、文字盤だけを描き直します。

## 決まり

- **書き込んでよいのは `design/cockpit/` の下だけ。** git の操作はしない。
- Blender は `/opt/homebrew/bin/blender`。運転席は `scripts/build_cockpit.py` で作り直す。
- 依頼 02・03・03c・04b の決まりは、そのまま有効。
  - 座標・オブジェクト名（`ARROW_*` の位置と回転軸を含む）
  - マテリアル名 `interior_*`
  - 三角形数
- 文字は、計器の目盛りと単位だけ（今と同じ）。

## やること

1. **書体を替える。**
   - SIL Open Font License 1.1 の書体を使う。今と似た形のもの（細い数字には、詰まった幅のサンセリフ。ほかには DIN に近い字形）を選ぶ。
   - 例: Barlow Semi Condensed／Barlow Condensed、Roboto Condensed（Apache 2.0 でもよい）、D-DIN など。
   - 書体のファイルと許諾の文（`OFL.txt` など）を、`design/cockpit/scripts/fonts/` に置く。
   - スクリプトは、そのファイルを読むようにする。`/System/Library/Fonts` を読まないようにする。
2. **文字盤の並び・目盛り・数字の位置・大きさ・色は、今と同じにする。**
   - 回転計 0〜10・×1000 r/min、油圧、水温 40〜120、燃料 E・½・F。
   - 針の 0 の位置と回る角度は変えない。ゲームの設定が、この角度を使っている。
   - 変えるのは字形だけ。
3. 夜に光らせているので、目盛りと数字のクリーム色の部分の面積は、今と大きく変えない。

## 確かめ方と届ける物（`design/cockpit/` の下を上書き）

- 作り直した `.blend` と `interior_dial_print.png`
- 新旧の文字盤を並べた比較画像 `compare/dial_fonts.png`（ラベル付き、1600 px 以下）
- `compare/` の運転席の視点の図を撮り直したもの
- `report.md` に「依頼 04f」の節。書くこと:
  - 書体の名前・版・許諾・入手元の URL
  - 変えたのが文字盤の絵だけであること（三角形数・オブジェクト・`ARROW_*` の座標が同じ）
