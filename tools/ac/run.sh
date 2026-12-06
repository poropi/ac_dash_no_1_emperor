#!/bin/bash
# 出典: ~/Documents/develop/ac_kanachu_bus/tools/ac/run.sh（車名・作業フォルダ・Lua アプリの名前を替え、susp の記録の回収を足した）
# 使い方: tools/ac/run.sh <track> <layout> <mode> [秒]
#   layout が無いコースは '' を渡す（NONE として送り launch.ps1 で空に戻す）。mode は drive / accel / circle / susp / steer。
#   susp: 止まったまま、静止・車体を押し下げ・引き上げ・左右に傾け（CSP の physics.addForce）・左右のフルロックの 7 状態で、
#         4 輪の寄りと車全体の斜めを撮る（35 枚）。続けてハンドルを 0・+20・+40・+90・+270・−270°（＋が右）にして運転席の視点で
#         撮る（AC の運転席のカメラ cockpit と、目からハンドル中心へ向けた eyedown。12 枚、cap_<tag>_steer_p040_cockpit.png など）。
#         秒は打ち切りの上限（省くと 180。作り物の API で 70〜100 秒）。
#   steer: 止まったまま、力を加えずに、運転席の手とハンドルだけを撮る（susp に足すと 180 秒を超えるので分けた）。ハンドルを 0°、
#         手が止まる ±40° の前後（±36・38・40・42・44・50°）、スポークが握った手の所を通る ±130°・±220° の前後（±120・130・140・
#         210・220・230°）の 25 段にして cockpit と eyedown で 2 枚ずつ（50 枚、cap_<tag>_steer_m130_eyedown.png など）。続けて
#         ハンドルを 60°/秒の一定の速さで 0 → +270 → −270 → 0 と回しながら、eyedown を 0.25 秒ごとに撮る（18 秒・73 枚、
#         cap_<tag>_sweep_000_eyedown.png〜sweep_072）。秒は打ち切りの上限（省くと 150。作り物の API で約 95 秒）。
#   環境変数 CAR=<車フォルダ>（既定 dash_emperor）: 別の既存の車で走らせる（こちらの車は送らない）。
#   環境変数 SKIN=<スキンのフォルダ名>（既定: 車のスキンを名前順に並べた最初、0_default）。NIGHT=1: 夜（SUN_ANGLE 120 ≒ 21 時）にしてヘッドライトを点ける。
#   撮影には後ろのカメラ rear（尾灯の高さ）も入る（昼も）。夜の drive は走り終わりにオートパイロットを切って lamp_brake（ブレーキを
#   踏んで止まる: rear・chase・front34）→ lamp_off（離してサイドブレーキ: rear・chase・cockpit）→ lamp_dark（ライトを消す: cockpit・
#   rear・chase）→ lamp_reverse（ライトは消したまま、リバースに入れる: rear・chase）を撮る。
#   環境変数 NOPROBE=1: Lua アプリを入れず、ログの SESSION INFO RECEIVED（物理開始後）+20 秒で閉じる。
#   自作の車のときは、運転手の build/driver/dash_emperor_driver.kn5 も送り、content\driver\dash_emperor_driver.kn5 に置く
#   （上書き。試走の後も残す。content\driver の他のファイルには触らない。神奈中バス MOD と同じ）。
#   環境変数 DRYRUN=1: ゲームを起動しない試し。検査・控え・車とアプリの導入・race.ini の照合・ロック・見張りのタスクの登録と
#         見張りの検査までふつうどおり行い、見張りは acs を起動せずに dryrun-<tag>.txt を書いて、ふつうの終わりと同じく戻して
#         ロックを外す。タグの頭に dry_ が付く。回収したものに dryrun-<tag>.txt が無ければ WARNING で exit 2。
#   見張りは最初に watcher-<tag>.started を書き、検査や本体の失敗を watcher-<tag>.err に書く。起動に失敗した回も含め、
#   watcher-* ・watching・skipped・launchfail・dryrun のファイルを export/ac/<tag>/ に回収する。
#   環境変数 IDLE_MIN=<分>（既定 10）: ゲーム PC のキーボード・マウスの最後の操作からこの分数が経っていなければ断る（0 で確かめない）。
# 試走は承認なしでこちらの判断で走らせる（2026-11-29 ユーザー指示。問題なしと判断できたらユーザーに判断を仰ぐ）。
# そのため、ユーザーがゲーム PC を使っている間は走らせない。launch.ps1 が何も変える前に次を確かめて断る（REFUSED）:
#   - ユーザーが置いた目印のファイル Documents\emperor-validation\IN_USE（または IN_USE.txt など IN_USE.<拡張子>）がある
#     （ユーザーの「今は走らせないで」のスイッチ。ゲーム PC の PowerShell で  ni $HOME\Documents\emperor-validation\IN_USE  で作り、消せば解除）
#     IN_USE と acs は見張りのタスクを登録する直前と、見張りが AC を起動する前にもう一度確かめる（REFUSED LATE。ini は launch.ps1 が戻し、こちらも -RestoreTag で戻す）
#   - acs が動いている／前の試走が戻っていない（restored-<tag>.txt・launchfail-<tag>.txt が restored=False なら戻っていない扱い。backup-<tag> から戻す。記録を消しても解けない。backup-<tag> を kept-backup-<tag> に改名して解くのはユーザーだけが決めること。エージェントはしない）
#     見張りも watching ファイルを書く前に <tag>.complete・run.lock の持ち主・IN_USE・acs・キーボードとマウスの最後の操作を確かめ、当たれば skipped-<tag>.txt だけ書いて抜ける
#     （AC を起動する直前に <tag>.complete をもう一度見る）
#   - 最後のキーボード・マウスの操作から IDLE_MIN 分たっていない（ユーザーのデスクトップのセッションで動く短いスケジュールタスクが
#     GetLastInputInfo を読む。ssh のセッションからは読めないため）。答えが 30 秒で返らなければ断る。
#     限界: ゲームパッド・ハンドルの入力や、動画を見ているだけの使い方は数えない（IN_USE で止める）。
#     見張りも AC を起動する直前に同じ上限で確かめる（ユーザーのセッションで動くので GetLastInputInfo を直に読む）。当たれば skipped（REFUSED LATE）
#   - 別の試走が Documents\emperor-validation\run.lock を持っている（1 時間より古く acs が無ければ消して進む）
# ゲーム PC で 2026-11-29 に確かめた（空運転と実走）。その後に足した次はまだ Windows で動かしていない: 見張りの使用中の確認
#   （GetLastInputInfo）と Start-Process 直前の <tag>.complete の再確認、ssh・scp の ServerAlive の設定（下の O）。
#   既知の限界: run.lock を取るのは launch.ps1 なので、その前の scp（car.zip・launch.ps1）はほぼ同時の 2 本どうしで上書きし合いうる。
# AC が使われていなければ、build/dash_emperor をゲーム PC（ssh のホスト名は環境変数 GAME_PC、または tools/ac/local.env）に置き直し、Lua アプリを送り、走らせて記録を export/ac/<tag>/ に回収する。
set -u
TRACK=${1:?track}; LAYOUT=${2-}; MODE=${3:?mode}; DUR=${4:-}
[ -n "$DUR" ] || case "$MODE" in susp) DUR=180;; steer) DUR=150;; *) DUR=30;; esac   # susp は作り物の API で 70〜100 秒（7 状態 × 5 枚＋ハンドル角 6 段 × 2 枚）、力が帯に届かない最悪で約 120 秒。steer は約 95 秒（25 段 × 2 枚＋連写 18 秒）
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
CAR=${CAR:-dash_emperor}; NOPROBE=${NOPROBE:-0}; DRYRUN=${DRYRUN:-0}
case "$DRYRUN" in 0|1) ;; *) echo "STOP: DRYRUN は 0 か 1: $DRYRUN"; exit 1;; esac
T="${MODE}_${TRACK}_$(date +%Y%m%d_%H%M%S)"; [ "$DRYRUN" = 1 ] && T="dry_$T"
# ゲーム PC の ssh ホスト名。tools/ac/local.env（git に入れない）に GAME_PC=<ホスト名> と書いておける
[ -f "$ROOT/tools/ac/local.env" ] && . "$ROOT/tools/ac/local.env"
GAME_PC=${GAME_PC:?GAME_PC にゲーム PC の ssh ホスト名を入れてください（tools/ac/local.env でもよい）}
D='Documents\emperor-validation'   # ゲーム PC のホームからの相対（ssh の作業フォルダはホーム）
OUT=$ROOT/export/ac/$T
# ssh・scp の共通の設定。配列にする（"${O[@]}" で 1 つずつの引数に分かれる）。ServerAlive: 黙って切れた接続を 15 秒×4 回の無応答（約 1 分）で切る
O=(-o BatchMode=yes -o ConnectTimeout=10 -o ServerAliveInterval=15 -o ServerAliveCountMax=4)
# ゲーム PC 側で「acs が動いていなければ backup-$T から戻して SHA256 を照合する」（launch.ps1 -RestoreTag）
restore_remote() { echo "$GAME_PC: backup-$T から戻します（acs が動いていなければ）"; ssh "${O[@]}" "$GAME_PC" "powershell.exe -NoProfile -ExecutionPolicy Bypass -File $D\\launch.ps1 -RestoreTag $T" 2>&1 | LC_ALL=C tr -d '\r' | tail -5; }
ps() { ssh "${O[@]}" "$GAME_PC" "powershell.exe -NoProfile -Command \"$1\"" 2>/dev/null | LC_ALL=C tr -d '\r'; }
# ゲーム PC の試走フォルダから、この回の記録を export/ac/<tag>/ に集める（無いファイルは飛ばす）。起動に失敗した回でも呼ぶ
fetch_records() {
  mkdir -p "$OUT"
  for f in "log-$T.txt" "log-$T.csv" "susp-$T.csv" "aclog-$T.txt" "csplog-$T.txt" "error-$T.txt" "restored-$T.txt" \
           "launchfail-$T.txt" "watching-$T.txt" "skipped-$T.txt" "watcher-$T.started" "watcher-$T.err" "dryrun-$T.txt" "watcher-$T.ps1"; do
    scp "${O[@]}" -q "$GAME_PC:Documents/emperor-validation/$f" "$OUT/" 2>/dev/null
  done
}
case "$MODE" in drive|accel|circle|susp|steer) ;; *) echo "STOP: mode は drive / accel / circle / susp / steer: $MODE"; exit 1;; esac
# こちらの判断で走らせる試走を、古い build や壊れた build で走らせない（転送の前に検査する）
# M2 からは外装のビルドを検査する（--box は M1 の箱のビルドを試すときだけ: EMPEROR_MODEL=box）
VFLAG=; [ "${EMPEROR_MODEL:-exterior}" = box ] && VFLAG=--box
[ "$CAR" != dash_emperor ] || python3 "$ROOT/tools/validate.py" $VFLAG || { echo "STOP: validate.py が NG です（python3 tools/assemble.py --model ${EMPEROR_MODEL:-exterior} で組み直してください）"; exit 1; }
[ "$CAR" != dash_emperor ] || [ -d "$ROOT/build/dash_emperor" ] || { echo "STOP: build/dash_emperor がありません（python3 tools/assemble.py --model ${EMPEROR_MODEL:-exterior}）"; exit 1; }
[ "$CAR" != dash_emperor ] || [ -s "$ROOT/build/driver/dash_emperor_driver.kn5" ] || { echo "STOP: build/driver/dash_emperor_driver.kn5 がありません（python3 tools/assemble.py）"; exit 1; }
# IN_USE の目印は IN_USE か IN_USE.<拡張子>（エクスプローラーで作ると IN_USE.txt になる）。$_ を使わない（ps() の引用で崩れる）
st=$(ps "if(Get-Process acs -EA 0){'BUSY'}elseif((Test-Path '$D\\IN_USE') -or (Test-Path '$D\\IN_USE.*')){'INUSE'}else{'idle'}" | tail -1)
if [ "$st" = "INUSE" ]; then echo "STOP: ゲーム PC に IN_USE の目印があります（ユーザーが使用中）"; exit 1; fi
if [ "$st" != "idle" ]; then echo "STOP: AC is in use"; exit 1; fi
TMP=$(mktemp -d) || exit 1
trap 'rm -rf "$TMP"' EXIT
[ "$CAR" = dash_emperor ] && { (cd "$ROOT/build" && zip -qr "$TMP/car.zip" dash_emperor) || exit 1; }
(cd "$ROOT/tools/ac" && zip -qr "$TMP/EmperorProbe.zip" EmperorProbe) || exit 1
ps "New-Item -ItemType Directory -Force $D | Out-Null" >/dev/null
DRV=""; [ "$CAR" = dash_emperor ] && DRV="$ROOT/build/driver/dash_emperor_driver.kn5"
scp "${O[@]}" -q "$TMP"/*.zip "$ROOT/tools/ac/launch.ps1" ${DRV:+"$DRV"} "$GAME_PC:Documents/emperor-validation/" || { echo "STOP: scp 失敗"; exit 1; }
LOUT=$(ssh "${O[@]}" "$GAME_PC" "powershell.exe -NoProfile -ExecutionPolicy Bypass -File $D\\launch.ps1 -Tag $T -Track $TRACK -Layout ${LAYOUT:-NONE} -Mode $MODE -Duration $DUR -Car $CAR -NoProbe $NOPROBE ${SKIN:+-Skin $SKIN} -Night ${NIGHT:-0} ${IDLE_MIN:+-MinIdleMinutes $IDLE_MIN} -DryRun $DRYRUN" 2>&1 | LC_ALL=C tr -d '\r')
echo "$LOUT" | tail -5
if echo "$LOUT" | grep -q "REFUSED:"; then
  echo "$LOUT" | grep -m1 "REFUSED:"   # 上の tail -5 から外れることがあるので、断った理由の行をもう一度出す
  echo "STOP: ゲーム PC 側で断られました（上の REFUSED の行。何も変える前に止まっています）。"
  exit 1
fi
if ! echo "$LOUT" | grep -q "^started $T"; then
  # REFUSED LATE: ini を変えた後、見張りの登録の直前か、見張りが AC を起動する前の検査（complete・run.lock・IN_USE・acs）で断られた（launch.ps1 の catch が戻し、run.lock も外す）。念のためこちらからも戻す
  echo "$LOUT" | grep -m1 "REFUSED LATE:"
  echo "STOP: launch が始まっていません（上の出力を確認）。ssh が途中で切れた場合は launch.ps1 が戻していないので、こちらから戻します。"
  restore_remote
  fetch_records
  echo "      回収した記録: ${OUT}（launchfail-$T.txt・watcher-$T.started・watcher-$T.err・skipped-$T.txt があれば見てください）"; ls "$OUT"
  exit 1
fi
FOUND=0
for i in $(seq 1 $(( (DUR + 500) / 5 ))); do
  sleep 5
  r=$(ps "if(Test-Path $D\\restored-$T.txt){'DONE'}" | tail -1)
  [ "$r" = "DONE" ] && { FOUND=1; break; }
done
ps "Unregister-ScheduledTask -TaskName Emperor-Probe-$T -Confirm:\`\$false" >/dev/null
fetch_records
scp "${O[@]}" -q "$GAME_PC:Documents/emperor-validation/cap_${T}_*.png" "$OUT/" 2>/dev/null
echo "DONE $T → $OUT"; ls "$OUT"; cat "$OUT/restored-$T.txt" 2>/dev/null
[ "$MODE" = susp ] && [ -f "$OUT/susp-$T.csv" ] && python3 "$ROOT/tools/ac/summarize.py" "$OUT/susp-$T.csv"
R="$OUT/restored-$T.txt"
if [ "$FOUND" != 1 ] || [ ! -s "$R" ]; then
  echo "WARNING: restored-$T.txt がありません。ゲーム PC の race.ini / video.ini が戻っていない可能性があります。"
  restore_remote
  echo "         戻らなかった場合はゲーム PC の $D\\backup-$T から手で戻してください。"
  exit 2
fi
if [ "$DRYRUN" = 1 ]; then
  if [ ! -s "$OUT/dryrun-$T.txt" ]; then echo "WARNING: 試しの回なのに dryrun-$T.txt がありません（見張りが試しの枝を通っていない）。"; exit 2; fi
  echo "--- dryrun-$T.txt"; cat "$OUT/dryrun-$T.txt"
fi
if grep -q "restored=False" "$R" || grep -q "lua_app_in_apps=True" "$R" || grep -q "acs_running=True" "$R"; then
  echo "WARNING: 戻し処理が不完全です（restored=False、Lua アプリが残っている、または戻した時点で acs が動いていました）。ゲーム PC の設定を確認してください。"
  exit 2
fi
exit 0
