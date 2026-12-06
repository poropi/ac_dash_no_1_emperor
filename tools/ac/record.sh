#!/bin/bash
# 使い方: tools/ac/record.sh <名前> <秒>
# ゲーム PC の既定の出力（AC が鳴らしている音）を WASAPI のループバックで <秒> だけ録り、export/ac/rec/<名前>.{wav,txt} に回収する。
# 何もインストールしない（record_loopback.ps1 が C# を Add-Type でその場で組む）。ゲーム PC に書くのは
# Documents\emperor-validation\fmod\rec\ の下だけで、回収した後に消す。録音はユーザーのデスクトップのセッションで動かす必要があるので、
# launch.ps1 と同じ Interactive のスケジュールタスク（Emperor-Rec-<名前>）で動かし、終わったら登録を消す。
# run.sh は変えない。試走と重ねるときは、このスクリプトをバックグラウンドで先に走らせてから run.sh を流す
# （録音の時刻は record_loopback の started_utc、試走の時刻は log-<tag>.csv。合わせ方は design/sound/scripts/ingame.py）。
set -u
NAME=${1:?名前}; SEC=${2:?秒}; TONE=${TONE:-0}; TONEARG=; [ "$TONE" = 1 ] && TONEARG=' -Tone'   # TONE=1: 自己診断（AC なしで 1 秒後に 1000 Hz・-20 dBFS を 1 秒鳴らして録る）
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
[ -f "$ROOT/tools/ac/local.env" ] && . "$ROOT/tools/ac/local.env"
GAME_PC=${GAME_PC:?GAME_PC にゲーム PC の ssh ホスト名を入れてください（tools/ac/local.env でもよい）}
O=(-o BatchMode=yes -o ConnectTimeout=10 -o ServerAliveInterval=15 -o ServerAliveCountMax=4)
D='Documents\emperor-validation\fmod\rec'
OUT=$ROOT/export/ac/rec; mkdir -p "$OUT"; rm -f "$OUT/$NAME".{wav,txt,err}
# ゲーム PC の既定のシェルは PowerShell で、"..." の中の $ を先に展開してしまうので、本文は UTF-16LE の base64 で渡す
ps() { local b; b=$(printf '%s' "$1" | iconv -f UTF-8 -t UTF-16LE | base64 | tr -d '\n'); ssh "${O[@]}" "$GAME_PC" "powershell.exe -NoProfile -NonInteractive -EncodedCommand $b" 2>/dev/null | LC_ALL=C tr -d '\r'; }
st=$(ps "if((Test-Path 'Documents\\emperor-validation\\IN_USE') -or (Test-Path 'Documents\\emperor-validation\\IN_USE.*')){'INUSE'}else{'ok'}" | tail -1)
[ "$st" = ok ] || { echo "STOP: ゲーム PC に IN_USE の目印があります（ユーザーが使用中）"; exit 1; }
ps "New-Item -ItemType Directory -Force '$D' | Out-Null; Remove-Item '$D\\$NAME.*' -Force -EA 0" >/dev/null
scp "${O[@]}" -q "$ROOT/tools/ac/record_loopback.ps1" "$GAME_PC:Documents/emperor-validation/fmod/rec/" || { echo "STOP: scp 失敗"; exit 1; }
TN="Emperor-Rec-$NAME"
r=$(ps "\$h=(Resolve-Path '$D').Path; \$a=New-ScheduledTaskAction -Execute conhost.exe -Argument ('--headless powershell.exe -NoProfile -NonInteractive -ExecutionPolicy Bypass -File '+[char]34+\$h+'\\record_loopback.ps1'+[char]34+' -Out '+[char]34+\$h+'\\$NAME'+[char]34+' -Seconds $SEC$TONEARG'); \$p=New-ScheduledTaskPrincipal -UserId \$env:USERNAME -LogonType Interactive -RunLevel Limited; Register-ScheduledTask -TaskName '$TN' -Action \$a -Principal \$p -Force | Out-Null; Start-ScheduledTask -TaskName '$TN'; 'started'" | tail -1)
[ "$r" = started ] || { echo "STOP: 録音のタスクを始められませんでした: $r"; ps "Unregister-ScheduledTask -TaskName '$TN' -Confirm:\$false -EA 0" >/dev/null; exit 1; }
echo "録音中 ${NAME}（${SEC} 秒）"
done=""
for i in $(seq 1 $(( (SEC + 60) / 5 ))); do
  sleep 5
  done=$(ps "if((Test-Path '$D\\$NAME.txt') -or (Test-Path '$D\\$NAME.err')){'DONE'}" | tail -1)
  [ "$done" = DONE ] && break
done
ps "Unregister-ScheduledTask -TaskName '$TN' -Confirm:\$false -EA 0" >/dev/null
for e in wav txt err; do scp "${O[@]}" -q "$GAME_PC:Documents/emperor-validation/fmod/rec/$NAME.$e" "$OUT/" 2>/dev/null; done
ps "Remove-Item '$D\\$NAME.*' -Force -EA 0" >/dev/null
if [ -f "$OUT/$NAME.err" ]; then echo "録音に失敗:"; cat "$OUT/$NAME.err"; exit 1; fi
[ -f "$OUT/$NAME.txt" ] || { echo "STOP: 録音の結果がありません"; exit 1; }
cat "$OUT/$NAME.txt"; ls -l "$OUT/$NAME.wav"
