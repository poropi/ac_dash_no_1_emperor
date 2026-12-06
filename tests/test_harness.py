"""tools/ac/launch.ps1・run.sh の文面の検査（PowerShell はこの Mac で動かせないので、必要な処理が書いてあるかと順番を見る）。

試走は承認なしでこちらの判断で走らせる（2026-11-29）。そのため launch.ps1 は、何かを変える前に
ユーザーの使用中（IN_USE の目印・キーボードとマウスの最後の操作）と、別の試走の run.lock を確かめて断る。"""
import re
from pathlib import Path

AC = Path(__file__).resolve().parents[1] / "tools" / "ac"
PS = (AC / "launch.ps1").read_text(encoding="ascii")
SH = (AC / "run.sh").read_text(encoding="utf8")


def _main_path():
    """-RestoreTag の分岐より後（ふだんの起動の流れ）。"""
    return PS[PS.index("$backup=\"$dir\\backup-$Tag\""):]


def _restore_path():
    s = PS.index("if ($RestoreTag) {")
    return PS[s:PS.index("\n}\n", s)]


def _watcher():
    s = PS.index('$body=@"')
    return PS[s:PS.index('\n"@\n', s)]


def _catch():
    """起動の失敗の catch（ふだんの流れの最後の try に付く catch）。"""
    return PS[PS.index("\n} catch {\n"):]


def test_brackets_balance():
    """括弧の数の釣り合い。正規表現の中のエスケープした括弧（\\[ など）は数えない。"""
    s = re.sub(r"\\[\[\](){}]", "", PS)
    for a, b in ("{}", "()", "[]"):
        assert s.count(a) == s.count(b), (a, s.count(a), s.count(b))


def test_checks_come_before_anything_is_changed():
    """IN_USE・acs・ユーザーの操作・ロックは、控え（backup）を作る前。"""
    m = _main_path()
    backup = m.index("New-Item -ItemType Directory $backup")
    marker = m.index("$inUse=@(Get-InUseMarker)")
    acs = m.index("Get-Process acs")
    idle = m.index("$idle=Get-IdleSeconds")
    lock = m.index("Get-Lock; $locked=$true")
    assert marker < acs < idle < lock < backup


def test_idle_check_runs_in_the_interactive_session_and_fails_closed():
    assert "GetLastInputInfo" in PS
    f = PS[PS.index("function Get-IdleSeconds"):PS.index("function Get-Lock")]
    assert "-LogonType Interactive" in f and "Emperor-Idle-$Tag" in f
    assert "Unregister-ScheduledTask -TaskName $tn" in f.split("} finally {")[1]       # 毎回片付ける
    assert "did not answer" in f                                                       # 答えが無ければ断る
    assert "TryParse" in f
    assert "(uint)Environment.TickCount - l.dwTime" in f                               # 25 日を超える稼働でも負にしない
    assert "[int]$MinIdleMinutes=10" in PS
    # 単一引用のヒアストリングの閉じは行頭
    assert "\n'@\n" in f


def test_lock_is_created_atomically_and_released_on_every_path():
    g = PS[PS.index("function Get-Lock"):PS.index("$backup=")]
    assert "'CreateNew'" in g
    assert "TotalHours" in g and "-ge 1" in g and "Get-Process acs" in g                 # 古いロックの決まり
    assert "REFUSED: another run holds" in g
    # 見張り（スケジュールタスク）の最後で、自分のタグのロックだけ消す
    w = _watcher()
    assert "run.lock" in w and "-eq `$tag" in w
    assert w.rindex("run.lock") > w.index("restored-`$tag.txt")                         # 解放は戻しの記録の後
    # 起動の失敗（catch）: 自分が取ったロックだけ
    c = _catch()
    assert "Remove-OwnLock $Tag" in c and "$locked" in c
    # -RestoreTag: そのタグのロックだけ。控えが無いときの早い exit 0 の前にも
    r = _restore_path()
    assert r.count("Remove-OwnLock $RestoreTag") == 2
    assert r.index("Remove-OwnLock $RestoreTag") < r.index("exit 0")
    assert "(Get-Content $lock -TotalCount 1) -eq $owner" in PS


def test_restore_path_writes_complete_before_exit():
    """生き残った見張りが AC を無人で起動しないよう、-RestoreTag でも <tag>.complete を書く（catch と同じ）。"""
    r = _restore_path()
    i = r.index('"$dir\\$RestoreTag.complete"')
    assert i < r.index("exit 0") and i < r.index("exit 3")


def test_remote_active_is_forced_off_and_verified():
    m = _main_path()
    assert "Set-Key $t 'REMOTE' 'ACTIVE' '0'" in m
    assert "[REMOTE]`r`nACTIVE=0" in m                                                 # 節が無ければ足す
    verify = next(l for l in m.splitlines() if "race.ini was not set as expected" in l)
    assert "(Get-Key $t 'REMOTE' 'ACTIVE') -ne '0'" in verify                           # 節の中だけを見る
    assert m.index("'REMOTE' 'ACTIVE'") < m.index('WriteAllText("$cfg\\race.ini"')


def test_run_sh_stops_on_marker_and_refusal():
    assert "IN_USE" in SH and "INUSE" in SH
    assert 'grep -q "REFUSED:"' in SH
    assert 'grep -m1 "REFUSED:"' in SH                                                 # 理由の行は tail -5 から外れうる
    # 断られたときは戻し（restore_remote）を呼ばずに止まる
    i = SH.index('grep -q "REFUSED:"')
    assert SH.index("exit 1", i) < SH.index("restore_remote", i)
    assert "-MinIdleMinutes" in SH
    assert "承認制" not in SH
    assert re.search(r"IDLE_MIN", SH)


def _watcher_finally():
    w = _watcher()
    return w[w.index("\nfinally {"):]


def test_watcher_checks_run_is_over_before_starting_ac():
    """見張りは AC を起動する前に <tag>.complete と run.lock の持ち主を確かめ、終わった試走なら何も触らずに抜ける
    （起動に失敗した後や -RestoreTag の後まで生き残った見張りが、AC を無人で起動しないように）。"""
    w = _watcher()
    start = w.index("Start-Process")
    complete = w.index('Test-Path "`$dir\\`$tag.complete"')
    own = w.index("Test-OwnLock)")
    skip = w.index("if(`$over) {")
    assert complete < start and own < start and skip < start
    # 抜けるのは try の外（finally の戻しを通らない）で、exit の前に AC・ini・ロックに触らない
    line = next(l for l in w.splitlines() if l.startswith("if(`$over) {"))
    assert "exit 0" in line
    main_try = w.index("\ntry {\n if(`$dryrun) {")
    assert skip < main_try
    checks = w[w.index("\n`$over=`$null\ntry {"):skip]                                # 検査だけを包む try（finally は無い）
    assert "finally" not in checks and "exit" not in checks
    for bad in ("Start-Process", "Copy-Item", "Remove-Item", "Kill", "Stop-Process"):
        assert bad not in line
    # 持ち主の確かめ方: run.lock の 1 行目が自分のタグ（読めなければ持っていない扱い）
    f = next(l for l in w.splitlines() if l.startswith("function Test-OwnLock"))
    assert "run.lock" in f and "-eq `$tag" in f and "return `$false" in f


def test_watcher_finally_writes_back_only_while_lock_is_ours():
    """finally は run.lock が自分のタグのときだけ acs を閉じ、ini を書き戻す（acs を待つ前と書き戻しの直前の 2 回）。
    <tag>.complete はプローブがふつうの終わりに書くので、書き戻しを止める理由にしない。"""
    f = _watcher_finally()
    kill = f.index("Get-Process acs")
    copy = f.index("Copy-Item \"`$dir\\backup-`$tag\\race.ini\"")
    checks = [i for i in range(len(f)) if f.startswith("Test-OwnLock", i)]
    assert len(checks) >= 2
    assert checks[0] < kill                                                            # acs を閉じる前
    assert kill < checks[1] < copy                                                     # 書き戻しの直前
    kill_line = next(l for l in f.splitlines() if "Get-Process acs" in l and "WaitForExit" in l)
    assert kill_line.lstrip().startswith("if(-not `$dryrun -and (Test-OwnLock)) {")        # 試しの回はどの acs も待たず閉じない
    copy_gate = next(l for l in f.splitlines() if "if(-not (Test-OwnLock))" in l)
    assert copy_gate.rstrip().endswith("} else {")
    assert ".complete" not in f[:copy]                                                 # .complete では書き戻しを止めない
    # ロックの解放と restored の記録も、持ち主のときの枝の中
    assert copy < f.index("restored-`$tag.txt") < f.rindex("run.lock")


def test_restored_false_counts_as_not_restored():
    m = _main_path()
    line = next(l for l in m.splitlines() if l.startswith("$unrestored="))
    assert "Test-RunRestored" in line
    assert "Test-Path \"$dir\\restored-" not in line                                   # 有るだけでは戻った扱いにしない
    msg = next(l for l in m.splitlines() if l.startswith("if ($unrestored.Count -gt 0)"))
    assert "restored=False" in msg and "backup-<tag>" in msg and "-RestoreTag" in msg
    # 判定: restored=False の行が 1 つでもあれば戻っていない。両方の ini の restored=True の行が要る
    f = PS[PS.index("function Test-RestoredFile"):PS.index("if ($RestoreTag) {")]
    assert "restored=False" in f and "StartsWith" in f
    assert "'race.ini restored=True','video.ini restored=True'" in f
    assert "launchfail-$n.txt" in f
    # 3 つの記録のどれかが restored=False なら戻っていない（-RestoreTag の記録がある場合を除く）。詳しくは次のテスト
    t = f[f.index("function Test-RunRestored"):]
    assert "return $false" in t and "before-restoretag.txt" in t
    # 関数は -RestoreTag の分岐より前に定義する（その分岐でも使う）
    assert PS.index("function Test-RestoredFile") < PS.index("if ($RestoreTag) {")


def test_restore_tag_replaces_a_restored_false_file():
    """-RestoreTag で戻せたら、restored=False の restored-<tag>.txt を退けて書き直す（そのままだと次の試走をずっと断る）。"""
    r = _restore_path()
    assert "Test-RestoredFile $rf" in r
    assert "before-restoretag.txt" in r
    assert r.index("Move-Item $rf") < r.index("Set-Content $rf")
    assert "-not (Test-Path \"$dir\\restored-$RestoreTag.txt\")" not in r


def test_in_use_marker_accepts_extensions():
    f = PS[PS.index("function Get-InUseMarker"):PS.index("function Test-RestoredFile")]
    assert "-eq 'IN_USE'" in f and "-like 'IN_USE.*'" in f
    assert "-Force" in f                                                                # 隠しファイルも見る
    assert r"ni $HOME\Documents\emperor-validation\IN_USE" in PS                     # 作り方を書いておく
    assert 'Test-Path "$dir\\IN_USE"' not in PS                                        # 名前の完全一致だけの検査を残さない
    st = next(l for l in SH.splitlines() if l.startswith("st=$(ps "))
    assert "IN_USE'" in st and "IN_USE.*'" in st
    assert "$_" not in st                                                               # ps() の引用で $_ が崩れる
    assert "ni $HOME" in SH


def test_lock_is_removed_when_writing_the_tag_fails():
    g = PS[PS.index("function Get-Lock"):PS.index("$backup=")]
    create = g.index("'CreateNew'")
    write = g.index("$fs.Write(")
    # CreateNew の失敗（他の試走のロック）と、作れた後の書き込みの失敗を別の catch にする
    assert g.index("REFUSED: another run holds") < write
    after = g[write:]
    assert "$fs.Flush()" in after                                                       # 書き込みの失敗は Dispose ではなくここで出す
    c = after[after.index("} catch {"):]
    assert c.index("Remove-Item $lock") < c.index("throw \"REFUSED: could not write")
    assert create < write
    # 他の試走のロックの枝では消さない（古いロックの決まりだけ）
    other = g[create:write]
    assert other.count("Remove-Item $lock") == 1 and "continue" in other


def test_in_use_and_acs_are_rechecked_right_before_registering_the_watcher():
    m = _main_path()
    reg = m.index('Register-ScheduledTask -TaskName "Emperor-Probe-$Tag"')
    ini = m.index('WriteAllText("$cfg\\video.ini"')
    marker = m.rindex("$inUse=@(Get-InUseMarker)", 0, reg)
    acs = m.rindex("Get-Process acs", 0, reg)
    assert ini < marker < reg and ini < acs < reg
    assert m.index("$inUse=@(Get-InUseMarker)") < m.index("Get-Lock; $locked=$true")       # 最初の検査も残す
    # 断る文言は REFUSED: ではなく REFUSED LATE:（ini を変えた後なので run.sh に戻させる）。try の中で catch が戻す
    throws = [l for l in m[ini:reg].splitlines() if "throw" in l]
    assert not any("REFUSED:" in l for l in throws)
    late = [l for l in throws if "REFUSED LATE:" in l]
    assert len(late) == 2
    assert m.index("$registered=$true") > reg
    nb = SH.index('if ! echo "$LOUT" | grep -q "^started $T"')
    assert SH.index('grep -m1 "REFUSED LATE:"', nb) < SH.index("restore_remote", nb)


def test_watcher_refuses_when_user_is_on_the_pc_before_writing_watching():
    """登録直前の再確認から AC の起動までの窓: 見張りも watching-<tag>.txt を書く前に IN_USE（IN_USE.*）と acs を見て、
    当たれば skipped-<tag>.txt だけ書いて抜ける（ユーザーの AC の横に 2 つ目を起動しない）。起動側はそれを見て REFUSED LATE で断る。"""
    w = _watcher()
    watching = w.index('[IO.File]::WriteAllText("`$dir\\watching-`$tag.txt"')
    marker = w.index("-eq 'IN_USE' -or `$_.Name -like 'IN_USE.*'")
    acs = w.index("if(-not `$over -and (Get-Process acs")
    skip = w.index("if(`$over) {")
    complete = w.index('Test-Path "`$dir\\`$tag.complete"')
    assert complete < marker < acs < watching < skip < w.index("Start-Process")
    assert "if(-not `$over) { [IO.File]::WriteAllText(\"`$dir\\watching-`$tag.txt\"" in w    # 検査に当たらなかったときだけ
    assert "Get-ChildItem `$dir -Force" in w[:skip]                                     # 隠しファイルも見る
    m = _main_path()
    reg = m.index('Register-ScheduledTask -TaskName "Emperor-Probe-$Tag"')
    wait = m.index("while (-not (Test-Path \"$dir\\watching-$Tag.txt\")", reg)
    assert "skipped-$Tag.txt" in m[wait:m.index("\n", wait)]                             # 待つ間に skipped も見る
    refuse = next(l for l in m[wait:].splitlines() if l.startswith('if (Test-Path "$dir\\skipped-$Tag.txt")'))
    assert "REFUSED LATE:" in refuse and "REFUSED:" not in refuse
    assert m.index(refuse) < m.index("the watching task did not start")


def test_launch_catch_writes_complete_first():
    """起動の失敗の catch は .complete を最初に書く（ini の戻しやタスクの登録解除の 1〜3 秒の間に、遅れて動き出した見張りが
    検査を通って AC を起動しないように）。"""
    c = _catch()
    done = c.index('Set-Content "$dir\\$Tag.complete"')
    assert done < c.index('Copy-Item "$backup\\race.ini"')
    assert done < c.index("Stop-ScheduledTask") and done < c.index("Unregister-ScheduledTask")
    assert c.count(".complete\"") == 1


def test_watcher_closes_its_own_ac_even_when_lock_is_not_ours():
    f = _watcher_finally()
    line = next(l for l in f.splitlines() if "if(-not (Test-OwnLock))" in l)
    branch = line[:line.rindex("} else {")]
    assert "`$p -and -not `$p.HasExited" in branch and "`$p.Kill()" in branch
    assert "Get-Process acs" not in branch                                              # 他の acs は閉じない
    assert "`$p=`$null" in _watcher().splitlines()[1]


def test_own_lock_read_is_retried():
    f = next(l for l in _watcher().splitlines() if l.startswith("function Test-OwnLock"))
    assert "for(`$r=0;`$r -lt 3;`$r++)" in f and "Start-Sleep -Milliseconds" in f
    assert "if(-not (Test-Path \"`$dir\\run.lock\")){ return `$false }" in f             # 無ければすぐ持っていない扱い


def test_unrestored_message_offers_keeping_the_current_ini():
    msg = next(l for l in _main_path().splitlines() if l.startswith("if ($unrestored.Count -gt 0)"))
    assert "kept-backup-<tag>" in msg
    assert "Filter 'backup-*'" in _main_path()                                          # kept-backup-* は数えない


def test_idle_recheck_limit_is_documented():
    m = _main_path()
    reg = m.index('Register-ScheduledTask -TaskName "Emperor-Probe-$Tag"')
    note = m[m.rindex("# Re-check right before", 0, reg):reg]
    assert "Get-IdleSeconds" in note and "not repeated" in note


def test_skipped_watcher_path_releases_our_lock():
    """見張りが skipped で抜けた（REFUSED LATE）とき、見張りは何も持たないので catch が run.lock を外す（Remove-OwnLock は持ち主を確かめる）。"""
    c = _catch()
    line = next(l for l in c.splitlines() if "skipped-$Tag.txt" in l)
    assert "Remove-OwnLock $Tag" in line and "$locked" in line


def test_any_restored_false_record_blocks_unless_restoretag_record():
    f = PS[PS.index("function Test-RunRestored"):PS.index("if ($RestoreTag) {")]
    for n in ("restored-$n.txt", "launchfail-$n.txt", "restored-$n.before-restoretag.txt"):
        assert n in f
    assert "restored by run.sh (RestoreTag)" in f
    assert f.index("restored by run.sh (RestoreTag)") < f.index("restored-$n.before-restoretag.txt")
    msg = next(l for l in _main_path().splitlines() if l.startswith("if ($unrestored.Count -gt 0)"))
    assert "user alone" in msg and "agents must not" in msg
    assert "ユーザーだけ" in SH and "エージェントはしない" in SH
    plan = (Path(__file__).resolve().parent.parent / "docs/superpowers/plans/2026-11-29-dash-emperor-m1.md").read_text(encoding="utf8")
    assert "ユーザーだけが決める" in plan and "エージェントはしない" in plan


def test_launch_catch_captures_error_first():
    c = _catch()
    assert c.index("$err = $_ | Out-String".replace("$err = ", "$err=")) < c.index('Set-Content "$dir\\$Tag.complete"')
    assert not any(l.strip().startswith("$err=") for l in c.splitlines()[c.splitlines().index(next(l for l in c.splitlines() if "$err=$_" in l)) + 1:])


# --- 見張りの中で呼ぶコマンドの検査（2026-11-29 の M2 の初回の試走で、見張りが watching も skipped も書かずに消えた件から） ---
# 見張りは別の PowerShell のプロセスで動くので、launch.ps1 の関数（Get-InUseMarker・Remove-OwnLock など）は見えない。
# 見張りが呼ぶ Verb-Noun のコマンドは、見張りの中で定義した関数か、次の PowerShell 組み込みだけにする。
PS_BUILTINS = {
    "Add-Content", "Add-Type", "Copy-Item", "ForEach-Object", "Get-ChildItem", "Get-CimInstance", "Get-Content",
    "Get-Date", "Get-FileHash", "Get-Item", "Get-Process", "Join-Path", "Move-Item", "New-Object", "Out-Null",
    "Out-String", "Remove-Item", "Select-Object", "Set-Content", "Split-Path", "Start-Process", "Start-Sleep",
    "Stop-Process", "Test-Path", "Where-Object",
}
_PS_COMMAND = re.compile(r"(?<![\w$`.-])([A-Z][a-z]+-[A-Z][A-Za-z]+)(?![\w-])")
_PS_FUNCTION = re.compile(r"(?m)^\s*function ([A-Za-z]+-[A-Za-z]+)\b")


def undefined_commands(body):
    """body が呼ぶ Verb-Noun のコマンドのうち、body の中で定義されておらず組み込みの許可にも無いもの。
    body の中の関数は、定義より前で呼んでいれば（その時点ではまだ無いので）それも返す。"""
    defined = {m.group(1): m.start() for m in _PS_FUNCTION.finditer(body)}
    bad = set()
    for m in _PS_COMMAND.finditer(body):
        name = m.group(1)
        if name in defined:
            if m.start() < defined[name] and not body[:m.start()].endswith("function "):
                bad.add(name + " (called before it is defined)")
        elif name not in PS_BUILTINS:
            bad.add(name)
    return bad


def _idle_src():
    s = PS.index("$src=@'")
    return PS[s:PS.index("\n'@\n", s)]


def test_watcher_calls_only_its_own_functions_and_builtins():
    assert undefined_commands(_watcher()) == set()
    assert undefined_commands(_idle_src()) == set()
    # 許可の一覧に launch.ps1 の関数を入れない（入れると見張りから呼んでも通ってしまう）
    outer = set(_PS_FUNCTION.findall(PS[:PS.index('$body=@"')]))
    assert outer and not (outer & PS_BUILTINS)


def test_watcher_does_not_use_any_launch_ps1_function():
    """Verb-Noun でない外側の関数（Q など）も、見張りの中に単独の語として出てこない（PowerShell は大文字小文字を区別しない）。"""
    w = _watcher()
    outer = re.findall(r"(?m)^function ([\w-]+)", PS[:PS.index('$body=@"')])
    assert "Q" in outer and "Get-InUseMarker" in outer
    for name in outer:
        assert not re.search(r"(?<![\w$`.-])" + re.escape(name) + r"(?![\w-])", w, re.I), name


def test_command_check_catches_a_missing_or_outer_helper():
    """検査が空振りでないこと: 見張りの関数の定義を消す・launch.ps1 の関数を呼ばせると、それが返る。"""
    w = _watcher()
    assert undefined_commands(w.replace("function Test-OwnLock", "function Test-OwnLockOld")) == {"Test-OwnLock"}
    assert undefined_commands(w.replace("`$over=`$null\n", "`$over=`$null; `$m=Get-InUseMarker\n")) == {"Get-InUseMarker"}
    # 定義より前で呼ぶのも見つける（PowerShell は上から順に実行するので、その時点では関数が無い）
    moved = w.replace("`$over=`$null\n", "`$x=Read-Shared `$lg\n`$over=`$null\n", 1)
    late = moved.replace(next(l for l in moved.splitlines() if l.startswith("function Read-Shared")) + "\n", "")
    late += "\n" + next(l for l in w.splitlines() if l.startswith("function Read-Shared"))   # 定義を最後へ
    assert "Read-Shared (called before it is defined)" in undefined_commands(late)


def test_launcher_checks_the_watcher_with_the_real_parser_before_registering():
    m = _main_path()
    reg = m.index('Register-ScheduledTask -TaskName "Emperor-Probe-$Tag"')
    parse = m.index("[System.Management.Automation.Language.Parser]::ParseInput($body")
    cmds = m.index("$unknown.Count -gt 0")
    assert m.index("$body=@\"") < parse < cmds < reg
    # launch.ps1 の関数（モジュールの無い Function）は見張りから見えないので数えない
    assert "$_.CommandType -ne 'Function' -or $_.ModuleName }" in m                   # 5.1 の Get-FileHash はモジュールの関数


def test_watcher_writes_started_first_and_its_errors_to_err():
    lines = _watcher().splitlines()
    assert lines[2].startswith('try { [IO.File]::WriteAllText("`$dir\\watcher-`$tag.started"')
    w = _watcher()
    checks_catch = next(l for l in w.splitlines() if l.startswith("} catch {") and "check before starting AC failed" in l)
    assert "Add-WatcherErr" in checks_catch and "`$over=" in checks_catch                 # 失敗しても skipped を書いて抜ける
    main_catch = next(l for l in w.splitlines() if l.startswith("} catch {") and "main part failed" in l)
    assert "error-`$tag.txt" in main_catch and "Add-WatcherErr" in main_catch
    assert "watcher-`$tag.err" in next(l for l in w.splitlines() if l.startswith("function Add-WatcherErr"))
    # 本体全体は try で包まない（finally の中の .NET の例外で戻しが飛ばされないように）: 最上位の try は検査と本体の 2 つ
    assert sum(1 for l in w.splitlines() if l == "try {") == 2


def test_dry_run_never_starts_acs_and_ends_like_a_normal_run():
    assert "[int]$DryRun=0" in PS
    w = _watcher()
    assert "`$dryrun=$DryRun" in w.splitlines()[1]
    branch = w.index(" if(`$dryrun) {")
    other = w.index(" } else {", branch)
    dry = w[branch:other]
    assert "dryrun-`$tag.txt" in dry
    for bad in ("Start-Process", "Kill", "Stop-Process", "CloseMainWindow", "Copy-Item", "Remove-Item"):
        assert bad not in dry
    assert w.count("Start-Process") == 1 and w.index("Start-Process") > other            # 起動は試しでない枝だけ
    f = _watcher_finally()
    assert "dryrun=`$([bool]`$dryrun)" in f
    kill_line = next(l for l in f.splitlines() if "Get-Process acs" in l and "WaitForExit" in l)
    assert "-not `$dryrun" in kill_line                                                 # 試しの回はユーザーの acs を待たず閉じない
    # 試しの回も書き戻し・restored の記録・ロックの解放はふつうと同じ（finally は dryrun で分けない）
    assert f.count("`$dryrun") == 2


def test_launch_failure_records_the_task_state_before_removing_it():
    c = _catch()
    diag = c.index("Get-ScheduledTaskInfo")
    assert diag < c.index("Stop-ScheduledTask") and diag < c.index("Unregister-ScheduledTask")
    for k in ("last_result=", "task_argument_length=", "watcher_powershell_since_start=", "watcher_started_file=",
              "started_400=", "stopped_403="):
        assert k in c
    out = next(l for l in c.splitlines() if "launchfail-$Tag.txt" in l)
    assert "+$diag+" in out
    assert "$startAt=Get-Date" in _main_path() and "$startAt=$null" in _main_path()


def test_run_sh_fetches_watcher_records_on_every_path_and_passes_dryrun():
    f = SH[SH.index("fetch_records() {"):SH.index("\n}\n", SH.index("fetch_records() {"))]
    for name in ("watcher-$T.started", "watcher-$T.err", "watching-$T.txt", "skipped-$T.txt", "launchfail-$T.txt",
                 "dryrun-$T.txt", "restored-$T.txt", "error-$T.txt", "watcher-$T.ps1"):
        assert name in f
    nb = SH.index('if ! echo "$LOUT" | grep -q "^started $T"')
    fail = SH[nb:SH.index("\nfi\n", nb)]
    assert fail.index("restore_remote") < fail.index("fetch_records") < fail.index("exit 1")
    assert SH.count("fetch_records") == 3                                                 # 定義・失敗の枝・ふつうの終わり
    assert "-DryRun $DRYRUN" in SH and 'T="dry_$T"' in SH
    assert 'dryrun-$T.txt がありません' in SH


# --- タスクの引数の長さ（2026-11-29 の空運転 dry_susp_drift_20261129_130813 から） ---
# 同じ登録（conhost.exe --headless powershell.exe …、Interactive、Limited）で、引数 2198 字（使用中の確認）と約 9770 字
# （M1 の見張り）は動き、17561 字（-EncodedCommand の見張り）は LastTaskResult 0x80070005 で powershell が起動しなかった
# （約 13280 字の b08077a も起動せず）。上限の正確な値と、どこが断っているかは分かっていない。そこで、見張りは
# ファイルにして -File で渡し、どのタスクの引数も動いた実績のある長さ以下に保つ。
TASK_ARG_SEEN_WORKING = 9770


def _encoded_len(text):
    n = len(text.encode("utf-16-le"))
    return (n + 2) // 3 * 4


def test_watcher_task_runs_a_file_not_an_encoded_command():
    m = _main_path()
    arg = next(l for l in m.splitlines() if l.startswith("$taskArg="))
    assert "-File \"'+$watcherFile+'\"" in arg and "-ExecutionPolicy Bypass" in arg
    assert "EncodedCommand" not in arg and "$encoded" not in m and "$body" not in arg
    assert '$watcherFile="$dir\\watcher-$Tag.ps1"' in m
    write = m.index("[IO.File]::WriteAllText($watcherFile,$body,(New-Object Text.UTF8Encoding($true)))")
    assert m.index("ParseInput($body") < write < m.index("ReadAllText($watcherFile) -ne $body") < m.index("Register-ScheduledTask -TaskName \"Emperor-Probe-$Tag\"")
    # 最も長いパスを入れても短い（Windows のパスの上限 260 字で見積もる）
    fixed = arg.replace("$taskArg='", "").replace("'+$watcherFile+'", "").rstrip("'")
    assert len(fixed) + 260 < 1000


def test_every_task_argument_stays_within_the_length_seen_working():
    """-EncodedCommand で渡すのは使用中の確認だけ。その引数（長めのパスで見積もる）が、動いた実績のある長さ以下。"""
    prefix = "--headless powershell.exe -NoProfile -NonInteractive -EncodedCommand "
    src = _idle_src()[len("$src=@'\n"):].replace("@FILE@", "C:\\Users\\" + "u" * 64 + "\\Documents\\emperor-validation\\idle-" + "t" * 80 + ".txt")
    assert len(prefix) + _encoded_len(src) <= TASK_ARG_SEEN_WORKING
    assert PS.count("-EncodedCommand '+$enc)") == 1 and PS.count("EncodedCommand '+") == 1


def test_run_sh_variables_are_not_followed_by_non_ascii():
    """bash は $OUT（ の全角文字を変数名の続きと読むことがある（2026-11-29 の空運転で「OUT…: unbound variable」）。${OUT} と書く。"""
    bad = [(i, m.group(0)) for i, l in enumerate(SH.splitlines(), 1)
           for m in re.finditer(r"\$[A-Za-z_][A-Za-z0-9_]*(?=[^\x00-\x7f])", l)]
    assert bad == []


# --- 2026-11-29 の最終レビューの直し（まだ Windows で動かしていない） ---
def test_watcher_checks_idle_before_start_process():
    """見張りもユーザーのセッションで GetLastInputInfo を直に読み、同じ上限より新しい操作があれば skipped で抜ける
    （起動側の確認は控え・車の展開の前の 1 回だけなので、その後の数十秒の操作を見落とさない）。"""
    w = _watcher()
    assert "`$minIdle=$($MinIdleMinutes*60)" in w.splitlines()[1]                     # 同じ上限（IDLE_MIN=0 で 0）
    checks = w[w.index("\n`$over=`$null\ntry {"):w.index("if(`$over) {")]
    idle = checks.index("GetLastInputInfo")
    assert checks.index("if(-not `$over -and (Get-Process acs") < checks.index("if(-not `$over -and `$minIdle -gt 0){") < idle
    assert idle < checks.index('WriteAllText("`$dir\\watching-`$tag.txt"')                # watching を書く前
    assert "Add-Type -TypeDefinition" in checks
    assert "(uint)Environment.TickCount - l.dwTime" in checks                          # 25 日を超える稼働でも負にしない
    gate = next(l for l in checks.splitlines() if "`$idleSeen -lt 0" in l)
    assert "`$over=" in gate and "`$idleSeen -lt `$minIdle" in gate                    # 失敗も当たりも skipped（閉じる側に倒す）
    assert idle < w.index("Start-Process")
    # 見張りの中の C# は 1 行の単一引用の文字列（ヒアストリングを入れ子にしない）
    assert '@"' not in w[len('$body=@"'):] and "'@" not in w
    # 試しの回の記録で、見張りの確認が動いたことが見える
    assert "watcher_idle_s=`$idleSeen" in w[w.index(" if(`$dryrun) {"):w.index(" } else {", w.index(" if(`$dryrun) {"))]


def test_watcher_rechecks_complete_right_before_start_process():
    w = _watcher()
    other = w.index(" } else {", w.index(" if(`$dryrun) {"))
    start = w.index("Start-Process")
    line = next(l for l in w[other:start].splitlines() if ".complete" in l)
    assert 'Test-Path "`$dir\\`$tag.complete"' in line and "throw" in line
    assert w.index(line) > w.index("`$env:SteamAppId") and w.index(line) < start
    assert "Start-Process" not in line                                                 # 起動は 1 か所だけ


def test_run_sh_ssh_and_scp_share_the_keepalive_options():
    line = next(l for l in SH.splitlines() if l.startswith("O="))
    assert line.startswith("O=(") and line.endswith(")")                               # 配列（語の分け方を引用に任せない）
    for opt in ("BatchMode=yes", "ConnectTimeout=10", "ServerAliveInterval=15", "ServerAliveCountMax=4"):
        assert "-o " + opt in line
    code = [l for l in SH.splitlines() if not l.lstrip().startswith("#")]
    ssh = [l for l in code if re.search(r"(?<![\w-])ssh [\"$-]", l)]                     # 呼び出し（文中の「ssh が」は除く）
    scp = [l for l in code if re.search(r"(?<![\w-])scp [\"$-]", l)]
    assert len(ssh) == 3 and len(scp) == 3
    for l in ssh:
        assert 'ssh "${O[@]}" "$GAME_PC" ' in l, l
    for l in scp:
        assert 'scp "${O[@]}" -q ' in l, l
    assert "$O " not in SH and "${O}" not in SH


def test_run_sh_options_array_expands_to_separate_words():
    import shutil
    import subprocess
    bash = "/bin/bash" if Path("/bin/bash").exists() else shutil.which("bash")      # run.sh の #! と同じ bash
    if not bash:
        import pytest
        pytest.skip("bash がない")
    line = next(l for l in SH.splitlines() if l.startswith("O="))
    out = subprocess.run([bash, "-c", "set -u; " + line + '; printf "%s\\n" "${O[@]}"'],
                         capture_output=True, text=True, check=True).stdout.splitlines()
    assert out == ["-o", "BatchMode=yes", "-o", "ConnectTimeout=10", "-o", "ServerAliveInterval=15",
                   "-o", "ServerAliveCountMax=4"]


def test_own_driver_kn5_is_sent_and_installed():
    """自作の運転手（tools/driver.py）: run.sh は build/driver/dash_emperor_driver.kn5 が無ければ止まり、車の zip と一緒に送る。
    launch.ps1 は自分の車のときだけ content\\driver\\dash_emperor_driver.kn5 に上書きで置き、大きさを照らす（神奈中バス MOD と同じ）。"""
    assert 'build/driver/dash_emperor_driver.kn5 がありません' in SH
    assert 'DRV="$ROOT/build/driver/dash_emperor_driver.kn5"' in SH and '${DRV:+"$DRV"}' in SH
    own = PS.index("if ($ownCar) {")
    i = PS.index('Copy-Item "$dir\\dash_emperor_driver.kn5" "$ac\\content\\driver\\dash_emperor_driver.kn5" -Force')
    assert own < i < PS.index("} else {", own)
    assert "driver_no_HANS" not in PS and "driver_no_HANS" not in SH
