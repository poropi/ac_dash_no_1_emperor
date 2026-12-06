# Copied from ~/Documents/develop/ac_kanachu_bus/tools/ac/launch.ps1 (renamed: car dash_emperor, folder Documents\emperor-validation,
# Lua app EmperorProbe, task Emperor-Probe-<tag>; our driver model is dash_emperor_driver.kn5 under content\driver).
# Runs are started at our discretion (no per-run approval), so before touching anything this script refuses when:
#  - the user placed the marker file Documents\emperor-validation\IN_USE or IN_USE.<ext> such as IN_USE.txt (the user's
#    own "do not run now" switch; make it with  ni $HOME\Documents\emperor-validation\IN_USE  and delete it to allow runs).
#    IN_USE and acs are checked again right before the watcher is registered (REFUSED LATE, restored by the catch);
#  - acs is running, or a previous run is not restored (restored-<tag>.txt / launchfail-<tag>.txt saying restored=False
#    does not count: restore from backup-<tag> first);
#    (the watcher also checks, before it writes watching-<tag>.txt: <tag>.complete, run.lock owner, IN_USE, acs, and the
#    keyboard/mouse idle time below; it checks <tag>.complete once more right before Start-Process);
#  - the user used keyboard/mouse on the game PC within -MinIdleMinutes (default 10; 0 skips this check).
#    GetLastInputInfo only sees the session it runs in, and this script runs in the ssh session, so the check runs as a
#    short Interactive scheduled task (Emperor-Idle-<tag>, the same way the watcher below starts AC on the user's desktop)
#    that writes the idle seconds to idle-<tag>.txt. No answer within 30 s means refuse (fail closed).
#    Limits: only keyboard/mouse count; gamepad/wheel input and passive use (video, a render) do not reset it, so the
#    IN_USE marker is the way to block those.
#    The watcher repeats this idle check itself (it already runs in the user's session, so it calls GetLastInputInfo
#    directly, same limit) right before it would start AC; a hit writes skipped-<tag>.txt (REFUSED LATE, restored).
# Verified on the game PC on 2026-11-29: the normal path (a dry run + 8 real runs: launcher idle task, lock, watcher run
# from a file with -File, restore). Refusal/recovery branches were not all exercised there. New and NOT yet run on
# Windows (added after that, 2026-11-29): the
# watcher's own idle check (Add-Type GetLastInputInfo in the watcher) and its <tag>.complete re-check right before
# Start-Process; run.sh's ssh/scp keep-alive options.
#  - another run holds Documents\emperor-validation\run.lock (created with CreateNew, first line = tag). The watcher
#    removes it at the end; -RestoreTag removes it when that tag owns it; a lock older than 1 h is removed when acs is
#    not running.
# race.ini also gets [REMOTE] ACTIVE=0 so an ini left by an online session cannot make AC join a server.
# -DryRun 1 (run.sh: DRYRUN=1) tests this harness on the game PC without starting the game: every check, the backup,
# the car/app install, the race.ini check, the lock, the watcher task and the watcher's own checks run as usual, but the
# watcher writes dryrun-<tag>.txt instead of starting acs, then restores, writes restored-<tag>.txt and releases the
# lock exactly like a normal end. The watcher writes watcher-<tag>.started as its first statement and its errors to
# watcher-<tag>.err; a launch that fails after the task was registered adds the task's state to launchfail-<tag>.txt.
param([string]$Tag,[string]$Track,[string]$Layout='',[string]$Mode='drive',[int]$Duration=30,[string]$Car='dash_emperor',[int]$NoProbe=0,[string]$Skin='',[int]$Night=0,[string]$RestoreTag='',[int]$MinIdleMinutes=10,[int]$DryRun=0)
$ErrorActionPreference='Stop'; $ProgressPreference='SilentlyContinue'
if ($Layout -eq 'NONE') { $Layout='' }
$dir=Join-Path $env:USERPROFILE 'Documents\emperor-validation'
$ac='C:\Program Files (x86)\Steam\steamapps\common\assettocorsa'
$cfg=Join-Path $env:USERPROFILE 'Documents\Assetto Corsa\cfg'
$car=$Car; $ownCar=($Car -eq 'dash_emperor')
$lock="$dir\run.lock"
function Q([string]$s) { return $s.Replace("'","''") }   # double single quotes in values embedded in single-quoted strings
function Remove-OwnLock([string]$owner) {
  # remove run.lock only when its first line is $owner (never another run's lock)
  try { if ((Test-Path $lock) -and ((Get-Content $lock -TotalCount 1) -eq $owner)) { Remove-Item $lock -Force } } catch {}
}
function Get-InUseMarker {
  # The user's "do not run now" switch: Documents\emperor-validation\IN_USE, or IN_USE.<anything> (IN_USE.txt made from
  # Explorer's New > Text Document). Make it in PowerShell with:  ni $HOME\Documents\emperor-validation\IN_USE
  # and delete it to allow runs again. Returns the marker names found (empty when none).
  return @(Get-ChildItem $dir -Force -ErrorAction SilentlyContinue | Where-Object { $_.Name -eq 'IN_USE' -or $_.Name -like 'IN_USE.*' } | ForEach-Object { $_.Name })
}
function Test-RestoredFile([string]$f,[string[]]$need) {
  # $true only when $f exists, has a line starting with each of $need and no line starting with "<x> restored=False"
  # or "restored=False" (a watcher or a failed launch that could not put the ini files back writes restored=False)
  if (-not (Test-Path $f)) { return $false }
  $l=@(Get-Content $f -ErrorAction SilentlyContinue)
  if (@($l | Where-Object { $_ -match '^(\S+ )?restored=False' }).Count -gt 0) { return $false }
  foreach ($x in $need) { if (@($l | Where-Object { $_.StartsWith($x) }).Count -eq 0) { return $false } }
  return $true
}
function Test-RunRestored([string]$n) {
  # a run counts as restored when restored-<n>.txt says both ini files are restored=True. restored-<n>.txt decides alone
  # whenever it exists (a watcher restored=False must not be hidden by launchfail restored=True); without it, launchfail-<n>.txt
  # must say restored=True. ANY restored=False record for the tag (restored-<n>.txt, launchfail-<n>.txt or
  # restored-<n>.before-restoretag.txt) means not restored, even when the others are withdrawn, unless the current
  # restored-<n>.txt was written by -RestoreTag ("restored by run.sh (RestoreTag)", written only after the SHA256 of both ini files matched).
  $need=@('race.ini restored=True','video.ini restored=True')
  $rt="$dir\restored-$n.txt"
  if ((Test-Path $rt) -and (Test-RestoredFile $rt $need) -and (@(Get-Content $rt -ErrorAction SilentlyContinue | Where-Object { $_.StartsWith('restored by run.sh (RestoreTag)') }).Count -gt 0)) { return $true }
  foreach ($x in @($rt,"$dir\launchfail-$n.txt","$dir\restored-$n.before-restoretag.txt")) {
    if ((Test-Path $x) -and (@(Get-Content $x -ErrorAction SilentlyContinue | Where-Object { $_ -match '^(\S+ )?restored=False' }).Count -gt 0)) { return $false }
  }
  if (Test-Path $rt) { return (Test-RestoredFile $rt $need) }
  return (Test-RestoredFile "$dir\launchfail-$n.txt" @('restored=True'))
}
if ($RestoreTag) {
  # Cleanup called from run.sh: if acs is not running, restore from backup-$RestoreTag and check SHA256
  # First tell a watcher that may still be alive to close AC and restore (same as the launch catch path below)
  if (Test-Path $dir) { try { Set-Content "$dir\$RestoreTag.complete" "restore requested" } catch {} }
  $b="$dir\backup-$RestoreTag"
  if (-not (Test-Path $b)) { Remove-OwnLock $RestoreTag; "RESTORE: backup-$RestoreTag is not there (nothing to restore)"; exit 0 }
  if (Get-Process acs -ErrorAction SilentlyContinue) { "RESTORE SKIPPED: acs is running; restore $b by hand after AC exits"; exit 3 }
  Stop-ScheduledTask -TaskName "Emperor-Probe-$RestoreTag" -ErrorAction SilentlyContinue
  Unregister-ScheduledTask -TaskName "Emperor-Probe-$RestoreTag" -Confirm:$false -ErrorAction SilentlyContinue
  Copy-Item "$b\race.ini","$b\video.ini" $cfg -Force
  if (Test-Path "$ac\apps\lua\EmperorProbe") { Remove-Item "$ac\apps\lua\EmperorProbe" -Recurse -Force }
  $ok=@(foreach($f in 'race.ini','video.ini'){ (Get-FileHash "$cfg\$f" -Algorithm SHA256).Hash -eq (Get-FileHash "$b\$f" -Algorithm SHA256).Hash }) -notcontains $false
  "RESTORE restored=$ok lua_app_in_apps=$(Test-Path "$ac\apps\lua\EmperorProbe")"
  # write restored-<tag>.txt unless a good one is there; a restored=False one (from the watcher) is kept as restored-<tag>.before-restoretag.txt
  $rf="$dir\restored-$RestoreTag.txt"
  if ($ok -and -not (Test-RestoredFile $rf @('race.ini restored=True','video.ini restored=True'))) {
    if (Test-Path $rf) { Move-Item $rf "$dir\restored-$RestoreTag.before-restoretag.txt" -Force }
    @("restored by run.sh (RestoreTag)","race.ini restored=True","video.ini restored=True") | Set-Content $rf
  }
  if ($ok) { Remove-OwnLock $RestoreTag }
  exit $(if($ok){0}else{1})
}
function Get-IdleSeconds {
  # Seconds since the last keyboard/mouse input in the user's interactive session (see the header for why a task)
  $f="$dir\idle-$Tag.txt"; $tn="Emperor-Idle-$Tag"; $txt=$null
  Remove-Item $f -Force -ErrorAction SilentlyContinue
  $src=@'
$ErrorActionPreference='Stop'
try {
Add-Type -TypeDefinition @"
using System;
using System.Runtime.InteropServices;
public static class EmperorIdle {
  [StructLayout(LayoutKind.Sequential)] struct LASTINPUTINFO { public uint cbSize; public uint dwTime; }
  [DllImport("user32.dll")] static extern bool GetLastInputInfo(ref LASTINPUTINFO p);
  public static long Seconds() {
    LASTINPUTINFO l = new LASTINPUTINFO(); l.cbSize = (uint)Marshal.SizeOf(typeof(LASTINPUTINFO));
    if (!GetLastInputInfo(ref l)) return -1;
    return (long)(unchecked((uint)Environment.TickCount - l.dwTime) / 1000);
  }
}
"@
$s=[string][EmperorIdle]::Seconds()
} catch { $s='error: '+($_ | Out-String) }
[IO.File]::WriteAllText('@FILE@', $s)
'@
  $enc=[Convert]::ToBase64String([Text.Encoding]::Unicode.GetBytes($src.Replace('@FILE@',(Q $f))))
  try {
    # -EncodedCommand here is short (about 2200 characters, seen working); the watcher below uses a file instead
    $act=New-ScheduledTaskAction -Execute conhost.exe -Argument ('--headless powershell.exe -NoProfile -NonInteractive -EncodedCommand '+$enc)
    $pr=New-ScheduledTaskPrincipal -UserId $env:USERNAME -LogonType Interactive -RunLevel Limited
    Register-ScheduledTask -TaskName $tn -Action $act -Principal $pr -Force | Out-Null
    Start-ScheduledTask -TaskName $tn | Out-Null   # the function must return only the number
    $w=0; while (-not ((Test-Path $f) -and (Get-Item $f).Length -gt 0) -and $w -lt 30) { Start-Sleep -Seconds 1; $w++ }
    if (Test-Path $f) { $txt=([IO.File]::ReadAllText($f)).Trim() }
  } finally {
    Stop-ScheduledTask -TaskName $tn -ErrorAction SilentlyContinue | Out-Null
    Unregister-ScheduledTask -TaskName $tn -Confirm:$false -ErrorAction SilentlyContinue | Out-Null
    Remove-Item $f -Force -ErrorAction SilentlyContinue
  }
  if (-not $txt) { throw 'REFUSED: the idle check did not answer within 30 s (user not logged on, or the check is broken); not started' }
  $n=0L
  if (-not [long]::TryParse($txt,[ref]$n) -or $n -lt 0) { throw "REFUSED: the idle check gave no number ($txt); not started" }
  return $n
}
function Get-Lock {
  # Create run.lock atomically (CreateNew fails when it exists); one retry after removing a stale lock
  for ($i=0; $i -lt 2; $i++) {
    $fs=$null
    try {
      $fs=[IO.File]::Open($lock,'CreateNew','Write','None')
    } catch {
      if (-not (Test-Path $lock)) { throw }
      $age=((Get-Date)-(Get-Item $lock).LastWriteTime).TotalHours
      $owner=Get-Content $lock -TotalCount 1 -ErrorAction SilentlyContinue
      if ($i -eq 0 -and $age -ge 1 -and -not (Get-Process acs -ErrorAction SilentlyContinue)) { Remove-Item $lock -Force; continue }
      throw "REFUSED: another run holds $lock (tag $owner, $([int]($age*60)) min old); not started. A lock older than 1 h is removed when acs is not running."
    }
    # We created the file, so it is ours: write our tag. If writing fails, remove the file before refusing, or this
    # ownerless lock would block every run for 1 h. Flush so a write error shows here and not in Dispose.
    try {
      $bytes=[Text.Encoding]::ASCII.GetBytes("$Tag`r`n"+(Get-Date).ToString('o')+"`r`n"); $fs.Write($bytes,0,$bytes.Length); $fs.Flush(); $fs.Dispose(); $fs=$null
    } catch {
      $msg=$_.Exception.Message
      try { if ($fs) { $fs.Dispose() } } catch {}
      $rm='removed the ownerless lock'; try { Remove-Item $lock -Force -ErrorAction Stop } catch { $rm='could not remove it either: delete it by hand' }
      throw "REFUSED: could not write the tag to $lock ($msg); $rm; not started"
    }
    return
  }
  throw "REFUSED: could not create $lock; not started"
}
$backup="$dir\backup-$Tag"; $backedUp=$false; $locked=$false; $registered=$false; $startAt=$null
try {
$inUse=@(Get-InUseMarker)
if ($inUse.Count -gt 0) { throw "REFUSED: the user marked the game PC as in use ($dir\$($inUse -join ', ') exists); not started" }
if (Get-Process acs -ErrorAction SilentlyContinue) {throw 'AC is already running'}
# Refuse to start while a previous run is unrestored: the modified ini would become the new backup. A backup-<tag> counts
# as restored only when Test-RunRestored says so; a restored-<tag>.txt or launchfail-<tag>.txt with restored=False does not.
$unrestored=@(Get-ChildItem $dir -Directory -Filter 'backup-*' -ErrorAction SilentlyContinue | Where-Object { -not (Test-RunRestored $_.Name.Substring(7)) } | ForEach-Object { $_.FullName })
if ($unrestored.Count -gt 0) { throw ("previous run is not restored (restored-<tag>.txt or launchfail-<tag>.txt is missing or says restored=False); refusing to start. Copy race.ini/video.ini from backup-<tag> back to $cfg by hand, or run launch.ps1 -RestoreTag <tag> after AC is closed; if the current ini files are already right (restored by hand), the user alone may rename that backup-<tag> folder to kept-backup-<tag> (agents must not; withdrawing the restored/launchfail record does not clear this, any restored=False record counts): "+($unrestored -join ', ')) }
if (-not (Test-Path $dir)) { New-Item -ItemType Directory -Force $dir | Out-Null }
if ($MinIdleMinutes -gt 0) {
  $idle=Get-IdleSeconds
  if ($idle -lt $MinIdleMinutes*60) { throw "REFUSED: the user is using the game PC (last keyboard/mouse input $idle s ago, limit $($MinIdleMinutes*60) s); not started" }
}
Get-Lock; $locked=$true
if (Test-Path $backup) {throw 'Backup already exists'}
New-Item -ItemType Directory $backup | Out-Null
Copy-Item "$cfg\race.ini","$cfg\video.ini" $backup
$backedUp=$true
if ($ownCar) {
  # our car folder is deleted and recreated each run (only this folder is touched under content\cars)
  if (Test-Path "$ac\content\cars\$car") { Remove-Item "$ac\content\cars\$car" -Recurse -Force }
  Expand-Archive "$dir\car.zip" "$ac\content\cars" -Force
  if (-not (Test-Path "$ac\content\cars\$car\$car.kn5")) { throw 'car was not installed' }
  # our driver model: overwrite only this one file under content\driver (it may stay installed after the run)
  if (-not (Test-Path "$dir\dash_emperor_driver.kn5")) { throw 'dash_emperor_driver.kn5 was not sent' }
  New-Item -ItemType Directory -Force "$ac\content\driver" | Out-Null
  Copy-Item "$dir\dash_emperor_driver.kn5" "$ac\content\driver\dash_emperor_driver.kn5" -Force
  if ((Get-Item "$ac\content\driver\dash_emperor_driver.kn5").Length -ne (Get-Item "$dir\dash_emperor_driver.kn5").Length) { throw 'driver kn5 was not installed' }
  # first skin folder by name (0_default) unless -Skin names one
  $first=Get-ChildItem "$ac\content\cars\$car\skins" -Directory -ErrorAction SilentlyContinue | Sort-Object Name | Select-Object -First 1
  if ($Skin) { if (-not (Test-Path "$ac\content\cars\$car\skins\$Skin")) { throw "skin $Skin was not found in $car" }; $skin=$Skin }
  elseif ($first) { $skin=$first.Name } else { throw "no skin folder in $car" }
} else {
  # an existing car, read-only: use its first skin folder
  $first=Get-ChildItem "$ac\content\cars\$car\skins" -Directory -ErrorAction SilentlyContinue | Sort-Object Name | Select-Object -First 1
  if (-not $first) { throw "car $car or its skins were not found" }
  $skin=$first.Name
}
if (-not $NoProbe) {
  if (Test-Path "$ac\apps\lua\EmperorProbe") { Remove-Item "$ac\apps\lua\EmperorProbe" -Recurse -Force }
  Expand-Archive "$dir\EmperorProbe.zip" "$ac\apps\lua" -Force
  # the probe writes its logs to this run folder: fill in the @OUTPUT@ placeholder with the real path
  $lua="$ac\apps\lua\EmperorProbe\EmperorProbe.lua"
  [IO.File]::WriteAllText($lua, ([IO.File]::ReadAllText($lua).Replace('@OUTPUT@', ($dir -replace '\\','/') + '/')), (New-Object Text.UTF8Encoding($false)))
}
Set-Content "$dir\tag.txt" $Tag
Set-Content "$dir\mode.txt" $Mode
Set-Content "$dir\duration.txt" $Duration
Set-Content "$dir\night.txt" $Night
function Set-Key([string]$text,[string]$section,[string]$key,[string]$value) {
  $pattern='(?ms)(^\['+[regex]::Escape($section)+'\]\s*\r?\n)(.*?)(?=^\[|\z)'
  $m=[regex]::Match($text,$pattern)
  if(-not $m.Success){ throw "section [$section] not found; refusing to edit" }
  $body=$m.Groups[2].Value; $kp='(?m)^'+[regex]::Escape($key)+'=.*$'
  if([regex]::IsMatch($body,$kp)){$body=[regex]::Replace($body,$kp,$key+'='+$value)}else{$body=$body.TrimEnd()+"`r`n$key=$value`r`n`r`n"}
  return $text.Substring(0,$m.Index)+$m.Groups[1].Value+$body+$text.Substring($m.Index+$m.Length)
}
function Get-Key([string]$text,[string]$section,[string]$key) {
  # value of $key inside [$section] only ($null when the section or key is missing)
  $m=[regex]::Match($text,'(?ms)^\['+[regex]::Escape($section)+'\]\s*\r?\n(.*?)(?=^\[|\z)')
  if(-not $m.Success){ return $null }
  $k=[regex]::Match($m.Groups[1].Value,'(?m)^'+[regex]::Escape($key)+'=(.*?)\r?$')
  if(-not $k.Success){ return $null }
  return $k.Groups[1].Value.Trim()
}
$t=Get-Content "$cfg\race.ini" -Raw
$t=Set-Key $t 'WEATHER' 'NAME' 'sol_01_clear'
$t=Set-Key $t 'LIGHTING' '__CM_WEATHER_TYPE' '15'
if ($Night) { $t=Set-Key $t 'LIGHTING' 'SUN_ANGLE' '120.00' }   # CSP sun angle: (hour - 13) x 15 deg, so 21:00 = 120 (the user's race.ini has -29.38 at about 11:00)
$t=Set-Key $t 'CAR_0' 'MODEL' $car
$t=Set-Key $t 'CAR_0' 'SKIN' $skin
$t=Set-Key $t 'RACE' 'MODEL' $car
$t=Set-Key $t 'RACE' 'SKIN' $skin
$t=Set-Key $t 'RACE' 'TRACK' $Track
$t=Set-Key $t 'RACE' 'CONFIG_TRACK' $Layout
# never join an online server: a race.ini left by an online session can have [REMOTE] ACTIVE=1
if ($t -match '(?m)^\[REMOTE\]') { $t=Set-Key $t 'REMOTE' 'ACTIVE' '0' } else { $t=$t.TrimEnd()+"`r`n`r`n[REMOTE]`r`nACTIVE=0`r`n" }
if ($t -notmatch ('(?m)^TRACK='+[regex]::Escape($Track)+'\r?$') -or $t -notmatch '(?m)^__CM_WEATHER_TYPE=15\r?$' -or $t -notmatch ('(?m)^CONFIG_TRACK='+[regex]::Escape($Layout)+'\r?$') -or $t -notmatch ('(?m)^MODEL='+$car+'\r?$') -or (Get-Key $t 'REMOTE' 'ACTIVE') -ne '0') { Copy-Item "$backup\race.ini","$backup\video.ini" $cfg -Force; throw 'race.ini was not set as expected; AC not started' }
[IO.File]::WriteAllText("$cfg\race.ini",$t)
$v=Get-Content "$cfg\video.ini" -Raw
$v=Set-Key $v 'VIDEO' 'FULLSCREEN' '0'; $v=Set-Key $v 'VIDEO' 'WIDTH' '1920'; $v=Set-Key $v 'VIDEO' 'HEIGHT' '1080'
[IO.File]::WriteAllText("$cfg\video.ini",$v)
$t0=(Get-Date).Ticks
$qDir=Q $dir; $qAc=Q $ac; $qCfg=Q $cfg; $qTag=Q $Tag; $qCar=Q $Car; $qSkin=Q $skin
$limit=$(if($NoProbe){$Duration+60}else{$Duration+400})
# The watcher (written to watcher-<tag>.ps1 and run by the task with -File; see $watcherFile below for why not -EncodedCommand):
#  - its first statement writes watcher-<tag>.started (pid, time): without it the task's powershell never ran a line.
#    Errors of its checks and of its main try go to watcher-<tag>.err (and error-<tag>.txt as before). Only the
#    checks section is wrapped: a try around the whole body would turn a .NET exception in finally (WaitForExit and
#    the like) into a jump out of finally, skipping the ini write-back, restored-<tag>.txt and the lock release.
#  - before it writes watching-<tag>.txt (and so before Start-Process) it exits touching nothing (no AC, no cfg
#    write-back, no lock), writing only skipped-<tag>.txt, when the run is over: <tag>.complete exists (a failed launch
#    or -RestoreTag wrote it) or run.lock is gone or names another tag (read up to 3 times, so one failed read does not
#    count); or when the user is on the PC now: an IN_USE / IN_USE.* marker or a running acs; or when a check (or the
#    watching write itself) threw. A watcher that outlived its launch must never start AC unattended, and a second AC
#    must never be started next to the user's. The launcher sees skipped-<tag>.txt while it waits and refuses
#    (REFUSED LATE), so its catch restores the ini files.
#  - it also checks the keyboard/mouse idle time there (same -MinIdleMinutes limit, 0 skips it): the task runs in the
#    user's interactive session, so GetLastInputInfo answers directly (Add-Type here; the launcher's own check needs a
#    separate task because it runs in the ssh session). Input newer than the limit, or a failed call, is a skip like the
#    others. Right before Start-Process it looks at <tag>.complete once more (a throw: the finally then restores).
#  - -DryRun 1: everything above runs, but instead of Start-Process acs it writes dryrun-<tag>.txt (what it would have
#    started, the race.ini/video.ini values it sees) and goes straight to its normal end. In a dry run its finally
#    neither waits for nor kills any acs (any acs then is the user's).
#  - its finally waits for/kills acs and writes back cfg only while run.lock still names this tag (checked before the
#    acs wait and again right before the write-back): otherwise the run was already restored and a later run may own
#    AC and cfg. <tag>.complete is NOT a reason to skip the write-back: the probe writes it at every normal end, and a
#    failed launch or -RestoreTag writes it to make a watcher that already started AC close it and restore.
#  - when run.lock is not ours, finally still closes the AC this watcher started ($p), but no other acs.
$body=@"
`$dir='$qDir'; `$ac='$qAc'; `$cfg='$qCfg'; `$tag='$qTag'; `$tag_car='$qCar'; `$skin_used='$qSkin'; `$t0=[long]$t0; `$crash=`$null; `$noprobe=$NoProbe; `$running=`$false; `$killed=`$false; `$runAt=`$null; `$p=`$null; `$dryrun=$DryRun; `$minIdle=$($MinIdleMinutes*60); `$idleSeen=`$null
try { [IO.File]::WriteAllText("`$dir\watcher-`$tag.started","pid=`$PID "+(Get-Date).ToString('o')) } catch {}
`$lg=Join-Path (Split-Path `$cfg) 'logs\log.txt'
function Add-WatcherErr([string]`$what) { try { [IO.File]::AppendAllText("`$dir\watcher-`$tag.err",(Get-Date).ToString('o')+' '+`$what+[Environment]::NewLine) } catch {} }
function Stop-Wer([int]`$id) { Get-CimInstance Win32_Process -Filter "Name='WerFault.exe'" -ErrorAction SilentlyContinue | Where-Object { `$_.CommandLine -match ('-p '+`$id+'\b') } | ForEach-Object { Stop-Process -Id `$_.ProcessId -Force -ErrorAction SilentlyContinue } }
function Test-OwnLock { for(`$r=0;`$r -lt 3;`$r++){ try { return ((Get-Content "`$dir\run.lock" -TotalCount 1 -ErrorAction Stop) -eq `$tag) } catch { if(-not (Test-Path "`$dir\run.lock")){ return `$false }; Start-Sleep -Milliseconds 500 } }; return `$false }
function Read-Shared([string]`$f) { `$fs=[IO.File]::Open(`$f,'Open','Read','ReadWrite,Delete'); try { `$r=New-Object IO.StreamReader(`$fs); return `$r.ReadToEnd() } finally { `$fs.Dispose() } }
`$over=`$null
try {
  if(Test-Path "`$dir\`$tag.complete"){ `$over='complete' } elseif(-not (Test-OwnLock)){ `$over='run.lock not ours' }
  if(-not `$over -and @(Get-ChildItem `$dir -Force -ErrorAction SilentlyContinue | Where-Object { `$_.Name -eq 'IN_USE' -or `$_.Name -like 'IN_USE.*' }).Count -gt 0){ `$over='IN_USE marker' }
  if(-not `$over -and (Get-Process acs -ErrorAction SilentlyContinue)){ `$over='acs already running' }
  if(-not `$over -and `$minIdle -gt 0){
    Add-Type -TypeDefinition 'using System; using System.Runtime.InteropServices; public static class EmperorWatchIdle { [StructLayout(LayoutKind.Sequential)] struct LASTINPUTINFO { public uint cbSize; public uint dwTime; } [DllImport("user32.dll")] static extern bool GetLastInputInfo(ref LASTINPUTINFO p); public static long Seconds() { LASTINPUTINFO l = new LASTINPUTINFO(); l.cbSize = (uint)Marshal.SizeOf(typeof(LASTINPUTINFO)); if (!GetLastInputInfo(ref l)) return -1; return (long)(unchecked((uint)Environment.TickCount - l.dwTime) / 1000); } }'
    `$idleSeen=[EmperorWatchIdle]::Seconds()
    if(`$idleSeen -lt 0){ `$over='idle check failed (GetLastInputInfo returned false)' } elseif(`$idleSeen -lt `$minIdle){ `$over="user is using the game PC (last keyboard/mouse input `$idleSeen s ago, limit `$minIdle s)" }
  }
  if(-not `$over) { [IO.File]::WriteAllText("`$dir\watching-`$tag.txt",(Get-Date).ToString('o')+" idle_s=`$idleSeen limit_s=`$minIdle") }
} catch { `$e=(`$_ | Out-String); Add-WatcherErr ('check before starting AC failed: '+`$e); `$over='its check before starting AC failed (see watcher-'+`$tag+'.err)' }
if(`$over) { try { [IO.File]::WriteAllText("`$dir\skipped-`$tag.txt","watcher did not start AC: `$over") } catch {}; exit 0 }
try {
 if(`$dryrun) {
  `$d=@('dry run: acs was NOT started; the watcher went straight to its normal end (ini write-back, restored record, lock release)')
  `$d+="would start: `$ac\acs.exe in `$ac with SteamAppId=244210, then wait up to $limit s for it to exit or for `$tag.complete"
  `$d+="acs_exe_exists=`$(Test-Path "`$ac\acs.exe") car_kn5_exists=`$(Test-Path "`$ac\content\cars\`$tag_car\`$tag_car.kn5") lua_app_exists=`$(Test-Path "`$ac\apps\lua\EmperorProbe\EmperorProbe.lua") probe=`$(-not `$noprobe)"
  `$d+="lock_is_ours=`$(Test-OwnLock) car=`$tag_car skin=`$skin_used watcher_idle_s=`$idleSeen idle_limit_s=`$minIdle"
  foreach(`$l in @(Get-Content "`$cfg\race.ini" -ErrorAction SilentlyContinue | Where-Object { `$_ -match '^(TRACK|CONFIG_TRACK|MODEL|SKIN|ACTIVE|NAME|__CM_WEATHER_TYPE|SUN_ANGLE)=' })) { `$d+="race.ini `$l" }
  foreach(`$l in @(Get-Content "`$cfg\video.ini" -ErrorAction SilentlyContinue | Where-Object { `$_ -match '^(FULLSCREEN|WIDTH|HEIGHT)=' })) { `$d+="video.ini `$l" }
  [IO.File]::WriteAllLines("`$dir\dryrun-`$tag.txt",[string[]]`$d)
 } else {
  `$env:SteamAppId='244210'
  if(Test-Path "`$dir\`$tag.complete"){ throw "`$tag.complete appeared right before acs would start (the run is over); acs not started" }
  `$p=Start-Process "`$ac\acs.exe" -WorkingDirectory `$ac -PassThru
  `$deadline=(Get-Date).AddSeconds($limit)
  while(-not `$p.HasExited -and (Get-Date) -lt `$deadline -and -not (Test-Path "`$dir\`$tag.complete")) {
    Start-Sleep -Seconds 1; `$p.Refresh()
    try {
      if((Test-Path `$lg) -and (Get-Item `$lg).LastWriteTime.Ticks -gt `$t0) {
        `$ls=(Read-Shared `$lg) -split "`r?`n"; `$i=[array]::IndexOf(`$ls,(`$ls | Where-Object { `$_ -like 'CRASH in:*' } | Select-Object -First 1))
        if(`$i -ge 0) { `$crash=(`$ls[`$i..([Math]::Min(`$i+4,`$ls.Count-1))] -join ' | '); break }
        if(`$noprobe -and -not `$running -and (`$ls | Where-Object { `$_ -like '*SESSION INFO RECEIVED*' } | Select-Object -First 1)) { `$running=`$true; `$runAt=Get-Date }
      }
    } catch {}
    if(`$running -and (Get-Date) -ge `$runAt.AddSeconds(20)) { break }
  }
  if(`$crash) {
    Stop-Wer `$p.Id
    Stop-Process -Id `$p.Id -Force -ErrorAction SilentlyContinue; `$p.WaitForExit(10000) | Out-Null
  }
  elseif(-not `$p.HasExited) { `$p.CloseMainWindow() | Out-Null; if(-not `$p.WaitForExit(15000)) { `$killed=`$true; `$p.Kill(); `$p.WaitForExit(10000) | Out-Null } }
  # WerFault can appear only after acs is gone: keep looking for 5 s
  if(`$crash -or `$killed) { for(`$k=0;`$k -lt 5;`$k++){ Stop-Wer `$p.Id; Start-Sleep -Seconds 1 } }
 }
} catch { `$e=(`$_ | Out-String); `$e | Set-Content "`$dir\error-`$tag.txt"; Add-WatcherErr ('main part failed: '+`$e) }
finally {
  # restore only after acs has exited (AC may write cfg after a restore made while it runs); a dry run started no acs
  if(-not `$dryrun -and (Test-OwnLock)) { foreach(`$a in @(Get-Process acs -ErrorAction SilentlyContinue)) { if(-not `$a.WaitForExit(30000)) { try { `$a.Kill() } catch {}; `$a.WaitForExit(10000) | Out-Null } } }
  if(-not (Test-OwnLock)) { if(`$p -and -not `$p.HasExited) { `$p.CloseMainWindow() | Out-Null; if(-not `$p.WaitForExit(15000)) { try { `$p.Kill() } catch {}; `$p.WaitForExit(10000) | Out-Null } }; try { [IO.File]::WriteAllText("`$dir\skipped-`$tag.txt","watcher did not restore: run.lock not ours") } catch {} } else {
  Copy-Item "`$dir\backup-`$tag\race.ini","`$dir\backup-`$tag\video.ini" `$cfg -Force
  if (Test-Path "`$ac\apps\lua\EmperorProbe") { Move-Item "`$ac\apps\lua\EmperorProbe" "`$dir\EmperorProbe-removed-`$tag" -Force }
  Copy-Item (Join-Path (Split-Path `$cfg) 'logs\log.txt') "`$dir\aclog-`$tag.txt" -Force -ErrorAction SilentlyContinue
  Copy-Item (Join-Path (Split-Path `$cfg) 'logs\custom_shaders_patch.log') "`$dir\csplog-`$tag.txt" -Force -ErrorAction SilentlyContinue
  `$o=@()
  foreach(`$f in 'race.ini','video.ini'){ `$a=(Get-FileHash "`$cfg\`$f" -Algorithm SHA256).Hash; `$b=(Get-FileHash "`$dir\backup-`$tag\`$f" -Algorithm SHA256).Hash; `$o+="`$f restored=`$(`$a -eq `$b) sha256=`$a backup=`$b" }
  `$o+="probe=`$(-not `$noprobe)"; if(`$noprobe){ `$o+="reached_running=`$running" }
  `$o+="car=`$tag_car skin=`$skin_used"
  `$o+="dryrun=`$([bool]`$dryrun)"
  `$o+="crashed=`$([bool]`$crash)"; if(`$crash){ `$o+="crash_line=`$crash" }
  `$o+="lua_app_in_apps=`$(Test-Path "`$ac\apps\lua\EmperorProbe")"
  `$o+="acs_running=`$([bool](Get-Process acs -ErrorAction SilentlyContinue))"
  `$o | Set-Content "`$dir\restored-`$tag.txt"
  # the run is over: release run.lock if it is ours
  try { `$lk="`$dir\run.lock"; if((Test-Path `$lk) -and ((Get-Content `$lk -TotalCount 1) -eq `$tag)) { Remove-Item `$lk -Force } } catch {}
  }
}
"@
# The watcher goes to the task as a file, not as -EncodedCommand on the task's command line. With the same task
# registration (conhost.exe --headless powershell.exe ..., Interactive, Limited, no settings) arguments of 2198
# (the idle check) and about 9770 characters (the M1 watcher) ran, while 17561 (dry run 20261129_130813) failed with
# LastTaskResult 0x80070005 before any powershell started (no engine event 400), and about 13280 (b08077a) did not
# start either. The exact limit and which part enforces it are not known; this argument stays short whatever the
# body grows to. The file also stays in the run folder as a record of what the watcher ran.
$watcherFile="$dir\watcher-$Tag.ps1"
$taskArg='--headless powershell.exe -NoProfile -NonInteractive -ExecutionPolicy Bypass -File "'+$watcherFile+'"'
# Check the watcher with this PowerShell's own parser before handing it over (the Mac tests cannot run PowerShell):
# a parse error, or a command that is neither defined in the body nor a cmdlet/alias/program/module function of this
# PC, would make the watcher die or misbehave unseen. Functions of this script do not count: the watcher cannot see them
# (they have no ModuleName; module functions such as Get-FileHash in 5.1 have one even before the module is imported).
$pe=$null; $ast=[System.Management.Automation.Language.Parser]::ParseInput($body,[ref]$null,[ref]$pe)
if (@($pe).Count -gt 0) { throw ('the watcher script does not parse; AC not started: '+(@($pe | ForEach-Object { "line $($_.Extent.StartLineNumber): $($_.Message)" }) -join '; ')) }
$defs=@($ast.FindAll({ param($a) $a -is [System.Management.Automation.Language.FunctionDefinitionAst] },$true) | ForEach-Object { $_.Name })
$unknown=@()
foreach ($n in @($ast.FindAll({ param($a) $a -is [System.Management.Automation.Language.CommandAst] },$true) | ForEach-Object { $_.GetCommandName() } | Where-Object { $_ } | Sort-Object -Unique)) {
  if ($defs -contains $n) { continue }
  if (@(Get-Command $n -ErrorAction SilentlyContinue | Where-Object { $_.CommandType -ne 'Function' -or $_.ModuleName }).Count -eq 0) { $unknown+=$n }
}
if ($unknown.Count -gt 0) { throw "the watcher script calls commands that are not defined in it: $($unknown -join ', '); AC not started" }
# UTF-8 with BOM: Windows PowerShell 5.1 reads a BOM-less file as CP932 (a path with non-ASCII would break)
[IO.File]::WriteAllText($watcherFile,$body,(New-Object Text.UTF8Encoding($true)))
if ([IO.File]::ReadAllText($watcherFile) -ne $body) { throw "could not write $watcherFile as expected; AC not started" }
$action=New-ScheduledTaskAction -Execute conhost.exe -Argument $taskArg
$principal=New-ScheduledTaskPrincipal -UserId $env:USERNAME -LogonType Interactive -RunLevel Limited
# Re-check right before handing over to the watcher: the user may have started using the PC (IN_USE marker, or AC)
# while the car was being installed. The prefix is REFUSED LATE (not "REFUSED:"), because the ini files were already
# changed: the catch below restores them, and run.sh treats it as a failed launch and also runs -RestoreTag.
# Limit: the keyboard/mouse idle check (Get-IdleSeconds) is not repeated here (it runs another scheduled task); only
# IN_USE and acs are. The watcher checks all three once more before it starts AC (idle with GetLastInputInfo directly).
$inUse=@(Get-InUseMarker)
if ($inUse.Count -gt 0) { throw "REFUSED LATE: the user marked the game PC as in use ($($inUse -join ', ')) during setup; restoring, AC not started" }
if (Get-Process acs -ErrorAction SilentlyContinue) { throw 'REFUSED LATE: acs started during setup; restoring, AC not started' }
Register-ScheduledTask -TaskName "Emperor-Probe-$Tag" -Action $action -Principal $principal -Force | Out-Null
$registered=$true
$startAt=Get-Date
Start-ScheduledTask -TaskName "Emperor-Probe-$Tag"
# Wait up to 20 s for the watching task to start (it writes watching-$Tag.txt after its own checks; it writes skipped-$Tag.txt instead when a check fails); otherwise the catch restores.
# Keep this file ASCII-only: Windows PowerShell 5.1 reads a BOM-less file as CP932, and a Japanese comment there
# swallowed the next line (run 20261126_104406: the wait loop vanished and the launch failed at once).
$w=0; while (-not (Test-Path "$dir\watching-$Tag.txt") -and -not (Test-Path "$dir\skipped-$Tag.txt") -and $w -lt 20) { Start-Sleep -Seconds 1; $w++ }
if (Test-Path "$dir\skipped-$Tag.txt") { $why=(Get-Content "$dir\skipped-$Tag.txt" -Raw -ErrorAction SilentlyContinue); throw "REFUSED LATE: the watcher did not start AC ($why); restoring, AC not started" }
if (-not (Test-Path "$dir\watching-$Tag.txt")) { throw "the watching task did not start within 20 s (watcher-$Tag.started exists: $(Test-Path "$dir\watcher-$Tag.started"); see launchfail-$Tag.txt and watcher-$Tag.err)" }
if ($DryRun) { "started $Tag (dry run: the watcher does not start AC; it writes dryrun-$Tag.txt and restores)" } else { "started $Tag" }
} catch {
  # anything before the scheduled task took over: put everything back and fail loudly
  # Write .complete first, before the slow restore/unregister below: a watcher that starts late must see it at its
  # check and exit, and one already running closes AC and restores again. (Stopping the task kills conhost but not its
  # powershell child: run 20261126_104406, the watcher still started AC.)
  $err=$_ | Out-String
  try { Set-Content "$dir\$Tag.complete" "launch failed" } catch {}
  if ($backedUp) { try { Copy-Item "$backup\race.ini","$backup\video.ini" $cfg -Force } catch {} }
  try { if ($backedUp -and (Test-Path "$ac\apps\lua\EmperorProbe")) { Remove-Item "$ac\apps\lua\EmperorProbe" -Recurse -Force } } catch {}
  # Evidence for a watcher that did not answer, taken before the task is stopped and removed: did the task run, with
  # what result, was the whole argument stored, is the watcher's powershell still alive, did it start.
  $diag=@()
  if ($registered) {
    try {
      $ti=Get-ScheduledTaskInfo -TaskName "Emperor-Probe-$Tag" -ErrorAction Stop; $tk=Get-ScheduledTask -TaskName "Emperor-Probe-$Tag" -ErrorAction Stop
      $diag+="task_state=$($tk.State) last_run=$($ti.LastRunTime) last_result=0x$('{0:X8}' -f $ti.LastTaskResult) start_requested=$startAt now=$(Get-Date)"
      $diag+="task_argument_length=$($tk.Actions[0].Arguments.Length) expected=$($taskArg.Length)"
    } catch { $diag+="task_info_error=$($_.Exception.Message)" }
    try {
      $live=@(Get-CimInstance Win32_Process -Filter "Name='powershell.exe'" -ErrorAction Stop | Where-Object { $_.CommandLine -like "*watcher-$Tag.ps1*" -and $startAt -and $_.CreationDate -ge $startAt } | ForEach-Object { "pid=$($_.ProcessId) parent=$($_.ParentProcessId) started=$($_.CreationDate) cmdline_length=$($_.CommandLine.Length)" })
      $diag+="watcher_powershell_since_start=$($live -join '; ')"
    } catch { $diag+="process_list_error=$($_.Exception.Message)" }
    # Engine start (400) / stop (403) records of the watcher's powershell since the start: none means no powershell was
    # created; 400 and 403 without watcher-<tag>.started means it ran but rejected the script (parse error, AMSI);
    # 400 without 403 means it is still running (slow or hung).
    try {
      $gwe=$null
      $ev=@(Get-WinEvent -FilterHashtable @{LogName='Windows PowerShell'; Id=400,403; StartTime=$startAt} -ErrorAction SilentlyContinue -ErrorVariable gwe | Where-Object { $_.Message -like "*watcher-$Tag.ps1*" })
      $diag+="ps_engine_watcher_since_start started_400=$(@($ev | Where-Object { $_.Id -eq 400 }).Count) stopped_403=$(@($ev | Where-Object { $_.Id -eq 403 }).Count) note=$(@($gwe | ForEach-Object { $_.Exception.Message }) -join ' / ')"
    } catch { $diag+="ps_engine_events_error=$($_.Exception.Message)" }
    $diag+="watcher_started_file=$(Test-Path "$dir\watcher-$Tag.started") watcher_err_file=$(Test-Path "$dir\watcher-$Tag.err")"
  }
  try { Stop-ScheduledTask -TaskName "Emperor-Probe-$Tag" -ErrorAction SilentlyContinue } catch {}
  try { Unregister-ScheduledTask -TaskName "Emperor-Probe-$Tag" -Confirm:$false -ErrorAction SilentlyContinue } catch {}
  # Release our lock only if the watcher was never registered; otherwise the watcher (or -RestoreTag, or the 1 h stale rule) releases it
  if ($locked -and -not $registered) { Remove-OwnLock $Tag }
  # The watcher exited without taking anything (skipped-<tag>.txt, REFUSED LATE): it holds no lock, so release ours (Remove-OwnLock checks ownership)
  if ($locked -and (Test-Path "$dir\skipped-$Tag.txt")) { Remove-OwnLock $Tag }
  try {
    $same=$true
    if ($backedUp) { $same=@(foreach($f in 'race.ini','video.ini'){ (Get-FileHash "$cfg\$f" -Algorithm SHA256).Hash -eq (Get-FileHash "$backup\$f" -Algorithm SHA256).Hash }) -notcontains $false }
    if (-not (Test-Path $dir)) { New-Item -ItemType Directory -Force $dir | Out-Null }
    @("launch failed before AC started","backed_up=$backedUp","restored=$same","lua_app_in_apps=$(Test-Path "$ac\apps\lua\EmperorProbe")","dryrun=$([bool]$DryRun)")+$diag+@("error=$err") | Set-Content "$dir\launchfail-$Tag.txt"
  } catch {}
  Write-Output "LAUNCH FAILED: $err"
  exit 1
}
