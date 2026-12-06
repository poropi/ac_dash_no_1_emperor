# Records what the game PC plays on its default output device (WASAPI loopback), mono float32, for -Seconds.
# Run it in the user's desktop session (a scheduled task with LogonType Interactive; tools/ac/record.sh does that).
# Nothing is installed: the WASAPI calls are compiled inline (Add-Type). Keep this file ASCII-only (Windows PowerShell 5.1
# reads a BOM-less file as CP932).
# Output: <Out>.wav (mono IEEE float, the device rate, all device channels summed) and <Out>.txt (start time, format,
# packets, inserted silence). Loopback delivers no packets while nothing plays; such gaps (> 100 ms behind the wall
# clock) are filled with zeros so the file time stays the wall-clock time from the start.
# -Tone: a self-test. One second after the capture starts, plays a 1 s 1000 Hz sine at -20 dBFS (System.Media.SoundPlayer)
# so the capture can be checked against a known pitch and level without starting AC.
param([Parameter(Mandatory=$true)][string]$Out, [double]$Seconds = 10, [switch]$Tone)
$ErrorActionPreference = 'Stop'
try {
Add-Type -TypeDefinition @"
using System;
using System.IO;
using System.Diagnostics;
using System.Runtime.InteropServices;
[ComImport, Guid("BCDE0395-E52F-467C-8E3D-C4579291692E")] class EmperorMMDeviceEnumerator {}
[Guid("A95664D2-9614-4F35-A746-DE8DB63617E6"), InterfaceType(ComInterfaceType.InterfaceIsIUnknown)]
interface IEmperorMMDeviceEnumerator {
  int EnumAudioEndpoints(int dataFlow, int stateMask, out IntPtr devices);
  int GetDefaultAudioEndpoint(int dataFlow, int role, out IEmperorMMDevice endpoint);
}
[Guid("D666063F-1587-4E43-81F1-B948E807363F"), InterfaceType(ComInterfaceType.InterfaceIsIUnknown)]
interface IEmperorMMDevice {
  int Activate(ref Guid iid, int clsCtx, IntPtr activationParams, [MarshalAs(UnmanagedType.IUnknown)] out object iface);
}
[Guid("1CB9AD4C-DBFA-4c32-B178-C2F568A703B2"), InterfaceType(ComInterfaceType.InterfaceIsIUnknown)]
interface IEmperorAudioClient {
  int Initialize(int shareMode, int streamFlags, long bufferDuration, long periodicity, IntPtr format, IntPtr sessionGuid);
  int GetBufferSize(out uint frames);
  int GetStreamLatency(out long latency);
  int GetCurrentPadding(out uint frames);
  int IsFormatSupported(int shareMode, IntPtr format, out IntPtr closest);
  int GetMixFormat(out IntPtr format);
  int GetDevicePeriod(out long defaultPeriod, out long minimumPeriod);
  int Start();
  int Stop();
  int Reset();
  int SetEventHandle(IntPtr handle);
  int GetService(ref Guid iid, [MarshalAs(UnmanagedType.IUnknown)] out object service);
}
[Guid("C8ADBD64-E71E-48a0-A4DE-185C395CD317"), InterfaceType(ComInterfaceType.InterfaceIsIUnknown)]
interface IEmperorAudioCaptureClient {
  int GetBuffer(out IntPtr data, out uint frames, out uint flags, out ulong devicePosition, out ulong qpcPosition);
  int ReleaseBuffer(uint frames);
  int GetNextPacketSize(out uint frames);
}
public static class EmperorLoopback {
  static void Check(int hr, string what) { if (hr != 0) throw new Exception(what + " failed: 0x" + hr.ToString("X8")); }
  public static string Record(string wavPath, double seconds) {
    var en = (IEmperorMMDeviceEnumerator)(new EmperorMMDeviceEnumerator());
    IEmperorMMDevice dev; Check(en.GetDefaultAudioEndpoint(0, 0, out dev), "GetDefaultAudioEndpoint");
    Guid iidClient = new Guid("1CB9AD4C-DBFA-4c32-B178-C2F568A703B2"); object o;
    Check(dev.Activate(ref iidClient, 23, IntPtr.Zero, out o), "Activate");
    var client = (IEmperorAudioClient)o;
    IntPtr fmt; Check(client.GetMixFormat(out fmt), "GetMixFormat");
    int tag = (ushort)Marshal.ReadInt16(fmt, 0), ch = Marshal.ReadInt16(fmt, 2), rate = Marshal.ReadInt32(fmt, 4), bits = Marshal.ReadInt16(fmt, 14);
    if (tag == 0xFFFE) { Guid sub = (Guid)Marshal.PtrToStructure(new IntPtr(fmt.ToInt64() + 24), typeof(Guid)); if (sub != new Guid("00000003-0000-0010-8000-00aa00389b71")) throw new Exception("mix format is not float: " + sub); }
    else if (tag != 3) throw new Exception("mix format tag " + tag);
    if (bits != 32) throw new Exception("bits " + bits);
    Check(client.Initialize(0, 0x00020000, 2000000, 0, fmt, IntPtr.Zero), "Initialize(loopback)");
    Guid iidCap = new Guid("C8ADBD64-E71E-48a0-A4DE-185C395CD317"); object c;
    Check(client.GetService(ref iidCap, out c), "GetService");
    var cap = (IEmperorAudioCaptureClient)c;
    long frames = 0, silent = 0, packets = 0, filled = 0;
    var fs = new FileStream(wavPath, FileMode.Create, FileAccess.Write);
    var w = new BinaryWriter(fs);
    w.Write(new byte[44]);
    var sw = Stopwatch.StartNew();
    string started = DateTime.UtcNow.ToString("o");
    Check(client.Start(), "Start");
    float[] buf = new float[0];
    while (sw.Elapsed.TotalSeconds < seconds) {
      System.Threading.Thread.Sleep(5);
      uint n; Check(cap.GetNextPacketSize(out n), "GetNextPacketSize");
      while (n > 0) {
        IntPtr data; uint got, flags; ulong dp, qp;
        Check(cap.GetBuffer(out data, out got, out flags, out dp, out qp), "GetBuffer");
        int count = (int)got * ch;
        if (buf.Length < count) buf = new float[count];
        if ((flags & 2) != 0) { Array.Clear(buf, 0, count); silent += got; } else Marshal.Copy(data, buf, 0, count);
        for (int i = 0; i < got; i++) { float s = 0; for (int k = 0; k < ch; k++) s += buf[i * ch + k]; w.Write(s); }
        frames += got; packets++;
        Check(cap.ReleaseBuffer(got), "ReleaseBuffer");
        Check(cap.GetNextPacketSize(out n), "GetNextPacketSize");
      }
      long expected = (long)(sw.Elapsed.TotalSeconds * rate);
      if (expected - frames > rate / 10) { long add = expected - frames - rate / 50; for (long i = 0; i < add; i++) w.Write(0f); frames += add; filled += add; }
    }
    client.Stop();
    long bytes = frames * 4;
    w.Seek(0, SeekOrigin.Begin);
    w.Write(new char[] {'R','I','F','F'}); w.Write((int)(36 + bytes)); w.Write(new char[] {'W','A','V','E'});
    w.Write(new char[] {'f','m','t',' '}); w.Write(16); w.Write((short)3); w.Write((short)1); w.Write(rate); w.Write(rate * 4); w.Write((short)4); w.Write((short)32);
    w.Write(new char[] {'d','a','t','a'}); w.Write((int)bytes);
    w.Close();
    return "started_utc=" + started + "\nrate=" + rate + "\nchannels_summed=" + ch + "\nframes=" + frames + "\npackets=" + packets +
           "\nsilent_flag_frames=" + silent + "\nfilled_gap_frames=" + filled + "\nseconds=" + seconds + "\n";
  }
}
"@
  if ($Tone) {
    $job = [PowerShell]::Create().AddScript({
      Start-Sleep -Seconds 1
      $rate = 48000; $n = $rate; $ms = New-Object IO.MemoryStream; $bw = New-Object IO.BinaryWriter($ms)
      $bw.Write([char[]]'RIFF'); $bw.Write([int](36 + 2 * $n)); $bw.Write([char[]]'WAVE'); $bw.Write([char[]]'fmt ')
      $bw.Write([int]16); $bw.Write([int16]1); $bw.Write([int16]1); $bw.Write([int]$rate); $bw.Write([int](2 * $rate))
      $bw.Write([int16]2); $bw.Write([int16]16); $bw.Write([char[]]'data'); $bw.Write([int](2 * $n))
      for ($i = 0; $i -lt $n; $i++) { $bw.Write([int16][math]::Round(32767 * 0.1 * [math]::Sin(2 * [math]::PI * 1000 * $i / $rate))) }
      $ms.Position = 0; (New-Object Media.SoundPlayer($ms)).PlaySync()
    })
    $null = $job.BeginInvoke()
  }
  $info = [EmperorLoopback]::Record($Out + '.wav', $Seconds)
  [IO.File]::WriteAllText($Out + '.txt', $info)
} catch {
  [IO.File]::WriteAllText($Out + '.err', ($_ | Out-String))
}
