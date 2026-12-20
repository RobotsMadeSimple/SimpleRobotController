using HidSharp;
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Runtime.InteropServices;
using System.Net.NetworkInformation;
using System.Threading;
namespace Controller.RobotControl.Controllers.STB4100;

public class STB4100 : IMotionDriver
{
    public string Kind => MotionDrivers.Stb4100;

    private readonly int VendorId = 42784;
    private readonly int ProductId = 63491;

    private HidDevice? _device;
    private HidStream? _stream;

    public List<StepperMotor> _motors { get; } = new();
    private readonly Dictionary<string, int> _commands = new()
    {
        { "Jog", Stb4100Packets.CommandJog },
        { "ClearSteps", Stb4100Packets.CommandClearSteps },
        { "Reset", Stb4100Packets.CommandReset },
        { "Move", Stb4100Packets.CommandMove }
    };

    private readonly Dictionary<int, string> _statusEnum = new()
    {
        { 0, "Error" },
        { 1, "IDLE" },
        { 2, "Moving" },
        { 6, "Moving" },
        { 7, "Stopping" }
    };

    public bool connected { get; private set; }
    public int status { get; private set; }
    private int _commandCount;
    private bool _ready;
    private bool _jogging;
    private bool _stopJog;
    public int _jogState { get; private set; }
    private bool _jog;
    private bool _flip;
    private bool _resetBit;

    // Written externally by RobotController — needs a public setter.
    public bool moving { get; set; }

    public bool Input1  { get; private set; }
    public bool Input2  { get; private set; }
    public bool Input3  { get; private set; }
    public bool Input4  { get; private set; }

    public bool Output1 { get; private set; }
    public bool Output2 { get; private set; }
    public bool Output3 { get; private set; }
    public bool Output4 { get; private set; }

    private byte _outputsByte = 0;

    public void SetOutput(int output, bool value)
    {
        int bit = output - 1; // output 1 = bit 0, etc.
        if (bit < 0 || bit > 3) return;

        if (value) _outputsByte |=  (byte)(1 << bit);
        else       _outputsByte &= (byte)~(1 << bit);

        Output1 = (_outputsByte & 1) != 0;
        Output2 = (_outputsByte & 2) != 0;
        Output3 = (_outputsByte & 4) != 0;
        Output4 = (_outputsByte & 8) != 0;
    }

    private readonly Stopwatch _statusTimer    = Stopwatch.StartNew();
    private readonly Stopwatch _autoResetTimer = new();

    public StepperMotor Motor1 { get; }
    public StepperMotor Motor2 { get; }
    public StepperMotor Motor3 { get; }
    public StepperMotor Motor4 { get; }

    public STB4100() {
        Motor1 = AddMotor(1, 1600, 1, 0);
        Motor2 = AddMotor(2, 1600, 1, 0);
        Motor3 = AddMotor(3, 1600, 1, 0);
        Motor4 = AddMotor(4, 400, 1, 0);
    }

    private bool Connect()
    {
        if (DryRun) return false; // [local diag] a dry run must never drive a board that happens to be plugged in
        // Check if already connected
        if (_device != null && _stream != null && _stream.CanRead && _stream.CanWrite)
            return true;

        // Get the first available device that matches vendor and product identifications
        _device = DeviceList.Local.GetHidDeviceOrNull(VendorId, ProductId);
        if (_device == null)
        {
            Console.WriteLine("STB4100 could not be found");
            return false;
        }

        // Get that stream open!
        try
        {
            Console.WriteLine("STB4100 found! Opening Connection");
            _stream = _device.Open();
            connected = true;
            return _stream != null && _stream.CanRead && _stream.CanWrite;
        }
        catch (Exception ex)
        {
            Console.WriteLine("Error trying to connect to STB4100: " + ex);
            _stream = null;
            _device = null;
            connected = false;
            return false;
        }
    }

    private StepperMotor AddMotor(int pin, int stepsPerRev, double gearRatio, double startAngle)
    {
        var newMotor = new StepperMotor(pin, stepsPerRev, gearRatio, startAngle);
        _motors.Add(newMotor);
        return newMotor;
    }

    public void SetMotorTargets(double? m1Deg = null, double? m2Deg = null, double? m3Deg = null, double? m4Deg=null)
    {
        int before = Trace ? TargetSum() : 0; // [local diag]
        if (m1Deg.HasValue) Motor1.SetTarget(m1Deg.Value);
        if (m2Deg.HasValue) Motor2.SetTarget(m2Deg.Value);
        if (m3Deg.HasValue) Motor3.SetTarget(m3Deg.Value);
        if (m4Deg.HasValue) Motor4.SetTarget(m4Deg.Value);
        if (Trace) TraceTargetChange(before);
        _tgtStamp = Stopwatch.GetTimestamp(); // [prototype] "targets valid as of"
    }

    public void OverwriteMotorTargets(double? m1Deg = null, double? m2Deg = null, double? m3Deg = null, double? m4Deg = null)
    {
        if (m1Deg.HasValue) Motor1.OverwriteTarget(m1Deg.Value);
        if (m2Deg.HasValue) Motor2.OverwriteTarget(m2Deg.Value);
        if (m3Deg.HasValue) Motor3.OverwriteTarget(m3Deg.Value);
        if (m4Deg.HasValue) Motor4.OverwriteTarget(m4Deg.Value);
        Array.Clear(_lastStep); Array.Clear(_slewAvg); // [prototype]
        _histResetReq = true; // [prototype] the step frame just changed: the target history is in the old frame
    }

    // Windows' default timer tick is 15.6 ms: without this, ControlLoop's Sleep(1) makes the
    // "5 ms" gate fire every ~16 ms, so each Jog packet carries ~3x the steps at uneven spacing.
    // STB_TIMER=0 leaves the default (A/B testing). STB_TRACE=1 logs packet timing every 2 s.
    [DllImport("winmm.dll")] private static extern uint timeBeginPeriod(uint uMilliseconds);
    private static readonly bool Trace = Environment.GetEnvironmentVariable("STB_TRACE") == "1";
    private readonly Stopwatch _traceClock = Stopwatch.StartNew();
    private long _traceLast, _traceWindow, _tracePackets, _traceMaxGap, _traceSumGap, _traceZero;
    private readonly int[] _traceMaxSteps = new int[4];
    // ── [diagnostics, STB_TRACE=1 only] ────────────────────────────────────────
    private long _traceJogPackets;
    private double _traceGapMs, _traceStepAvg;
    private int _gc0, _gc1, _gc2;

    // [prototype, not for commit] Slew limiter: after a stall the planner's target has jumped ahead and the
    // whole jump used to go out as one packet. Cap how much a motor's steps/packet may GROW from one packet
    // to the next; unsent error stays in StepError and goes out over the next packets. Shrinking is never
    // limited and a packet never passes the target, so stops (homing sensor included) settle exactly as before.
    // STB_SLEW=1: limit growth against the previous packet. STB_SLEW=2: against the larger of the previous
    // packet and the recent average rate, so a single small packet doesn't force a slow re-ramp.
    private static readonly int SlewMode = int.TryParse(Environment.GetEnvironmentVariable("STB_SLEW"), out var smode) ? smode : 0;
    private static readonly bool Slew = SlewMode > 0;
    private readonly double[] _slewAvg = new double[4];
    private static readonly int SlewMin = int.TryParse(Environment.GetEnvironmentVariable("STB_SLEW_MIN"), out var sm) ? sm : 4;
    private static readonly double SlewFrac = double.TryParse(Environment.GetEnvironmentVariable("STB_SLEW_FRAC"), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var sf) ? sf : 0.25;
    private readonly int[] _lastStep = new int[4];
    private readonly int[] _prevSent = new int[4];
    private int _traceMaxDelta, _traceMaxLag;

    private int LimitStep(int pin, int err)
    {
        int last = _lastStep[pin];
        if (SlewMode == 2)
        {
            // reference = whichever is further along in the direction of travel: last packet or recent average
            int avg = (int)Math.Round(_slewAvg[pin]);
            if (err > 0) last = Math.Max(last, avg); else if (err < 0) last = Math.Min(last, avg);
        }
        int maxDelta = Math.Max(SlewMin, (int)Math.Ceiling(Math.Abs(last) * SlewFrac));
        int s = Math.Clamp(err, last - maxDelta, last + maxDelta);
        s = err >= 0 ? Math.Clamp(s, 0, err) : Math.Clamp(s, err, 0);   // never past the target, never away from it
        _lastStep[pin] = s;
        _slewAvg[pin] = _slewAvg[pin] * 0.9 + s * 0.1;
        return s;
    }
    private long _tgtLastChange, _tgtMaxGap;   // Stopwatch timestamps/ticks, written by the motion thread

    // ── [prototype, not for commit] Sliced, buffered sending — what Mach3 does with this board ──────────
    // The board plays each Jog packet over one fixed ~5 ms slice and queues the packets it is given.
    // STB_SLICE=1: every packet carries exactly one slice of motion (the planner's target interpolated at
    // the slice boundary, not "whatever built up since the last send"), slices missed during a stall are
    // sent as equal slices instead of one big one, and each motion starts with STB_LEAD_MS of empty slices
    // so the board always has that much queued and a late packet cannot run it dry.
    // Cost: motion starts and stops STB_LEAD_MS later than the planner asks.
    private static readonly bool Slice = Environment.GetEnvironmentVariable("STB_SLICE") != "0";   // on unless STB_SLICE=0
    private static double EnvD(string n, double d) => double.TryParse(Environment.GetEnvironmentVariable(n), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var v) ? v : d;
    private static readonly double SliceMs = EnvD("STB_SLICE_MS", 5.0);
    private static readonly int LeadSlices = (int)Math.Round(EnvD("STB_LEAD_MS", 40) / SliceMs);
    private static readonly long SliceTicks = (long)(SliceMs * Stopwatch.Frequency / 1000.0);
    private bool _sliceArmed;
    private long _sliceEnd;
    private volatile int _queueNow = -1;   // board queue in slices, from the latest status report (-1 = unknown)
    private static readonly bool DriftControl = Environment.GetEnvironmentVariable("STB_SLICE_DRIFT") != "0";
    private readonly int[] _sliceBuf = new int[4];

    private double TargetStepsExact(int pin)
    {
        foreach (var m in _motors) if (m.Pin == pin + 1) return m.TargetAngle * m.AngleToSteps;
        return 0;
    }
    private int CurrentStepsOf(int pin)
    {
        foreach (var m in _motors) if (m.Pin == pin + 1) return m.CurrentSteps;
        return 0;
    }

    // Target history: (when the planner last wrote the targets, what they were). Slices are cut from this
    // history STB_SLICE_DELAY_MS in the past, so a planner pause shorter than that is bridged by interpolation.
    private static readonly long DelayTicks = (long)(EnvD("STB_SLICE_DELAY_MS", 25) * Stopwatch.Frequency / 1000.0);
    private const int HistN = 128;
    private readonly long[] _histT = new long[HistN];
    private readonly double[,] _histP = new double[HistN, 4];
    private int _histHead = -1, _histCount;
    private long _tgtStamp;   // written by the motion thread on every SetMotorTargets

    private void HistPush(long t)
    {
        if (_histCount > 0 && t <= _histT[_histHead]) t = _histT[_histHead] + 1;
        _histHead = (_histHead + 1) % HistN;
        if (_histCount < HistN) _histCount++;
        _histT[_histHead] = t;
        for (int pin = 0; pin < 4; pin++) _histP[_histHead, pin] = TargetStepsExact(pin);
    }

    private double HistAt(long t, int pin)
    {
        int i = _histHead;
        if (t >= _histT[i]) return _histP[i, pin];                 // newer than anything known: hold
        for (int k = 1; k < _histCount; k++)
        {
            int older = (i - 1 + HistN) % HistN;
            if (t >= _histT[older])
            {
                double f = (double)(t - _histT[older]) / (_histT[i] - _histT[older]);
                return _histP[older, pin] + (_histP[i, pin] - _histP[older, pin]) * f;
            }
            i = older;
        }
        return _histP[i, pin];                                      // older than anything kept: hold oldest
    }

    private void SendSlices()
    {
        long now = Stopwatch.GetTimestamp();
        if (_sliceArmed)
        {
            _sliceArmed = false;
            Array.Clear(_sliceBuf); Array.Clear(_lastStep); Array.Clear(_slewAvg);
            long p0 = Stopwatch.GetTimestamp(); double maxW = 0; int firstSlow = -1;
            for (int i = 0; i < LeadSlices; i++)
            {
                long w = Stopwatch.GetTimestamp();
                SendCommand("Jog", _sliceBuf);
                double wm = Stopwatch.GetElapsedTime(w).TotalMilliseconds;
                if (wm > maxW) maxW = wm;
                if (wm > 3 && firstSlow < 0) firstSlow = i;
            }
            if (Trace) Console.WriteLine($"[STB trace] prefill {LeadSlices} empty slices in {Stopwatch.GetElapsedTime(p0).TotalMilliseconds:F1} ms, slowest write {maxW:F1} ms, first write over 3 ms at #{firstSlow}");
            now = Stopwatch.GetTimestamp();
            _sliceEnd = now; _queueNow = -1;
            // start the history at "where we are now" so nothing moves until real targets are DelayTicks old
            _histCount = 0; _histHead = -1;
            _histHead = 0; _histCount = 1; _histT[0] = now - DelayTicks - SliceTicks;
            for (int pin = 0; pin < 4; pin++) _histP[0, pin] = CurrentStepsOf(pin);
            return;
        }

        if (_histResetReq)
        {
            // Positions were re-declared (homing re-reference, SetHomed, SetJointPosition): drop the history so
            // nothing is interpolated between the old and the new step frame.
            _histResetReq = false;
            _histHead = 0; _histCount = 1; _histT[0] = now - DelayTicks - SliceTicks;
            for (int pin = 0; pin < 4; pin++) _histP[0, pin] = CurrentStepsOf(pin);
            _sliceEnd = now;
            return;
        }
        long stamp = _tgtStamp;
        if (stamp == 0 || stamp > now) stamp = now;
        if (stamp > _histT[_histHead]) HistPush(stamp);
        else for (int pin = 0; pin < 4; pin++) _histP[_histHead, pin] = TargetStepsExact(pin);

        // The board's slice clock is not the PC's (measured ~0.45% slower on this board), so cutting exact
        // 5.000 ms slices slowly fills its queue. Stretch or shrink our slice length by up to 2% to hold the
        // measured queue at the lead we asked for.
        long ticks = SliceTicks;
        int q = _queueNow;
        if (DriftControl && q >= 0)
            ticks = (long)(SliceTicks * (1 + Math.Clamp(0.003 * (q - LeadSlices), -0.02, 0.02)));

        // _sliceEnd is the read pointer into "real time minus the delay". Bound how far behind it may fall:
        // past MaxBacklog the missed time is skipped, and the position it represents goes out through the
        // step limiter below as a capped speed-up instead of as a queue of late slices.
        long behind = now - _sliceEnd;
        if (behind > BacklogTicks)
        {
            _sliceEnd = now - ticks;
            if (Trace) _traceSkips++;
        }
        // Missed ticks are not sent as a burst: one extra slice per tick, more only while the board is short.
        int maxNow = q >= 0 && q < LeadSlices ? 2 + (LeadSlices - q) : 2;

        int n = 0;
        while (n < maxNow && _sliceEnd + ticks <= now)     // slices whose end boundary has passed
        {
            _sliceEnd += ticks;
            long tb = _sliceEnd - DelayTicks;
            for (int pin = 0; pin < 4; pin++)
                _sliceBuf[pin] = LimitSlice(pin, (int)HistAt(tb, pin) - CurrentStepsOf(pin));   // same truncation as StepperMotor.TargetSteps
            SendCommand("Jog", _sliceBuf);
            n++;
        }
        if (Trace && n > 1) _traceSplit += n - 1;
    }

    // No slice may jump: growth is limited against the larger of the last slice and the recent average, and
    // nothing exceeds the hard cap. What is held back stays in StepError and goes out in the next slices.
    private static readonly int SliceMaxSteps = (int)EnvD("STB_SLICE_MAXSTEPS", 1000000);   // no cap unless set; TODO: from each motor's max speed x slice x 1.1
    private static readonly long BacklogTicks = (long)(EnvD("STB_SLICE_BACKLOG_MS", 100) * Stopwatch.Frequency / 1000.0);
    private int _traceSkips;
    private int _gcW0, _gcW1, _gcW2; private long _gcWBytes; private double _gcWPause;
    private int LimitSlice(int pin, int want)
    {
        int last = _lastStep[pin];
        int avg = (int)Math.Round(_slewAvg[pin]);
        if (want > 0) last = Math.Max(last, avg); else if (want < 0) last = Math.Min(last, avg);
        int maxDelta = Math.Max(SlewMin, (int)Math.Ceiling(Math.Abs(last) * SlewFrac));
        int s2 = Math.Clamp(want, last - maxDelta, last + maxDelta);
        s2 = want >= 0 ? Math.Clamp(s2, 0, want) : Math.Clamp(s2, want, 0);   // never past the target, never away from it
        s2 = Math.Clamp(s2, -SliceMaxSteps, SliceMaxSteps);
        _lastStep[pin] = s2;
        _slewAvg[pin] = _slewAvg[pin] * 0.9 + s2 * 0.1;
        return s2;
    }

    // [test hook] STB_TEST_STOP_AT=<jog packet #> with STB_TEST_STOP_KIND=none|poll|clear|reset: at that packet,
    // stop sending motion, optionally send ClearSteps or the full reset sequence, and log what the board does.
    private static readonly int TestStopAt = (int)EnvD("STB_TEST_STOP_AT", 0);
    private static readonly string TestStopKind = Environment.GetEnvironmentVariable("STB_TEST_STOP_KIND") ?? "none";
    private readonly int[] _lastRepPos = new int[4];
    private long _lastRepTs;
    private volatile bool _histResetReq;
    private volatile bool _frozen;
    private long _frozenTs;
    private int _frozenReports;

    // Lead measurement: the board's status report echoes the counter of a packet it has received and gives
    // its own position, so (what we had sent by that counter) - (where the board is) = motion still queued.
    private readonly int[][] _sentRing = { new int[65536], new int[65536], new int[65536], new int[65536] };
    private readonly bool[] _ringIsJog = new bool[65536];
    private readonly int[] _sentBoard = new int[4];
    private readonly int[] _boardOffset = new int[4];
    private bool _offsetValid;
    private int _leadMin = int.MaxValue, _leadMax = int.MinValue, _leadStepsMax, _leadSamples, _traceSplit;
    private long _leadSum;
    private long _lastJogPacketTs;

    private void RingRecord(int counter, bool isJog)
    {
        int c = counter & 0xFFFF;
        for (int i = 0; i < 4; i++) _sentRing[i][c] = _sentBoard[i];
        _ringIsJog[c] = isJog;
    }

    private void TraceLead(byte[] buffer)
    {
        int echo = buffer[3] | buffer[4] << 8;
        Span<int> board = stackalloc int[4];
        for (int i = 0; i < 4; i++) board[i] = BitConverter.ToInt32(buffer, 9 + 8 * i);
        if (_frozen)
        {
            if (_frozenReports++ < 40)
                Console.WriteLine($"[STB test] +{Stopwatch.GetElapsedTime(_frozenTs).TotalMilliseconds:F0} ms status {buffer[1]} board pos {board[0]},{board[1]},{board[2]},{board[3]}");
            return;
        }
        if (!_jogging && status == 1)
        {
            for (int i = 0; i < 4; i++) _boardOffset[i] = _sentRing[i][echo] - board[i];
            _offsetValid = true;
            return;
        }
        for (int i = 0; i < 4; i++) _lastRepPos[i] = board[i];
        _lastRepTs = Stopwatch.GetTimestamp();
        if (!_offsetValid || !_jogging) return;
        int axis = 0, lead = 0;
        for (int i = 0; i < 4; i++)
        {
            int l = _sentRing[i][echo] - _boardOffset[i] - board[i];
            if (Math.Abs(l) > Math.Abs(lead)) { lead = l; axis = i; }
        }
        // how many of the most recent slices add up to that many queued steps
        int need = Math.Abs(lead), acc = 0, slices = 0, c = echo;
        for (int k = 0; k < 4000 && acc < need; k++)
        {
            int prev = (c - 1) & 0xFFFF;
            if (_ringIsJog[c]) { acc += Math.Abs(_sentRing[axis][c] - _sentRing[axis][prev]); slices++; }
            c = prev;
        }
        _queueNow = need == 0 ? -1 : slices;   // nothing measurable queued: unknown, not "empty"
        _leadSamples++; _leadSum += slices;
        if (slices < _leadMin) _leadMin = slices;
        if (slices > _leadMax) _leadMax = slices;
        if (need > _leadStepsMax) _leadStepsMax = need;
    }
    // ──────────────────────────────────────────────────────────────────────────────────────────────────
    private static readonly bool DryRun = Trace && Environment.GetEnvironmentVariable("STB_DRYRUN") == "1";

    [StructLayout(LayoutKind.Sequential)]
    private struct PowerThrottlingState { public uint Version, ControlMask, StateMask; }
    [DllImport("kernel32.dll", SetLastError = true)]
    private static extern bool SetProcessInformation(IntPtr hProcess, int infoClass, ref PowerThrottlingState info, uint size);
    [DllImport("kernel32.dll")] private static extern IntPtr GetCurrentProcess();

    // Windows 11 ignores timeBeginPeriod for a process with no visible window unless it opts out.
    private static string KeepTimerResolution()
    {
        if (!OperatingSystem.IsWindows()) return "not needed (not Windows)";
        if (Environment.GetEnvironmentVariable("STB_NOTHROTTLE") == "0") return "off";
        try
        {
            var st = new PowerThrottlingState { Version = 1, ControlMask = 0x4, StateMask = 0 };
            return SetProcessInformation(GetCurrentProcess(), 4, ref st, (uint)Marshal.SizeOf<PowerThrottlingState>())
                ? "on" : $"failed (error {Marshal.GetLastWin32Error()})";
        }
        catch (Exception ex) { return "failed (" + ex.GetType().Name + ")"; }
    }

    private void TraceTargetChange(int before)
    {
        int after = Motor1.TargetSteps + Motor2.TargetSteps * 3 + Motor3.TargetSteps * 7 + Motor4.TargetSteps * 13;
        if (after == before) return;
        long now = Stopwatch.GetTimestamp();
        long last = _tgtLastChange;
        if (last != 0 && now - last > _tgtMaxGap) _tgtMaxGap = now - last;
        _tgtLastChange = now;
    }
    private int TargetSum() => Motor1.TargetSteps + Motor2.TargetSteps * 3 + Motor3.TargetSteps * 7 + Motor4.TargetSteps * 13;

    private void TraceOddPacket(int[] steps, double writeMs)
    {
        int big = steps.Max(Math.Abs);
        double avg = _traceStepAvg;
        double tgtAgeMs = (Stopwatch.GetTimestamp() - _tgtLastChange) * 1000.0 / Stopwatch.Frequency;
        double tgtMaxGapMs = _tgtMaxGap * 1000.0 / Stopwatch.Frequency;
        _tgtMaxGap = 0;
        int g0 = GC.CollectionCount(0), g1 = GC.CollectionCount(1), g2 = GC.CollectionCount(2);
        string gc = $"gc {g0 - _gc0}/{g1 - _gc1}/{g2 - _gc2}";
        _gc0 = g0; _gc1 = g1; _gc2 = g2;
        bool odd = _traceGapMs > 10 || writeMs > 5 || (_traceJogPackets > 20 && big >= 8 && big > 2 * avg);
        if (odd)
            Console.WriteLine($"[STB trace] ODD packet #{_traceJogPackets}: gap {_traceGapMs:F1} ms, write {writeMs:F1} ms, steps {string.Join(",", steps)} (avg {avg:F1}), target age {tgtAgeMs:F1} ms, longest target pause since last packet {tgtMaxGapMs:F1} ms, {gc}");
        _traceStepAvg = _traceJogPackets <= 1 ? big : avg * 0.95 + big * 0.05;
    }
    // ────────────────────────────────────────────────────────────────────────

    private void TraceJog(int[] steps)
    {
        long now = _traceClock.ElapsedTicks;
        _traceGapMs = 0;
        if (_traceLast != 0)
        {
            long gap = now - _traceLast;
            _traceGapMs = gap * 1000.0 / Stopwatch.Frequency; // [local diag]
            _traceSumGap += gap;
            if (gap > _traceMaxGap) _traceMaxGap = gap;
        }
        _traceLast = now;
        _traceJogPackets++;
        _tracePackets++;
        if (steps.All(x => x == 0)) _traceZero++;
        for (int i = 0; i < 4; i++) _traceMaxSteps[i] = Math.Max(_traceMaxSteps[i], Math.Abs(steps[i]));
        if (now - _traceWindow < 2 * Stopwatch.Frequency) return;
        double ms(long t) => t * 1000.0 / Stopwatch.Frequency;
        if (_tracePackets > 1)
            Console.WriteLine($"[STB trace] {_tracePackets} jog packets, gap avg {ms(_traceSumGap) / (_tracePackets - 1):F1} ms max {ms(_traceMaxGap):F1} ms, empty {_traceZero}, max steps/packet {string.Join(",", _traceMaxSteps)}, max change between packets {_traceMaxDelta}, max lag {_traceMaxLag} steps, catch-up slices {_traceSplit}, skips {_traceSkips}, board queue min/avg/max {(_leadSamples > 0 ? $"{_leadMin}/{(double)_leadSum / _leadSamples:F1}/{_leadMax} slices (max {_leadStepsMax} steps, {_leadSamples} reports)" : "n/a")}");
        if (_tracePackets > 1)
        {
            // [diagnostics] how hard the process is allocating: collections and bytes allocated in this window
            int g0 = GC.CollectionCount(0), g1 = GC.CollectionCount(1), g2 = GC.CollectionCount(2); long ab = GC.GetTotalAllocatedBytes(false);
            Console.WriteLine($"[STB trace] gc in window: gen0 {g0 - _gcW0}, gen1 {g1 - _gcW1}, gen2 {g2 - _gcW2}, allocated {(ab - _gcWBytes) / 1048576.0:F0} MB, pause total {GC.GetTotalPauseDuration().TotalMilliseconds - _gcWPause:F0} ms");
        }
        _gcW0 = GC.CollectionCount(0); _gcW1 = GC.CollectionCount(1); _gcW2 = GC.CollectionCount(2); _gcWBytes = GC.GetTotalAllocatedBytes(false); _gcWPause = GC.GetTotalPauseDuration().TotalMilliseconds;
        _traceMaxDelta = 0; _traceMaxLag = 0; _traceSplit = 0; _traceSkips = 0;
        _leadMin = int.MaxValue; _leadMax = int.MinValue; _leadStepsMax = 0; _leadSamples = 0; _leadSum = 0;
        _traceWindow = now; _tracePackets = 0; _traceMaxGap = 0; _traceSumGap = 0; _traceZero = 0; _traceLast = 0;
        Array.Clear(_traceMaxSteps);
    }

    public void Start()
    {
        if (OperatingSystem.IsWindows() && Environment.GetEnvironmentVariable("STB_TIMER") != "0")
        {
            Console.WriteLine($"[STB4100] Keep timer resolution when windowless: {KeepTimerResolution()}"); // [local diag]
            try { timeBeginPeriod(1); } catch { /* no winmm */ }
        }
        Console.WriteLine($"[STB4100] Slew limiter: {(Slew ? $"on (mode {SlewMode}, min {SlewMin}, frac {SlewFrac})" : "off")}"); // [prototype]
        Console.WriteLine($"[STB4100] Sliced sending: {(Slice ? $"on (slice {SliceMs} ms, lead {LeadSlices} slices = {LeadSlices * SliceMs} ms, delay {DelayTicks * 1000.0 / Stopwatch.Frequency:F0} ms, drift control {(DriftControl ? "on" : "off")})" : "off")}"); // [prototype]
        if (DryRun) Console.WriteLine("[STB4100] DRY RUN: jog packets are built and timed with no board attached"); // [local diag]
        Console.WriteLine($"[STB4100] Timer resolution raise: {(OperatingSystem.IsWindows() && Environment.GetEnvironmentVariable("STB_TIMER") != "0" ? "on" : "off")}{(Trace ? ", trace on" : "")}");
        Connect();

        new Thread(StatusLoop) { IsBackground = true }.Start();
        new Thread(ControlLoop) { IsBackground = true }.Start();
    }

    // LOAD-BEARING TIMING — see docs/stb-loop-timing.md before changing.
    // The 5ms-moving / 20ms-idle gate keeps the command (and therefore report)
    // rate bounded to what StatusLoop provably keeps up with. Full-throttling
    // this loop floods the reader and starves the homing sensor inputs. Broke
    // homing in #112/#113; restored to this shape in #115.
    private void ControlLoop()
    {
        // [local diag] STB_PRIO=1: run the write loop above normal threads so a wake from Sleep(1) isn't queued behind them
        if (Environment.GetEnvironmentVariable("STB_PRIO") == "1") Thread.CurrentThread.Priority = ThreadPriority.Highest;
        Console.WriteLine($"[STB4100] Write loop priority: {Thread.CurrentThread.Priority}, cores {Environment.ProcessorCount}, server GC {System.Runtime.GCSettings.IsServerGC}, GC mode {System.Runtime.GCSettings.LatencyMode}");
        var sw = Stopwatch.StartNew();
        long nextTick = 0;

        double periodSec = 0.004; // 4ms
        long periodTicks = (long)(periodSec * Stopwatch.Frequency);

        while (true)
        {
            long now = sw.ElapsedTicks;

            if (now >= nextTick)
            {
                if (connected) Loop();
                else if (DryRun) { status = 1; Loop(); } // [local diag] no board: still build + time the packets

                if (moving)
                {
                    periodSec = 0.005; // 5ms
                    periodTicks = (long)(periodSec * Stopwatch.Frequency);
                }
                else
                {
                    periodSec = 0.02; // 20ms
                    periodTicks = (long)(periodSec * Stopwatch.Frequency);
                }

                nextTick += periodTicks;
                
            }

            Thread.Sleep(1);
        }
    }


    // LOAD-BEARING TIMING — see docs/stb-loop-timing.md before changing.
    // Gated ~20ms sampling with a plain blocking single read per call. Reading
    // continuously or draining-to-newest here livelocks/starves the sensor
    // inputs (#113). Do not add a ReadTimeout or a drain loop to GetStatus.
    private void StatusLoop()
    {
        while (true)
        {
            if (_stream is null)
            {
                Thread.Sleep(2000);
                Connect();
                continue;
            }
            if (_statusTimer.ElapsedMilliseconds >= 20)
            {
                GetStatus();
                _statusTimer.Restart();
            }
            Thread.Sleep(15);
        }
    }

    public void Loop()
    {
        if (_frozen)
        {
            SendStatus(TestStopKind == "poll" ? Stb4100Packets.StatusJogPoll : Stb4100Packets.StatusHeartbeat);
            return;
        }
        if (TestStopAt > 0 && _jogState == 1 && _traceJogPackets >= TestStopAt)
        {
            Console.WriteLine($"[STB test] stop test '{TestStopKind}' at jog packet #{_traceJogPackets}, board queue {_queueNow} slices; last report {Stopwatch.GetElapsedTime(_lastRepTs).TotalMilliseconds:F0} ms ago: board pos {_lastRepPos[1]},{_lastRepPos[2]}; commanded (board frame) {_sentBoard[1] - _boardOffset[1]},{_sentBoard[2] - _boardOffset[2]}; last slice {_prevSent[1]},{_prevSent[2]}");
            if (TestStopKind == "clear") SendCommand("ClearSteps");
            if (TestStopKind == "reset") ResetInternal();
            if (TestStopKind == "s7" || TestStopKind == "s7s2") SendStatus(Stb4100Packets.StatusResetPhase1);
            if (TestStopKind == "s2" || TestStopKind == "s7s2") SendStatus(Stb4100Packets.StatusResetPhase2);
            if (TestStopKind == "cmd15") SendCommand("Reset");
            _frozenTs = Stopwatch.GetTimestamp(); _frozenReports = 0; _frozen = true;
            return;
        }
        bool move = moving || _motors.Any(m => m.StepError != 0);

        if (move && !_jogging) _jog = true;
        if (!move && _jogging) _stopJog = true;

        if (_jog)
        {
            switch (_jogState)
            {
                case 0:
                    SendStatus(Stb4100Packets.StatusJogStart);
                    if (Trace) { _traceLast = 0; _traceJogPackets = 0; Console.WriteLine("[STB trace] jog start"); } // [local diag, not for commit]
                    _sliceArmed = true; // [prototype]
                    _jogging = true;
                    _jogState++;
                    break;

                case 1:
                    if (Slice) SendSlices(); else
                    SendCommand("Jog");
                    if (_stopJog) _jogState++;
                    break;

                case 2:
                    SendStatus(Stb4100Packets.StatusJogPoll);
                    if (status == 1)
                    {
                        if (Trace) Console.WriteLine($"[STB trace] jog end: board reported idle {Stopwatch.GetElapsedTime(_lastJogPacketTs).TotalMilliseconds:F0} ms after the last jog packet"); // [local diag]
                        _jogState = 0;
                        _jog = false;
                        _stopJog = false;
                        _jogging = false;
                    }
                    break;
            }
        }
        else
        {
            if (!_ready && _flip)
            {
                SendStatus(Stb4100Packets.StatusAwaitReady);
                _flip = false;
            }
            else
            {
                SendStatus(Stb4100Packets.StatusHeartbeat);
                _flip = true;
            }
        }

        if (_resetBit)
        {
            ResetInternal();
            _ready = true;
            _resetBit = false;
        }
    }

    public void Reset() => _resetBit = true;

    private void ResetInternal()
    {
        SendStatus(Stb4100Packets.StatusResetPhase1);
        SendStatus(Stb4100Packets.StatusResetPhase2);
        Array.Clear(_lastStep); Array.Clear(_slewAvg); // [prototype]
        SendCommand("ClearSteps");
        SendCommand("Reset");
    }

    private void GetStatus()
    {
        var buffer = new byte[49];
        if (_stream is null)
            return;

        int bytesRead;
        try { bytesRead = _stream.Read(buffer); }
        catch (Exception ex)
        {
            Console.WriteLine($"[STB4100] Read error: {ex.Message} — disconnected");
            _stream = null; _device = null; connected = false;
            return;
        }
        if (bytesRead != buffer.Length) return;

        status = buffer[1];
        if (Trace || Slice) TraceLead(buffer); // [local diag; the slicer uses the queue measurement]

        if (status == 0 && connected && (!_autoResetTimer.IsRunning || _autoResetTimer.ElapsedMilliseconds > 2000))
        {
            Console.WriteLine("[STB4100] Fault detected — auto-resetting");
            Reset();
            _autoResetTimer.Restart();
        }

        var steps = new[]
        {
            BitTools.BytesToNumber(buffer[9..17]),
            BitTools.BytesToNumber(buffer[17..25]),
            BitTools.BytesToNumber(buffer[25..33]),
            BitTools.BytesToNumber(buffer[33..41])
        };

        for (int i = 0; i < 4; i++)
        {
            foreach (var m in _motors)
                if (m.Pin == i + 1)
                    m.Steps = steps[i];
        }

        var bits = BitTools.ByteToBits(buffer[42]);
        Input1 = bits[0];
        Input2 = bits[1];
        Input3 = bits[2];
        Input4 = bits[3];
    }

    private void SendCommand(string command, int[]? sliceSteps = null)
    {
        int commandCount = _commandCount++;
        byte[] send;
        int[]? traceSteps = null; // [local diag]

        if (command == "Jog" || command == "Move")
        {
            var steps = new int[4];
            for (int pin = 0; pin < 4; pin++)
            {
                int step = 0;
                foreach (var m in _motors)
                {
                    if (m.Pin == pin + 1)
                    {
                        step = sliceSteps != null ? sliceSteps[pin] : m.StepError;
                        if (Slew && sliceSteps == null) step = LimitStep(pin, step);
                        m.CurrentSteps += step;
                        if (Trace && command == "Jog")
                        {
                            _traceMaxDelta = Math.Max(_traceMaxDelta, Math.Abs(step - _prevSent[pin]));
                            _traceMaxLag   = Math.Max(_traceMaxLag, Math.Abs(m.StepError));
                            _prevSent[pin] = step;
                        }
                        if (m.InvertDirection)
                        {
                            step *= -1;
                        }
                    }
                }
                steps[pin] = step;
                _sentBoard[pin] += step; // [local diag]
            }
            if (command == "Jog") _lastJogPacketTs = Stopwatch.GetTimestamp();

            if (Trace && command == "Jog") { TraceJog(steps); traceSteps = steps; }
            send = Stb4100Packets.BuildMoveCommandPacket((byte)_commands[command], commandCount, steps);
        }
        else if (command == "ClearSteps")
        {
            send = Stb4100Packets.BuildClearStepsPacket(commandCount);
        }
        else if (command == "Reset")
        {
            send = Stb4100Packets.BuildResetPacket(commandCount);
        }
        else
        {
            send = [3, (byte)_commands[command], 0, .. BitTools.NumberToBytes(commandCount, 2)];
        }

        RingRecord(commandCount, command == "Jog"); // [local diag]
        if (_stream is null)
        {
            if (DryRun && command == "Jog") TraceOddPacket(traceSteps!, 0); // [local diag]
            return;
        }

        //Console.WriteLine("Command: " + string.Join(", ", send.Select(b => (int)b)));
        try
        {
            // [local diag, not for commit] a blocking HID write would stall the 5 ms gate
            long w0 = Trace ? Stopwatch.GetTimestamp() : 0;
            _stream.Write(send);
            if (Trace && command == "Jog") TraceOddPacket(traceSteps!, Stopwatch.GetElapsedTime(w0).TotalMilliseconds);
        }
        catch (Exception ex)
        {
            Console.WriteLine($"[STB4100] Write error: {ex.Message} — disconnected");
            _stream = null; _device = null; connected = false;
        }
    }

    private void SendStatus(int command)
    {
        RingRecord(_commandCount, false); // [local diag]
        var send = Stb4100Packets.BuildStatusPacket((byte)command, _commandCount++, _outputsByte);

        if (_stream is null)
            return;

        //Console.WriteLine("Status: " + string.Join(", ", send.Select(b => (int)b)));
        try { _stream.Write(send); }
        catch (Exception ex)
        {
            Console.WriteLine($"[STB4100] Write error: {ex.Message} — disconnected");
            _stream = null; _device = null; connected = false;
        }
    }
}
