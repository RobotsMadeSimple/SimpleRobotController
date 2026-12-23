using System.Diagnostics;
using System.Globalization;
using System.IO.Ports;
using System.Runtime.InteropServices;
using System.Text;
using Controller.RobotControl.Controllers.STB4100;
using Controller.RobotControl.Serial;

namespace Controller.RobotControl.Controllers.SerialStepper;

/// <summary>
/// Motion driver for an Arduino-class step board (Anet V1.5, Uno + CNC Shield) running
/// SimpleArduino's <c>StepStreamDriver</c> firmware (1.1+). All planning stays here: every
/// <see cref="StreamPeriodMs"/> the absolute step target of each motor is sampled and streamed as
/// <c>T:us,p0,p1,p2,p3</c>, where <c>us</c> is the real time since the previous sample. The board
/// buffers a few of these timed segments (~30 ms) and plays them back to back, so the step rate is
/// continuous even though Windows and USB deliver the lines unevenly. A late or lost line can only
/// make the robot pause at the last target — the board never moves past what it was told.
///
/// The board is found like the Nano / aux boards: every USB serial port is probed with <c>ID?</c>
/// until one answers <c>ID:STEP_STREAM_001</c>, and the port is then claimed in
/// <see cref="SerialPortRegistry"/> so the other scanners leave it alone.
///
/// Protocol (115200 baud, newline-terminated ASCII) — see the firmware header for the full list:
///   host → board   T:us,p0,p1,p2,p3 timed targets · Z:p0,p1,p2,p3 set position · E:0|1 enable ·
///                  X stop · O:n,0|1 output
///   board → host   S:p0,p1,p2,p3,inputs,flags  (every 20 ms and on any input change)
/// Motor m maps to board axis m-1; inputs bit n-1 = Input n (1 = sensor active).
/// </summary>
public sealed class SerialStepperDriver : SerialLineDevice, IMotionDriver
{
    public const string DeviceId = "STEP_STREAM_001";

    /// <summary>How often targets are streamed. The firmware measures the real interval, so jitter
    /// only changes the step rate slightly; it doesn't move the robot anywhere else.</summary>
    public const int StreamPeriodMs = 10;

    /// <summary>No status line for this long while connected = the board stopped answering.</summary>
    private const int StatusTimeoutMs = 500;

    public SerialStepperDriver() : base(DeviceId, "Step stream board")
    {
        Motor1 = new StepperMotor(1, 3200, 1, 0);
        Motor2 = new StepperMotor(2, 3200, 1, 0);
        Motor3 = new StepperMotor(3, 3200, 1, 0);
        Motor4 = new StepperMotor(4, 3200, 1, 0);
        _motors = [Motor1, Motor2, Motor3, Motor4];
    }

    public string Kind => MotionDrivers.SerialStepper;

    /// <summary>Board variant from the firmware handshake ("uno" = Uno + CNC Shield, "anet"), kept
    /// after an unplug so the app keeps labelling its pins; null until a board has been seen.</summary>
    public string? Board { get; private set; }

    // ── SerialLineDevice knobs ─────────────────────────────────────────────
    protected override string DeviceTag => "StepStream";
    protected override string ThreadNamePrefix => "StepStream";
    public override string SketchName => "StepStreamDriver";
    // The bootloader runs ~1–2 s after the DTR reset that opening the port causes: poll ID? across it.
    protected override int PostOpenResetDelayMs => 1000;
    protected override int ProbeAttempts => 12;
    protected override int ProbeResponseDelayMs => 150;
    protected override int ProbeReadTimeoutMs => 400;
    protected override bool KeepProbePortOpenForSession => true;   // a reopen would reset it again
    protected override bool CatchIOException => true;
    protected override int SessionReadTimeoutMs => 50;

    // ── IMotionDriver ──────────────────────────────────────────────────────
    private readonly StepperMotor[] _motors;
    public StepperMotor Motor1 { get; }
    public StepperMotor Motor2 { get; }
    public StepperMotor Motor3 { get; }
    public StepperMotor Motor4 { get; }

    private volatile bool _sessionLive;
    private readonly Stopwatch _sinceStatus = new();

    public bool connected => Connected && _sessionLive && _sinceStatus.ElapsedMilliseconds < StatusTimeoutMs;

    public int status => !connected ? 0 : (_boardMoving || moving) ? 2 : 1;

    public bool moving { get; set; }

    private volatile bool _boardMoving;
    private volatile int _inputs;
    public bool Input1 => (_inputs & 1) != 0;
    public bool Input2 => (_inputs & 2) != 0;
    public bool Input3 => (_inputs & 4) != 0;
    public bool Input4 => (_inputs & 8) != 0;

    private volatile int _outputs;
    public bool Output1 => (_outputs & 1) != 0;
    public bool Output2 => (_outputs & 2) != 0;
    public bool Output3 => (_outputs & 4) != 0;
    public bool Output4 => (_outputs & 8) != 0;

    /// <summary>Board-reported step counters (signed, board direction), for diagnostics.</summary>
    public long[] BoardPositions { get; } = new long[4];

    // Every write goes out under this lock so a Z (re-zero) and the T stream can never interleave
    // or reorder: a T computed before a re-zero must not reach the board after it.
    private readonly object _io = new();

    public void SetOutput(int output, bool value)
    {
        if (output < 1 || output > 4) return;
        int bit = 1 << (output - 1);
        _outputs = value ? _outputs | bit : _outputs & ~bit;
        lock (_io) Send($"O:{output},{(value ? 1 : 0)}");
    }

    public void SetMotorTargets(double? m1Deg = null, double? m2Deg = null, double? m3Deg = null, double? m4Deg = null)
    {
        if (m1Deg.HasValue) Motor1.SetTarget(m1Deg.Value);
        if (m2Deg.HasValue) Motor2.SetTarget(m2Deg.Value);
        if (m3Deg.HasValue) Motor3.SetTarget(m3Deg.Value);
        if (m4Deg.HasValue) Motor4.SetTarget(m4Deg.Value);
    }

    public void OverwriteMotorTargets(double? m1Deg = null, double? m2Deg = null, double? m3Deg = null, double? m4Deg = null)
    {
        lock (_io)
        {
            if (m1Deg.HasValue) Motor1.OverwriteTarget(m1Deg.Value);
            if (m2Deg.HasValue) Motor2.OverwriteTarget(m2Deg.Value);
            if (m3Deg.HasValue) Motor3.OverwriteTarget(m3Deg.Value);
            if (m4Deg.HasValue) Motor4.OverwriteTarget(m4Deg.Value);
            // The board keeps absolute counters: tell it where it now is, so the next T is no jump.
            Send("Z:" + BoardTargets());
        }
    }

    // Windows' default timer tick is 15.6 ms, so a Sleep(1) loop can't hold a 10 ms cadence.
    [DllImport("winmm.dll")] private static extern uint timeBeginPeriod(uint uMilliseconds);

    public new void Start()
    {
        if (OperatingSystem.IsWindows())
        {
            try { timeBeginPeriod(1); } catch { /* no winmm: the board's buffer still copes */ }
        }
        base.Start();
        new Thread(StreamLoop) { IsBackground = true, Name = "StepStream-Tx" }.Start();
    }

    public void Reset()
    {
        lock (_io) { Send("Z:" + BoardTargets()); Send("E:1"); }
    }

    // ── Session ────────────────────────────────────────────────────────────

    protected override void OnSessionStarted(SerialPort port)
    {
        if (!Firmware.Has("timed"))
            Console.WriteLine($"[{LogPrefix}] Firmware {Firmware.Describe()} predates timed segments - flash StepStreamDriver 1.1+ or it will reject every target");
        _lastSample = 0;
        if (Firmware.Board != null) Board = Firmware.Board;
        lock (_io)
        {
            // Board boots with counters at 0 and drivers off: give it the host's notion of where the
            // motors are first, so enabling and the first T cause no motion, then re-send outputs.
            Send("Z:" + BoardTargets());
            int outs = _outputs;
            for (int n = 1; n <= 4; n++)
                if ((outs & (1 << (n - 1))) != 0) Send($"O:{n},1");
            Send("E:1");
        }
        _sinceStatus.Restart();
        _sessionLive = true;
    }

    protected override void OnSessionEnded()
    {
        _sessionLive = false;
        _boardMoving = false;
        Console.WriteLine($"[{LogPrefix}] Disconnected");
    }

    protected override void OnLine(string line)
    {
        // S:p0,p1,p2,p3,inputs,flags
        if (line.StartsWith("S:", StringComparison.Ordinal))
        {
            var parts = line.AsSpan(2).ToString().Split(',');
            if (parts.Length < 6) return;
            for (int i = 0; i < 4; i++)
            {
                if (!long.TryParse(parts[i], NumberStyles.Integer, CultureInfo.InvariantCulture, out long p)) return;
                BoardPositions[i] = p;
                _motors[i].Steps = (int)(_motors[i].InvertDirection ? -p : p);
            }
            if (int.TryParse(parts[4], NumberStyles.Integer, CultureInfo.InvariantCulture, out int inputs)) _inputs = inputs;
            if (int.TryParse(parts[5], NumberStyles.Integer, CultureInfo.InvariantCulture, out int flags)) _boardMoving = (flags & 2) != 0;
            _sinceStatus.Restart();
        }
        else if (line == "RDY")
        {
            // The board rebooted under us (brown-out, reset button): its counters are 0 and its
            // drivers off. Re-sync instead of letting the next T jump the motors.
            Console.WriteLine($"[{LogPrefix}] Board restarted — re-syncing position");
            OnSessionStarted(null!);
        }
        else if (line == "ERR")
        {
            Console.WriteLine($"[{LogPrefix}] Board rejected a command");
        }
    }

    // ── Streaming ──────────────────────────────────────────────────────────

    private long _lastSample;   // Stopwatch ticks of the last streamed sample; 0 = none this session

    private void StreamLoop()
    {
        var sw = Stopwatch.StartNew();
        long period = StreamPeriodMs * Stopwatch.Frequency / 1000;
        long next = sw.ElapsedTicks;
        while (true)
        {
            long now = sw.ElapsedTicks;
            if (now >= next)
            {
                if (_sessionLive)
                {
                    lock (_io)
                    {
                        // The segment's duration is the real time since the previous sample, so a late
                        // tick becomes a longer segment instead of a speed burst.
                        long t = sw.ElapsedTicks;
                        long us = _lastSample == 0 ? StreamPeriodMs * 1000L
                                : (t - _lastSample) * 1_000_000L / Stopwatch.Frequency;
                        _lastSample = t;
                        foreach (var m in _motors) m.CurrentSteps = m.TargetSteps;
                        Send("T:" + us.ToString(CultureInfo.InvariantCulture) + "," + BoardTargets());
                    }
                }
                next += period;
                if (now - next > period * 5) next = now + period; // fell far behind (sleep, debugger): resync
            }
            Thread.Sleep(1);
        }
    }

    /// <summary>The four targets in board steps (motor direction inversion applied).</summary>
    private string BoardTargets()
    {
        var sb = new StringBuilder(48);
        for (int i = 0; i < 4; i++)
        {
            var m = _motors[i];
            long t = m.TargetSteps;
            if (m.InvertDirection) t = -t;
            if (i > 0) sb.Append(',');
            sb.Append(t.ToString(CultureInfo.InvariantCulture));
        }
        return sb.ToString();
    }

    private void Send(string line)
    {
        if (!Connected) return;
        WriteRaw(line + "\n");
    }
}
