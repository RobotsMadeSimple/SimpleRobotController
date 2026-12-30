using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using Controller.RobotControl.Execution;

namespace Controller.RobotControl.Gcode
{
    /// <summary>
    /// One live G-code stream (raw TCP or WebSocket). Lines run in order on the session's own
    /// thread, so the connection is always free to read a stop. A move is acknowledged once the
    /// motion queue has room (at most <see cref="QueueCap"/> waiting), which paces the sender;
    /// everything else (outputs, dwell, homing, pauses) first waits for the moves before it.
    /// While a session is open it owns the motion queue: program runs are refused, and a session
    /// refuses to open while a program is running.
    /// </summary>
    internal sealed class GcodeStreamSession : IDisposable
    {
        private const int QueueCap = 16;
        /// <summary>Lines a sender may have waiting before it is told off (a whole file sent at once fits).</summary>
        internal const int MaxPending = 500_000;

        private const string StoppedReply = "error:Stopped. Send $X to start again";

        private readonly RobotController  _robot;
        private readonly GcodeInterpreter _interp;
        private readonly GcodeOptions     _options;
        private readonly GcodeZero        _zero;
        private readonly GcodeOutputs     _outputs;
        private readonly CancellationTokenSource _closed = new();
        private CancellationTokenSource   _stop = new(); // cancelled by Stop, replaced by $X
        private readonly ManualResetEventSlim _continue = new(false);
        private BlockingCollection<string>? _lines;
        private Thread? _worker;
        private Vector6 _at;            // where the last queued move ends, in robot coordinates
        private double _turnedTo;       // where the auxiliary axis was last sent, when A turns one
        private volatile bool _stopped; // locked until $X
        private volatile bool _holding;
        private bool _disposed;

        /// <summary>Opens a session unless a program is running or another stream is active.</summary>
        public static bool TryCreate(RobotController robot, out GcodeStreamSession? session, out string error)
        {
            session = null; error = "";
            if (robot.ProgramRunning)       { error = "A program is running";              return false; }
            if (robot.GcodeStreamActive)    { error = "Another G-code stream is active";   return false; }
            if (robot.HomingState != "WaitingForStart") { error = "The robot is homing";   return false; }
            robot.GcodeStreamActive = true;
            session = new GcodeStreamSession(robot);
            return true;
        }

        private GcodeStreamSession(RobotController robot)
        {
            _robot   = robot;
            _outputs = robot.Config.GcodeOutputs();
            _options = robot.Config.GcodeOptions();
            _at      = robot.GetCurrentPosition();
            _zero    = new GcodeZero(robot.ActiveLocalOffset ?? Vector6.Zero, _at) { Rotary = robot.GcodeRotary() };
            _turnedTo = _zero.Rotary.Angle();
            _interp  = GcodeToSteps.NewInterpreter(_options, _zero, _at);
        }

        /// <summary>A short banner senders can show on connect.</summary>
        public static string Banner => "SimpleRobot G-code stream ready";

        // ── Line queue ────────────────────────────────────────────────────────

        /// <summary>Starts running submitted lines; <paramref name="reply"/> gets one answer per line, in order,
        /// from the session's thread.</summary>
        public void Start(Action<string> reply)
        {
            _lines  = new BlockingCollection<string>(new ConcurrentQueue<string>());
            _worker = new Thread(() =>
            {
                try
                {
                    foreach (var line in _lines.GetConsumingEnumerable(_closed.Token))
                        reply(Feed(line, _closed.Token));
                }
                catch (OperationCanceledException) { }
                catch (Exception ex) { Console.WriteLine($"[Gcode] Stream ended: {ex.Message}"); }
            }) { IsBackground = true, Name = "GcodeStream" };
            _worker.Start();
        }

        /// <summary>Queues a line. False when far too many are waiting.</summary>
        public bool Submit(string line)
        {
            if (_disposed || _lines == null || _lines.Count >= MaxPending) return false;
            _lines.Add(line);
            return true;
        }

        /// <summary>
        /// Runs one line and returns the reply ("ok" or "error:&lt;msg&gt;"). Blocks for as long as the
        /// line has to wait; <see cref="Stop"/> and <paramref name="ct"/> end the wait.
        /// </summary>
        public string Feed(string line, CancellationToken ct)
        {
            if (_disposed) return "error:Stream closed";
            var text = line.Trim();
            if (text.StartsWith('$')) return Dollar(text);
            if (_stopped) return StoppedReply;
            if (_robot.Estop.Inhibits) { Stop(); return "error:Emergency stop is active"; }

            IReadOnlyList<GcodeOp> ops;
            try { ops = _interp.Feed(text); }
            catch (GcodeException ex) { return "error:" + ex.Message; }

            using var linked = CancellationTokenSource.CreateLinkedTokenSource(ct, _stop.Token);
            try
            {
                if (Run(ops, linked.Token) is { } error)
                {
                    Stop(); // the lines after a failed one were written for a place the robot is not at
                    return "error:" + error;
                }
            }
            catch (OperationCanceledException) { return _stopped ? StoppedReply : "error:Stream closed"; }
            return "ok";
        }

        private string Dollar(string text)
        {
            switch (text.ToUpperInvariant())
            {
                case "$X":
                    if (!_stopped) return "ok";
                    if (_robot.Estop.Inhibits) return "error:Emergency stop is active";
                    SpinWait.SpinUntil(() => !_robot.MotionBusy, 2000);
                    _stop = new CancellationTokenSource();
                    Resync();
                    _robot.ConsumeMotionError();
                    _stopped = false;
                    return "ok";
                case "$H": return Feed("G28", _closed.Token);
                default:   return "error:Only $X (start again after a stop) and $H (home) are supported";
            }
        }

        // The robot is not where the last line left it (a stop, or homing): carry on from where it is.
        private void Resync()
        {
            _at = _robot.GetCurrentPosition();
            _zero.KeepToolAngle(_at);
            _turnedTo = _zero.Rotary.Angle();
            var p = _zero.FromRobot(_at);
            _interp.SetPosition(p.x, p.y, p.z, p.a);
        }

        // ── Running a line ────────────────────────────────────────────────────

        private string? Run(IReadOnlyList<GcodeOp> ops, CancellationToken ct)
        {
            var moves = ops.Where(o => o.Kind == GcodeOpKind.Move).ToList();
            bool moved = false;
            foreach (var op in ops)
            {
                if (op.Kind == GcodeOpKind.Move)
                {
                    if (!moved && Enqueue(moves, ct) is { } error) return error;
                    moved = true; // the whole line went out at once
                    continue;
                }
                if (op.Kind == GcodeOpKind.SetPosition) continue;

                if (WaitForMoves(ct) is { } fault) return fault;
                switch (op.Kind)
                {
                    case GcodeOpKind.Dwell:   Sleep(op.DwellMs, ct); break;
                    case GcodeOpKind.Spindle: Switch(_outputs.Spindle, op.On); break;
                    case GcodeOpKind.Coolant: Switch(_outputs.Coolant, op.On); break;
                    case GcodeOpKind.Pause:
                    case GcodeOpKind.ToolChange:
                        _continue.Reset();
                        _holding = true;
                        try { _continue.Wait(ct); }
                        finally { _holding = false; }
                        break;
                    case GcodeOpKind.Home:
                        if (Home(ct) is { } failed) return failed;
                        break;
                }
            }
            return null;
        }

        // One line's moves: a single MoveL, or an arc's segments as one smooth path.
        private string? Enqueue(List<GcodeOp> moves, CancellationToken ct)
        {
            var targets = new List<Vector6>();
            var from = _at;
            bool turns = _zero.Rotary.IsAux && moves.Any(m => Math.Abs(m.A - _turnedTo) > 1e-6);
            if (turns && GcodeToSteps.TurnProblem(_zero.Rotary, moves.Count > 1) is { } problem) return problem;
            foreach (var m in moves)
            {
                var to = _zero.ToRobot(m.X, m.Y, m.Z, m.A);
                if (from.Distance3(to) < 1e-6 && Math.Abs(from.RZ - to.RZ) < 1e-6 && !turns) continue;
                var reach = _robot.CheckReach(to, _robot.CurrentTool);
                if (!reach.Ok) return $"The robot can't reach X{F(to.X)} Y{F(to.Y)} Z{F(to.Z)} ({reach.Reason})";
                targets.Add(to);
                from = to;
            }
            if (targets.Count == 0) return null;

            while (_robot.QueuedCommands.Count >= QueueCap)
            {
                if (Fault() is { } fault) return fault;
                ct.ThrowIfCancellationRequested();
                Thread.Sleep(2);
            }
            ct.ThrowIfCancellationRequested();
            if (Fault() is { } f) return f;

            double speed = moves[0].Rapid ? _options.RapidSpeedMmPerSec : moves[0].FeedMmPerSec ?? _options.DefaultFeedMmPerSec;
            if (targets.Count == 1)
            {
                var t = targets[0];
                _robot.QueuedCommands.Enqueue(new RobotCommand
                {
                    CommandType = "MoveL",
                    X = t.X, Y = t.Y, Z = t.Z, RX = t.RX, RY = t.RY, RZ = t.RZ,
                    Speed = speed, ApplySpeedOverride = true,
                    Turn = turns ? _zero.Rotary.TurnTo(moves[0].A) : null,
                });
                if (turns) _turnedTo = moves[0].A;
            }
            else
            {
                var radii = new List<double>(targets.Count);
                for (int i = 0; i < targets.Count; i++)
                {
                    double r = 0;
                    if (i < targets.Count - 1)
                        GcodeToSteps.CornerRadius(i == 0 ? _at : targets[i - 1], targets[i], targets[i + 1], _options.ArcToleranceMm, out r);
                    radii.Add(r);
                }
                _robot.QueuedCommands.Enqueue(new RobotCommand
                {
                    CommandType = "StartContinuous", Waypoints = targets, BlendRadii = radii,
                    Speed = speed, ApplySpeedOverride = true,
                });
            }
            _at = targets[^1];
            // A stop that landed between the check above and here must not leave this move behind.
            if (_stopped) { _robot.HardStop(); ct.ThrowIfCancellationRequested(); }
            return null;
        }

        private string? Fault() =>
            _robot.Estop.Inhibits ? "Emergency stop is active" : _robot.ConsumeMotionError();

        private string? WaitForMoves(CancellationToken ct)
        {
            while (!_robot.QueuedCommands.IsEmpty || _robot.MotionBusy)
            {
                if (Fault() is { } fault) return fault;
                ct.ThrowIfCancellationRequested();
                Thread.Sleep(2);
            }
            ct.ThrowIfCancellationRequested();
            return Fault();
        }

        private string? Home(CancellationToken ct)
        {
            _robot.RequestHome();
            long startBy = Environment.TickCount64 + 5000;
            while (_robot.HomingState == "WaitingForStart")
            {
                if (Fault() is { } fault) return fault;
                if (Environment.TickCount64 > startBy) return "Homing did not start";
                ct.ThrowIfCancellationRequested();
                Thread.Sleep(5);
            }
            while (_robot.HomingState != "WaitingForStart")
            {
                if (Fault() is { } fault) return fault;
                ct.ThrowIfCancellationRequested();
                Thread.Sleep(5);
            }
            ct.ThrowIfCancellationRequested();
            Resync();
            return null;
        }

        private static void Sleep(double ms, CancellationToken ct)
        {
            ct.WaitHandle.WaitOne((int)Math.Clamp(ms, 0, int.MaxValue));
            ct.ThrowIfCancellationRequested();
        }

        private void Switch(GcodeOutput output, bool on)
        {
            if (output.Enabled) IoSteps.ApplyOutput(_robot, output.Type, output.Pin, on, null);
        }

        // Each on its own, so one that fails does not leave the other on.
        private void OutputsOff()
        {
            foreach (var output in new[] { _outputs.Spindle, _outputs.Coolant })
            {
                try { Switch(output, false); }
                catch (Exception ex) { Console.WriteLine($"[Gcode] Output {output.Type} {output.Pin} not switched off: {ex.Message}"); }
            }
        }

        private static string F(double v) => v.ToString("0.###", CultureInfo.InvariantCulture);

        // ── Realtime controls (single bytes from the transport, any thread) ──

        /// <summary>'?': a one-line status report.</summary>
        public string Status()
        {
            var p = _robot.GetCurrentPosition();
            string state = _stopped ? "Alarm"
                         : _robot.HomingState != "WaitingForStart" ? "Home"
                         : _robot.MotionBusy || !_robot.QueuedCommands.IsEmpty ? "Run"
                         : _holding ? "Hold" : "Idle";
            var c = CultureInfo.InvariantCulture;
            double a = _zero.Rotary.IsAux ? _zero.Rotary.Angle() : p.RZ;
            return $"<{state}|MPos:{p.X.ToString("0.000", c)},{p.Y.ToString("0.000", c)},{p.Z.ToString("0.000", c)}|A:{a.ToString("0.000", c)}>";
        }

        /// <summary>'!' or 0x18: stop now, turn the outputs off and refuse every line (the ones
        /// already sent too) until <c>$X</c>. There is no resumable hold.</summary>
        public void Stop()
        {
            _stopped = true;
            _stop.Cancel();
            _robot.HardStop();
            _interp.ClearOutputs();
            OutputsOff();
        }

        /// <summary>'~': carry on after M0, M1 or a tool change.</summary>
        public void Continue() => _continue.Set();

        public void Dispose()
        {
            if (_disposed) return;
            _disposed = true;
            _closed.Cancel();
            _worker?.Join(2000);
            // A dropped connection mid-run should not keep cutting.
            OutputsOff();
            _robot.HardStop();
            _robot.GcodeStreamActive = false;
        }
    }
}
