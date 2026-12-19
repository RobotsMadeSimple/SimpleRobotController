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
        if (m1Deg.HasValue) Motor1.SetTarget(m1Deg.Value);
        if (m2Deg.HasValue) Motor2.SetTarget(m2Deg.Value);
        if (m3Deg.HasValue) Motor3.SetTarget(m3Deg.Value);
        if (m4Deg.HasValue) Motor4.SetTarget(m4Deg.Value);
    }

    public void OverwriteMotorTargets(double? m1Deg = null, double? m2Deg = null, double? m3Deg = null, double? m4Deg = null)
    {
        if (m1Deg.HasValue) Motor1.OverwriteTarget(m1Deg.Value);
        if (m2Deg.HasValue) Motor2.OverwriteTarget(m2Deg.Value);
        if (m3Deg.HasValue) Motor3.OverwriteTarget(m3Deg.Value);
        if (m4Deg.HasValue) Motor4.OverwriteTarget(m4Deg.Value);
    }

    // Windows' default timer tick is 15.6 ms: without this, ControlLoop's Sleep(1) makes the
    // "5 ms" gate fire every ~16 ms, so each Jog packet carries ~3x the steps at uneven spacing.
    // STB_TIMER=0 leaves the default (A/B testing). STB_TRACE=1 logs packet timing every 2 s.
    [DllImport("winmm.dll")] private static extern uint timeBeginPeriod(uint uMilliseconds);
    private static readonly bool Trace = Environment.GetEnvironmentVariable("STB_TRACE") == "1";
    private readonly Stopwatch _traceClock = Stopwatch.StartNew();
    private long _traceLast, _traceWindow, _tracePackets, _traceMaxGap, _traceSumGap, _traceZero;
    private readonly int[] _traceMaxSteps = new int[4];

    private void TraceJog(int[] steps)
    {
        long now = _traceClock.ElapsedTicks;
        if (_traceLast != 0)
        {
            long gap = now - _traceLast;
            _traceSumGap += gap;
            if (gap > _traceMaxGap) _traceMaxGap = gap;
        }
        _traceLast = now;
        _tracePackets++;
        if (steps.All(x => x == 0)) _traceZero++;
        for (int i = 0; i < 4; i++) _traceMaxSteps[i] = Math.Max(_traceMaxSteps[i], Math.Abs(steps[i]));
        if (now - _traceWindow < 2 * Stopwatch.Frequency) return;
        double ms(long t) => t * 1000.0 / Stopwatch.Frequency;
        if (_tracePackets > 1)
            Console.WriteLine($"[STB trace] {_tracePackets} jog packets, gap avg {ms(_traceSumGap) / (_tracePackets - 1):F1} ms max {ms(_traceMaxGap):F1} ms, empty {_traceZero}, max steps/packet {string.Join(",", _traceMaxSteps)}");
        _traceWindow = now; _tracePackets = 0; _traceMaxGap = 0; _traceSumGap = 0; _traceZero = 0; _traceLast = 0;
        Array.Clear(_traceMaxSteps);
    }

    public void Start()
    {
        if (OperatingSystem.IsWindows() && Environment.GetEnvironmentVariable("STB_TIMER") != "0")
        {
            try { timeBeginPeriod(1); } catch { /* no winmm */ }
        }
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
        bool move = moving || _motors.Any(m => m.StepError != 0);

        if (move && !_jogging) _jog = true;
        if (!move && _jogging) _stopJog = true;

        if (_jog)
        {
            switch (_jogState)
            {
                case 0:
                    SendStatus(Stb4100Packets.StatusJogStart);
                    _jogging = true;
                    _jogState++;
                    break;

                case 1:
                    SendCommand("Jog");
                    if (_stopJog) _jogState++;
                    break;

                case 2:
                    SendStatus(Stb4100Packets.StatusJogPoll);
                    if (status == 1)
                    {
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

    private void SendCommand(string command)
    {
        int commandCount = _commandCount++;
        byte[] send;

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
                        step = m.StepError;
                        m.CurrentSteps += step;
                        if (m.InvertDirection)
                        {
                            step *= -1;
                        }
                    }
                }
                steps[pin] = step;
            }

            if (Trace && command == "Jog") TraceJog(steps);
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

        if (_stream is null)
            return;

        //Console.WriteLine("Command: " + string.Join(", ", send.Select(b => (int)b)));
        try { _stream.Write(send); }
        catch (Exception ex)
        {
            Console.WriteLine($"[STB4100] Write error: {ex.Message} — disconnected");
            _stream = null; _device = null; connected = false;
        }
    }

    private void SendStatus(int command)
    {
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
