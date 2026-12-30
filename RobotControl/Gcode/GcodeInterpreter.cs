using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;

namespace Controller.RobotControl.Gcode
{
    /// <summary>Thrown for a line the interpreter cannot run: bad syntax, or a code whose effect it
    /// would get wrong. Files and steps are checked whole, so this stops a run before it moves; a
    /// stream sends it back as <c>error:</c>.</summary>
    public sealed class GcodeException : Exception
    {
        public GcodeException(string message, int line = 0) : base(message) => Line = line;

        /// <summary>1-based line in the file, 0 when not known (a stream).</summary>
        public int Line { get; }
    }

    /// <summary>Tuning shared by the file/step and streaming paths.</summary>
    public sealed class GcodeOptions
    {
        /// <summary>Rapid (G0) speed in mm/s. Linear (G1) uses the F word (÷60) instead.</summary>
        public double RapidSpeedMmPerSec { get; set; } = 100.0;
        /// <summary>Feed used when a G1 has never been given an F word (mm/s).</summary>
        public double DefaultFeedMmPerSec { get; set; } = 50.0;
        /// <summary>How far (mm) the path may stray from the drawn one: flattening G2/G3 into lines,
        /// and rounding the small corners between short lines.</summary>
        public double ArcToleranceMm { get; set; } = 0.1;
    }

    public enum GcodeOpKind { Move, Dwell, Spindle, Coolant, SetPosition, Pause, ToolChange, End, Home }

    /// <summary>
    /// One executable effect of a G-code line. A single line can yield several (an arc becomes
    /// many <see cref="GcodeOpKind.Move"/> ops). A move always carries the full target in the
    /// file's own coordinates (mm, degrees), with units, G91 and G92 already applied.
    /// </summary>
    public sealed class GcodeOp
    {
        public GcodeOpKind Kind { get; init; }

        // Move
        public bool   Rapid { get; init; }
        public double X { get; init; }
        public double Y { get; init; }
        public double Z { get; init; }
        /// <summary>Rotary target in degrees, sent to RZ.</summary>
        public double A { get; init; }
        /// <summary>Feed in mm/s for a linear move; null for a rapid (uses the rapid speed).</summary>
        public double? FeedMmPerSec { get; init; }
        /// <summary>False after a G28 until every axis has been given again: where homing leaves the
        /// robot is not known until it has run.</summary>
        public bool PositionKnown { get; init; } = true;

        // Dwell
        public double DwellMs { get; init; }

        // Spindle (M3/M4/M5, S) and Coolant (M7/M8/M9)
        public bool On { get; init; }

        // ToolChange
        public int? Tool { get; init; }
    }

    /// <summary>
    /// A modal G-code interpreter for the common milling, laser and plotting codes. Pure: it holds
    /// only parsing state and turns each line into zero or more <see cref="GcodeOp"/>. The supported
    /// and ignored codes are listed in docs/gcode.md. The rule for anything else is to throw: a code
    /// is only ignored when skipping it cannot change where the tool goes or when it cuts.
    /// </summary>
    public sealed class GcodeInterpreter
    {
        private const int NoMotion = 80;

        private readonly GcodeOptions _opt;

        private double _scale = 1.0;        // mm per unit (1 for G21, 25.4 for G20)
        private bool   _absolute = true;    // G90 / G91
        private bool   _centreAbsolute;     // G90.1 / G91.1 (I/J/K as positions, or from the start point)
        private int    _motionMode;         // 0,1,2,3, or NoMotion after G80
        private double _feedMmPerMin;       // 0 = never set, use the default feed
        private int    _plane = 17;

        // Where the tool is, and the G92 offset, in the file's coordinates: X, Y, Z (mm), A (deg).
        private readonly double[] _pos    = new double[4];
        private readonly double[] _offset = new double[4];
        private readonly bool[]   _known  = new bool[4];  // the value in _pos is real
        private readonly bool[]   _given  = new bool[4];  // the file itself has set this axis

        private readonly double[] _min = [double.MaxValue, double.MaxValue, double.MaxValue];
        private readonly double[] _max = [double.MinValue, double.MinValue, double.MinValue];

        private bool _spindleMode, _spindleZero, _coolantMode;
        private bool _homed;               // a G28 with no move since: another one has nothing to do
        private bool _toolFitted;
        private int? _tool, _selectedTool;

        private readonly List<string>    _notes    = new();
        private readonly HashSet<string> _noteKeys = new();

        /// <param name="start">Where the tool is when the G-code starts, in the file's coordinates.</param>
        /// <param name="startIsZero">The file's zero was put where the tool is, so an arc may start
        /// there without the file giving X and Y first.</param>
        public GcodeInterpreter(GcodeOptions? options = null, (double x, double y, double z, double a)? start = null,
                                bool startIsZero = false)
        {
            _opt = options ?? new GcodeOptions();
            if (start is { } s) SetPosition(s.x, s.y, s.z, s.a);
            if (startIsZero) Array.Fill(_given, true);
        }

        /// <summary>Things worth telling the operator that do not stop the file: codes that were
        /// ignored, and long waits. One entry per kind.</summary>
        public IReadOnlyList<string> Notes => _notes;

        /// <summary>True while M3/M4 has the spindle on.</summary>
        public bool SpindleOn { get; private set; }

        /// <summary>The file has turned the spindle on at some point.</summary>
        public bool SpindleUsed { get; private set; }

        /// <summary>True while M7 or M8 has the coolant output on. Many machines switch something else
        /// with it, such as a welding torch.</summary>
        public bool CoolantOn { get; private set; }

        /// <summary>The file has turned the coolant output on at some point.</summary>
        public bool CoolantUsed { get; private set; }

        /// <summary>Tells the interpreter where the tool really is (after homing, or a stop).</summary>
        public void SetPosition(double x, double y, double z, double a)
        {
            _pos[0] = x; _pos[1] = y; _pos[2] = z; _pos[3] = a;
            Array.Fill(_known, true);
        }

        /// <summary>The outputs were turned off from outside (a stop).</summary>
        public void ClearOutputs() => _spindleMode = SpindleOn = _coolantMode = CoolantOn = false;

        /// <summary>Interpret one line. Returns the ops it produces (possibly empty).</summary>
        public IReadOnlyList<GcodeOp> Feed(string rawLine)
        {
            var ops   = new List<GcodeOp>();
            var words = Tokenize(rawLine);
            if (words.Count == 0) return ops;

            var axis = new double?[4];
            double? iw = null, jw = null, kw = null, rw = null, pw = null, sw = null, fw = null, lw = null, tw = null;
            var g = new List<int>();   // codes ×10, so G91.1 (911) and G91 (910) stay apart
            var m = new List<int>();

            foreach (var (letter, value) in words)
            {
                switch (letter)
                {
                    case 'G': g.Add(Code(letter, value)); break;
                    case 'M': m.Add(Code(letter, value)); break;
                    case 'X': axis[0] = value; break;
                    case 'Y': axis[1] = value; break;
                    case 'Z': axis[2] = value; break;
                    case 'A':
                    case 'C':
                        if (axis[3].HasValue) throw new GcodeException("A line can have A or C, not both");
                        axis[3] = value;
                        break;
                    case 'I': iw = value; break;
                    case 'J': jw = value; break;
                    case 'K': kw = value; break;
                    case 'R': rw = value; break;
                    case 'P': pw = value; break;
                    case 'S': sw = value; break;
                    case 'F': fw = value; break;
                    case 'L': lw = value; break;
                    case 'T': tw = value; break;
                    case 'N': case 'O':            // line and program numbers
                    case 'H': case 'D': break;     // tool offset numbers: the robot's own tool is used
                    case 'E': throw new GcodeException("E (extruder) is not supported");
                    case 'B': throw new GcodeException("The B axis is not supported; only A or C");
                    default:  throw new GcodeException($"{letter}{Num(value)} is not supported");
                }
            }

            // ── Settings ──
            bool dwell = false, home = false, setPosition = false, motionGiven = false, g10 = false;
            foreach (var code in g)
            {
                switch (code)
                {
                    case 0: case 10: case 20: case 30: case 800:
                        if (motionGiven) throw new GcodeException("Two motion codes on one line");
                        motionGiven = true;
                        _motionMode = code / 10;
                        break;
                    case 40:  dwell = true; break;
                    case 100: g10 = true; break;
                    case 170: case 180: case 190: _plane = code / 10; break;
                    case 200: _scale = 25.4; break;
                    case 210: _scale = 1.0;  break;
                    case 280: home = true; break;
                    case 900: _absolute = true;  break;
                    case 910: _absolute = false; break;
                    case 901: _centreAbsolute = true;  break;
                    case 911: _centreAbsolute = false; break;
                    case 920: setPosition = true; break;
                    case 921: case 922: Array.Clear(_offset); break;

                    // No effect here: compensation off, the first work offset, path modes, cycle
                    // return levels, feed per minute, plain rpm.
                    case 400: case 490: case 540: case 610: case 611: case 640:
                    case 940: case 970: case 980: case 990: break;
                    case 430:
                        Note("G43", "G43 (tool length) is ignored: the robot's active tool sets the length.");
                        break;

                    default: throw new GcodeException(UnsupportedG(code));
                }
            }

            if (g10)
            {
                if (lw != 20 || (pw is { } n && n != 0 && n != 1))
                    throw new GcodeException("G10 is only supported as G10 L20 P1 (set the current position)");
                setPosition = true;
            }
            else if (lw.HasValue) throw new GcodeException($"L{Num(lw.Value)} is not supported");

            if (fw is { } f)
            {
                if (f <= 0) throw new GcodeException("The feed (F) must be more than 0");
                _feedMmPerMin = f * _scale;
            }
            if (sw is { } s) _spindleZero = s <= 0;
            if (tw is { } t) _selectedTool = (int)Math.Round(t);

            // ── M-codes that act before the move ──
            bool pause = false, end = false, toolChange = false;
            foreach (var code in m)
            {
                switch (code)
                {
                    case 30: case 40:  _spindleMode = true;  break;
                    case 50:           _spindleMode = false; break;
                    case 60:           toolChange = true; break;
                    case 0: case 10:   pause = true; break;
                    case 20: case 300: end = true; break;
                    case 70: case 80:  _coolantMode = true;  break;
                    case 90:           _coolantMode = false; break;
                    case 480: case 490: break; // override switches
                    default:
                        throw new GcodeException(code is 980 or 990
                            ? $"M{code / 10} (subprograms) is not supported"
                            : $"M{Num(code / 10.0)} is not supported");
                }
            }

            if (toolChange) ToolChange(ops);
            UpdateOutputs(ops);

            if (dwell)
            {
                if (pw is not { } sec) throw new GcodeException("G4 needs a time in seconds, like G4 P1.5");
                if (axis.Any(a => a.HasValue)) throw new GcodeException("G4 cannot be on the same line as a move");
                if (sec < 0) throw new GcodeException("G4 needs a time of 0 or more");
                if (sec > 60)
                    Note("dwell", $"G4 P{Num(sec)} waits {Num(sec)} seconds. P is in seconds here; some programs write milliseconds.");
                ops.Add(new GcodeOp { Kind = GcodeOpKind.Dwell, DwellMs = sec * 1000.0 });
            }

            if (setPosition)
            {
                for (int i = 0; i < 4; i++)
                    if (axis[i] is { } v)
                    {
                        if (!_known[i]) throw new GcodeException("The position can't be set straight after G28: move first");
                        _offset[i] = _pos[i] - v * Scale(i);
                        _given[i]  = true;
                    }
                ops.Add(new GcodeOp { Kind = GcodeOpKind.SetPosition });
            }
            else if (home)
            {
                // Axis words with G28 are a point to pass on the way, not a place to go afterwards.
                if (!_homed)
                {
                    ops.Add(new GcodeOp { Kind = GcodeOpKind.Home });
                    Array.Clear(_known);
                    Array.Clear(_given);
                    _homed = true;
                }
            }
            else if (axis.Any(a => a.HasValue) || (_motionMode is 2 or 3 && (iw ?? jw ?? kw).HasValue))
            {
                if (_motionMode == NoMotion) throw new GcodeException("A move needs G0, G1, G2 or G3 after G80");
                if (_motionMode is 2 or 3) Arc(ops, _motionMode == 2, axis, iw, jw, kw, rw, pw);
                else Line(ops, axis);
                _homed = false;
            }

            // ── Stops act after the move on the same line ──
            if (pause) ops.Add(new GcodeOp { Kind = GcodeOpKind.Pause });
            if (end)
            {
                _spindleMode = _coolantMode = false;
                UpdateOutputs(ops);
                ops.Add(new GcodeOp { Kind = GcodeOpKind.End });
            }
            return ops;
        }

        // S0 is how laser files switch the beam off between M3 and M5, so it counts as off.
        private void UpdateOutputs(List<GcodeOp> ops)
        {
            bool on = _spindleMode && !_spindleZero;
            if (on != SpindleOn)
            {
                SpindleOn = on;
                SpindleUsed |= on;
                ops.Add(new GcodeOp { Kind = GcodeOpKind.Spindle, On = on });
            }
            if (_coolantMode != CoolantOn)
            {
                CoolantOn = _coolantMode;
                CoolantUsed |= CoolantOn;
                ops.Add(new GcodeOp { Kind = GcodeOpKind.Coolant, On = CoolantOn });
            }
        }

        private void ToolChange(List<GcodeOp> ops)
        {
            int? next = _selectedTool;
            if (!_toolFitted)
            {
                _toolFitted = true;
                _tool = next;
                Note("M6", next is { } n
                    ? $"The first tool change is skipped: tool {n} is taken to be fitted already."
                    : "The first tool change is skipped: the tool is taken to be fitted already.");
                return;
            }
            if (next.HasValue && next == _tool) return;
            _tool = next;
            _spindleMode = _coolantMode = false; // someone is about to put their hands in
            UpdateOutputs(ops);
            ops.Add(new GcodeOp { Kind = GcodeOpKind.ToolChange, Tool = next });
        }

        private void Note(string key, string text)
        {
            if (_noteKeys.Add(key)) _notes.Add(text);
        }

        /// <summary>A is a distance (a linear auxiliary axis), so G20 applies to it. Degrees have no inch form.</summary>
        public bool LinearA { get; init; }

        private double Scale(int axis) => axis == 3 && !LinearA ? 1.0 : _scale;

        private double EffectiveFeed() =>
            _feedMmPerMin > 0 ? _feedMmPerMin / 60.0 : _opt.DefaultFeedMmPerSec;

        /// <summary>The target the axis words give; marks the axes the file has set.</summary>
        private double[] Target(double?[] axis)
        {
            var to = (double[])_pos.Clone();
            for (int i = 0; i < 4; i++)
            {
                if (axis[i] is not { } v) continue;
                if (_absolute)
                {
                    to[i]     = v * Scale(i) + _offset[i];
                    _known[i] = true;
                    _given[i] = true;
                }
                else to[i] = _pos[i] + v * Scale(i);
            }
            return to;
        }

        private GcodeOp Move(double[] to, bool rapid)
        {
            for (int i = 0; i < 3; i++)
                if (_given[i])
                {
                    _min[i] = Math.Min(_min[i], to[i]);
                    _max[i] = Math.Max(_max[i], to[i]);
                }
            return new GcodeOp
            {
                Kind = GcodeOpKind.Move, Rapid = rapid,
                X = to[0], Y = to[1], Z = to[2], A = to[3],
                FeedMmPerSec  = rapid ? null : EffectiveFeed(),
                PositionKnown = _known[0] && _known[1] && _known[2] && _known[3],
            };
        }

        /// <summary>The X, Y and Z range of the moves so far. An axis counts once the file has set it, so
        /// wherever the tool happens to start is left out; one the file never sets has no range (0).</summary>
        public (double[] Min, double[] Max) Range()
        {
            double[] Pick(double[] v) => v.Select((x, i) => _min[i] <= _max[i] ? x : _pos[i]).ToArray();
            return (Pick(_min), Pick(_max));
        }

        private void Line(List<GcodeOp> ops, double?[] axis)
        {
            var to = Target(axis);
            to.CopyTo(_pos, 0);
            ops.Add(Move(to, _motionMode == 0));
        }

        // ── Arc (G2 clockwise, G3 counter-clockwise), flattened to short lines ──
        private void Arc(List<GcodeOp> ops, bool clockwise, double?[] axis,
                         double? iw, double? jw, double? kw, double? rw, double? pw)
        {
            if (pw is { } turns && turns != 1) throw new GcodeException("Arcs of more than one turn (P) are not supported");

            // In-plane axes, right-handed about the plane's normal: XY, ZX or YZ.
            var (a, b, c, offA, offB) = _plane switch
            {
                18 => (2, 0, 1, kw, iw),
                19 => (1, 2, 0, jw, kw),
                _  => (0, 1, 2, iw, jw),
            };
            string first = "XYZ"[Math.Min(a, b)].ToString(), second = "XYZ"[Math.Max(a, b)].ToString();
            if (_absolute && !(_given[a] && _given[b]))
                throw new GcodeException($"This arc has no start point: give {first} and {second} in a move before it");
            if (!(_known[a] && _known[b]))
                throw new GcodeException("This arc has no start point after G28: move to one first");

            var from = (double[])_pos.Clone();
            var to   = Target(axis);
            double sa = from[a], sb = from[b], ea = to[a], eb = to[b];
            double chord = Math.Sqrt((ea - sa) * (ea - sa) + (eb - sb) * (eb - sb));

            double ca, cb;
            if (rw is { } rWord)
            {
                double r = rWord * _scale;
                if (chord < 1e-6) throw new GcodeException("An arc with R must end somewhere other than where it starts; use I and J for a full circle");
                if (2 * Math.Abs(r) < chord - 0.01) throw new GcodeException("The arc's radius is too small to reach its end point");
                double h = Math.Sqrt(Math.Max(0, r * r - chord * chord / 4.0));
                // The centre is to one side of the chord; a negative R asks for the long way round.
                double side = (r < 0 ? -1 : 1) * (clockwise ? -1 : 1);
                ca = (sa + ea) / 2.0 - side * h * (eb - sb) / chord;
                cb = (sb + eb) / 2.0 + side * h * (ea - sa) / chord;
            }
            else if (offA.HasValue || offB.HasValue)
            {
                if (_centreAbsolute)
                {
                    if (!offA.HasValue || !offB.HasValue) throw new GcodeException("With G90.1 an arc needs both centre words");
                    ca = offA.Value * _scale + _offset[a];
                    cb = offB.Value * _scale + _offset[b];
                }
                else
                {
                    ca = sa + (offA ?? 0) * _scale;
                    cb = sb + (offB ?? 0) * _scale;
                }
            }
            else throw new GcodeException("An arc needs a centre (I and J) or a radius (R)");

            double r0 = Math.Sqrt((sa - ca) * (sa - ca) + (sb - cb) * (sb - cb));
            double r1 = Math.Sqrt((ea - ca) * (ea - ca) + (eb - cb) * (eb - cb));
            if (r0 < 1e-6) throw new GcodeException("The arc's centre is on its start point");
            // Rounding in the file is fine; a real mismatch means the wrong centre (often G90.1/G91.1).
            double miss = Math.Abs(r0 - r1);
            if (rw is null && (miss > 0.5 || (miss > Math.Max(0.005, _opt.ArcToleranceMm) && miss > 0.001 * r0)))
                throw new GcodeException($"The arc's end is not on its circle (radius {Num(r0)} mm at the start, {Num(r1)} mm at the end)");

            double startAngle = Math.Atan2(sb - cb, sa - ca);
            double sweep;
            if (chord < 1e-6) sweep = clockwise ? -2 * Math.PI : 2 * Math.PI;
            else
            {
                sweep = Math.Atan2(eb - cb, ea - ca) - startAngle;
                if (clockwise) { if (sweep >= 0) sweep -= 2 * Math.PI; }
                else           { if (sweep <= 0) sweep += 2 * Math.PI; }
            }

            // Short enough to stay within tolerance, and never more than 15° so the lines blend.
            double tol    = Math.Max(1e-3, _opt.ArcToleranceMm);
            double maxAng = Math.Min(Math.PI / 12, r0 > tol ? 2 * Math.Acos(1 - tol / r0) : Math.PI / 12);
            int    count  = Math.Max(1, (int)Math.Ceiling(Math.Abs(sweep) / maxAng - 1e-9));

            for (int i = 1; i <= count; i++)
            {
                double u = (double)i / count;
                var p = new double[4];
                if (i == count) to.CopyTo(p, 0);
                else
                {
                    double ang = startAngle + sweep * u, rad = r0 + (r1 - r0) * u;
                    p[a] = ca + rad * Math.Cos(ang);
                    p[b] = cb + rad * Math.Sin(ang);
                    p[c] = from[c] + (to[c] - from[c]) * u;
                    p[3] = from[3] + (to[3] - from[3]) * u;
                }
                ops.Add(Move(p, rapid: false));
            }
            to.CopyTo(_pos, 0);
        }

        // ── Codes that are refused, with what to do about it ──
        private static string UnsupportedG(int code) => code switch
        {
            >= 380 and <= 385 => "G38 (probing) is not supported",
            410 or 420 => $"G{code / 10} (cutter compensation) is not supported; set compensation to \"in computer\" in your CAM program",
            530 => "G53 (machine coordinates) is not supported; turn it off in your CAM post processor",
            >= 550 and <= 599 => $"G{Num(code / 10.0)} (another work offset) is not supported; only G54",
            730 or (>= 810 and <= 890) => $"G{Num(code / 10.0)} (drilling cycle) is not supported; turn canned cycles off in your CAM post processor",
            930 => "G93 (inverse time feed) is not supported",
            950 => "G95 (feed per revolution) is not supported",
            281 or 300 or 301 => $"G{Num(code / 10.0)} (stored positions) is not supported",
            _ => $"G{Num(code / 10.0)} is not supported",
        };

        private static int Code(char letter, double value)
        {
            double x10 = value * 10, r = Math.Round(x10);
            if (value < 0 || value > 9999 || Math.Abs(x10 - r) > 1e-6) throw new GcodeException($"{letter}{Num(value)} is not supported");
            return (int)r;
        }

        // ── Tokenizer ──
        // Splits a line into (letter, value) words after removing '(...)' and ';...' comments, a
        // leading '/' (block delete) and a trailing '*nn' checksum. '%' lines are file markers.
        private static List<(char Letter, double Value)> Tokenize(string line)
        {
            var result = new List<(char, double)>();
            if (string.IsNullOrWhiteSpace(line)) return result;

            var sb = new System.Text.StringBuilder(line.Length);
            int depth = 0;
            foreach (char ch in line)
            {
                if (depth == 0 && ch == ';') break;
                if (ch == '(') { depth++; continue; }
                if (ch == ')') { if (depth > 0) depth--; continue; }
                if (depth == 0 && ch != '﻿') sb.Append(ch);
            }
            var s = sb.ToString().Trim();
            if (s.Length == 0 || s[0] == '%') return result;
            if (s[0] == '/') s = s[1..];
            int star = s.LastIndexOf('*');
            if (star >= 0 && int.TryParse(s.AsSpan(star + 1), out _)) s = s[..star];

            const string noVariables = "Variables and expressions (#, [ ]) are not supported";
            int i = 0;
            while (i < s.Length)
            {
                char c = s[i];
                if (char.IsWhiteSpace(c)) { i++; continue; }
                if (c is '#' or '[' or '=') throw new GcodeException(noVariables);
                char letter = char.ToUpperInvariant(c);
                if (letter is < 'A' or > 'Z') throw new GcodeException($"Unexpected character '{c}'");
                i++;
                while (i < s.Length && char.IsWhiteSpace(s[i])) i++;
                int from = i;
                if (i < s.Length && (s[i] == '+' || s[i] == '-')) i++;
                while (i < s.Length && (char.IsAsciiDigit(s[i]) || s[i] == '.')) i++;
                var num = s[from..i];
                if (i < s.Length && (s[i] == '#' || s[i] == '[')) throw new GcodeException(noVariables);
                if (!num.Any(char.IsAsciiDigit)) throw new GcodeException($"There is no number after '{letter}'");
                if (!double.TryParse(num, NumberStyles.Float, CultureInfo.InvariantCulture, out double val))
                    throw new GcodeException($"Bad number '{letter}{num}'");
                result.Add((letter, val));
            }
            return result;
        }

        private static string Num(double v) => v.ToString("0.####", CultureInfo.InvariantCulture);
    }
}
