using System;
using System.Collections.Generic;
using System.Linq;

namespace Controller.RobotControl.Gcode
{
    /// <summary>
    /// A run of G-code as positions over time, for drawing the path in 3D and playing it back: where
    /// the tool is, which line put it there, and when. Filled by <see cref="GcodeCheck.Run"/>.
    /// </summary>
    public sealed class GcodeTimeline
    {
        /// <summary>How the tool got to a sample. Nothing is drawn to a <see cref="Start"/>.</summary>
        public enum Kind { Cut = 0, Rapid = 1, Start = 2 }

        public readonly record struct Sample(double Seconds, Vector6 At, int Line, Kind Kind, double Turned = 0);

        /// <summary>Corners kept, then points added along the lines between them.</summary>
        private const int MaxCorners = 3000, MaxBetween = 1500;
        private const double MinStepMm = 5;

        private readonly List<Sample> _all = [];
        private readonly List<(Vector6 At, int Line, Kind Kind, double Length, double Turned)> _run = [];

        internal void Start(double seconds, Vector6 at, int line, double turned = 0) => _all.Add(new(seconds, at, line, Kind.Start, turned));

        /// <param name="length">How far the current run of joined moves has come.</param>
        /// <param name="turned">The auxiliary axis's angle at the end of the move.</param>
        internal void Move(Vector6 to, int line, bool rapid, double length, double turned = 0) =>
            _run.Add((to, line, rapid ? Kind.Rapid : Kind.Cut, length, turned));

        /// <summary>The run of joined moves stopped; its time is shared out by distance.</summary>
        internal void EndRun(double from, double duration)
        {
            if (_run.Count == 0) return;
            double length = _run[^1].Length;
            foreach (var m in _run) _all.Add(new(from + (length > 0 ? duration * m.Length / length : duration), m.At, m.Line, m.Kind, m.Turned));
            _run.Clear();
        }

        internal void Wait(double until, int line)
        {
            if (_all.Count > 0) _all.Add(_all[^1] with { Seconds = until, Line = line });
        }

        /// <summary>
        /// The samples a screen needs: corners thinned in a very long file, and long lines divided so an
        /// arm's joints, which do not turn evenly along a line, can be worked out at each sample.
        /// </summary>
        public List<Sample> Samples()
        {
            int every = Math.Max(1, (int)Math.Ceiling(_all.Count / (double)MaxCorners));
            var corners = _all.Where((s, i) => i % every == 0 || i == _all.Count - 1 || s.Kind == Kind.Start || _all[i + 1].Kind != s.Kind).ToList();
            double total = 0;
            for (int i = 1; i < corners.Count; i++)
                if (corners[i].Kind != Kind.Start) total += corners[i - 1].At.Distance3(corners[i].At);
            double step = Math.Max(MinStepMm, total / MaxBetween);

            var result = new List<Sample>(corners.Count);
            foreach (var s in corners)
            {
                if (result.Count > 0 && s.Kind != Kind.Start)
                {
                    var a = result[^1];
                    int n = (int)Math.Ceiling(Math.Max(a.At.Distance3(s.At) / step, Math.Max(Math.Abs(s.At.RZ - a.At.RZ), Math.Abs(s.Turned - a.Turned)) / 10));
                    n = Math.Min(n, 400);
                    for (int k = 1; k < n; k++)
                    {
                        double f = k / (double)n;
                        double Mix(double p, double q) => p + (q - p) * f;
                        result.Add(new(Mix(a.Seconds, s.Seconds),
                            new Vector6(Mix(a.At.X, s.At.X), Mix(a.At.Y, s.At.Y), Mix(a.At.Z, s.At.Z), s.At.RX, s.At.RY, Mix(a.At.RZ, s.At.RZ)), s.Line, s.Kind, Mix(a.Turned, s.Turned)));
                    }
                }
                result.Add(s);
            }
            return result;
        }
    }
}
