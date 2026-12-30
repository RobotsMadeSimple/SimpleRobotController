using System;
using System.Collections.Generic;
using System.Text;

namespace Controller.RobotControl.MotionProfilers
{
    using System.Diagnostics;

    internal class ContinuousPathingProfiler
    {
        private List<PathSegment> segments = new();
        private List<double> cumulative = new();
        private DistanceScalarProfiler scalar = new();
        private Stopwatch sw = Stopwatch.StartNew();

        private double totalLength;
        private double lastS;

        /// <summary>Total arc length of the blended path.</summary>
        public double TotalLength => totalLength;

        /// <summary>True once the path has been fully traversed.</summary>
        public bool IsFinished => lastS >= totalLength - 1e-6;

        // Returned by Loop() when the path has no segments (degenerate zero-length move).
        private Vector6 endPoint = new();

        // Set when the path runs a jerk-limited S-curve along its arc length instead of the trapezoid.
        private SCurveProfile? scurve;

        public ContinuousPathingProfiler(
            List<Vector6> points,
            List<double> blendRadii,   // per-waypoint corner radius; index i applies at points[i]
            double speed,
            double accel,
            double decel
        ) : this(points, blendRadii, speed, accel, decel, MotionProfileSettings.Trapezoid)
        {
        }

        /// <summary>
        /// A blended path driven by one speed profile over its whole arc length — the trapezoid,
        /// or a jerk-limited S-curve (the geometry is the same either way; only the timing along
        /// it changes, so the path stays exactly as continuous as before).
        /// </summary>
        public ContinuousPathingProfiler(
            List<Vector6> points,
            List<double> blendRadii,
            double speed,
            double accel,
            double decel,
            MotionProfileSettings profile
        )
        {
            if (points != null && points.Count > 0) endPoint = points[^1];
            BuildPath(points!, blendRadii);

            if (profile.IsSCurve)
                scurve = new SCurveProfile(totalLength, speed, accel, decel,
                                           profile.JerkFor(speed, accel), profile.JerkFor(speed, decel));
            else
                scalar.Setup(totalLength, speed, accel, decel);
            sw.Restart();
        }

        // Build a blended path: straight line segments joined by tangent arcs of the
        // given blend radius at each interior waypoint. A blend radius of 0 (or a
        // collinear / reversing corner) falls back to passing straight through the point.
        private void BuildPath(List<Vector6> pts, List<double> radii)
        {
            segments.Clear();
            cumulative.Clear();
            totalLength = 0;

            if (pts == null || pts.Count < 2) return;

            // Running start of the next line — advances to each blend's exit point.
            Vector6 prevEnd = pts[0];

            for (int i = 1; i < pts.Count - 1; i++)
            {
                double r = (radii != null && i < radii.Count) ? radii[i] : 0;

                Vector6 P = pts[i - 1];   // previous waypoint
                Vector6 V = pts[i];       // corner
                Vector6 B = pts[i + 1];   // next waypoint

                double inx = V.X - P.X, iny = V.Y - P.Y, inz = V.Z - P.Z;
                double outx = B.X - V.X, outy = B.Y - V.Y, outz = B.Z - V.Z;
                double lin  = Math.Sqrt(inx * inx + iny * iny + inz * inz);
                double lout = Math.Sqrt(outx * outx + outy * outy + outz * outz);

                if (r <= 0 || lin < 1e-6 || lout < 1e-6)
                {
                    AddLine(prevEnd, V);
                    prevEnd = V;
                    continue;
                }

                double dinx = inx / lin,  diny = iny / lin,  dinz = inz / lin;
                double doutx = outx / lout, douty = outy / lout, doutz = outz / lout;

                double cosang = Math.Clamp(dinx * doutx + diny * douty + dinz * doutz, -1, 1);
                double alpha  = Math.Acos(cosang);   // turn (deflection) angle

                double half = alpha / 2.0;
                double sinHalf = Math.Sin(half);
                if (alpha < 1e-4 || sinHalf < 1e-6 || alpha > Math.PI - 1e-4)
                {
                    // Nearly straight (no arc needed) or a ~180° reversal (tan(α/2)
                    // explodes and no tangent arc exists) — pass through the corner.
                    AddLine(prevEnd, V);
                    prevEnd = V;
                    continue;
                }

                double trim   = r * Math.Tan(half);
                double rEff   = r;
                // A corner may consume the whole of an endpoint leg (used only by this
                // corner), but only half of an interior leg it shares with a neighbour —
                // otherwise adjacent blends would overrun each other.
                double inCap  = (i == 1)              ? lin  : 0.5 * lin;
                double outCap = (i == pts.Count - 2)  ? lout : 0.5 * lout;
                double maxTrim = Math.Min(inCap, outCap);
                if (trim > maxTrim)
                {
                    trim = maxTrim;
                    rEff = trim / Math.Tan(half);
                }

                // Tangent points — orientation is held at the corner's value through the arc.
                var tin  = new Vector6(V.X - dinx * trim,  V.Y - diny * trim,  V.Z - dinz * trim,  V.RX, V.RY, V.RZ);
                var tout = new Vector6(V.X + doutx * trim, V.Y + douty * trim, V.Z + doutz * trim, V.RX, V.RY, V.RZ);

                // Corner-interior bisector: unit(-din + dout). Zero only on a 180° reversal.
                double bx = -dinx + doutx, by = -diny + douty, bz = -dinz + doutz;
                double blen = Math.Sqrt(bx * bx + by * by + bz * bz);
                if (blen < 1e-9)
                {
                    AddLine(prevEnd, V);
                    prevEnd = V;
                    continue;
                }
                bx /= blen; by /= blen; bz /= blen;

                double dc = rEff / Math.Cos(half);   // distance from corner to arc centre
                var centre = new Vector6(V.X + bx * dc, V.Y + by * dc, V.Z + bz * dc, 0, 0, 0);

                // Rotation axis = din × dout.
                var axis = new Vector6(
                    diny * doutz - dinz * douty,
                    dinz * doutx - dinx * doutz,
                    dinx * douty - diny * doutx,
                    0, 0, 0);

                AddLine(prevEnd, tin);
                AddArc(tin, tout, centre, axis, rEff, alpha);
                prevEnd = tout;
            }

            AddLine(prevEnd, pts[^1]);
        }

        private void AddLine(Vector6 a, Vector6 b)
        {
            var seg = new LineSegment(a, b);
            if (seg.Length < 1e-9) return;
            segments.Add(seg);
            totalLength += seg.Length;
            cumulative.Add(totalLength);
        }

        private void AddArc(Vector6 a, Vector6 b, Vector6 centre, Vector6 axis, double radius, double sweep)
        {
            var seg = new ArcSegment(a, b, centre, axis, radius, sweep);
            if (seg.Length < 1e-9) return;
            segments.Add(seg);
            totalLength += seg.Length;
            cumulative.Add(totalLength);
        }

        public Vector6 Loop() => SampleAt(sw.Elapsed.TotalSeconds);

        /// <summary>
        /// The pose <paramref name="t"/> seconds into the path (advances <see cref="IsFinished"/>).
        /// <see cref="Loop"/> is this with the path clock; tests sample it directly.
        /// </summary>
        internal Vector6 SampleAt(double t)
        {
            // Degenerate path (all waypoints coincident) — nothing to traverse.
            if (segments.Count == 0) return endPoint;

            double s = scurve != null ? scurve.Position(t) : scalar.Sample(t);
            lastS = s;

            // The first segment ending at or after s. A search, not a scan: a G-code path can have
            // thousands of segments and this runs on every motion tick.
            int i = cumulative.BinarySearch(s);
            if (i < 0) i = ~i;
            if (i < segments.Count) return segments[i].Sample(s - (i == 0 ? 0 : cumulative[i - 1]));

            return segments[^1].Sample(segments[^1].Length);
        }
    }

}
