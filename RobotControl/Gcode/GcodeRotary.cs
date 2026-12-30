using System;

namespace Controller.RobotControl.Gcode
{
    /// <summary>What an A (or C) word in G-code drives.</summary>
    public enum GcodeRotaryKind
    {
        /// <summary>The tool on the robot (RZ), measured from the zero frame's axes.</summary>
        Tool,
        /// <summary>Joint 4 drives something other than the tool (<see cref="RobotConfig.Joint4Separate"/>): the angle is the joint's own.</summary>
        Joint4,
        /// <summary>An auxiliary axis, rotary or linear, started together with the robot.</summary>
        AuxAxis,
    }

    /// <summary>The axis A drives, and what it can do.</summary>
    public sealed class GcodeRotary
    {
        public static readonly GcodeRotary Tool = new();

        public GcodeRotaryKind Kind { get; init; } = GcodeRotaryKind.Tool;
        public string DeviceId { get; init; } = "";
        public int    Axis     { get; init; }
        /// <summary>A linear auxiliary axis: A is in mm (or inches after G20), not degrees. Everything called degrees here is then mm.</summary>
        public bool   Linear   { get; init; }
        /// <summary>deg/s and deg/s², or mm.</summary>
        public double MaxSpeed { get; init; } = 90;
        public double Accel    { get; init; } = 360;
        /// <summary>Where the auxiliary axis is now, in degrees or mm.</summary>
        public Func<double> Angle { get; init; } = () => 0;
        /// <summary>Why the auxiliary axis can't be used; only a file that moves it is refused.</summary>
        public string? Problem { get; init; }

        public bool IsAux => Kind == GcodeRotaryKind.AuxAxis;

        public AxisTurn TurnTo(double degrees) => new(DeviceId, Axis, degrees, MaxSpeed, Accel);
    }

    /// <summary>An auxiliary axis that goes to <paramref name="Degrees"/> (mm on a linear one) during a robot move.</summary>
    public sealed record AxisTurn(string DeviceId, int Axis, double Degrees, double MaxSpeed, double Accel)
    {
        /// <summary>
        /// One move shared by the robot (<paramref name="length"/>) and the axis (<paramref name="degrees"/>).
        /// Speed and ramps run along the two together, as when joint 4 moves, so both are the same
        /// fraction of the way at any time and finish together. The whole move slows down when the axis
        /// would have to go faster than it can.
        /// </summary>
        public AxisTurnPlan Plan(double length, double degrees, double speed, double accel, double decel)
        {
            degrees = Math.Abs(degrees);
            double all = Math.Sqrt(length * length + degrees * degrees);
            if (all < 1e-9) return default;
            double r = length / all, a = degrees / all;
            if (a > 1e-9)
            {
                speed = Math.Min(speed, MaxSpeed / a);
                accel = Math.Min(accel, Accel / a);
                decel = Math.Min(decel, Accel / a);
            }
            return new AxisTurnPlan(all, speed, accel, speed * r, accel * r, decel * r, speed * a, accel * a, decel * a);
        }
    }

    public readonly record struct AxisTurnPlan(double Length, double Speed, double Accel,
        double RobotSpeed, double RobotAccel, double RobotDecel, double AxisSpeed, double AxisAccel, double AxisDecel);
}
