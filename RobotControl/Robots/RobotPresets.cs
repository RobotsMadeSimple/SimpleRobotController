using Controller.RobotControl.Robots.ASTRO;

namespace Controller.RobotControl;

/// <summary>
/// Per-robot-type hardware defaults for the ASTRO family: motor steps/rev, gearing, belt pulley and
/// the 3D model's column/reach lengths. Applied when the robot type changes and by a Motor Setup
/// reset, so picking "ASTRO Mini" gives a correctly scaled robot without typing every value.
/// </summary>
internal static class RobotPresets
{
    /// <summary>ASTRO Mini J4 axis offset from the reach line (mm), measured in the Mini CAD
    /// (same side as the ASTRO's 58.5).</summary>
    public const double AstroMiniJ4OffsetMm = 37.0;

    /// <summary>J4 axis offset from the reach line for this robot type (mm).</summary>
    public static double J4OffsetMm(string? robotType) =>
        string.Equals(robotType, RobotTypes.AstroMini, StringComparison.OrdinalIgnoreCase)
            ? AstroMiniJ4OffsetMm
            : ASTROKinematics.AstroJ4OffsetMm;

    /// <summary>Writes the type's motor setup into <paramref name="c"/>. Only ASTRO-family values
    /// are touched (the CNC has its own fields); a non-ASTRO type leaves the config unchanged.
    /// <paramref name="build"/> also sets the build-specific geometry - column/reach lengths and the
    /// home positions - which a type switch does but a Motor Setup reset leaves alone (those are
    /// calibrated on the robot).</summary>
    public static void ApplyMotorSetup(RobotConfig c, string? robotType, bool build)
    {
        if (string.Equals(robotType, RobotTypes.AstroMini, StringComparison.OrdinalIgnoreCase))
        {
            // NEMA 17s on drivers at 1/16 microstepping (3200 steps/rev), no motor gearboxes.
            c.AstroStepsPerRevM1 = c.AstroStepsPerRevM2 = c.AstroStepsPerRevM3 = c.AstroStepsPerRevM4 = 3200;
            c.AstroGearRatioM1   = c.AstroGearRatioM2   = c.AstroGearRatioM3   = c.AstroGearRatioM4   = 1.0;
            c.AstroJoint1GearRatio   = 5.0;               // 100T flange / 20T motor pulley
            c.AstroJoint4GearRatio   = 1.0;               // direct coupling, no gearbox
            c.AstroCoreXyPulleyPcdMm = 40.0 / Math.PI;    // 20T GT2 (2 mm pitch) = 40 mm per turn
            if (build)
            {
                c.AstroVerticalTravelMm = 200;            // 200 mm J2 column
                c.AstroRadialTravelMm   = 250;            // 250 mm J3 beam
                // Home trips from the CAD (sensor centred on its target; the real switch trips a few
                // mm early, so calibrate on the robot). J2 homes up, J3 outward at J2's home height.
                c.VerticalHomePosition      = 208.8;      // flange Z at the J2 trip
                c.VerticalHomingDirection   = 1;
                c.HorizontalHomePosition    = 223.2;      // radial at the J3 trip (~1 mm inside the hard stop)
                c.HorizontalHomingDirection = 1;
                c.J1HomeOffsetDeg           = 90.7;       // SN04 lines up 0.69 deg CW of the drawn pose (J1 90)
            }
        }
        else if (string.Equals(robotType, RobotTypes.Astro, StringComparison.OrdinalIgnoreCase))
        {
            var d = new RobotConfig();
            c.AstroStepsPerRevM1 = d.AstroStepsPerRevM1;
            c.AstroStepsPerRevM2 = d.AstroStepsPerRevM2;
            c.AstroStepsPerRevM3 = d.AstroStepsPerRevM3;
            c.AstroStepsPerRevM4 = d.AstroStepsPerRevM4;
            c.AstroGearRatioM1   = d.AstroGearRatioM1;
            c.AstroGearRatioM2   = d.AstroGearRatioM2;
            c.AstroGearRatioM3   = d.AstroGearRatioM3;
            c.AstroGearRatioM4   = d.AstroGearRatioM4;
            c.AstroJoint1GearRatio   = d.AstroJoint1GearRatio;
            c.AstroJoint4GearRatio   = d.AstroJoint4GearRatio;
            c.AstroCoreXyPulleyPcdMm = d.AstroCoreXyPulleyPcdMm;
            if (build)
            {
                c.AstroVerticalTravelMm     = d.AstroVerticalTravelMm;
                c.AstroRadialTravelMm       = d.AstroRadialTravelMm;
                c.VerticalHomePosition      = d.VerticalHomePosition;
                c.VerticalHomingDirection   = d.VerticalHomingDirection;
                c.HorizontalHomePosition    = d.HorizontalHomePosition;
                c.HorizontalHomingDirection = d.HorizontalHomingDirection;
                c.J1HomeOffsetDeg           = d.J1HomeOffsetDeg;
            }
        }
    }
}
