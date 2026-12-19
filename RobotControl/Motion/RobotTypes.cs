namespace Controller.RobotControl;

/// <summary>Values of <see cref="RobotConfig.RobotType"/> that select the kinematics model.</summary>
internal static class RobotTypes
{
    /// <summary>ASTRO SCARA-style arm (the default).</summary>
    public const string Astro = "ASTRO";

    /// <summary>ASTRO Mini: the ASTRO layout on NEMA 17s, 2020 extrusion and 6 mm GT2 belts. Same
    /// kinematics as <see cref="Astro"/> with its own gearing, J4 offset and 3D model.</summary>
    public const string AstroMini = "ASTROMini";

    /// <summary>Four-axis CNC gantry (X, Y, Z, RZ).</summary>
    public const string Cnc4Axis = "CNC4Axis";

    /// <summary>True for every robot that runs the ASTRO kinematics (ASTRO, ASTRO Mini).</summary>
    public static bool IsAstroFamily(string? type) =>
        string.Equals(type, Astro, StringComparison.OrdinalIgnoreCase)
        || string.Equals(type, AstroMini, StringComparison.OrdinalIgnoreCase);
}
