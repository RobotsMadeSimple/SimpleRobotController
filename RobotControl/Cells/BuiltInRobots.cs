using System.Text.Json.Nodes;

namespace Controller.RobotControl.Cells;

/// <summary>
/// The robot definitions a cell package gets when it leaves <c>robot</c> out (docs/cell-package.md §3.1),
/// embedded in the controller per robot type. ASTRO is FusionRobotSim's blocky <c>robots/astro.json</c>
/// plus the <c>adjustable</c> axes and <c>adjust</c> shape tags; the ASTRO Mini's is <c>astro-mini.json</c>
/// (ASTRO's stands in until that file is embedded); CNC4Axis has none.
/// </summary>
public static class BuiltInRobots
{
    private static readonly Lazy<JsonObject>  Astro     = new(() => Load("Cells.Robots.astro.json"));
    private static readonly Lazy<JsonObject?> AstroMini = new(() => TryLoad("Cells.Robots.astro-mini.json"));

    /// <summary>A fresh copy of the built-in robot for <paramref name="robotType"/>, or null when there is none.</summary>
    public static JsonObject? For(string? robotType)
    {
        if (string.Equals(robotType, RobotTypes.AstroMini, StringComparison.OrdinalIgnoreCase))
            return (JsonObject)(AstroMini.Value ?? Astro.Value).DeepClone();
        return string.Equals(robotType, RobotTypes.Astro, StringComparison.OrdinalIgnoreCase)
            ? (JsonObject)Astro.Value.DeepClone()
            : null;
    }

    private static JsonObject? TryLoad(string resource) =>
        typeof(BuiltInRobots).Assembly.GetManifestResourceNames().Contains(resource) ? Load(resource) : null;

    private static JsonObject Load(string resource)
    {
        using var stream = typeof(BuiltInRobots).Assembly.GetManifestResourceStream(resource)
            ?? throw new InvalidOperationException($"Embedded robot definition '{resource}' is missing");
        return JsonNode.Parse(stream)?.AsObject()
            ?? throw new InvalidOperationException($"Embedded robot definition '{resource}' is empty");
    }
}
