using Controller.RobotControl.Execution;

namespace Controller.RobotControl.Programs;

/// <summary>
/// Brings a saved program up to the current format. When a step type changes how it is stored, add a
/// conversion to <see cref="Conversions"/>: every program saved by an older controller goes through the
/// ones it has not had yet, when it is loaded or saved. The program as it was stays in its history.
/// A conversion must leave what the program does unchanged, and leave alone what it cannot convert.
/// </summary>
public static class ProgramUpgrader
{
    /// <summary>Conversion i takes a program from format i to format i + 1. Never remove or reorder one.</summary>
    private static readonly Action<BuiltProgram>[] Conversions =
    [
        SavePositionToVariable,
    ];

    /// <summary>The format this controller writes. A program without one is format 0.</summary>
    public static int CurrentFormat => Conversions.Length;

    /// <summary>Runs the conversions <paramref name="program"/> has not had. True when it was in an older format.</summary>
    public static bool Upgrade(BuiltProgram program)
    {
        if (program.FormatVersion >= CurrentFormat) return false;
        for (int i = Math.Max(0, program.FormatVersion); i < CurrentFormat; i++) Conversions[i](program);
        program.FormatVersion = CurrentFormat;
        return true;
    }

    /// <summary>
    /// 0 → 1: Save Position only saves to a saved point. Into a variable it is now Set Variable, with the
    /// robot's position as the value: <c>$p = here</c>, <c>$pts.append(here)</c>.
    /// </summary>
    private static void SavePositionToVariable(BuiltProgram program)
    {
        foreach (var s in StepTree.Walk(program.Steps))
        {
            if (s.Type != StepType.SavePosition || s.SavePositionTo == "point") continue;
            var name = s.VariableName?.Trim().TrimStart('$');
            var variable = string.IsNullOrEmpty(name) ? null : program.Variables?.FirstOrDefault(v => string.Equals(v.Name, name, StringComparison.OrdinalIgnoreCase));
            if (variable?.Items == null) continue;

            bool joints = s.SavePositionSource == SavePositionStep.JointsSource;
            string value = joints ? "hereJoints" : s.SavePositionSource == "target" ? "lastTarget" : "here";
            string mode = string.IsNullOrEmpty(s.SavePositionMode) ? "replace" : s.SavePositionMode;
            string? indexExpr = null;
            s.Expressions?.TryGetValue("savePositionIndex", out indexExpr);

            if (variable.IsPoint == true)
            {
                if (joints || mode != "replace") continue;
                s.Type = StepType.SetVariable;
                s.VariableExpr = value;
            }
            else
            {
                // A list replaced by the one position has no single step that does the same: it stays.
                var holds = variable.ElementType ?? ListElementType.Record;
                if (holds != (joints ? ListElementType.Record : ListElementType.Point) || mode is not ("append" or "insert" or "set")) continue;
                s.Type = StepType.ListOp;
                s.ListAction = mode;
                s.ListValueExpr = value;
                if (mode != "append")
                {
                    s.ListIndex = s.SavePositionIndex ?? 0;
                    if (!string.IsNullOrEmpty(indexExpr)) s.Expressions!["listIndex"] = indexExpr;
                }
            }
            s.VariableName = variable.Name;
            s.SavePositionTo = s.SavePositionMode = s.SavePositionSource = null;
            s.SavePositionIndex = null;
            s.Expressions?.Remove("savePositionIndex");
            s.PointId = s.PointName = null;
        }
    }
}
