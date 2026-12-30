using System;
using System.Collections.Generic;
using System.IO;
using System.Text.Json.Serialization;
using Controller.RobotControl.Execution;
using Controller.RobotControl.Gcode;

namespace Controller.RobotControl.Commands;

/// <summary>A stored file (or the text itself, for a file still being written) and where its zero is.</summary>
public sealed class GcodeFileParams
{
    [JsonPropertyName("name")]      public string  Name      { get; set; } = "";
    [JsonPropertyName("text")]      public string? Text      { get; set; }
    [JsonPropertyName("gcodeZero")] public string? GcodeZero { get; set; }
    [JsonPropertyName("localId")]   public string? LocalId   { get; set; }
    [JsonPropertyName("localName")] public string? LocalName { get; set; }
    [JsonPropertyName("gcodeAxis")]    public string? GcodeAxis    { get; set; }
    [JsonPropertyName("auxDeviceId")]  public string? AuxDeviceId  { get; set; }
    [JsonPropertyName("auxAxisIndex")] public int?    AuxAxisIndex { get; set; }
    /// <summary>ValidateGcodeFile also answers <c>path</c>: the run in 3D, with the robot's joints.</summary>
    [JsonPropertyName("path")]      public bool    Path      { get; set; }
}

/// <summary>
/// Checking and running G-code. <c>ValidateGcodeFile</c> reads a file or text without moving and
/// returns the first problem, the size, the time and a preview. <c>RunGcodeFile</c> wraps a stored
/// file in a one-step program and hands it to the executor, so stop, continue, the monitor and the
/// speed override all work as for any program. Upload/list/delete are HTTP (<c>/gcode</c>).
/// </summary>
internal sealed class GcodeCommands
{
    private readonly RobotController _robot;
    private readonly ProgramExecutor? _executor;

    public GcodeCommands(RobotController robot, ProgramExecutor? executor)
    {
        _robot    = robot;
        _executor = executor;
    }

    public void Register(CommandDispatcher d)
    {
        d.Add("RunGcodeFile",      RunGcodeFile);
        d.Add("ValidateGcodeFile", ValidateGcodeFile);
    }

    private object? RunGcodeFile(CommandMessage msg)
    {
        var p = CommandJson.LoadParams<GcodeFileParams>(msg);
        p.Text = null; // only a stored file can be run
        if (_robot.GcodeStreamActive) return new { ok = false, error = "A G-code stream is running. Stop it first." };
        if (_robot.ProgramRunning)    return new { ok = false, error = "A program is running. Stop it first." };
        if (Check(p, out var error) is not { } check) return new { ok = false, error };
        if (!check.Ok) return new { ok = false, error = check.Error };

        _robot.DisplaceRunningBuiltProgram(p.Name);
        // A left-running jog would hold the motion queue until its watchdog times out.
        _robot.StopJog();
        _executor?.Start(new BuiltProgram
        {
            Id    = "gcode:" + p.Name,
            Name  = p.Name,
            Steps =
            [
                new ProgramStep
                {
                    Id = Guid.NewGuid().ToString("N"), Type = StepType.GcodeProgram,
                    GcodeFile = p.Name, GcodeZero = p.GcodeZero, LocalId = p.LocalId, LocalName = p.LocalName,
                    GcodeAxis = p.GcodeAxis, AuxDeviceId = p.AuxDeviceId, AuxAxisIndex = p.AuxAxisIndex,
                },
            ],
        });
        return new { ok = true };
    }

    private object? ValidateGcodeFile(CommandMessage msg)
    {
        var p = CommandJson.LoadParams<GcodeFileParams>(msg);
        var timeline = p.Path ? new GcodeTimeline() : null;
        if (Check(p, out var error, out var zero, timeline) is not { } c) return new { ok = false, error };
        return new
        {
            valid      = c.Error == null,
            error      = c.Error,
            line       = c.ErrorLine,
            lines      = c.Lines,
            moves      = c.Moves,
            seconds    = Math.Round(c.Seconds, 1),
            notes      = c.Notes,
            min        = c.Min,
            max        = c.Max,
            cutPaths   = c.CutPaths,
            rapidPaths = c.RapidPaths,
            axisUnit   = zero!.Rotary.Linear ? "mm" : "deg", // what A is measured in
            path       = timeline == null ? null : PathOf(timeline, zero!),
        };
    }

    // One row of numbers per sample. The joints have GetStatus's names, so a 3D view poses the robot
    // from a row as it does from the live status.
    private object PathOf(GcodeTimeline timeline, GcodeZero zero)
    {
        var kin  = _robot.WithJoint4(zero.Rotary.Kind == GcodeRotaryKind.Joint4).Kinematics;
        var tool = _robot.CurrentTool;
        var data = new List<double>();
        foreach (var s in timeline.Samples())
        {
            var j = kin.InverseKinematics(s.At, tool);
            double wrist  = zero.Rotary.Kind == GcodeRotaryKind.Joint4 ? 0 : j.RZ; // the arm has no wrist then
            double turned = zero.Rotary.IsAux ? s.Turned : s.At.RZ;
            foreach (double v in new[] { s.Seconds, s.At.X, s.At.Y, s.At.Z, s.At.RZ, s.Line, (int)s.Kind, j.X, j.Y, j.Z, wrist, turned })
                data.Add(double.IsFinite(v) ? Math.Round(v, 3) : 0);
        }
        var f = zero.Frame;
        return new
        {
            fields = new[] { "t", "x", "y", "z", "rz", "line", "kind", "joint1Angle", "joint2X", "joint2Z", "joint4Angle", "a" },
            data,
            axis = zero.Rotary.Kind switch { GcodeRotaryKind.Joint4 => "joint4", GcodeRotaryKind.AuxAxis => "aux", _ => "tool" },
            zero = new { x = f.X, y = f.Y, z = f.Z, rx = f.RX, ry = f.RY, rz = f.RZ },
        };
    }

    private GcodeCheck? Check(GcodeFileParams p, out string error) => Check(p, out error, out _, null);

    private GcodeCheck? Check(GcodeFileParams p, out string error, out GcodeZero? zero, GcodeTimeline? timeline)
    {
        zero = null;
        var text = p.Text;
        if (text == null)
        {
            var path = GcodeSteps.PathFor(p.Name);
            if (!File.Exists(path)) { error = $"G-code file not found: {p.Name}"; return null; }
            try { text = File.ReadAllText(path); }
            catch (IOException ex) { error = $"Could not read {p.Name}: {ex.Message}"; return null; }
        }
        var rotary = _robot.GcodeRotary(p.GcodeAxis, p.AuxDeviceId, p.AuxAxisIndex);
        var live   = _robot.WithJoint4(rotary.Kind == GcodeRotaryKind.Joint4).Live;
        zero = GcodeSteps.ResolveZero(p.GcodeZero, p.LocalId, p.LocalName, _robot.localRepo, _robot.ActiveLocalOffset, live, rotary, out error);
        return zero == null ? null : GcodeSteps.Check(_robot, text, zero, live, timeline);
    }
}
