using System;
using System.Collections.Generic;
using System.Linq;
using Controller.RobotControl;
using Controller.RobotControl.Gcode;

namespace RobotControl.Tests;

/// <summary>The G-code interpreter: one line in, its effects out.</summary>
public class GcodeInterpreterTests
{
    private static GcodeInterpreter New(double x = 0, double y = 0, double z = 0, double a = 0, GcodeOptions? opt = null) =>
        new(opt, (x, y, z, a));

    private static GcodeOp Single(GcodeInterpreter g, string line)
    {
        var ops = g.Feed(line);
        Assert.Single(ops);
        return ops[0];
    }

    private static string Refusal(string line, params string[] before)
    {
        var g = New();
        foreach (var b in before) g.Feed(b);
        return Assert.Throws<GcodeException>(() => g.Feed(line)).Message;
    }

    // ── Moves, units and modes ─────────────────────────────────────────────

    [Fact]
    public void A_linear_move_has_its_target_and_feed()
    {
        var op = Single(New(), "G1 X10 Y20 Z-5 F600");
        Assert.Equal(GcodeOpKind.Move, op.Kind);
        Assert.False(op.Rapid);
        Assert.Equal((10, 20, -5), (op.X, op.Y, op.Z));
        Assert.Equal(10.0, op.FeedMmPerSec!.Value, 6); // 600 mm/min ÷ 60
    }

    [Fact]
    public void Axes_a_line_leaves_out_stay_where_they_are()
    {
        var g = New(1, 2, 3, 45);
        var op = Single(g, "G1 Y30 F600");
        Assert.Equal((1, 30, 3, 45), (op.X, op.Y, op.Z, op.A));
        op = Single(g, "X5"); // still G1
        Assert.Equal((5, 30, 3), (op.X, op.Y, op.Z));
        Assert.False(op.Rapid);
    }

    [Fact]
    public void A_rapid_has_no_feed()
    {
        var op = Single(New(), "G0 X5 Y5");
        Assert.True(op.Rapid);
        Assert.Null(op.FeedMmPerSec);
    }

    [Fact]
    public void Inches_scale_lengths_and_feed_but_not_degrees()
    {
        var op = Single(New(), "G20 G1 X1 A90 F60");
        Assert.Equal(25.4, op.X, 6);
        Assert.Equal(25.4, op.FeedMmPerSec!.Value, 6);
        Assert.Equal(90, op.A, 6);
    }

    [Fact]
    public void Relative_moves_add_up()
    {
        var g = New(100, 0, 50);
        g.Feed("G91 G1 X2 Z-1 F600");
        var op = Single(g, "X2 Z-1");
        Assert.Equal((104, 48), (op.X, op.Z));
        op = Single(g, "G90 X10");
        Assert.Equal((10, 48), (op.X, op.Z));
    }

    [Fact]
    public void The_arc_centre_mode_does_not_change_the_distance_mode()
    {
        var g = New(500, 0, 0);
        g.Feed("G90 G94 G91.1 G40 G49 G17"); // a common Mach3 header
        Assert.Equal(270, Single(g, "G1 X270 F600").X);
    }

    [Fact]
    public void The_default_feed_is_used_until_F_is_given()
    {
        var g = New(opt: new GcodeOptions { DefaultFeedMmPerSec = 42 });
        Assert.Equal(42, Single(g, "G1 X1").FeedMmPerSec!.Value, 6);
        g.Feed("F1200");
        Assert.Equal(20, Single(g, "X2").FeedMmPerSec!.Value, 6);
    }

    [Fact]
    public void Setting_the_position_moves_the_zero()
    {
        var g = New(100, 20, 0);
        g.Feed("G92 X0");
        Assert.Equal((110, 20), (Single(g, "G1 X10 F600").X, Single(g, "X10").Y));
        g.Feed("G92.1");
        Assert.Equal(10, Single(g, "X10").X);
        g.Feed("G10 L20 P1 X0");
        Assert.Equal(15, Single(g, "X5").X);
    }

    // ── Arcs ────────────────────────────────────────────────────────────────

    private static double Radius(GcodeOp o, double cx, double cy) => Math.Sqrt((o.X - cx) * (o.X - cx) + (o.Y - cy) * (o.Y - cy));

    [Theory]
    [InlineData("G3 X0 Y10 I-10 J0", 1)]    // quarter turn
    [InlineData("G3 X0 Y10 R10", 1)]        // the same by radius
    [InlineData("G3 X0 Y10 R-10", 0)]       // the long way round: another circle
    [InlineData("G90.1 G3 X0 Y10 I0 J0", 1)] // the same with the centre as a position
    public void An_arc_follows_its_circle_and_ends_on_the_target(string line, int aboutOrigin)
    {
        var g = New();
        g.Feed("G1 X10 Y0 F600");
        var ops = g.Feed(line);
        Assert.True(ops.Count > 3);
        Assert.Equal((0, 10), (ops[^1].X, ops[^1].Y));
        double c = aboutOrigin == 1 ? 0 : 10; // the long arc turns about (10, 10)
        Assert.All(ops, o => Assert.Equal(10, Radius(o, c, c), 6));
    }

    [Fact]
    public void A_clockwise_arc_goes_the_other_way()
    {
        var g = New();
        g.Feed("G1 X10 Y0 F600");
        var ops = g.Feed("G2 X0 Y10 I-10 J0"); // three quarters of a turn, through -Y
        Assert.Contains(ops, o => o.Y < -9.9);
        Assert.Contains(ops, o => o.X < -9.9);
    }

    [Fact]
    public void An_arc_that_ends_where_it_starts_is_a_full_circle()
    {
        var g = New();
        g.Feed("G1 X10 Y0 F600");
        var ops = g.Feed("G2 I-10 J0");
        Assert.True(ops.Count >= 24); // never more than 15° a step
        Assert.Contains(ops, o => o.X < -9.9);
        Assert.Equal((10, 0), (ops[^1].X, ops[^1].Y));
    }

    [Fact]
    public void A_helix_spreads_Z_over_the_arc()
    {
        var g = New();
        g.Feed("G1 X10 Y0 Z0 F600");
        var ops = g.Feed("G3 X-10 Y0 Z-4 I-10 J0");
        Assert.Equal(-2, ops[ops.Count / 2 - 1].Z, 1);
        Assert.Equal(-4, ops[^1].Z);
    }

    [Fact]
    public void Arcs_work_in_relative_mode_and_the_other_planes()
    {
        var g = New(100, 50, 10);
        var ops = g.Feed("G91 G3 X-10 Y10 I-10 J0 F600");
        Assert.Equal((90, 60), (ops[^1].X, ops[^1].Y));
        Assert.All(ops, o => Assert.Equal(10, Radius(o, 90, 50), 6));

        g = New();
        g.Feed("G90 G18 G1 X10 Z0 F600");
        ops = g.Feed("G2 X0 Z10 I-10 K0"); // XZ plane: clockwise seen from +Y is X towards Z... the short way
        Assert.Equal((0, 10), (ops[^1].X, ops[^1].Z));
        Assert.All(ops, o => Assert.Equal(10, Math.Sqrt(o.X * o.X + o.Z * o.Z), 6));
        Assert.All(ops, o => Assert.Equal(0, o.Y));
        Assert.DoesNotContain(ops, o => o.X < -1);
    }

    [Fact]
    public void A_bad_arc_is_refused()
    {
        Assert.Contains("no start point", Refusal("G2 X10 Y0 I5 J0"));
        Assert.Contains("not on its circle", Refusal("G2 X0 Y10 I-7 J0", "G1 X10 Y0 F600"));
        Assert.Contains("needs a centre", Refusal("G2 X0 Y10", "G1 X10 Y0 F600"));
        Assert.Contains("too small", Refusal("G2 X30 Y0 R5", "G1 X10 Y0 F600"));
    }

    // ── Other codes ─────────────────────────────────────────────────────────

    [Fact]
    public void Dwell_is_in_seconds()
    {
        var g = New();
        var op = Single(g, "G4 P2.5");
        Assert.Equal((GcodeOpKind.Dwell, 2500), (op.Kind, op.DwellMs));
        Assert.Empty(g.Notes);
        g.Feed("G4 P1000");
        Assert.Contains("1000 seconds", g.Notes.Single());
        Assert.Contains("G4 needs a time", Refusal("G4"));
    }

    [Fact]
    public void S0_switches_a_laser_off_and_a_real_S_back_on()
    {
        var g = New();
        Assert.True(Single(g, "M3 S1000").On);
        Assert.Empty(g.Feed("M3 S500"));
        var ops = g.Feed("G0 X10 S0");
        Assert.Equal([GcodeOpKind.Spindle, GcodeOpKind.Move], ops.Select(o => o.Kind)); // off before the move
        Assert.False(ops[0].On);
        Assert.True(g.Feed("G1 X20 S500 F600")[0].On);
        Assert.False(Single(g, "M5").On);
    }

    [Fact]
    public void M7_and_M8_switch_the_coolant_output_on_and_M9_off()
    {
        var g = New();
        var on = Single(g, "m7");
        Assert.Equal((GcodeOpKind.Coolant, true), (on.Kind, on.On));
        Assert.Empty(g.Feed("M8")); // on already
        var off = Single(g, "M9");
        Assert.Equal((GcodeOpKind.Coolant, false), (off.Kind, off.On));
        g.Feed("M8");
        Assert.Equal([GcodeOpKind.Coolant, GcodeOpKind.End], g.Feed("M30").Select(o => o.Kind)); // off at the end
    }

    [Fact]
    public void A_stop_on_the_same_line_comes_after_the_move()
    {
        Assert.Equal([GcodeOpKind.Move, GcodeOpKind.Pause], New().Feed("G1 X1 F60 M0").Select(o => o.Kind));
        Assert.Equal([GcodeOpKind.Move, GcodeOpKind.End], New().Feed("G1 X1 F60 M30").Select(o => o.Kind));
    }

    [Fact]
    public void The_first_tool_is_taken_as_fitted_and_later_ones_ask()
    {
        var g = New();
        Assert.Empty(g.Feed("T1 M6"));
        g.Feed("M3 S1000");
        Assert.Empty(g.Feed("T1 M6")); // the same tool again
        var ops = g.Feed("T2 M6");
        Assert.Equal([GcodeOpKind.Spindle, GcodeOpKind.ToolChange], ops.Select(o => o.Kind));
        Assert.False(ops[0].On);
        Assert.Equal(2, ops[1].Tool);
    }

    [Fact]
    public void Homing_runs_once_and_its_axis_words_are_not_a_target()
    {
        var g = New(10, 10, 10);
        Assert.Equal(GcodeOpKind.Home, Single(g, "G91 G28 Z0").Kind);
        Assert.Empty(g.Feed("G28 X0 Y0"));                  // the usual second line: already home
        Assert.False(g.Feed("G90 G0 Z5")[0].PositionKnown); // X and Y are wherever home is
        Assert.Contains("no start point", Assert.Throws<GcodeException>(() => g.Feed("G2 X1 Y1 R5")).Message);
        Assert.True(g.Feed("G0 X0 Y0 A0")[0].PositionKnown);
        Assert.Equal(GcodeOpKind.Home, Single(g, "G28").Kind); // moved since: home again
    }

    [Theory]
    [InlineData("G40 G49 G54 G80 G94 G98 G17 G21 G90 G64")]
    [InlineData("O1234")]
    [InlineData("%")]
    [InlineData("; a comment")]
    [InlineData("(a comment) ; and another")]
    [InlineData("N10 M48")]
    [InlineData("")]
    public void Harmless_lines_do_nothing(string line) => Assert.Empty(New().Feed(line));

    [Fact]
    public void A_move_on_a_line_with_ignored_codes_still_runs()
    {
        var g = New();
        Assert.Equal(15, Single(g, "N5 G43 G0 Z15 H1 (safe height)").Z);
        Assert.Contains("G43", g.Notes.Single());
        Assert.Equal(7, Single(g, "/G1X7F600*71").X);
    }

    [Theory]
    [InlineData("G53 G0 Z0", "machine coordinates")]
    [InlineData("G55", "only G54")]
    [InlineData("G81 X1 Y1 Z-5 R2 F100", "drilling cycle")]
    [InlineData("G41 D1", "cutter compensation")]
    [InlineData("G38.2 Z-10", "probing")]
    [InlineData("G93", "inverse time")]
    [InlineData("G33 X1", "G33 is not supported")]
    [InlineData("G91.5", "not supported")]
    [InlineData("M98 P100", "subprograms")]
    [InlineData("M104 S200", "M104 is not supported")]
    [InlineData("G1 X1 E5", "extruder")]
    [InlineData("G1 X#1", "Variables")]
    [InlineData("G1 X[1+2]", "Variables")]
    [InlineData("G1 X", "no number after 'X'")]
    [InlineData("G1 F0 X1", "feed")]
    [InlineData("HELLO", "no number after 'H'")]
    [InlineData("G0 G1 X5", "Two motion codes")]
    public void Anything_else_is_refused_with_a_reason(string line, string reason) => Assert.Contains(reason, Refusal(line));

    [Fact]
    public void A_move_after_G80_needs_a_motion_code() => Assert.Contains("after G80", Refusal("X5", "G80"));
}

/// <summary>G-code text to program steps, and the check that runs before a file moves.</summary>
public class GcodeToStepsTests
{
    private static readonly GcodeOutputs Laser = new(new("stb", 1)), None = default;

    private static List<ProgramStep> Steps(string text, GcodeOutputs? spindle = null, GcodeZero? zero = null, Vector6? start = null,
                                           Func<Vector6>? home = null)
    {
        var at = start ?? Vector6.Zero;
        return GcodeToSteps.Generate(text, new GcodeOptions(), spindle ?? Laser, zero ?? new GcodeZero(Vector6.Zero, at), at, home).ToList();
    }

    private static GcodeCheck Check(string text) =>
        GcodeCheck.Run(text, new GcodeOptions(), None, new GcodeZero(Vector6.Zero, Vector6.Zero), Vector6.Zero);

    [Fact]
    public void A_step_id_names_the_gcode_step_and_the_line()
    {
        var steps = GcodeToSteps.Generate("G21\n\nG1 X5 F600\nM0", new GcodeOptions(), None, new GcodeZero(Vector6.Zero, Vector6.Zero), Vector6.Zero, idPrefix: "abc").ToList();
        Assert.Equal(["abc#3.1", "abc#4.2"], steps.Select(s => s.Id));
    }

    [Fact]
    public void The_timeline_says_where_the_tool_is_when_and_ends_with_the_time_estimate()
    {
        var t = new GcodeTimeline();
        var zero = new GcodeZero(new Vector6(100, 0, 0, 0, 0, 90), Vector6.Zero);
        var c = GcodeCheck.Run("G0 X0 Y0 Z0\nG1 X50 F600\nG4 P2\nG1 X50 Y1", new GcodeOptions(), None, zero, new Vector6(100, 0, 20), timeline: t);
        var s = t.Samples();
        Assert.Equal(GcodeTimeline.Kind.Start, s[0].Kind);
        Assert.Equal(GcodeTimeline.Kind.Rapid, s[1].Kind);
        Assert.Equal(c.Seconds, s[^1].Seconds, 6);
        Assert.True(s.Zip(s.Skip(1)).All(p => p.Second.Seconds >= p.First.Seconds && p.First.At.Distance3(p.Second.At) <= 5.001));
        var end = s.Last(x => x.Line == 2);
        Assert.Equal((100.0, 50.0, 0.0), (Math.Round(end.At.X, 6), Math.Round(end.At.Y, 6), Math.Round(end.At.Z, 6))); // the zero is turned 90°
        var wait = s.Single(x => x.Line == 3);
        Assert.Equal(2, wait.Seconds - end.Seconds, 6);
    }

    [Fact]
    public void A_long_file_is_thinned_for_the_screen()
    {
        var text = string.Join('\n', Enumerable.Range(0, 40_000).Select(i => $"G1 X{(i % 200) * 0.1:0.0} Y{i * 0.001:0.000} F3000"));
        var t = new GcodeTimeline();
        var c = GcodeCheck.Run(text, new GcodeOptions(), None, new GcodeZero(Vector6.Zero, Vector6.Zero), Vector6.Zero, timeline: t);
        var s = t.Samples();
        Assert.InRange(s.Count, 2000, 7000);
        Assert.Equal(c.Seconds, s[^1].Seconds, 3);
        Assert.Equal(40_000, s[^1].Line);
    }

    [Fact]
    public void Each_output_is_switched_by_its_own_codes_and_neither_is_left_on()
    {
        var both = new GcodeOutputs(new("stb", 1), new("relay", 3));
        var outs = Steps("M3 S1\nM7\nG1 X5 F600\nM9\nM7", both).Where(s => s.Type == StepType.SetOutput)
            .Select(s => (s.OutputCard, s.OutputNumber, s.OutputValue)).ToList();
        Assert.Equal([("stb", 1, true), ("relay", 3, true), ("relay", 3, false), ("relay", 3, true), ("stb", 1, false), ("relay", 3, false)], outs);
        Assert.Contains(Check("M7\nG1 X1 F60\nM9").Notes, n => n.Contains("M7, M8 and M9 do nothing yet"));
        Assert.DoesNotContain(GcodeCheck.Run("M7\nG1 X1 F60", new GcodeOptions(), both, new GcodeZero(Vector6.Zero, Vector6.Zero), Vector6.Zero).Notes, n => n.Contains("M7"));
    }

    [Fact]
    public void A_file_becomes_the_expected_steps()
    {
        var steps = Steps("G21 G90\nG0 X1 Y0 Z5\nM3 S1000\nG1 Z-1 F300\nG1 X10 Y0\nG4 P0.5\nM5\nM30\nG1 X99");
        Assert.Equal([StepType.MoveL, StepType.SetOutput, StepType.MoveL, StepType.MoveL, StepType.Wait, StepType.SetOutput],
                     steps.Select(s => s.Type));
        Assert.Equal(new GcodeOptions().RapidSpeedMmPerSec, steps[0].Speed);
        Assert.Equal(5.0, steps[2].Speed!.Value, 6);
        Assert.Equal(500, steps[4].WaitMs);
        Assert.Equal((true, false), (steps[1].OutputValue, steps[5].OutputValue));
        Assert.Equal("Line 4: G1 Z-1 F300", steps[2].Caption);
        Assert.Equal((10, 0, -1), (steps[3].WorldTarget!.X, steps[3].WorldTarget!.Y, steps[3].WorldTarget!.Z));
    }

    [Fact]
    public void An_output_left_on_goes_off_at_the_end()
    {
        Assert.False(Steps("M3 S1\nG1 X1 F60").Last().OutputValue);
        Assert.False(Steps("M3 S1\nG1 X1 F60\nM30").Last().OutputValue);
        Assert.DoesNotContain(Steps("M3 S1\nG1 X1 F60", None), s => s.Type == StepType.SetOutput);
    }

    [Fact]
    public void Short_lines_run_on_and_real_corners_stop()
    {
        // Two slight bends, a square corner, a speed change, then a rapid.
        var s = Steps("G1 X10 F600\nX20 Y1\nX30 Y3\nX27 Y13\nX24 Y23 F900\nG0 X21 Y33");
        Assert.Equal([true, true, null, null, null, null], s.Select(x => x.Blend));
        Assert.All(s.Take(2), x => Assert.True(x.BlendRadius > 0));
    }

    [Fact]
    public void An_arc_runs_without_a_stop_and_joins_the_line_it_leaves()
    {
        var s = Steps("G1 X10 Y0 F600\nX20\nG3 X30 Y10 I0 J10\nG1 Y20");
        Assert.True(s.Count > 8);
        Assert.All(s.Take(s.Count - 1), x => Assert.True(x.Blend));
        Assert.Null(s[^1].Blend);
    }

    [Fact]
    public void Rounding_stays_within_the_tolerance()
    {
        Vector6 a = new(0, 0, 0, 0, 0, 0), b = new(100, 0, 0, 0, 0, 0), c = new(190, 40, 0, 0, 0, 0);
        Assert.True(GcodeToSteps.CornerRadius(a, b, c, 0.1, out double r));
        double turn = Math.Atan2(40, 90);
        Assert.Equal(0.1, r * (1 / Math.Cos(turn / 2) - 1), 6);
        Assert.False(GcodeToSteps.CornerRadius(a, b, new(100, 50, 0, 0, 0, 0), 0.1, out _));
        Assert.False(GcodeToSteps.CornerRadius(a, b, new(100, 0, 0, 0, 0, 90), 0.1, out _)); // only turns the tool
    }

    [Fact]
    public void The_zero_can_be_a_local_frame_or_the_tool()
    {
        var live  = new Vector6(300, 50, 80, 0, 0, 10);
        var frame = new Vector6(200, 100, 20, 0, 0, 90);
        var t = Steps("G1 X10 Y0 Z5 F600", zero: new GcodeZero(frame, live), start: live).Single().WorldTarget!;
        Assert.Equal((200.0, 110.0, 25.0), (Math.Round(t.X, 6), Math.Round(t.Y, 6), Math.Round(t.Z, 6)));
        Assert.Equal(10, t.RZ, 6); // no A in the file: the tool keeps its angle

        t = Steps("G1 X10 Z-5 F600", zero: GcodeZero.AtTool(live, null), start: live).Single().WorldTarget!;
        Assert.Equal((310, 50, 75), (t.X, t.Y, t.Z));
        // Zero at the tool: the start is X0 Y0, so an arc may come first.
        Assert.NotEmpty(Steps("G2 X10 Y0 I5 J0 F600", zero: GcodeZero.AtTool(live, null), start: live));
    }

    [Fact]
    public void Moves_after_homing_start_from_where_homing_ended()
    {
        var s = Steps("G1 X5 F600\nG28\nG91 G1 X1", home: () => new Vector6(100, 7, 9, 0, 0, 0));
        Assert.Equal([StepType.MoveL, StepType.RunHoming, StepType.MoveL], s.Select(x => x.Type));
        Assert.Equal((101, 7, 9), (s[2].WorldTarget!.X, s[2].WorldTarget!.Y, s[2].WorldTarget!.Z));
    }

    [Fact]
    public void The_check_names_the_line_and_reports_size_and_time()
    {
        var bad = Check("G1 X1 F600\nG1 X2\nG81 X3 Z-1 R1\nG1 X4");
        Assert.Equal(3, bad.ErrorLine);
        Assert.StartsWith("Line 3: G81", bad.Error);

        var ok = Check("G0 X10 Y0\nM3 S1\nG1 X60 F600\nG4 P2\nM5");
        Assert.True(ok.Ok, ok.Error);
        Assert.Equal((5, 2), (ok.Lines, ok.Moves));
        Assert.InRange(ok.Seconds, 7, 8); // 5 s of cutting, 2 s of waiting and a short rapid
        Assert.Equal((10, 60), (ok.Min![0], ok.Max![0])); // where the tool started is not part of it
        Assert.Contains(ok.Notes, n => n.Contains("M3"));
        Assert.Equal([10, 0, 60, 0], ok.CutPaths.Single());
        Assert.Equal([0, 0, 10, 0], ok.RapidPaths.Single());

        // Nothing to move is not a mistake: it may only switch an output, or not be finished.
        var none = Check("G21\n(nothing)");
        Assert.True(none.Ok, none.Error);
        Assert.Equal(0, none.Moves);
    }

    [Fact]
    public void A_large_file_is_checked_quickly_and_its_preview_stays_small()
    {
        var text = string.Join("\n", Enumerable.Range(0, 100_000).Select(i => FormattableString.Invariant($"G1 X{i * 0.01:0.###} Y{Math.Sin(i * 0.01):0.###} F1200")));
        var clock = System.Diagnostics.Stopwatch.StartNew();
        var c = Check(text);
        Assert.True(c.Ok, c.Error);
        Assert.True(clock.ElapsedMilliseconds < 8000, $"took {clock.ElapsedMilliseconds} ms");
        Assert.True(c.CutPaths.Sum(p => p.Count) < 13_000);
    }
}

/// <summary>The GcodeProgram step in a running program.</summary>
public class GcodeProgramStepTests
{
    private static ProgramStep Gcode(string text, Action<ProgramStep>? init = null) =>
        StepsRig.Step(StepType.GcodeProgram, s => { s.GcodeText = text; init?.Invoke(s); });

    [Fact]
    public void A_bad_line_stops_the_run_before_anything_moves()
    {
        using var rig = new StepsRig();
        rig.Run(StepsRig.Prog(Gcode("G1 X10 F600\nG1 X20\nG55\nG1 X30")));
        Assert.Empty(rig.Dispatched);
        Assert.Equal("Error", rig.Status());
        Assert.Contains("Line 3", rig.Error());
    }

    [Fact]
    public void A_try_can_catch_it()
    {
        using var rig = new StepsRig();
        rig.Run(StepsRig.Prog([StepsRig.Num("caught")], StepsRig.Step(StepType.Try, s =>
        {
            s.TrySteps   = [Gcode("G55")];
            s.CatchCodes = ["gcodeInvalid"];
            s.CatchSteps = [StepsRig.Set("caught", "1")];
        })));
        rig.AssertComplete();
    }

    [Fact]
    public void Moves_ignore_the_active_local_only_once_the_zero_is_set()
    {
        using var rig = new StepsRig();
        rig.Locals.SaveLocal("Part", new Vector6(100, 200, 0, 0, 0, 0));
        rig.Run(StepsRig.Prog(
            StepsRig.Step(StepType.SetLocal, s => s.LocalName = "Part"),
            Gcode("G1 X10 Y0 Z0 F600"),                                    // the active local
            Gcode("G1 X11 Y0 Z0 F600", s => s.GcodeZero = "robot"),
            Gcode("G1 X12 Y0 Z0 F600", s => s.LocalName = "Part")));
        rig.AssertComplete();
        var moves = rig.Dispatched.Where(c => c.CommandType == "MoveL").Select(c => (c.X, c.Y)).ToList();
        Assert.Equal([(110, 200), (11, 0), (112, 200)], moves);
    }

    [Fact]
    public void Short_lines_go_out_as_one_path_and_every_line_counts_as_progress()
    {
        using var rig = new StepsRig();
        rig.Run(StepsRig.Prog(Gcode("G1 X10 F600\nX20 Y1\nX30 Y3\nX30 Y30")));
        Assert.Equal(["StartContinuous", "MoveL"], rig.Dispatched.Select(c => c.CommandType));
        Assert.Equal(3, rig.Dispatched[0].Waypoints!.Count);
        var sum = rig.Summary();
        Assert.Equal((5, 5), (sum.GetProperty("currentStepNumber").GetInt32(), sum.GetProperty("maxStepCount").GetInt32())); // four moves and the step itself
    }

    [Fact]
    public void A_file_longer_than_a_batch_runs_to_the_end()
    {
        using var rig = new StepsRig();
        var text = string.Join("\n", Enumerable.Range(1, 5001).Select(i => $"G1 X{i % 2} Y{i} F600")); // all sharp corners
        rig.Run(StepsRig.Prog(Gcode(text)), maxTicks: 20_000);
        rig.AssertComplete();
        Assert.Equal(5001, rig.Dispatched.Count);
        Assert.Equal(5001, rig.Dispatched[^1].Y);
    }

    [Fact]
    public void Stop_and_abort_switch_a_torch_off_too()
    {
        using var rig = new StepsRig();
        rig.Robot.Config.GcodeSpindleOutputType = rig.Robot.Config.GcodeCoolantOutputType = "stb";
        rig.Robot.Config.GcodeCoolantOutputPin  = 2;
        rig.Start(StepsRig.Prog(Gcode("M3 S1\nM7\nG4 P60\nM9\nG1 X1 F600")));
        rig.Tick(10);
        Assert.Equal((true, true), (rig.Robot.stb.Output1, rig.Robot.stb.Output2));
        rig.Exec.Stop();
        Assert.Equal((false, false), (rig.Robot.stb.Output1, rig.Robot.stb.Output2));
        rig.Exec.Resume();
        Assert.Equal((true, true), (rig.Robot.stb.Output1, rig.Robot.stb.Output2));
        rig.Exec.Reset();
        Assert.Equal((false, false), (rig.Robot.stb.Output1, rig.Robot.stb.Output2));
    }

    [Fact]
    public void Stop_switches_the_output_off_and_continue_switches_it_back()
    {
        using var rig = new StepsRig();
        rig.Robot.Config.GcodeSpindleOutputType = "stb";
        rig.Robot.Config.GcodeSpindleOutputPin  = 2;
        rig.Start(StepsRig.Prog(Gcode("M3 S1\nG4 P60\nM5\nG1 X1 F600")));
        rig.Tick(10);
        Assert.True(rig.Robot.stb.Output2);
        rig.Exec.Stop();
        Assert.False(rig.Robot.stb.Output2);
        rig.Exec.Resume();
        Assert.True(rig.Robot.stb.Output2);
        rig.Exec.Reset(); // aborted
        Assert.False(rig.Robot.stb.Output2);
    }
}
