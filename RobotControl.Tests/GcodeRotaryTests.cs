using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Threading;
using Controller.RobotControl;
using Controller.RobotControl.AuxAxis;
using Controller.RobotControl.Gcode;
using Controller.RobotControl.Robots.ASTRO;

namespace RobotControl.Tests;

/// <summary>G-code's A word on something other than the tool: joint 4 on its own, or an auxiliary axis turning with the robot.</summary>
[Collection("RobotController")]
public sealed class GcodeRotaryTests : IDisposable
{
    private const string Dev = "AUX_TABLETEST";
    private static readonly GcodeOutputs NoOutputs = new(new GcodeOutput("none", 1));
    private readonly string _tmp = Directory.CreateTempSubdirectory("rms-table-").FullName;

    public void Dispose() { try { Directory.Delete(_tmp, true); } catch { } }

    private static GcodeRotary Aux(double at = 0, string? problem = null) =>
        new() { Kind = GcodeRotaryKind.AuxAxis, DeviceId = Dev, Axis = 1, MaxSpeed = 90, Accel = 360, Angle = () => at, Problem = problem };

    private static List<ProgramStep> Steps(string text, GcodeRotary rotary, Vector6? frame = null, Vector6? live = null)
    {
        var at = live ?? Vector6.Zero;
        return GcodeToSteps.Generate(text, new GcodeOptions(), NoOutputs, new GcodeZero(frame ?? Vector6.Zero, at) { Rotary = rotary }, at).ToList();
    }

    // ── Joint 4 on its own ────────────────────────────────────────────────

    [Theory]
    [InlineData(300, -80, 100, -270, 0, 0)]
    [InlineData(-120, 260, 50, 725, 12, -30)]
    [InlineData(0, -350, 200, 0, -20, 45)]
    public void With_joint_4_on_its_own_the_arm_reaches_the_same_place_at_any_angle(double x, double y, double z, double a, double tx, double ty)
    {
        var kin  = new ASTROKinematics { J4Separate = true };
        var tool = new Vector6(tx, ty, -15, 0, 0, 0);
        var j    = kin.InverseKinematics(new Vector6(x, y, z, 0, 0, a), tool);
        Assert.Equal(a, j.RZ, 6); // the whole turns are kept
        var back = kin.ForwardFromJoints(j, tool);
        Assert.Equal((x, y, z, a), (Math.Round(back.X, 2), Math.Round(back.Y, 2), Math.Round(back.Z, 2), Math.Round(back.RZ, 6)));
        var other = kin.InverseKinematics(new Vector6(x, y, z, 0, 0, a + 90), tool);
        Assert.Equal((j.X, j.Y, j.Z), (other.X, other.Y, other.Z));
    }

    [Fact]
    public void Joint_4_on_its_own_is_not_turned_by_the_zero_frame()
    {
        var to = Steps("G0 X10 Y0 A-270", new GcodeRotary { Kind = GcodeRotaryKind.Joint4 }, new Vector6(100, 0, 0, 0, 0, 90)).Single().WorldTarget!;
        Assert.Equal((100, 10, -270), (Math.Round(to.X, 6), Math.Round(to.Y, 6), Math.Round(to.RZ, 6)));
    }

    [Fact]
    public void Turning_the_setting_on_moves_nothing_and_a_tool_offset_follows_the_arm()
    {
        var robot = new RobotController();
        robot.Config.Joint4Separate = true;
        robot.SetConfig(robot.Config);
        // Pointing along -Y (joint 1 at 90°) with the table at 30°: tool X is still along the arm.
        var kin = robot.Kinematics;
        var pose = kin.ForwardFromJoints(new Vector6(90, 300, 100, 0, 0, 30), Vector6.Zero);
        Assert.Equal(30, pose.RZ, 6);
        var p = robot.OffsetByTool(pose, new Vector6(10, 0, 0, 0, 0, 0));
        Assert.Equal((pose.X, pose.Y - 10, 30), (Math.Round(p.X, 3) + (pose.X - Math.Round(pose.X, 3)), Math.Round(p.Y - pose.Y, 3) + pose.Y, Math.Round(p.RZ, 6)));
    }

    private static ProgramStep Gcode(string text, string? axis) =>
        StepsRig.Step(StepType.GcodeProgram, s => { s.GcodeText = text; s.GcodeZero = "robot"; s.GcodeAxis = axis; });

    [Fact]
    public void A_program_can_use_joint_4_on_its_own_for_itself_only()
    {
        using var rig = new StepsRig(identityKinematics: false);
        rig.Robot.ApplyJoint4Use();
        double before = rig.Robot.GetCurrentPosition().RZ;
        rig.Start(StepsRig.Prog(Gcode("G0 X0 Y250 Z0 A-270", "joint4"), Gcode("G0 X0 Y250 Z0 A45", null)));
        var tables = new List<bool>();
        for (int i = 0; i < 200 && rig.Exec.IsRunning; i++)
        {
            int n = rig.Dispatched.Count;
            rig.Exec.Update();
            if (rig.Robot.QueuedCommands.Count > 0) tables.Add(rig.Robot.Joint4Separate);
            rig.Drain();
        }
        rig.AssertComplete();
        Assert.Equal([true, false], tables);
        Assert.Equal([-270, 45], rig.Dispatched.Select(c => Math.Round(c.RZ!.Value, 6)));
        Assert.False(rig.Robot.Joint4Separate);
        Assert.Equal(before, rig.Robot.GetCurrentPosition().RZ, 4); // nothing really moved
    }

    [Fact]
    public void A_program_can_turn_the_tool_when_the_robot_has_joint_4_on_its_own()
    {
        using var rig = new StepsRig(identityKinematics: false);
        rig.Robot.Config.Joint4Separate = true;
        rig.Robot.ApplyJoint4Use();
        Assert.Equal(GcodeRotaryKind.Joint4, rig.Robot.GcodeRotary().Kind);
        Assert.Equal(GcodeRotaryKind.Tool, rig.Robot.GcodeRotary("tool").Kind);
        rig.Run(StepsRig.Prog(Gcode("G0 X0 Y250 Z0", "tool")));
        rig.AssertComplete();
        Assert.True(rig.Robot.Joint4Separate);
    }

    [Theory]
    [InlineData("G0 X5000 Y0 Z0 A90")] // out of reach
    [InlineData("G1 X200\nG81")]        // refused
    public void Joint_4_goes_back_when_the_G_code_fails_inside_a_Try(string text)
    {
        using var rig = new StepsRig(identityKinematics: false);
        rig.Run(StepsRig.Prog(StepsRig.Step(StepType.Try, s =>
        {
            s.TrySteps   = [Gcode(text, "joint4")];
            s.CatchSteps = [StepsRig.Set("caught", "1")];
        })));
        rig.AssertComplete();
        Assert.False(rig.Robot.Joint4Separate);
    }

    [Fact]
    public void A_check_sees_the_joints_as_the_program_will_use_them()
    {
        var robot = new RobotController();
        var (kin, live) = robot.WithJoint4(true);
        Assert.Equal((58.5, 0), (Math.Round(live.Y, 2), Math.Round(live.RZ, 6)));
        Assert.Equal(12, kin.InverseKinematics(new Vector6(200, -200, 100, 0, 0, 12), Vector6.Zero).RZ, 6);
        Assert.False(robot.Joint4Separate);
    }

    [Fact]
    public void An_auxiliary_axis_that_does_not_exist_or_a_wrong_choice_has_a_problem()
    {
        var robot = new RobotController();
        Assert.Contains("does not exist", robot.GcodeRotary("aux", "AUX_NONE", 1).Problem);
        Assert.Contains("Unknown", robot.GcodeRotary("table").Problem);
    }

    [Fact]
    public void A_linear_auxiliary_axis_takes_A_as_a_distance()
    {
        static GcodeRotary Rail() => new() { Kind = GcodeRotaryKind.AuxAxis, DeviceId = Dev, Axis = 1, Linear = true, Angle = () => 0 };
        Assert.Equal([10, 254], Steps("G21 G0 A10\nG20 G0 A10", Rail()).Select(s => s.GcodeTurn!.Degrees));
        Assert.Equal([10, 10.5], Steps("G20 G0 A10\nG91 A0.5", Aux()).Select(s => s.GcodeTurn!.Degrees)); // degrees stay degrees
    }

    // ── An auxiliary axis ─────────────────────────────────────────────────

    [Fact]
    public void A_turns_the_auxiliary_axis_and_the_tool_keeps_its_angle()
    {
        var steps = Steps("G0 A-90 Y7 X-3\nG0 Z5\nG0 A-90\nG1 A0 F600", Aux(), live: new Vector6(0, 0, 0, 0, 0, 33));
        Assert.Equal([-90, null, 0], steps.Select(s => s.GcodeTurn?.Degrees));
        Assert.All(steps, s => Assert.Equal(33, s.WorldTarget!.RZ));
    }

    [Fact]
    public void Moves_that_turn_it_are_not_joined()
    {
        Assert.Contains(Steps("G1 X10 F600\nX20\nX30", Aux()), s => s.Blend == true);
        Assert.DoesNotContain(Steps("G1 X10 A5 F600\nX20 A10\nX30 A15", Aux()), s => s.Blend == true);
    }

    [Fact]
    public void Only_a_file_that_turns_an_axis_with_a_problem_is_refused()
    {
        var bad = Aux(problem: "not connected");
        Assert.Single(Steps("G0 X1", bad));
        var ex = Assert.Throws<GcodeException>(() => Steps("G0 X1\nG0 A90", bad));
        Assert.Equal((2, "not connected"), (ex.Line, ex.Message));
        Assert.Contains("arc", Assert.Throws<GcodeException>(() => Steps("G1 X10 Y0 F600\nG3 X0 Y10 I-10 J0 A90", Aux())).Message);
    }

    [Fact]
    public void Robot_and_axis_take_the_same_time_and_the_axis_keeps_to_its_top_speed()
    {
        var plan = Aux().TurnTo(90).Plan(length: 10, degrees: 90, speed: 200, accel: 1000, decel: 1000);
        Assert.Equal(90, plan.AxisSpeed, 6);
        Assert.Equal(10 / plan.RobotSpeed, 90 / plan.AxisSpeed, 6);
        Assert.Equal(10 / plan.RobotAccel, 90 / plan.AxisAccel, 6);
        Assert.True(plan.AxisAccel <= 360 + 1e-9);
    }

    [Fact]
    public void The_check_times_a_move_that_only_turns()
    {
        var timeline = new GcodeTimeline();
        var c = GcodeCheck.Run("G0 A-90", new GcodeOptions(), NoOutputs, new GcodeZero(Vector6.Zero, Vector6.Zero) { Rotary = Aux() }, Vector6.Zero, timeline: timeline);
        Assert.Null(c.Error);
        Assert.InRange(c.Seconds, 1.2, 1.3); // 90° at 90°/s, plus the ramps
        Assert.Equal(-90, timeline.Samples()[^1].Turned);
        Assert.Contains(timeline.Samples(), s => s.Turned is < -35 and > -55);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void The_robot_and_the_axis_run_together_and_the_next_move_waits_for_both(bool inverted)
    {
        var robot = new RobotController().WithIdentityKinematics();
        var mgr = new AuxAxisManager(Path.Combine(_tmp, inverted + ".json"));
        typeof(RobotController).GetProperty(nameof(RobotController.AuxAxisManager))!.SetValue(robot, mgr);
        var cfg = new AuxAxisConfig { Id = Dev, Axes = { new() { AxisIndex = 1, AxisType = AuxAxisType.Rotary, StepsPerRev = 3600, InvertDirection = inverted } } };
        mgr.GetConfig().Devices.Add(cfg);
        using var device = new AuxAxisDevice(cfg);
        ((List<AuxAxisDevice>)typeof(AuxAxisManager).GetField("_devices", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance)!.GetValue(mgr)!).Add(device);
        robot.Config.GcodeAxisDeviceId = Dev;
        robot.Config.GcodeAxisIndex    = 1;

        var rotary = robot.GcodeRotary();
        Assert.Null(rotary.Problem);
        robot.QueuedCommands.Enqueue(new RobotCommand { CommandType = "MoveL", X = 20, Speed = 100, Accel = 500, Decel = 500, Turn = rotary.TurnTo(-90) });
        robot.QueuedCommands.Enqueue(new RobotCommand { CommandType = "MoveL", X = 21, Speed = 100 });

        double worst = 0;
        bool together = false;
        var until = DateTime.UtcNow.AddSeconds(10);
        while (robot.QueuedCommands.Count > 0 && DateTime.UtcNow < until)
        {
            robot.RunCommands();
            robot.RunMotion();
            double x = robot.GetCurrentPosition().X / 20;
            mgr.TryGetLivePosition(Dev, 1, out double steps, out _);
            double a = (inverted ? -1 : 1) * steps / 10 / -90;
            if (x is > 0.1 and < 0.9) { together = true; worst = Math.Max(worst, Math.Abs(x - a)); }
            Thread.Sleep(1);
        }
        Assert.Equal(-90, rotary.Angle(), 6);
        Assert.True(together);
        Assert.InRange(worst, 0, 0.25); // the simulated board only steps every 50 ms
    }
}
