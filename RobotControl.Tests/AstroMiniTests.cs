using Controller.RobotControl;
using Controller.RobotControl.Cells;
using Controller.RobotControl.Robots.ASTRO;

namespace RobotControl.Tests;

/// <summary>
/// The ASTRO Mini robot type: its motor-setup preset, that it keeps the ASTRO's preset separate,
/// its built-in 3D robot, and the configurable J4 offset in the shared ASTRO kinematics.
/// </summary>
public class AstroMiniTests
{
    [Fact]
    public void Mini_preset_sets_its_gearing_steps_and_lengths()
    {
        var c = new RobotConfig();
        RobotPresets.ApplyMotorSetup(c, RobotTypes.AstroMini, build: true);

        Assert.All(new[] { c.AstroStepsPerRevM1, c.AstroStepsPerRevM2, c.AstroStepsPerRevM3, c.AstroStepsPerRevM4 },
                   s => Assert.Equal(3200, s));
        Assert.Equal(5.0, c.AstroJoint1GearRatio);
        Assert.Equal(1.0, c.AstroJoint4GearRatio);
        Assert.Equal(40.0, c.AstroCoreXyPulleyPcdMm * Math.PI, 6);   // 20T GT2 = 40 mm per turn
        Assert.Equal(200, c.AstroVerticalTravelMm);
        Assert.Equal(250, c.AstroRadialTravelMm);
        Assert.Equal(208.8, c.VerticalHomePosition);
        Assert.Equal(223.2, c.HorizontalHomePosition);
        Assert.Equal(90.7, c.J1HomeOffsetDeg);
        Assert.Equal(37.0, RobotPresets.J4OffsetMm(RobotTypes.AstroMini));
        Assert.Equal(58.5, RobotPresets.J4OffsetMm(RobotTypes.Astro));
    }

    [Fact]
    public void Astro_preset_restores_the_astro_defaults_and_a_reset_keeps_build_lengths()
    {
        var c = new RobotConfig();
        RobotPresets.ApplyMotorSetup(c, RobotTypes.AstroMini, build: true);
        RobotPresets.ApplyMotorSetup(c, RobotTypes.Astro, build: false);

        var d = new RobotConfig();
        Assert.Equal(d.AstroStepsPerRevM1, c.AstroStepsPerRevM1);
        Assert.Equal(d.AstroStepsPerRevM4, c.AstroStepsPerRevM4);
        Assert.Equal(d.AstroJoint1GearRatio, c.AstroJoint1GearRatio);
        Assert.Equal(d.AstroJoint4GearRatio, c.AstroJoint4GearRatio);
        Assert.Equal(d.AstroCoreXyPulleyPcdMm, c.AstroCoreXyPulleyPcdMm);
        Assert.Equal(200, c.AstroVerticalTravelMm);   // build: false leaves the build alone
        Assert.Equal(208.8, c.VerticalHomePosition);
    }

    [Fact]
    public void Cnc_type_leaves_the_astro_fields_untouched()
    {
        var c = new RobotConfig { AstroJoint1GearRatio = 7 };
        RobotPresets.ApplyMotorSetup(c, RobotTypes.Cnc4Axis, build: true);
        Assert.Equal(7, c.AstroJoint1GearRatio);
    }

    [Fact]
    public void Astro_family_covers_both_astros_only()
    {
        Assert.True(RobotTypes.IsAstroFamily("ASTRO"));
        Assert.True(RobotTypes.IsAstroFamily("ASTROMini"));
        Assert.False(RobotTypes.IsAstroFamily("CNC4Axis"));
        Assert.False(RobotTypes.IsAstroFamily(null));
    }

    [Fact]
    public void Mini_has_a_built_in_robot_for_the_3d_view()
    {
        var robot = BuiltInRobots.For(RobotTypes.AstroMini);
        Assert.NotNull(robot);
        Assert.Equal("ASTRO Mini", (string?)robot!["name"]);
        Assert.Equal("Wrist", (string?)robot["flange"]);
    }

    [Fact]
    public void Step_board_handshake_reports_which_board_it_is()
    {
        Assert.True(Controller.RobotControl.Serial.FirmwareInfo.TryParseHandshake(
            "ID:STEP_STREAM_001;fw=1.1.0;caps=stream,timed,io;board=uno", "STEP_STREAM_001", out var fw));
        Assert.Equal("uno", fw.Board);
        Assert.True(fw.Has("timed"));
        Assert.True(Controller.RobotControl.Serial.FirmwareInfo.TryParseHandshake(
            "ID:STEP_STREAM_001;fw=1.0.0;caps=stream", "STEP_STREAM_001", out var old));
        Assert.Null(old.Board);
    }

    [Theory]
    [InlineData(58.5)]
    [InlineData(30.0)]
    public void J4_offset_moves_the_tcp_sideways_and_ik_inverts_it(double offset)
    {
        var k = new ASTROKinematics(5, 1, 40.0 / Math.PI, offset);
        // J1 0 deg: the reach runs along X, so the J4 offset shows up on Y (operator Y = -math Y,
        // hence +offset).
        var pose = k.ForwardFromJoints(new Vector6(0, 150, 100, 0, 0, 0), Vector6.Zero);
        Assert.Equal(150, pose.X, 3);
        Assert.Equal(offset, pose.Y, 3);

        var joints = k.InverseKinematics(k.ForwardFromJoints(new Vector6(25, 120, 80, 0, 0, 15), Vector6.Zero), Vector6.Zero);
        Assert.Equal(25, joints.X, 3);
        Assert.Equal(120, joints.Y, 3);
        Assert.Equal(80, joints.Z, 3);
        Assert.Equal(15, joints.RZ, 3);
    }
}
