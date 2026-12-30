using Controller.RobotControl;
using Controller.RobotControl.AuxAxis;
using Controller.RobotControl.Execution;
using Controller.RobotControl.Language;

namespace RobotControl.Tests.Language;

/// <summary>Pins and axes by name in the steps that act on them, as expressions read them.</summary>
public class DevicePartTests
{
    private static SrsNameTable Names()
    {
        var t = SrsTestKit.Names();
        t.DeviceParts.AddRange([
            new(DevicePartKind.LoadCell, "nano-1", 2, "io.Arduino_Nano.Load_Cell"),
            new(DevicePartKind.Output, "nano-1", 5, "io.Arduino_Nano.Valve"),
            new(DevicePartKind.Input, "nano-1", 6, "io.Arduino_Nano.Door"),
            new(DevicePartKind.Axis, "aux-1", 0, "aux.Feeder.Lift"),
            new(DevicePartKind.Axis, "aux-1", 1, "aux.Feeder.1")]);
        return t;
    }

    [Theory]
    [InlineData("Tare $io.Arduino_Nano.Load_Cell", "Tare device=Arduino_Nano, pin=2")]
    [InlineData("ReadLoadCell $w, $io.Arduino_Nano.Load_Cell, unit=kg", "ReadLoadCell $w, device=Arduino_Nano, pin=2, unit=kg")]
    [InlineData("AuxMove $aux.Feeder.Lift, unit=mm, distance=10", "AuxMove device=Aux, axis=0, unit=mm, distance=10")]
    [InlineData("AuxMove $aux.Feeder.Lift, distance=5", "AuxMove $aux.Feeder.0, distance=5")] // by its number
    [InlineData("AuxStop $aux.Feeder.1", "AuxStop device=Aux, axis=1")]
    [InlineData("AuxEnable on, $aux.Feeder.Lift", "AuxEnable on, device=Aux, axis=0")]
    [InlineData("GripperAction to 25, $aux.Feeder.1", "GripperAction to 25, device=Aux, axis=1")]
    [InlineData("SiloAction home, $aux.Feeder.Lift", "SiloAction home, device=Aux, axis=0")]
    [InlineData("SetOutput $io.Arduino_Nano.Valve on, pulse=250ms", "SetOutput io Arduino_Nano 5 on, pulse=250ms")]
    [InlineData("SetOutput stb 1 on", "SetOutput $stb.out1 on")]
    [InlineData("SetOutput relay 2 toggle", "SetOutput $relay.2 toggle")]
    public void Both_forms_are_the_same_step(string now, string other)
    {
        ParseProgramTextResult Parse(string line) => SrsLanguage.Parse("var $w = 0\n\n" + line, null, Names());
        foreach (var line in new[] { now, other, now.Replace("$aux.Feeder", "$AUX.feeder") })
        {
            var r = Parse(line);
            Assert.True(r.Ok, string.Join("; ", r.Problems.Select(p => p.Message)));
            Assert.Equal(now, SrsLanguage.Format(r.Program!, Names()).Text.TrimEnd().Split('\n')[^1]);
        }
    }

    [Theory]
    [InlineData("Tare $io.Arduino_Nano.Scale", "There is no load cell $io.Arduino_Nano.Scale. For example $io.Arduino_Nano.Load_Cell")]
    [InlineData("AuxMove $aux.Feeder.Tilt, distance=5", "There is no axis $aux.Feeder.Tilt")]
    [InlineData("StartRecording $rec, $io.Arduino_Nano.Load_Cell", "Write what to record as value=$io.Arduino_Nano.Load_Cell")]
    public void One_that_does_not_exist(string line, string message) =>
        Assert.Contains(SrsLanguage.Parse("var $rec: list[record]\n\n" + line, null, Names()).Problems, p => p.Message.StartsWith(message));

    [Fact]
    public void A_pin_without_a_name_keeps_device_and_pin()
    {
        var r = SrsLanguage.Parse("Tare device=Arduino_Nano, pin=9", null, Names());
        Assert.EndsWith("Tare device=Arduino_Nano, pin=9", SrsLanguage.Format(r.Program!, Names()).Text.TrimEnd());
    }

    [Fact]
    public void Paths_come_from_the_names()
    {
        var parts = DeviceParts.All([], [new AuxAxisConfig { Id = "AUX_1", Name = "Part feeder", Axes =
            [new() { AxisIndex = 0, Name = "Lift 1" }, new() { AxisIndex = 1 }, new() { AxisIndex = 2, Name = "Lift-1" }, new() { AxisIndex = 3, Name = "moving" }] }]);
        Assert.Equal(["aux.Part_feeder.Lift_1", "aux.Part_feeder.1", "aux.Part_feeder.3"], parts.Select(p => p.Path));
    }
}
