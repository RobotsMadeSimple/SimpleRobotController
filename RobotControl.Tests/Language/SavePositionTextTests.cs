using Controller.RobotControl;
using Controller.RobotControl.Language;
using static RobotControl.Tests.Language.SrsTestKit;

namespace RobotControl.Tests.Language;

/// <summary>
/// Saving the robot's position in text: <c>SavePosition Pick1</c> to a saved point, and the word <c>here</c>
/// as a value for variables: <c>$p = here</c>, <c>$pts.append(here)</c> (docs/program-text.md).
/// </summary>
public class SavePositionTextTests
{
    private const string Vars = "var $i = 0\nvar $p: point\nvar $pts: list[point]\nvar $home: list[record]\n\n";

    private static ProgramStep One(string line, ISrsNames? names = null)
    {
        var r = SrsLanguage.Parse(Vars + line, null, names ?? Names());
        Assert.True(r.Ok, string.Join("; ", r.Problems.Select(p => p.Message)));
        return Assert.Single(r.Program!.Steps);
    }

    private static string Print(ProgramStep s, ISrsNames? names = null)
    {
        var p = SrsLanguage.Parse(Vars, null, Names()).Program!;
        p.Steps = [s];
        AssertRoundTrip(p, names);
        return SrsLanguage.Format(p, names ?? Names()).Text.TrimEnd().Split('\n')[^1];
    }

    [Theory]
    [InlineData("SavePosition Pick1", "pt-1", null)]
    [InlineData("SavePosition Pick1, source=target", "pt-1", "target")]
    [InlineData("SavePosition Fresh", null, null)] // created when the step runs
    public void A_saved_point(string line, string? id, string? source)
    {
        var s = One(line);
        Assert.Equal((StepType.SavePosition, "point", id, source), (s.Type, s.SavePositionTo, s.PointId, s.SavePositionSource));
        Assert.Equal(line, Print(s));
    }

    [Theory] // names that mean something else in a program
    [InlineData("Wait")] [InlineData("if")] [InlineData("end")] [InlineData("here")] [InlineData("point")]
    [InlineData("source")] [InlineData("to")] [InlineData("SavePosition")] [InlineData("$x")] [InlineData("3")]
    [InlineData("a = here")] [InlineData("on")] [InlineData("var")] [InlineData("a, b")] [InlineData("# note")]
    public void Any_point_name_works(string name)
    {
        var names = new SrsNameTable().Add(SrsRefKind.Point, "pt-x", name);
        var line = Print(new ProgramStep { Id = "s", Type = StepType.SavePosition, SavePositionTo = "point", PointId = "pt-x", PointName = name }, names);
        Assert.StartsWith("SavePosition ", line);
        Assert.Equal(("pt-x", name), (One(line, names).PointId, One(line, names).PointName));
    }

    [Theory]
    [InlineData("$p = here", StepType.SetVariable)]
    [InlineData("$p = lastTarget", StepType.SetVariable)]
    [InlineData("$pts.append(here)", StepType.ListOp)]
    [InlineData("$pts.insert(2, lastTarget)", StepType.ListOp)]
    [InlineData("$pts[2] = here", StepType.ListOp)]
    [InlineData("$home.append(hereJoints)", StepType.ListOp)]
    public void Variables_take_it_as_a_value(string line, StepType type)
    {
        Assert.Equal(type, One(line).Type);
        Assert.Equal(line, Print(One(line)));
    }

    [Theory] // text and steps from before
    [InlineData("SavePosition point Pick1", "SavePosition Pick1")]
    [InlineData("SavePosition $p", "SavePosition $p, mode=replace")]
    [InlineData("SavePosition $pts, mode=append", "SavePosition $pts, mode=append")]
    [InlineData("SavePosition $pts, mode=set, index=1, source=target", null)]
    [InlineData("SavePosition $home, source=joints", null)]
    public void The_old_forms_still_read(string old, string? now)
    {
        var printed = Print(One(old));
        if (now != null) Assert.Equal(now, printed);
    }

    [Fact]
    public void A_step_with_no_point_yet_reads_back()
    {
        Assert.Equal("SavePosition", Print(new ProgramStep { Id = "s", Type = StepType.SavePosition, SavePositionTo = "point" }));
        Assert.Equal("SavePosition", Print(new ProgramStep { Id = "s", Type = StepType.SavePosition }));
        Assert.Equal("point", One("SavePosition").SavePositionTo);
    }

    [Theory]
    [InlineData("count = 5", "$count = ")]
    [InlineData("Pick1 = here", "SavePosition Pick1")]
    [InlineData("\"Pick 1\" = here", "SavePosition")]
    public void A_bare_name_with_an_equals_is_explained(string line, string says) =>
        Assert.Contains(says, Assert.Single(SrsLanguage.Parse(line, null, Names()).Problems, x => x.Severity == "error").Message);

    [Fact]
    public void A_comparison_is_not_an_assignment() =>
        Assert.Contains(SrsLanguage.Parse("wrong == here", null, Names()).Problems, p => p.Message.Contains("Unknown statement"));
}
