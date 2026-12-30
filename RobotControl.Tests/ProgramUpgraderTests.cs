using Controller.RobotControl;
using Controller.RobotControl.Execution;
using Controller.RobotControl.Persistence;
using Controller.RobotControl.Programs;

namespace RobotControl.Tests;

/// <summary>Programs saved by an older controller are converted when they are loaded or saved.</summary>
public sealed class ProgramUpgraderTests : IDisposable
{
    private readonly string _dir = Path.Combine(Path.GetTempPath(), "upg-" + Guid.NewGuid().ToString("N"));
    public ProgramUpgraderTests() => Directory.CreateDirectory(Path.Combine(_dir, "builtPrograms"));
    public void Dispose() { try { Directory.Delete(_dir, true); } catch { } }

    private const string Old = """
        {"id":"p1","name":"Old","lastUpdatedUnixMs":123,"steps":[
          {"id":"a","type":"SavePosition","variableName":"spot","label":"x"},
          {"id":"l","type":"Loop","loopSteps":[
            {"id":"b","type":"SavePosition","variableName":"pts","savePositionMode":"append","savePositionSource":"target"}]},
          {"id":"c","type":"SavePosition","variableName":"pts","savePositionMode":"set","expressions":{"savePositionIndex":"$n + 1"}},
          {"id":"d","type":"SavePosition","variableName":"home","savePositionMode":"insert","savePositionIndex":2,"savePositionSource":"joints"},
          {"id":"e","type":"SavePosition","savePositionTo":"point","pointId":"pt","pointName":"Pick1"},
          {"id":"f","type":"SavePosition","variableName":"pts"},
          {"id":"g","type":"SavePosition","variableName":"unknown","savePositionMode":"append"}],
         "variables":[
          {"name":"spot","isPoint":true,"elementType":"Point","items":[{"x":0,"y":0,"z":0,"rx":0,"ry":0,"rz":0}]},
          {"name":"pts","elementType":"Point","items":[]},{"name":"home","elementType":"Record","items":[]},{"name":"n","value":0}]}
        """;

    private string ProgramFile => Path.Combine(_dir, "builtPrograms", "Old.json");

    private static void AssertConverted(BuiltProgram p)
    {
        var s = StepTree.Walk(p.Steps).ToDictionary(x => x.Id);
        Assert.Equal((StepType.SetVariable, "spot", "here"), (s["a"].Type, s["a"].VariableName, s["a"].VariableExpr));
        Assert.Equal((StepType.ListOp, "append", "lastTarget"), (s["b"].Type, s["b"].ListAction, s["b"].ListValueExpr));
        Assert.Equal((StepType.ListOp, "set", "here", "$n + 1"), (s["c"].Type, s["c"].ListAction, s["c"].ListValueExpr, s["c"].Expressions!["listIndex"]));
        Assert.Equal((StepType.ListOp, "insert", "hereJoints", 2), (s["d"].Type, s["d"].ListAction, s["d"].ListValueExpr, (int)s["d"].ListIndex!));
        Assert.All(new[] { "a", "b", "c", "d" }, id => Assert.Null(s[id].SavePositionMode));
        // What has no equal keeps working as it is.
        Assert.All(new[] { "e", "f", "g" }, id => Assert.Equal(StepType.SavePosition, s[id].Type));
        Assert.Equal(ProgramUpgrader.CurrentFormat, p.FormatVersion);
    }

    [Fact]
    public void An_old_file_is_converted_once_and_kept_in_the_history()
    {
        File.WriteAllText(ProgramFile, Old);
        var repo = new BuiltProgramRepository(_dir);
        AssertConverted(repo.Get("Old")!);
        Assert.Equal(123, repo.Get("Old")!.LastUpdatedUnixMs); // nobody edited it
        Assert.Contains("formatVersion", File.ReadAllText(ProgramFile));
        var revision = Assert.Single(repo.ListRevisions("Old"));
        Assert.Equal(StepType.SavePosition, repo.GetRevision("Old", revision.Id)!.Steps[0].Type);

        var again = new BuiltProgramRepository(_dir);
        AssertConverted(again.Get("Old")!);
        Assert.Single(again.ListRevisions("Old"));
        AssertConverted(again.RestoreRevision("Old", revision.Id)!);
    }

    [Fact]
    public void A_program_with_nothing_to_convert_is_only_stamped()
    {
        File.WriteAllText(ProgramFile, """{"id":"p","name":"Old","steps":[{"id":"w","type":"Wait","waitMs":5}]}""");
        var repo = new BuiltProgramRepository(_dir);
        Assert.Empty(repo.ListRevisions("Old"));
        Assert.Equal(ProgramUpgrader.CurrentFormat, repo.Get("Old")!.FormatVersion);
    }

    [Fact]
    public void Saving_stamps_the_controller_version_and_converts()
    {
        var repo = new BuiltProgramRepository(_dir);
        repo.Save(System.Text.Json.JsonSerializer.Deserialize<BuiltProgram>(Old, new System.Text.Json.JsonSerializerOptions
            { Converters = { new System.Text.Json.Serialization.JsonStringEnumConverter() } })!);
        AssertConverted(repo.Get("Old")!);
        Assert.Equal(RobotController.Version, new BuiltProgramRepository(_dir).Get("Old")!.ControllerVersion);
        Assert.Empty(repo.ListRevisions("Old"));
    }

    [Fact]
    public void A_newer_program_is_left_alone()
    {
        var text = """{"id":"p","name":"Old","formatVersion":999,"controllerVersion":"99.0.0","steps":[]}""";
        File.WriteAllText(ProgramFile, text);
        var repo = new BuiltProgramRepository(_dir);
        Assert.Equal(999, repo.Get("Old")!.FormatVersion);
        Assert.Equal(text, File.ReadAllText(ProgramFile));
    }
}
