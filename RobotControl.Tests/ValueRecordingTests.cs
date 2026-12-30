using Controller.RobotControl;
using Controller.RobotControl.Language;
using Controller.RobotControl.Validation;
using RobotControl.Tests.Language;

namespace RobotControl.Tests;

/// <summary>Start Recording with a value: added to a list at an interval while the program goes on.</summary>
public class ValueRecordingTests
{
    private static BuiltProgram Program(string text)
    {
        var r = SrsLanguage.Parse(text, null, SrsTestKit.Names());
        Assert.True(r.Program != null && r.Problems.All(p => p.Severity != "error"), string.Join("\n", r.Problems.Select(p => $"{p.Line}: {p.Message}")));
        r.Program!.Id = "main"; r.Program.Name = "Main";
        return r.Program;
    }

    private static StepsRig Run(string text) 
    {
        var rig = new StepsRig();
        rig.Start(Program(text));
        for (int i = 0; i < 2000 && rig.Exec.IsRunning; i++) { rig.Tick(); Thread.Sleep(1); }
        Assert.False(rig.Exec.IsRunning, "program did not finish");
        return rig;
    }

    private static List<double> Read(StepsRig rig, string list, string suffix = "") =>
        Enumerable.Range(0, rig.Count(list)).Select(i => rig.Live($"${list}[{i}]{suffix}")).ToList();

    private static List<string> Problems(string text) =>
        ProgramValidator.Validate(Program(text), ValidationContext.Offline()).Select(p => p.Message).ToList();

    [Fact]
    public void An_expression_is_added_to_a_number_list_until_it_is_stopped()
    {
        using var rig = Run("""
            var $n = 1
            var $vals: list[number] = [99]
            StartRecording $vals, value=$n * 2, every=10ms
            Wait 60ms
            $n = 5
            Wait 60ms
            StopRecording $vals
            Wait 50ms
            """);
        rig.AssertComplete();
        var v = Read(rig, "vals");
        Assert.Equal([99, 2], v.Take(2));                 // added at the end, the first one at once
        Assert.InRange(v.Count, 5, 15);                   // 13 at most, and none after the stop
        Assert.Contains(10, v);
        Assert.Equal(v.Skip(1).Order(), v.Skip(1));       // 2 2 2 … 10 10
    }

    [Fact]
    public void An_objects_list_gets_the_time_and_a_points_list_the_position()
    {
        using var rig = Run("""
            var $log: list[record]
            var $path: list[point]
            var $sw = 0
            StartRecording $log, value=$robot.z, every=10
            StartRecording $path, value=here, every=20ms
            Wait 80ms
            StopRecording
            """);
        rig.AssertComplete();
        var t = Read(rig, "log", ".t");
        Assert.True(t.Count >= 3);
        Assert.Equal(0, t[0]);
        Assert.All(t.Zip(t.Skip(1)), p => Assert.True(p.Second > p.First));
        Assert.All(Read(rig, "log", ".v"), z => Assert.Equal(rig.Live("$robot.z"), z, 3));
        Assert.InRange(rig.Count("path"), 2, t.Count);
        Assert.Equal(rig.Live("$robot.x"), rig.Live("$path[0].x"), 3);
    }

    [Fact]
    public void It_ends_with_the_run_and_the_list_keeps_its_samples()
    {
        using var rig = Run("var $v: list[number]\nStartRecording $v, value=1, every=5ms\nWait 40ms");
        rig.AssertComplete();
        int n = rig.Count("v");
        Assert.True(n >= 2);
        Thread.Sleep(30);
        rig.Exec.Update();
        Assert.Equal(n, rig.Count("v"));
    }

    [Fact]
    public void A_value_that_does_not_fit_fails_the_step() =>
        Assert.Contains(Problems("var $p: list[point]\nStartRecording $p, value=5"), m => m.Contains("records a position"));

    [Theory]
    [InlineData("var $v: list[number]\n\nStartRecording $v, value=$stb.in1, every=50ms", null)]
    [InlineData("var $v: list[number]\n\nStartRecording $v, value=1\nStopRecording $v", null)]
    [InlineData("var $v: list[number]\n\nStartRecording $v", "Nothing to record")]
    [InlineData("var $v: list[number]\n\nStartRecording $v, value=here", "can't hold a position")]
    [InlineData("var $v: list[number]\n\nStartRecording $v, value=$nope", "nope")]
    [InlineData("var $n = 0\n\nStartRecording $n, value=1", "is not a list variable")]
    [InlineData("StopRecording", null)]
    public void Validation_and_text(string text, string? problem)
    {
        var problems = Problems(text);
        if (problem == null) Assert.DoesNotContain(problems, m => m.Contains("record", StringComparison.OrdinalIgnoreCase));
        else Assert.Contains(problems, m => m.Contains(problem));
        Assert.EndsWith(text, SrsLanguage.Format(Program(text), SrsTestKit.Names()).Text.TrimEnd());
    }
}
