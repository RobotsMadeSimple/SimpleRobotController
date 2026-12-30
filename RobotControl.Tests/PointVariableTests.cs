using System.Collections.Generic;
using System.Linq;
using Controller.RobotControl;
using Controller.RobotControl.Execution;
using Controller.RobotControl.Language;
using Controller.RobotControl.Validation;
using RobotControl.Tests.Language;

namespace RobotControl.Tests;

/// <summary>Point variables: one pose, declared <c>var p: point</c>, read as <c>$p.x</c>, moved to as <c>$p</c>.</summary>
public class PointVariableTests
{
    private static BuiltProgram Program(string text)
    {
        var r = SrsLanguage.Parse(text, null, SrsTestKit.Names());
        Assert.True(r.Program != null && r.Problems.All(p => p.Severity != "error"),
                    string.Join("\n", r.Problems.Select(p => $"{p.Line}: {p.Message}")));
        r.Program!.Id = "main"; r.Program.Name = "Main";
        return r.Program;
    }

    private static List<string> Errors(string text) =>
        ProgramValidator.Validate(Program(text), ValidationContext.Offline())
            .Where(p => p.Severity == ValidationSeverity.Error).Select(p => p.Message).ToList();

    private static StepsRig Run(string text, System.Action<StepsRig>? setup = null)
    {
        var rig = new StepsRig();
        setup?.Invoke(rig);
        rig.Run(Program(text));
        return rig;
    }

    private static RobotCommand Move(StepsRig rig, int i = 0) => rig.Dispatched.Where(c => c.CommandType == "MoveL").ElementAt(i);

    [Fact]
    public void It_is_a_move_target_and_its_axes_are_numbers()
    {
        using var rig = Run("""
            var $p: point = (x=100, y=20, z=50, rz=90)
            var $n = 0
            $n = $p.x + $p.rz
            MoveL $p
            $p.z = $p.z + 5
            MoveL $p, offset=(x=1)
            $p = (x=7, y=$n)
            MoveL $p
            """);
        rig.AssertComplete();
        Assert.Equal((100, 20, 50, 90), (Move(rig).X, Move(rig).Y, Move(rig).Z, Move(rig).RZ));
        Assert.Equal((101, 55), (Move(rig, 1).X, Move(rig, 1).Z));
        Assert.Equal((7, 190, 55, 90), (Move(rig, 2).X, Move(rig, 2).Y, Move(rig, 2).Z, Move(rig, 2).RZ)); // axes left out are kept
    }

    [Fact]
    public void It_can_be_set_from_a_saved_point_a_list_or_another_point()
    {
        using var rig = Run("""
            var $p: point
            var $q: point = (x=1, y=2, z=3)
            var $pts: list[point] = [(x=10), (x=20)]
            $p = "Spot A"
            MoveL $p
            $p = $pts[1]
            MoveL $p
            $p = $q
            $q.x = 99
            MoveL $p
            """, r => r.Points.SavePoint("Spot A", new Vector6(5, 6, 7, 0, 0, 8)));
        rig.AssertComplete();
        Assert.Equal((5, 6, 7, 8), (Move(rig).X, Move(rig).Y, Move(rig).Z, Move(rig).RZ));
        Assert.Equal(20, Move(rig, 1).X);
        Assert.Equal(1, Move(rig, 2).X); // a copy: changing $q later does not move $p
    }

    [Fact]
    public void A_saved_point_is_linked_by_id_so_renaming_it_is_safe()
    {
        var program = Program("var $p: point\n$p = \"Pick 1\"\nMoveL $p");
        Assert.Equal("pt-2", program.Steps[0].PointId);
        using var rig = new StepsRig();
        rig.Points.SavePoint("Renamed", new Vector6(5, 0, 0, 0, 0, 0));
        program.Steps[0].PointId = rig.Points.Get("Renamed")!.Id;
        rig.Run(program);
        rig.AssertComplete();
        Assert.Equal(5, Move(rig).X);
    }

    [Fact]
    public void A_missing_saved_point_stops_the_program()
    {
        using var rig = Run("var $p: point\n$p = \"Nowhere\"\nMoveL $p");
        rig.AssertError("Nowhere");
        Assert.Empty(rig.Dispatched);
    }

    [Fact]
    public void Here_and_save_position_store_the_current_pose()
    {
        using var rig = Run("""
            var $p: point = (x=1)
            var $q: point = (x=1)
            $p = here
            SavePosition $q
            MoveL $p, set=(z=5)
            MoveL $q, set=(z=6)
            """);
        rig.AssertComplete();
        Assert.Equal((0, 5), (Move(rig).X, Move(rig).Z));
        Assert.Equal((0, 6), (Move(rig, 1).X, Move(rig, 1).Z));
    }

    [Fact]
    public void A_text_shows_the_pose_or_one_axis()
    {
        using var rig = Run("var $p: point = (x=1, y=2.5)\nvar $s: string = \"\"\n$s = \"at {$p} or {$p.y}\"");
        Assert.Equal(1, rig.Live("$s.contains(\"x=1\")"));
        Assert.Equal(1, rig.Live("$s.endsWith(\"or 2.5\")"));
    }

    [Fact]
    public void Writing_a_list_into_it_keeps_one_pose_and_an_empty_one_changes_nothing()
    {
        var vars = new VariableScope();
        vars.Initialize(Program("var $p: point = (x=1)"));
        vars.SetList("p", ListVar.OfPoints([new() { X = 5 }, new() { X = 6 }]));
        Assert.True(vars.IsPoint("p"));
        Assert.Equal(5, vars.Eval.Evaluate("$p.x"));
        Assert.Equal(5, vars.Eval.Evaluate("$p[0].x")); // the list form still reads
        vars.SetList("p", ListVar.OfPoints([]));
        Assert.Equal(5, vars.Eval.Evaluate("$p.x"));
    }

    [Fact]
    public void The_program_definition_is_not_changed_by_a_run()
    {
        var program = Program("var $p: point = (x=1)\n$p.x = 50\n$p = (y=3)");
        using var rig = new StepsRig();
        rig.Run(program);
        rig.AssertComplete();
        Assert.Equal((1, 0), (program.Variables![0].Items![0]["x"], program.Variables[0].Items![0]["y"]));
    }

    [Fact]
    public void A_routine_takes_a_point_parameter()
    {
        var routine = Program("param in $where: point\nparam out $seen: point\nMoveL $where\n$seen = $where\n$seen.z = 9");
        routine.Id = "go"; routine.Name = "Point variable go"; routine.IsRoutine = true;
        using var rig = new StepsRig();
        rig.Points.SavePoint("Spot A", new Vector6(5, 6, 7, 0, 0, 8));
        rig.Robot.builtProgramRepo.Save(routine);
        try
        {
            ProgramStep Call(string arg) => StepsRig.Step(StepType.CallRoutine, s =>
            {
                s.RoutineId = "go"; s.RoutineName = "Point variable go";
                s.RoutineArgs = new() { ["where"] = arg };
                s.RoutineOutputs = [new() { Key = "seen", VariableName = "back" }];
            });
            var main = Program("var $p: point = (x=70)\nvar $back: point\nWait 0ms");
            main.Steps = [Call("$p"), Call("Spot A"), StepsRig.Step(StepType.MoveL, s => s.PointNameExpr = "$back")];
            rig.Run(main);
            rig.AssertComplete();
            Assert.Equal((70, 5), (Move(rig).X, Move(rig, 1).X));
            Assert.Equal((5, 9), (Move(rig, 2).X, Move(rig, 2).Z));
        }
        finally { try { rig.Robot.builtProgramRepo.Delete("Point variable go"); } catch (System.IO.IOException) { /* another test is reading the shared folder */ } }
    }

    [Fact]
    public void Every_kind_of_write_can_set_one_axis()
    {
        var vars = new VariableScope();
        var program = Program("var $p: point = (x=1, y=2)");
        vars.Initialize(program);
        vars.Set("p.Z", 30);
        Assert.Equal((1, 30), (vars.Eval.Evaluate("$p.x"), vars.Eval.Evaluate("$p.z")));
        Assert.Equal(0, program.Variables![0].Items![0]["z"]);
    }

    // ── Positions written out ─────────────────────────────────────────────

    [Fact]
    public void A_move_can_be_given_its_coordinates()
    {
        using var rig = Run("""
            var $h = 40
            MoveL x=100, y=110, z=120, rz=90, speed=50
            MoveL z=($h + 5)
            MoveJ (x=1, y=2, z=3)
            JumpL (x=10, y=20, z=5), z=60
            """);
        rig.AssertComplete();
        Assert.Equal((100, 110, 120, 90, 50), (Move(rig).X, Move(rig).Y, Move(rig).Z, Move(rig).RZ, Move(rig).Speed));
        Assert.Equal(45, Move(rig, 1).Z);
        var joint = rig.Dispatched.Single(c => c.CommandType == "MoveJ");
        Assert.Equal((1, 2, 3), (joint.X, joint.Y, joint.Z));
        Assert.Equal((10, 20, 5), (rig.Dispatched[^1].X, rig.Dispatched[^1].Y, rig.Dispatched[^1].Z));
        Assert.Equal(60, rig.Dispatched[^2].Z);
    }

    [Theory]
    [InlineData("MoveL x=100, y=100, z=100")]
    [InlineData("MoveL x=100, y=$n, z=$n * 2, speed=50, blend=5")]
    [InlineData("MoveJ z=5, offset=(x=1)")]
    [InlineData("JumpL (x=10, y=20, z=5), z=60")]
    [InlineData("MoveC x=1, y=2, via=Pick1")]
    [InlineData("MoveL Pick1, set=(z=30)")]
    [InlineData("MoveL here, offset=(z=50)")]
    public void Coordinates_read_back_the_same(string line) =>
        Assert.Equal("var $n = 0\n\n" + line, SrsLanguage.Format(Program("var $n = 0\n" + line), SrsTestKit.Names()).Text.Replace("#!srs 1\n", "").Trim());

    [Theory]
    [InlineData("MoveL 100, 100, 100", "Name the axes")]
    [InlineData("MoveL Pick1, z=5", "set=(z=…)")]
    [InlineData("JumpL x=1, y=2, z=3", "in parentheses")]
    [InlineData("MoveL x=1, x=2", "given twice")]
    [InlineData("MoveL (w=1)", "Expected an axis")]
    public void Wrong_coordinates_say_what_to_write(string line, string says) => Wrong_text_is_reported(line, says);

    // ── Checking and text ─────────────────────────────────────────────────

    [Fact]
    public void Correct_uses_have_no_problems() => Assert.Empty(Errors("""
        var $p: point = (x=1)
        var $pts: list[point] = [(x=1), (x=2)]
        var $n = 0
        var $ok: bool
        $n = $p.x
        $p = here
        $p = $pts[$n]
        $p.rz = 5
        $ok = reachable($p)
        $n = jointsOf($p).j1
        MoveL $p
        MoveC $p, via=$pts[0]
        SavePosition $p
        """));

    [Theory]
    [InlineData("$n = $p", "read one axis")]
    [InlineData("$n = $p.w", "x, y, z, rx, ry and rz")]
    [InlineData("$q.z = 5", "not declared")]
    [InlineData("$p.append(x=1)", "one point, not a list")]
    [InlineData("$p = $q", "Unknown")]
    public void Wrong_uses_are_reported(string line, string says) =>
        Assert.Contains(Errors($"var $p: point\nvar $n = 0\n{line}"), e => e.Contains(says));

    [Theory]
    [InlineData("var $pts: list[point]\n$pts.x = 5", "is a list: say which element")]
    [InlineData("var $n = 0\n$n = (x=5)", "is not a point")]
    [InlineData("var $p: point = 5", "A point is written")]
    [InlineData("computed $c: point = 5", "cannot be")]
    public void Wrong_text_is_reported(string text, string says) =>
        Assert.Contains(SrsLanguage.Parse(text, null, SrsTestKit.Names()).Problems, p => p.Severity == "error" && p.Message.Contains(says));

    [Theory]
    [InlineData("var $p: point")]
    [InlineData("var $p: point = (x=1, rz=90)")]
    [InlineData("persistent monitor var $p: point = (z=5)")]
    [InlineData("var $p: point\n\n$p = (x=1, y=$p.x)")]
    [InlineData("var $p: point\n\n$p.z = 5")]
    [InlineData("var $p: point\n\n$p = here")]
    [InlineData("var $p: point\n\n$p = \"Spot A\"")]
    [InlineData("var $p: point\n\n$p = \"Pick 1\"")]
    [InlineData("var $p: point\n\nMoveL $p, offset=(z=50)")]
    public void Text_reads_back_the_same(string text) =>
        Assert.Equal(text, SrsLanguage.Format(Program(text), SrsTestKit.Names()).Text.Replace("#!srs 1\n", "").Trim());
}
