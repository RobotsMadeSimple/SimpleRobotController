using Controller.RobotControl;
using Controller.RobotControl.Language;
using static RobotControl.Tests.Language.SrsTestKit;

namespace RobotControl.Tests.Language;

/// <summary>
/// A scalar number variable should declare cleanly: `param in x = 0` (implicit number), with
/// `: number` also accepted on input — never a `@with {"elementType":"Number"}` line, which
/// `elementType` (a list's element type) only earns on an actual list. (Order 3632b752.)
/// </summary>
public class ScalarNumberDeclTests
{
    private static BuiltProgram WithVars(params ProgramVariable[] vars) =>
        new() { Id = "prog-1", Name = "Test", Steps = new(), Variables = vars.ToList() };

    [Fact]
    public void ScalarNumberParamPrintsImplicitlyWithNoWithLine()
    {
        // Mirrors the checkers "Unload Checker" routine: two number params carrying a redundant
        // scalar elementType, plus a string param for contrast.
        var p = WithVars(
            new ProgramVariable { Id = "v1", Name = "square",    ParamMode = ParamModes.In, Value = 0, ElementType = ListElementType.Number },
            new ProgramVariable { Id = "v2", Name = "siloPoint", ParamMode = ParamModes.In, IsString = true, StringValue = "" },
            new ProgramVariable { Id = "v3", Name = "gripGap",   ParamMode = ParamModes.In, Value = 0, ElementType = ListElementType.Number });

        var text = SrsLanguage.Format(p, Names(), false).Text;

        Assert.DoesNotContain("elementType", text);        // no @with {"elementType":"Number"}
        Assert.DoesNotContain("@with", text);
        Assert.Contains("param in $square = 0", text);
        Assert.Contains("param in $gripGap = 0", text);
        Assert.Contains("param in $siloPoint: string", text); // string still carries its inline type
        AssertRoundTrip(p);
    }

    [Fact]
    public void PlainVarScalarNumberAlsoPrintsClean()
    {
        var p = WithVars(new ProgramVariable { Id = "v1", Name = "count", Value = 3, ElementType = ListElementType.Number });
        var text = SrsLanguage.Format(p, Names(), false).Text;
        Assert.DoesNotContain("@with", text);
        Assert.Contains("var $count = 3", text);
        AssertRoundTrip(p);
    }

    [Fact]
    public void NumberTypeAnnotationIsAcceptedOnInput()
    {
        var doc = SrsLanguage.Parse("param in $square: number = 0", null, Names());
        var errors = doc.Problems.Where(x => x.Severity == "error").ToList();
        Assert.True(doc.Ok, string.Join("\n", errors.Select(e => $"{e.Line}:{e.Col} {e.Message}")));
        var v = Assert.Single(doc.Program!.Variables!);
        Assert.Equal("square", v.Name);
        Assert.NotEqual(true, v.IsString);
        Assert.NotEqual(true, v.IsBoolean);
        Assert.Null(v.Items);
    }
}
