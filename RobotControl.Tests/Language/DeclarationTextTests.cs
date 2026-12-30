using Controller.RobotControl.Language;
using static RobotControl.Tests.Language.SrsTestKit;

namespace RobotControl.Tests.Language;

/// <summary>Declarations are written <c>var $name: list[number] = [1, 2]</c>; the way they were written before still reads.</summary>
public class DeclarationTextTests
{
    [Theory]
    [InlineData("var count = 3", "var $count = 3")]
    [InlineData("var vals: list number = (1, 2.5)", "var $vals: list[number] = [1, 2.5]")]
    [InlineData("var flags: list bool = (on, off)", "var $flags: list[bool] = [on, off]")]
    [InlineData("var pts: list point = ((x=1), (y=2))", "var $pts: list[point] = [(x=1), (y=2)]")]
    [InlineData("var cells: list record = ((row=0, col=1))", "var $cells: list[record] = [(row=0, col=1)]")]
    [InlineData("var p: point = (x=1)", "var $p: point = (x=1)")]
    [InlineData("persistent var runs = 0", "persistent var $runs = 0")]
    [InlineData("computed twice = 2 * 3", "computed $twice = 2 * 3")]
    [InlineData("prompt \"Go?\", buttons=(\"Yes\", \"No\")", "prompt \"Go?\", buttons=[\"Yes\", \"No\"]")]
    public void Both_forms_read_and_the_new_one_is_written(string before, string now)
    {
        foreach (var text in new[] { before, now })
        {
            var r = SrsLanguage.Parse(text, null, Names());
            Assert.True(r.Ok, string.Join("; ", r.Problems.Select(p => p.Message)));
            Assert.DoesNotContain(r.Problems, p => p.Source == "parse");
            Assert.Equal(now, SrsLanguage.Format(r.Program!, Names()).Text.TrimEnd().Split('\n')[^1]);
        }
    }

    [Theory]
    [InlineData("var $list: list[number] = []", null)]
    [InlineData("var $list: list[number]= [ 1 , 2 ]", null)]
    [InlineData("var $list: list[number", "")]
    [InlineData("var $list: list", "Say what the list holds")]
    [InlineData("var $list: list[number] = 5", "A list value is written in brackets: [1, 2, 3]")]
    [InlineData("var $list: list[number] = [1, 2)", "")]
    [InlineData("var $: number", "Expected the variable name")]
    public void Brackets(string text, string? problem)
    {
        var r = SrsLanguage.Parse(text, null, Names());
        Assert.Equal(problem == null, r.Ok);
        if (problem != null) Assert.Contains(r.Problems, p => p.Message.StartsWith(problem));
    }
}
