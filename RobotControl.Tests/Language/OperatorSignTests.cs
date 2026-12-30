using Controller.RobotControl;
using Controller.RobotControl.Language;
using static RobotControl.Tests.Language.SrsTestKit;

namespace RobotControl.Tests.Language;

/// <summary>× ÷ − from a phone keyboard are read as * / - (docs/program-text.md).</summary>
public class OperatorSignTests
{
    [Theory]
    [InlineData("MoveL x=10×3", "MoveL x=10*3")]
    [InlineData("MoveL x=−5, y=$n ÷ 2", "MoveL x=-5, y=$n / 2")]
    [InlineData("$n = $n × 2 + 1", "$n = $n * 2 + 1")]
    [InlineData("status \"2 × \\\" 4 ÷ 2\"", "status \"2 × \\\" 4 ÷ 2\"")] // text stays as written
    public void They_read_as_the_plain_operators(string typed, string plain)
    {
        string Text(string line)
        {
            var r = SrsLanguage.Parse("var $n = 0\n\n" + line, null, Names());
            Assert.True(r.Ok, string.Join("; ", r.Problems.Select(p => p.Message)));
            return SrsLanguage.Format(r.Program!, Names()).Text.TrimEnd().Split('\n')[^1];
        }
        Assert.Equal(Text(plain), Text(typed));
        Assert.Contains(typed.StartsWith("status") ? "2 × " : plain.Split(' ')[0], Text(typed));
        Assert.Equal(typed.StartsWith("status"), Text(typed).Contains('×'));
    }
}
