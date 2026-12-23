using System.Text.Json;
using Controller.RobotControl;

namespace RobotControl.Tests;

/// <summary>The listen port: "port" in robot-config.json, overridden by --port, 9000 by default.</summary>
public class ConfigPortTests
{
    [Fact]
    public void Default_port_is_9000_and_a_config_without_port_still_loads_as_9000()
    {
        Assert.Equal(9000, new RobotConfig().Port);
        var old = JsonSerializer.Deserialize<RobotConfig>("{\"robotType\":\"ASTRO\"}")!;
        Assert.Equal(9000, old.Port);
    }

    [Fact]
    public void Port_round_trips_through_the_config_file()
    {
        var json = JsonSerializer.Serialize(new RobotConfig { Port = 9100 });
        Assert.Contains("\"port\":9100", json);
        Assert.Equal(9100, JsonSerializer.Deserialize<RobotConfig>(json)!.Port);
    }

    [Theory]
    [InlineData(null, 9100, 9100)]    // config wins without --port
    [InlineData(9300, 9100, 9300)]    // --port overrides the config
    [InlineData(null, 0,    9000)]    // invalid config port falls back to the default
    [InlineData(null, 70000, 9000)]
    [InlineData(-1,  9100, 9100)]     // invalid --port is ignored
    public void Resolve_port(int? cli, int configPort, int expected)
    {
        Assert.Equal(expected, RobotConfigService.ResolvePort(cli, new RobotConfig { Port = configPort }));
    }
}
