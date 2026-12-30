using Controller.RobotControl;
using Controller.RobotControl.Language;

namespace RobotControl.Tests.Language;

/// <summary>Nobody should ever read an id in a message.</summary>
public class IdTextTests
{
    private const string Id = "4b0f403d-2603-40d5-9ade-dc25a9df90ac";
    private static readonly ISrsNames Names = new SrsNameTable().Add(SrsRefKind.Grid, Id, "Grid 2").Add(SrsRefKind.Device, "AUX_STEPPER_001", "Feeder");

    [Theory]
    [InlineData($"Grid '{Id}' has no base point", "Grid 'Grid 2' has no base point")]
    [InlineData("Silo axis 1 of 'AUX_STEPPER_001' is empty", "Silo axis 1 of 'Feeder' is empty")]
    [InlineData("Point 'Pick1' does not exist", "Point 'Pick1' does not exist")]
    [InlineData("", "")]
    public void A_known_one_becomes_its_name(string message, string expected) => Assert.Equal(expected, IdText.Readable(message, Names));

    [Theory]
    [InlineData($"Grid '{Id}' does not exist", "The grid this step uses no longer exists")]
    [InlineData($"Vision program '{Id}' does not exist", "The vision program this step uses no longer exists")]
    [InlineData($"Move Linear: Stack not found: {Id}", "Move Linear: The stack this step uses no longer exists")]
    [InlineData($"Label id '{Id}' is also used at step 3", "Label id is also used at step 3")]
    public void One_that_is_gone_is_left_out(string message, string expected) => Assert.Equal(expected, IdText.Readable(message, null));
}
