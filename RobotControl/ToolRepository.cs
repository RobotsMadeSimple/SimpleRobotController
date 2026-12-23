namespace Controller.RobotControl.Persistence;
/// <summary>
/// Persists named TCP-offset tool frames (Tool).
/// All CRUD and history logic lives in NamedVectorRepository&lt;Tool, ToolHistoryEntry&gt;.
/// </summary>
public class ToolRepository : NamedVectorRepository<Tool, ToolHistoryEntry>
{
    public Dictionary<string, Tool> Tools => Items;
    public string? toolsJson              => ItemsJson;

    public ToolRepository(
        string toolsFile   = "tools.json",
        string historyFile = "toolsHistory.json")
        : base(toolsFile, historyFile) { }

    protected override ToolHistoryEntry CreateHistoryEntry(Tool item) =>
        new() { TimestampUnixMs = NowUnixMs(), Tool = item };

    // Keep the tool's 3D model when its TCP is re-taught (a new pose must not wipe the model).
    protected override void CarryForwardMetadata(Tool fresh, Tool prior)
    {
        base.CarryForwardMetadata(fresh, prior);
        fresh.Model = prior.Model?.DeepClone();
        fresh.Thumbnail = prior.Thumbnail;
    }

    public Tool SaveTool(string name, Vector6 vector)                                                    => SaveItem(name, vector);
    public void EditTool(string name, System.Collections.Generic.Dictionary<string, object?> values)     => EditItem(name, values);
    public void DeleteTool(string name)                                                                  => DeleteItem(name);
}
