using System.Text.Json;
using System.Text.Json.Nodes;
using Controller.RobotControl.Cells;

namespace Controller.RobotControl.Commands;

/// <summary>
/// 3D cell packages (docs/cell-package.md §4): list, set the active one, delete. Upload and the
/// resolved cell.json / mesh files are HTTP (<see cref="Hosting.CellEndpoints"/>).
/// </summary>
internal sealed class CellCommands
{
    private readonly Func<CellRepository> _cells;

    public CellCommands(RobotController robot) : this(() => robot.Cells) { }

    /// <summary>For tests: commands over a standalone repository.</summary>
    internal CellCommands(CellRepository cells) : this(() => cells) { }

    private CellCommands(Func<CellRepository> cells) => _cells = cells;

    public void Register(CommandDispatcher d)
    {
        d.Add("GetCells",      GetCells);
        d.Add("SetActiveCell", SetActiveCell);
        d.Add("DeleteCell",    DeleteCell);
        d.Add("UpdateCell",    UpdateCell);
        d.Add("CreateCell",    CreateCell);
    }

    private object? GetCells(CommandMessage msg)
    {
        var cells = _cells();
        return new { cells = cells.List().Select(ToJson).ToList(), activeCellId = cells.ActiveId };
    }

    private object? SetActiveCell(CommandMessage msg)
    {
        var p = Params(msg);
        string? id = null;
        if (p.TryGetProperty("id", out var el))
        {
            if (el.ValueKind == JsonValueKind.String) id = el.GetString();
            else if (el.ValueKind != JsonValueKind.Null) return Fail("badParams", "id must be a string or null");
        }
        if (!_cells().SetActive(id)) return Fail("unknownCell", $"No cell package '{id}'");
        return new { activeCellId = _cells().ActiveId };
    }

    private object? DeleteCell(CommandMessage msg)
    {
        var p = Params(msg);
        string? id = p.TryGetProperty("id", out var el) && el.ValueKind == JsonValueKind.String ? el.GetString() : null;
        if (string.IsNullOrEmpty(id)) return Fail("badParams", "id is required");
        return _cells().Delete(id) ? null : Fail("unknownCell", $"No cell package '{id}'");
    }

    /// <summary>
    /// Overwrites a stored package's cell.json in place (keeping its meshes) from the in-app scene editor.
    /// Params: <c>id</c> (string) and <c>cell</c> (the full cell.json object).
    /// </summary>
    private object? UpdateCell(CommandMessage msg)
    {
        var p = Params(msg);
        string? id = p.TryGetProperty("id", out var idEl) && idEl.ValueKind == JsonValueKind.String ? idEl.GetString() : null;
        if (string.IsNullOrEmpty(id)) return Fail("badParams", "id is required");

        if (!p.TryGetProperty("cell", out var cellEl) || cellEl.ValueKind != JsonValueKind.Object
            || JsonNode.Parse(cellEl.GetRawText()) is not JsonObject cell)
            return Fail("badParams", "cell must be an object");

        var r = _cells().SaveCell(id, cell);
        return r.Ok ? new { ok = true, cell = ToJson(r.Cell!) } : Fail(r.Error ?? "badPackage", r.Message ?? "Could not update cell");
    }

    /// <summary>
    /// Creates a new empty cell package from a display name (the scene editor's "New Cell Package"),
    /// so a cell can be built up from scratch. Params: <c>name</c> (optional string). Returns the new
    /// package's id and summary; it does not become active until <c>SetActiveCell</c>.
    /// </summary>
    private object? CreateCell(CommandMessage msg)
    {
        var p = Params(msg);
        string? name = p.TryGetProperty("name", out var el) && el.ValueKind == JsonValueKind.String ? el.GetString() : null;
        var r = _cells().CreateBlank(name);
        // NB: never return a property named `id` — it collides with the ack envelope's message id and
        // breaks request/response correlation on the client. Use `cellId`.
        return r.Ok ? new { ok = true, cellId = r.Id, cell = ToJson(r.Cell!) } : Fail(r.Error ?? "badPackage", r.Message ?? "Could not create cell");
    }

    /// <summary>The summary shape shared by GetCells and <c>GET /cells</c>.</summary>
    internal static object ToJson(CellSummary s) => new
    {
        id            = s.Id,
        name          = s.Name,
        updatedUnixMs = s.UpdatedUnixMs,
        active        = s.Active,
        tools         = s.Tools,
        fixtures      = s.Fixtures,
    };

    private static object Fail(string code, string message) => new { ok = false, error = code, message };

    private static readonly JsonElement EmptyObject = JsonDocument.Parse("{}").RootElement.Clone();

    private static JsonElement Params(CommandMessage msg) =>
        msg.Params is { ValueKind: JsonValueKind.Object } p ? p : EmptyObject;
}
