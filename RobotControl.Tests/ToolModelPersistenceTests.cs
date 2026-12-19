using System;
using System.Collections.Generic;
using System.IO;
using System.Text.Json.Nodes;
using Controller.RobotControl;
using Controller.RobotControl.Persistence;
using Xunit;

namespace RobotControl.Tests;

/// <summary>
/// The Tool's 3D model (migrated onto the controller Tool, out of the cell package) must persist to
/// disk and survive a TCP re-teach — a new pose must never wipe the model.
/// </summary>
public class ToolModelPersistenceTests
{
    private static (string tools, string hist) TempFiles()
    {
        var dir = Path.Combine(Path.GetTempPath(), "rms-tooltest-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(dir);
        return (Path.Combine(dir, "tools.json"), Path.Combine(dir, "toolsHistory.json"));
    }

    [Fact]
    public void Model_RoundTrips_To_Disk_And_Survives_Reteach()
    {
        var (tf, hf) = TempFiles();
        var repo = new ToolRepository(tf, hf);
        repo.SaveTool("Gripper", new Tool { X = 0, Y = 50, Z = 0 });

        var model = JsonNode.Parse(
            "{\"meshes\":[{\"mesh\":\"meshes/g.glb\"}],\"transform\":{\"x\":1,\"y\":2,\"z\":3},\"moving\":[]}");
        repo.EditTool("Gripper", new Dictionary<string, object?> { ["Model"] = model });

        // Reload a fresh repo from the same files → the model persisted.
        var reloaded = new ToolRepository(tf, hf);
        var t = reloaded.Get("Gripper");
        Assert.NotNull(t?.Model);
        Assert.Equal("meshes/g.glb", (string?)t!.Model!["meshes"]![0]!["mesh"]);
        Assert.Equal(3, (double?)t.Model!["transform"]!["z"]);

        // Re-teach the TCP (a new pose) → the model is carried forward, pose updated.
        reloaded.SaveTool("Gripper", new Tool { X = 10, Y = 60, Z = 5 });
        var t2 = reloaded.Get("Gripper");
        Assert.NotNull(t2?.Model);
        Assert.Equal("meshes/g.glb", (string?)t2!.Model!["meshes"]![0]!["mesh"]);
        Assert.Equal(10, t2.X);
    }

    [Fact]
    public void Thumbnail_RoundTrips_To_Disk_And_Survives_Reteach()
    {
        var (tf, hf) = TempFiles();
        var repo = new ToolRepository(tf, hf);
        repo.SaveTool("Gripper", new Tool { X = 0, Y = 50, Z = 0 });

        const string thumb = "data:image/png;base64,ABC123";
        repo.EditTool("Gripper", new Dictionary<string, object?> { ["Thumbnail"] = thumb });

        // Reload a fresh repo from disk → the thumbnail persisted.
        var reloaded = new ToolRepository(tf, hf);
        Assert.Equal(thumb, reloaded.Get("Gripper")?.Thumbnail);

        // Re-teach the TCP → the thumbnail is carried forward, pose updated.
        reloaded.SaveTool("Gripper", new Tool { X = 10, Y = 60, Z = 5 });
        var t2 = reloaded.Get("Gripper");
        Assert.Equal(thumb, t2?.Thumbnail);
        Assert.Equal(10, t2!.X);

        // Clearing it (empty string) is honoured and persists.
        reloaded.EditTool("Gripper", new Dictionary<string, object?> { ["Thumbnail"] = "" });
        Assert.Equal("", new ToolRepository(tf, hf).Get("Gripper")?.Thumbnail);
    }
}
