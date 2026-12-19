using System;
using System.IO;
using System.Linq;
using System.Threading.Tasks;
using Microsoft.AspNetCore.Builder;
using Microsoft.AspNetCore.Http;

namespace Controller.RobotControl.Hosting;

/// <summary>
/// Serves a tool's 3D-model asset files (GLB meshes, textures) at <c>/tool-assets/{id}/{path}</c>,
/// stored under <c>&lt;cwd&gt;/tool-assets/&lt;id&gt;/</c>. A tool's model (<see cref="Tool.Model"/>)
/// references these by relative path, resolved against this base URL — so the model travels with the
/// tool itself, not a cell package. CORS open like the cell/dxf surfaces; GET-only (assets are placed
/// by the tool-package install / migration, not posted here yet).
/// </summary>
internal static class ToolAssetEndpoints
{
    private static string Root => Path.Combine(Directory.GetCurrentDirectory(), "tool-assets");

    public static void MapToolAssetEndpoints(this WebApplication app, RobotController robot)
    {
        app.MapMethods("/tool-assets/{**rest}", new[] { "OPTIONS" }, (HttpContext ctx) =>
        {
            ctx.Response.Headers["Access-Control-Allow-Origin"] = "*";
            ctx.Response.StatusCode = 204;
            return Task.CompletedTask;
        });

        app.MapGet("/tool-assets/{id}/{**path}", async (string id, string? path, HttpContext ctx) =>
        {
            ctx.Response.Headers["Access-Control-Allow-Origin"] = "*";
            var full = SafeFile(id, path);
            if (full is null || !File.Exists(full)) { ctx.Response.StatusCode = 404; return; }
            ctx.Response.ContentType = CellEndpoints.ContentTypeFor(full);
            ctx.Response.Headers["Cache-Control"] = "no-cache";
            await ctx.Response.SendFileAsync(full);
        });
    }

    // Resolve &lt;Root&gt;/&lt;id&gt;/&lt;path&gt; and ensure it stays within &lt;Root&gt;/&lt;id&gt;/ (no traversal).
    private static string? SafeFile(string id, string? path)
    {
        if (string.IsNullOrEmpty(id) || !id.All(c => char.IsLetterOrDigit(c) || c is '-' or '_')) return null;
        if (string.IsNullOrEmpty(path) || path.Split('/', '\\').Any(seg => seg is "" or "." or "..")) return null;
        var baseDir = Path.GetFullPath(Path.Combine(Root, id)) + Path.DirectorySeparatorChar;
        var full = Path.GetFullPath(Path.Combine(baseDir, path!.Replace('/', Path.DirectorySeparatorChar)));
        return full.StartsWith(baseDir, StringComparison.OrdinalIgnoreCase) ? full : null;
    }
}
