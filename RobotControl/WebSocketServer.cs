using System.Net.WebSockets;
using System.Text;
using System.Text.Json;
using System.Text.Json.Serialization;
using Microsoft.AspNetCore.Builder;
using Microsoft.AspNetCore.Http;

namespace Controller.RobotControl.Hosting;

public class RobotWebSocketServer
{
    private readonly PathString _path;
    private readonly Func<CommandMessage, Task<object?>> _commandHandler;
    private CancellationToken _shutdownToken = CancellationToken.None;

    public RobotWebSocketServer(
        PathString path,
        Func<CommandMessage, Task<object?>> commandHandler)
    {
        _path = path;
        _commandHandler = commandHandler;
    }

    /// <summary>
    /// Provide the host's ApplicationStopping token so that active receive loops
    /// unblock immediately when the process begins shutting down.
    /// </summary>
    public void SetShutdownToken(CancellationToken token) => _shutdownToken = token;

    public void Map(IApplicationBuilder app)
    {
        app.Map(_path, wsApp =>
        {
            wsApp.Run(async context =>
            {
                if (!context.WebSockets.IsWebSocketRequest)
                {
                    context.Response.StatusCode = 400;
                    return;
                }

                using var socket = await context.WebSockets.AcceptWebSocketAsync();
                await HandleClient(socket);
            });
        });
    }

    private async Task HandleClient(WebSocket socket)
    {
        var buffer = new byte[4096];
        var ms     = new MemoryStream();

        try
        {
            while (socket.State == WebSocketState.Open)
            {
                ms.SetLength(0);
                WebSocketReceiveResult result;

                do
                {
                    result = await socket.ReceiveAsync(new ArraySegment<byte>(buffer), _shutdownToken);
                    ms.Write(buffer, 0, result.Count);
                }
                while (!result.EndOfMessage && socket.State == WebSocketState.Open);

                if (result.MessageType == WebSocketMessageType.Close)
                    break;

                if (ms.Length > 0)
                {
                    var json = Encoding.UTF8.GetString(ms.GetBuffer(), 0, (int)ms.Length);
                    await HandleMessage(socket, json);
                }
            }
        }
        catch (OperationCanceledException) { /* shutdown triggered — fall through to close */ }
        catch (WebSocketException)         { return; /* client disconnected abruptly */ }

        if (socket.State is WebSocketState.Open or WebSocketState.CloseReceived)
        {
            using var closeCts = new CancellationTokenSource(TimeSpan.FromSeconds(3));
            try
            {
                await socket.CloseAsync(
                    socket.State == WebSocketState.CloseReceived
                        ? WebSocketCloseStatus.NormalClosure
                        : WebSocketCloseStatus.EndpointUnavailable,
                    "Server shutting down",
                    closeCts.Token);
            }
            catch { socket.Abort(); }
        }
    }

    private static readonly JsonSerializerOptions JsonOpts = new()
    {
        PropertyNameCaseInsensitive = true,
        NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals
    };

    private async Task HandleMessage(WebSocket socket, string json)
    {
        //Console.WriteLine("New Message" + json);
        string? type;

        try
        {
            using var doc = JsonDocument.Parse(json);
            if (!doc.RootElement.TryGetProperty("type", out var typeProp))
            {
                await SendJson(socket, new
                {
                    Type = "error",
                    Error = "missingType"
                });
                return;
            }

            type = typeProp.GetString();
        }
        catch (JsonException)
        {
            await SendJson(socket, new
            {
                Type = "error",
                Error = "invalidJson",
                ReturnData = json
            });
            return;
        }

        if (type == null)
            return;

        switch (type)
        {
            case "Command":
                {
                    CommandMessage? cmd;
                    try
                    {
                        cmd = JsonSerializer.Deserialize<CommandMessage>(json, JsonOpts);
                    }
                    catch (Exception ex)
                    {
                        // Malformed Command envelope (e.g. wrong field types) — report it
                        // instead of letting the exception tear down the client socket.
                        Console.WriteLine($"[WebSocket] Failed to deserialize Command: {ex}");
                        await SendJson(socket, new Dictionary<string, object?>
                        {
                            ["type"]    = "ack",
                            ["command"] = null,
                            ["id"]      = null,
                            ["ok"]      = false,
                            ["error"]   = Controller.RobotControl.Language.IdText.Readable(ex.Message, null)
                        });
                        return;
                    }
                    if (cmd == null)
                        return;

                    object? resultObj;
                    try
                    {
                        resultObj = await _commandHandler(cmd);
                    }
                    catch (Exception ex)
                    {
                        Console.WriteLine($"[WebSocket] Command '{cmd.Command}' failed: {ex}");
                        await SendJson(socket, new Dictionary<string, object?>
                        {
                            ["type"]    = "ack",
                            ["command"] = cmd.Command,
                            ["id"]      = cmd.Id,
                            ["ok"]      = false,
                            ["error"]   = Controller.RobotControl.Language.IdText.Readable(ex.Message, null)
                        });
                        return;
                    }

                    // Base ACK object
                    var ack = new Dictionary<string, object?>
                    {
                        ["type"] = "ack",
                        ["command"] = cmd.Command.Clone(),
                        ["id"] = cmd.Id,
                        ["ok"] = true
                    };

                    if (resultObj != null)
                    {
                        // Serialize result object to JSON
                        var resultJson = JsonSerializer.Serialize(resultObj, JsonOpts);

                        // Parse into JsonDocument
                        using var doc = JsonDocument.Parse(resultJson);

                        if (doc.RootElement.ValueKind == JsonValueKind.Object)
                        {
                            foreach (var prop in doc.RootElement.EnumerateObject())
                            {
                                ack[prop.Name] = prop.Value.Clone();
                            }
                        }
                    }

                    await SendJson(socket, ack);
                    break;
                }


            default:
                await SendJson(socket, new
                {
                    Type = "error",
                    Error = "unknownMessageType",
                    Received = type
                });
                break;
        }
    }



    private static async Task SendJson(WebSocket socket, object payload)
    {
        var json = JsonSerializer.Serialize(payload);
        var bytes = Encoding.UTF8.GetBytes(json);

        await socket.SendAsync(
            bytes,
            WebSocketMessageType.Text,
            true,
            CancellationToken.None);
    }
}
