using Controller.RobotControl;
using Controller.RobotControl.Hosting;
using Microsoft.AspNetCore.Builder;
using Microsoft.Extensions.DependencyInjection;
using Microsoft.Extensions.Hosting;
using System.Runtime.InteropServices;

class Program
{
    static void Main(string[] args)
    {
        // ── CLI args: --port <n>  --data <dir> ────────────────────────────────
        // The port comes from "port" in robot-config.json (default 9000); --port overrides it.
        int?   cliPort = null;
        string dataDir = AppContext.BaseDirectory;

        for (int i = 0; i < args.Length - 1; i++)
        {
            if (args[i] == "--port" && int.TryParse(args[i + 1], out int p)) cliPort = p;
            if (args[i] == "--data") dataDir = Path.GetFullPath(args[i + 1]);
        }

        Directory.CreateDirectory(dataDir);
        // All relative-path file operations (repos, config, identity, relay) resolve
        // against this directory, so each robot instance gets its own isolated data.
        Directory.SetCurrentDirectory(dataDir);

        Console.WriteLine($"[Boot] Simple Robot Controller {RobotController.Version}");
        Console.WriteLine($"[Boot] Data: {dataDir}");
        Console.WriteLine($"[Boot] OS: {RuntimeInformation.OSDescription}");
        Console.WriteLine($"[Boot] Runtime: {RuntimeInformation.FrameworkDescription}");

        // Last-resort diagnostic — catches unhandled exceptions from any thread that
        // weren't caught by the control-loop try/catch (e.g. background Task faults).
        AppDomain.CurrentDomain.UnhandledException += (_, e) =>
            Console.WriteLine($"[FATAL] Unhandled exception: {e.ExceptionObject}");

        // ── Controller ────────────────────────────────────────────────────────
        var identity = RobotIdentityService.Load();
        var config   = RobotConfigService.Load();
        int port     = RobotConfigService.ResolvePort(cliPort, config);
        Console.WriteLine($"[Boot] Port: {port}{(cliPort == port ? " (--port)" : "")}");

        var robot = new RobotController();
        robot.SetIdentity(identity);
        robot.SetConfig(config);
        // Start devices and the motion/program threads only once the real
        // identity and config are applied (the first ticks must not see defaults).
        robot.Start();

        // ── Web host ──────────────────────────────────────────────────────────
        var builder = WebApplication.CreateBuilder(args);
        var app     = builder.Build();
        app.UseWebSockets();

        var lifetime = app.Services.GetRequiredService<IHostApplicationLifetime>();

        var wsServer = new RobotWebSocketServer("/control", async cmd => await robot.AddCommand(cmd));
        // Wire shutdown token so active WebSocket receive loops unblock immediately.
        wsServer.SetShutdownToken(lifetime.ApplicationStopping);
        wsServer.Map(app);

        app.MapRobotEndpoints(robot, vectorFileDir: "dxf",
            gcodeFileDir: Controller.RobotControl.Execution.GcodeSteps.FileDir);

        // ── G-code raw-TCP stream ─────────────────────────────────────────────
        // GRBL-style line protocol for standard senders. WebSocket streaming lives on
        // /gcode/stream (mapped above). Toggle/port in robot-config.json.
        if (config.GcodeStreamTcpEnabled && config.GcodeStreamTcpPort > 0)
        {
            var gcodeTcp = new Controller.RobotControl.Hosting.GcodeTcpServer(robot, config.GcodeStreamTcpPort);
            gcodeTcp.Start();
            lifetime.ApplicationStopping.Register(gcodeTcp.Stop);
        }

        // ── Plugins ───────────────────────────────────────────────────────────
        // Discovered now, launched once Kestrel is listening (they connect back to
        // ws://127.0.0.1:<port>/plugin), stopped before the server shuts down.
        app.MapPluginEndpoints(robot.PluginManager, lifetime.ApplicationStopping);
        // Plugin expression functions (scale.tare()) — resolved through the live manager at evaluation.
        ExpressionEvaluator.SetDynamicFunctions(new Controller.RobotControl.Execution.PluginExpressionFunctions(() => robot.PluginManager));
        try { robot.PluginManager.Discover(); }
        catch (Exception ex) { Console.WriteLine($"[Plugins] Discovery failed: {ex.Message}"); }
        lifetime.ApplicationStarted.Register(() => robot.PluginManager.StartAll(ListeningPort(app, port)));
        lifetime.ApplicationStopping.Register(() => robot.PluginManager.StopAll());
        // Release serial ports held by generic serial devices on shutdown.
        lifetime.ApplicationStopping.Register(() => robot.SerialManager.Stop());

        // ── mDNS discovery ────────────────────────────────────────────────────
        // Optional: set "enableMdns": false in robot-config.json to run without
        // network discovery (the robot is then only reachable by direct address).
        if (config.EnableMdns)
        {
            var mdns = new MdnsAdvertiser(identity, port, lifetime);
            robot.OnIdentityChanged = mdns.IdentityChanged;
            mdns.Start();
        }
        else
        {
            Console.WriteLine("[mDNS] Disabled via robot-config.json (enableMdns=false) — not advertising");
        }

        app.Run($"http://0.0.0.0:{port}");
    }

    /// <summary>The port Kestrel actually bound (falls back to the requested one).</summary>
    private static int ListeningPort(WebApplication app, int requested)
    {
        foreach (var url in app.Urls)
            if (Uri.TryCreate(url.Replace("0.0.0.0", "localhost").Replace("[::]", "localhost").Replace("*", "localhost").Replace("+", "localhost"),
                              UriKind.Absolute, out var uri) && uri.Port > 0)
                return uri.Port;
        return requested;
    }
}
