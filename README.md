# SimpleRobotController

The control server for [Robots Made Simple](https://github.com/RobotsMadeSimple) robots. It runs on a Windows or Linux PC that's plugged into the robot, and it handles motion, programs and I/O. Apps talk to it over a WebSocket, on port 9000 unless you change it, and anything on the same network can find it automatically.

## How it connects

```mermaid
flowchart LR
  App["SimpleRobotApp"] <-->|"WebSocket (default port 9000)"| Ctl["SimpleRobotController"]
  Ctl <-->|USB| Board["Motion board"]
  Ctl <-->|"USB / network"| Dev["I/O devices and cameras"]
  Board --> Robot["Robot"]
```

## What it does

| Area | What it covers |
|---|---|
| Motion | Homing, jogging, straight and curved moves, moving through grids and stacks, conveyor tracking and safety stops |
| Programs | Programs written as blocks or as text, with variables, routines, cycles and background programs |
| I/O | Arduino devices, USB relays, serial devices, load cells, extra motors, and phones |
| Vision | USB and network cameras, calibration, and tools for finding parts |
| 3D view | The models of the robot, tools and work area that the app shows |
| Plugins | Your own features, written in .NET or Python |
| Backup | Backing up and restoring the robot, and the alarm log |

## Supported robots

| Robot | Motion board |
|---|---|
| ASTRO | STB4100 |
| ASTRO Mini | Arduino Uno + CNC Shield running the StepStreamDriver firmware from [SimpleArduino](https://github.com/RobotsMadeSimple/SimpleArduino) |
| CNC 4-axis | STB4100 |

## Install

### Linux

Run this to install the latest release. It sets the controller to start every time the PC boots.

```bash
curl -sSL https://raw.githubusercontent.com/RobotsMadeSimple/SimpleRobotController/main/install.sh | sudo bash
```

Check it with `sudo systemctl status robot-controller` and follow the log with `sudo journalctl -u robot-controller -f`. More detail is in [docs/linux-install.md](docs/linux-install.md).

### Windows

Download `SimpleRobotController.exe` from the [latest release](https://github.com/RobotsMadeSimple/SimpleRobotController/releases/latest) and run it. There's nothing to install.

### From source

Needs the [.NET 10 SDK](https://dotnet.microsoft.com/download/dotnet/10.0).

```bash
git clone https://github.com/RobotsMadeSimple/SimpleRobotController.git
cd SimpleRobotController/RobotControl
dotnet run
```

> [!NOTE]
> The controller listens on port 9000 by default. To change it, set `"port"` in `robot-config.json` and restart the controller. The file is in the same folder as the controller. Starting it with `--port` overrides the setting, and `--data` picks a different folder for the settings, points and programs.

## Supported hardware

| Kind | Devices |
|---|---|
| Motion boards | STB4100, Arduino Uno + CNC Shield |
| I/O | Arduino Nano, USB relays, serial devices, HX711 load cells |
| Cameras | USB webcams, RTSP and MJPEG network cameras, Sofia / XMeye cameras |

## Docs

Every WebSocket command is listed in [docs/websocket-api.md](docs/websocket-api.md).

<details>
<summary>All docs</summary>

- [Architecture](docs/architecture.md)
- [Program language](docs/program-language.md), [text programs](docs/program-text.md) and [program blocks](docs/program-blocks.md)
- [Expressions and variables](docs/expressions-and-variables.md)
- [Plugins](docs/plugins.md)
- [Cell packages](docs/cell-package.md) (3D work cells)
- [Vision tools](docs/vision-tools.md), [camera calibration](docs/camera-calibration.md) and [network cameras](docs/network-cameras.md)
- [Conveyor tracking](docs/conveyor-tracking.md)
- [E-stop](docs/estop.md)
- [Linux install](docs/linux-install.md)
- [Programming manual](docs/manual/README.md)

</details>

## Developer tools

| Folder | What's in it |
|---|---|
| `live-tests/` | Scripts that run real programs on a running controller and check the results |
| `mcp/` | An MCP server so an AI assistant can drive the robot |
| `examples/` | Example plugins and programs |
| `plugins-sdk/` | The SDK for writing plugins |

## Related repos

- [SimpleRobotApp](https://github.com/RobotsMadeSimple/SimpleRobotApp), the app you use to run the robot
- [SimpleArduino](https://github.com/RobotsMadeSimple/SimpleArduino), firmware for the Arduino boards
- [ASTRO](https://github.com/RobotsMadeSimple/ASTRO), print files and build docs for the robot
- [SimpleTooling](https://github.com/RobotsMadeSimple/SimpleTooling), grippers and other tools

## License

MIT. See [LICENSE](LICENSE).
