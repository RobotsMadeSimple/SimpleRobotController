namespace Controller.RobotControl.Execution
{
    /// <summary>The live state of one program run, as the <c>$program.*</c> properties expose it.</summary>
    internal interface IProgramRunInfo
    {
        /// <summary>How many times this program has been started since the controller booted (this run included).</summary>
        int  RunCount  { get; }
        /// <summary>Completed top-level steps so far (the monitor's step number).</summary>
        int  StepIndex { get; }
        /// <summary>Total steps the run reports (MaxStepCount).</summary>
        int  StepCount { get; }
        /// <summary>Milliseconds since the run started; 0 when not running.</summary>
        long ElapsedMs { get; }
        /// <summary>Number of loop bodies currently executing (0 at top level).</summary>
        int  LoopDepth { get; }
    }

    /// <summary>
    /// The read-only system properties of the expression language — <c>$robot.*</c>,
    /// <c>$program.*</c>, <c>$time.*</c> and <c>$aux.*</c> (docs/expressions-and-variables.md §3).
    /// </summary>
    /// <remarks>
    /// Every value is read at lookup time, so nothing is added to the per-tick variable
    /// snapshot; a program that never mentions a property pays nothing for it. Names are
    /// case-insensitive. Robot reads are the same lock-free snapshots GetStatus uses.
    /// </remarks>
    internal sealed partial class RobotPropertySource : IPropertySource
    {
        private readonly RobotController? _robot;
        private readonly IProgramRunInfo? _run;
        private readonly IPropertySource? _plugins;

        /// <param name="robot">Null in tests / offline: <c>$robot.*</c> and <c>$aux.*</c> are then unknown.</param>
        /// <param name="run">Null when evaluating outside a program: <c>$program.*</c> reads 0.</param>
        /// <param name="plugins">Plugin properties (<c>$scale.weight</c>), consulted first — the chain
        /// is computed → plugin → robot. Null: the robot's <see cref="RobotController.PluginManager"/>
        /// (read at lookup time), or none without a robot.</param>
        public RobotPropertySource(RobotController? robot, IProgramRunInfo? run, IPropertySource? plugins = null)
        {
            _robot   = robot;
            _run     = run;
            _plugins = plugins;
        }

        private IPropertySource? Plugins => _plugins ?? _robot?.PluginManager?.Properties;

        private enum Group { Robot, Program, Time }

        private sealed record Prop(string Name, string Description, string Type, Group Group,
                                   Func<RobotController, double>? Robot = null,
                                   Func<IProgramRunInfo, double>? Program = null,
                                   Func<double>? Time = null);

        private static double B(bool b) => b ? 1 : 0;

        private static readonly Prop[] Props =
        [
            new("robot.x",  "Current TCP X (mm)",   "number", Group.Robot, r => r.LivePosition.X),
            new("robot.y",  "Current TCP Y (mm)",   "number", Group.Robot, r => r.LivePosition.Y),
            new("robot.z",  "Current TCP Z (mm)",   "number", Group.Robot, r => r.LivePosition.Z),
            new("robot.rx", "Current TCP RX (deg)", "number", Group.Robot, r => r.LivePosition.RX),
            new("robot.ry", "Current TCP RY (deg)", "number", Group.Robot, r => r.LivePosition.RY),
            new("robot.rz", "Current TCP RZ (deg)", "number", Group.Robot, r => r.LivePosition.RZ),
            new("robot.targetX",  "Commanded target X (mm)",   "number", Group.Robot, r => r.LiveTargetPosition.X),
            new("robot.targetY",  "Commanded target Y (mm)",   "number", Group.Robot, r => r.LiveTargetPosition.Y),
            new("robot.targetZ",  "Commanded target Z (mm)",   "number", Group.Robot, r => r.LiveTargetPosition.Z),
            new("robot.targetRx", "Commanded target RX (deg)", "number", Group.Robot, r => r.LiveTargetPosition.RX),
            new("robot.targetRy", "Commanded target RY (deg)", "number", Group.Robot, r => r.LiveTargetPosition.RY),
            new("robot.targetRz", "Commanded target RZ (deg)", "number", Group.Robot, r => r.LiveTargetPosition.RZ),
            new("robot.moving",          "1 while the robot is moving",          "boolean", Group.Robot, r => B(r.IsMoving)),
            new("robot.homed",           "1 once the robot has been homed",      "boolean", Group.Robot, r => B(r.Homed)),
            new("robot.faulted",         "1 while a joint-limit fault is active", "boolean", Group.Robot, r => B(r.FaultStatus.Faulted)),
            new("robot.driverConnected", "1 while the motor driver is connected", "boolean", Group.Robot, r => B(r.stb.connected)),
            new("robot.speedS", "Current linear speed default (mm/s)",      "number", Group.Robot, r => r.MotionParameters.SpeedS),
            new("robot.accelS", "Current linear accel default (mm/s²)",     "number", Group.Robot, r => r.MotionParameters.AccelS),
            new("robot.decelS", "Current linear decel default (mm/s²)",     "number", Group.Robot, r => r.MotionParameters.DecelS),
            new("robot.speedJ", "Current joint speed default",              "number", Group.Robot, r => r.MotionParameters.SpeedJ),
            new("robot.accelJ", "Current joint accel default",              "number", Group.Robot, r => r.MotionParameters.AccelJ),
            new("robot.decelJ", "Current joint decel default",              "number", Group.Robot, r => r.MotionParameters.DecelJ),
            new("robot.speedOverride", "Speed override (percent)",          "number", Group.Robot, r => r.SpeedOverrideFactor * 100.0),
            new("robot.joint1",  "Joint 1 angle (deg)",  "number", Group.Robot, r => r.Kinematics.GetJointAngles().joint1),
            new("robot.joint2x", "Joint 2 X readout",    "number", Group.Robot, r => r.Kinematics.GetJointAngles().joint2x),
            new("robot.joint2z", "Joint 2 Z readout",    "number", Group.Robot, r => r.Kinematics.GetJointAngles().joint2z),
            new("robot.joint4",  "Joint 4 angle (deg)",  "number", Group.Robot, r => r.Kinematics.GetJointAngles().joint4),
            new("robot.joint1Referenced", "1 once J1/X is homed or set to a known value",         "boolean", Group.Robot, r => B(r.JointReferenced[0])),
            new("robot.joint2Referenced", "1 once Horizontal/Y is homed or set to a known value", "boolean", Group.Robot, r => B(r.JointReferenced[1])),
            new("robot.joint3Referenced", "1 once Vertical/Z is homed or set to a known value",   "boolean", Group.Robot, r => B(r.JointReferenced[2])),
            new("robot.joint4Referenced", "1 once J4/RZ is homed or set to a known value",        "boolean", Group.Robot, r => B(r.JointReferenced[3])),

            new("program.runCount",  "Times this program has been started (this run included)", "number", Group.Program, Program: p => p.RunCount),
            new("program.stepIndex", "Completed top-level steps in this run",   "number", Group.Program, Program: p => p.StepIndex),
            new("program.stepCount", "Total steps in this run",                 "number", Group.Program, Program: p => p.StepCount),
            new("program.elapsedMs", "Milliseconds since this run started",     "number", Group.Program, Program: p => p.ElapsedMs),
            new("program.loopDepth", "Number of loops currently executing",     "number", Group.Program, Program: p => p.LoopDepth),
            new("program.speedFactor", "This program's Set Speed Factor (percent, 100 = full speed)", "number", Group.Program,
                Program: p => p is ExecutionContext ctx ? ctx.Motion.SpeedFactorPercent : 100),

            new("time.now",       "Unix time in milliseconds",           "number", Group.Time, Time: () => DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()),
            new("time.hour",      "Local hour (0–23)",                   "number", Group.Time, Time: () => DateTime.Now.Hour),
            new("time.minute",    "Local minute (0–59)",                 "number", Group.Time, Time: () => DateTime.Now.Minute),
            new("time.second",    "Local second (0–59)",                 "number", Group.Time, Time: () => DateTime.Now.Second),
            new("time.dayOfWeek", "Day of the week, 0 = Sunday",         "number", Group.Time, Time: () => (int)DateTime.Now.DayOfWeek),
            new("time.dayOfYear", "Day of the year (1–366)",             "number", Group.Time, Time: () => DateTime.Now.DayOfYear),
        ];

        private static readonly Dictionary<string, Prop> ByName =
            Props.ToDictionary(p => p.Name, StringComparer.OrdinalIgnoreCase);

        /// <summary>The fixed property names (everything except <c>$aux.*</c>, which depends on configured devices).</summary>
        public static IEnumerable<string> StaticNames => Props.Select(p => p.Name);

        /// <summary>The first segment of every property name — a <c>$name.…</c> starting with one of these is a property reference.</summary>
        public static readonly IReadOnlySet<string> Roots =
            new HashSet<string>(["robot", "program", "time", "aux", "camera", "device", "conveyor"], StringComparer.OrdinalIgnoreCase);

        public bool TryGet(string name, out double value)
        {
            if (ByName.TryGetValue(name, out var p))
            {
                switch (p.Group)
                {
                    case Group.Robot:
                        if (_robot == null) break;
                        value = p.Robot!(_robot);
                        return true;
                    case Group.Program:
                        value = _run == null ? 0 : p.Program!(_run);
                        return true;
                    case Group.Time:
                        value = p.Time!();
                        return true;
                }
                value = 0;
                return false;
            }

            name = ById(name);
            if (name.StartsWith("aux.", StringComparison.OrdinalIgnoreCase))
                return TryGetAux(name, out value);

            if (name.StartsWith("camera.", StringComparison.OrdinalIgnoreCase))
                return TryGetCamera(name, out value);

            if (name.StartsWith("device.", StringComparison.OrdinalIgnoreCase))
                return TryGetDevice(name, out value);

            if (name.StartsWith("conveyor.", StringComparison.OrdinalIgnoreCase))
                return TryGetConveyor(name, out value);

            // $<pluginId>.<name>. Plugin ids can never be one of the roots above (manifest
            // rule), so asking after them is the documented computed → plugin → robot order
            // without a plugin lookup on every $robot.x read.
            if (Plugins is { } plugins) return plugins.TryGet(name, out value);

            value = 0;
            return false;
        }

        // ── Names ─────────────────────────────────────────────────────────────

        /// <summary>
        /// <c>aux.Feeder.Lift.position</c> with the ids in place of the names: a device, axis, camera or conveyor
        /// is written by its name, and by its id as well (as programs did before).
        /// </summary>
        private string ById(string name)
        {
            if (_robot == null) return name;
            var parts = name.Split('.');
            if (parts.Length < 3) return name;
            switch (parts[0].ToLowerInvariant())
            {
                case "aux":
                {
                    var devices = _robot.AuxAxisManager.GetConfig().Devices;
                    var d = Find(devices, parts[1], x => x.Id, x => x.Name);
                    if (d == null) return name;
                    parts[1] = d.Id;
                    if (parts.Length == 4 && !int.TryParse(parts[2], out _) &&
                        d.Axes.FirstOrDefault(a => parts[2].Equals(DeviceParts.AxisSegment(a), StringComparison.OrdinalIgnoreCase)) is { } axis)
                        parts[2] = axis.AxisIndex.ToString();
                    break;
                }
                case "camera":
                    if (_robot.CameraManager?.GetState() is { } cameras && Find(cameras, parts[1], x => x.Id, x => x.Name) is { } c) parts[1] = c.Id;
                    break;
                case "conveyor":
                    if (_robot.Conveyors?.Ids() is { } conveyors && Find(conveyors.Select(x => new ConveyorName(x.Id, x.Name)), parts[1], x => x.Id, x => x.Name) is { } v) parts[1] = v.Id;
                    break;
                default: return name;
            }
            return string.Join('.', parts);
        }

        private sealed record ConveyorName(string Id, string Name);

        /// <summary>The item with this id, else the first with this name.</summary>
        private static T? Find<T>(IEnumerable<T> items, string text, Func<T, string> id, Func<T, string?> name) where T : class
        {
            var all = items.ToList();
            return all.FirstOrDefault(x => id(x).Equals(text, StringComparison.OrdinalIgnoreCase))
                ?? all.FirstOrDefault(x => text.Equals(DeviceParts.Segment(name(x)), StringComparison.OrdinalIgnoreCase));
        }

        /// <summary>How an item is written: its name, or its id when it has none or an earlier one took it.</summary>
        private static string Written(string id, string? name, HashSet<string> taken) =>
            DeviceParts.Segment(name) is { } s && taken.Add(s) ? s : id;

        // $camera.<cameraId>.calibrated
        private bool TryGetCamera(string name, out double value)
        {
            value = 0;
            if (_robot == null) return false;
            // Camera ids may not contain dots, but split from the right in case one does.
            int last = name.LastIndexOf('.');
            if (last <= "camera.".Length || !name[(last + 1)..].Equals("calibrated", StringComparison.OrdinalIgnoreCase))
                return false;
            var id = name["camera.".Length..last];
            var cameraId = CameraIds().FirstOrDefault(c => string.Equals(c, id, StringComparison.OrdinalIgnoreCase));
            if (cameraId == null) return false;
            value = B(_robot.CalibrationRepo?.IsCalibrated(cameraId) ?? false);
            return true;
        }

        private IEnumerable<string> CameraIds() =>
            _robot?.CameraManager?.GetState().Select(s => s.Id) ?? [];

        // $device.<deviceId>.<channel>  — a value a phone/client pushed over /devices/{id}/ingest.
        // The device id is the first segment (ids never contain dots); the channel is the rest,
        // so a dotted channel like "accel.x" stays intact.
        private bool TryGetDevice(string name, out double value)
        {
            value = 0;
            if (_robot?.DeviceManager is not { } mgr) return false;
            var rest = name["device.".Length..];
            int dot = rest.IndexOf('.');
            if (dot <= 0 || dot == rest.Length - 1) return false;
            return mgr.TryGetChannel(rest[..dot], rest[(dot + 1)..], out value);
        }

        // $conveyor.<conveyorId>.<prop> — travel, speed, count, inWindow, tracking, part.x, part.id,
        // latched, picked, missed (docs/conveyor-tracking.md). The id is the first segment; the
        // property is the rest, so "part.x" stays intact.
        private bool TryGetConveyor(string name, out double value)
        {
            value = 0;
            if (_robot?.Conveyors is not { } svc) return false;
            var rest = name["conveyor.".Length..];
            int dot = rest.IndexOf('.');
            if (dot <= 0 || dot == rest.Length - 1) return false;
            return svc.TryGetProperty(rest[..dot], rest[(dot + 1)..], out value);
        }

        // $aux.<deviceId>.<axisIndex>.position  and  $aux.<deviceId>.moving
        private bool TryGetAux(string name, out double value)
        {
            value = 0;
            if (_robot == null) return false;
            var parts = name.Split('.');
            if (parts.Length < 3) return false;

            var deviceId = ResolveDeviceId(parts[1]);
            if (deviceId == null) return false;
            var mgr = _robot.AuxAxisManager;

            if (parts.Length == 3 && parts[2].Equals("moving", StringComparison.OrdinalIgnoreCase))
            {
                value = B(mgr.IsDeviceMoving(deviceId));
                return true;
            }
            if (parts.Length == 4 && parts[3].Equals("position", StringComparison.OrdinalIgnoreCase)
                && int.TryParse(parts[2], out int axis)
                && mgr.GetAxisConfig(deviceId, axis) != null)
            {
                value = mgr.GetPosition(deviceId, axis);
                return true;
            }
            // Silo role (docs/aux-silo.md): parts left, and whether the lift is homed.
            if (parts.Length == 4 && int.TryParse(parts[2], out int siloAxis)
                && mgr.GetAxisConfig(deviceId, siloAxis) is { } siloCfg)
            {
                if (parts[3].Equals("siloCount", StringComparison.OrdinalIgnoreCase))
                {
                    value = siloCfg.SiloCount;
                    return true;
                }
                if (parts[3].Equals("siloHomed", StringComparison.OrdinalIgnoreCase))
                {
                    value = B(mgr.IsSiloHomed(deviceId, siloAxis));
                    return true;
                }
            }
            return false;
        }

        /// <summary>The configured device id matching <paramref name="id"/> case-insensitively, or null.</summary>
        private string? ResolveDeviceId(string id)
        {
            foreach (var d in _robot!.AuxAxisManager.GetConfig().Devices)
                if (string.Equals(d.Id, id, StringComparison.OrdinalIgnoreCase)) return d.Id;
            return null;
        }

        /// <summary>Every name an expression may use: <see cref="List()"/>, the same by id, and an aux axis's
        /// device and number in any mix (<c>aux.Feeder.0.position</c>).</summary>
        public IEnumerable<string> AllNames()
        {
            foreach (var p in List().Concat(List(byId: true))) yield return p.Name;
            foreach (var d in _robot?.AuxAxisManager.GetConfig().Devices ?? [])
                foreach (var dev in new[] { d.Id, DeviceParts.Segment(d.Name) })
                    foreach (var a in d.Axes)
                        foreach (var axis in new[] { a.AxisIndex.ToString(), DeviceParts.AxisSegment(a) })
                            if (dev != null && axis != null)
                                foreach (var prop in a.Role == AuxAxis.AuxAxisRole.Silo ? new[] { "position", "siloCount", "siloHomed" } : ["position"])
                                    yield return $"aux.{dev}.{axis}.{prop}";
        }

        public IEnumerable<(string Name, string Description, string Type)> List() => List(byId: false);

        private IEnumerable<(string Name, string Description, string Type)> List(bool byId)
        {
            var taken = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
            string Name(string id, string? name) => byId ? id : Written(id, name, taken);
            foreach (var p in Props)
                if (p.Group != Group.Robot || _robot != null)
                    yield return (p.Name, p.Description, p.Type);

            if (_robot == null) yield break;
            foreach (var d in _robot.AuxAxisManager.GetConfig().Devices)
            {
                string dev = Name(d.Id, d.Name);
                var axes = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
                var axisName = d.Axes.ToDictionary(a => a, a => !byId && DeviceParts.AxisSegment(a) is { } s && axes.Add(s) ? s : a.AxisIndex.ToString());
                yield return ($"aux.{dev}.moving", $"1 while aux device '{d.Name}' is moving", "boolean");
                foreach (var a in d.Axes)
                    yield return ($"aux.{dev}.{axisName[a]}.position",
                                  $"Aux '{d.Name}' axis {a.AxisIndex}{(string.IsNullOrEmpty(a.Name) ? "" : $" ({a.Name})")} position (steps)",
                                  "number");
                foreach (var a in d.Axes.Where(a => a.Role == AuxAxis.AuxAxisRole.Silo))
                {
                    yield return ($"aux.{dev}.{axisName[a]}.siloCount", $"Parts left in silo '{d.Name}' axis {a.AxisIndex}", "number");
                    yield return ($"aux.{dev}.{axisName[a]}.siloHomed", $"1 while silo '{d.Name}' axis {a.AxisIndex} is homed", "boolean");
                }
            }

            taken.Clear();
            foreach (var cam in _robot.CameraManager?.GetState().ToList() ?? [])
                yield return ($"camera.{Name(cam.Id, cam.Name)}.calibrated", $"1 when camera '{(string.IsNullOrEmpty(cam.Name) ? cam.Id : cam.Name)}' has a camera-to-robot calibration", "boolean");

            taken.Clear();
            if (_robot.Conveyors is { } conveyors)
                foreach (var (id, cname) in conveyors.Ids())
                {
                    string conveyor = Name(id, cname);
                    foreach (var (prop, desc, type) in Conveyors.ConveyorService.PropertyNames)
                        yield return ($"conveyor.{conveyor}.{prop}", $"Conveyor '{cname}': {desc}", type);
                }

            if (_robot.DeviceManager is { } devices)
                foreach (var (id, channel, unit) in devices.ListChannels())
                    yield return ($"device.{id}.{channel}",
                                  string.IsNullOrEmpty(unit) ? $"Phone channel '{channel}'" : $"Phone channel '{channel}' ({unit})",
                                  "number");
        }
    }
}
