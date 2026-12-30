using Controller.RobotControl.AuxAxis;
using Controller.RobotControl.Io;

namespace Controller.RobotControl.Execution
{
    public enum DevicePartKind { Input, Output, LoadCell, Axis }

    /// <summary>One pin of an IO device or one axis of an aux device, and how programs write it:
    /// <c>io.Arduino_Nano.Load_Cell</c>, <c>aux.Feeder.Lift</c> (without the $).</summary>
    public sealed record DevicePart(DevicePartKind Kind, string DeviceId, int Index, string Path);

    /// <summary>
    /// The pins and axes by name. Expressions read them (<c>$io.Arduino_Nano.Load_Cell</c>,
    /// <c>$aux.Feeder.Lift.position</c>) and steps that act on one take the same name in place of
    /// <c>device=</c> and <c>pin=</c> / <c>axis=</c>. Steps store the ids, so a rename does not break them.
    /// </summary>
    internal static class DeviceParts
    {
        /// <summary>A path two of them share is only the first one's; the others are left out.</summary>
        public static List<DevicePart> All(IEnumerable<IoDeviceState> io, IEnumerable<AuxAxisConfig> aux)
        {
            var list = new List<DevicePart>();
            var seen = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
            void Add(DevicePart p) { if (seen.Add(p.Path)) list.Add(p); }

            foreach (var d in io)
            {
                if (string.IsNullOrEmpty(d.Name)) continue;
                foreach (var pin in d.Pins)
                {
                    if (string.IsNullOrEmpty(pin.Name)) continue;
                    DevicePartKind? kind = pin.Type switch
                    {
                        PinType.LoadCell => DevicePartKind.LoadCell,
                        PinType.Output   => DevicePartKind.Output,
                        PinType.Input    => DevicePartKind.Input,
                        _ => null,
                    };
                    if (kind is { } k) Add(new(k, d.Id, pin.Pin, IoVariableNames.Alias(d.Name, pin.Name) ?? IoVariableNames.Key(d.Name, pin.Name)));
                }
            }
            foreach (var d in aux)
                foreach (var a in d.Axes)
                    Add(new(DevicePartKind.Axis, d.Id, a.AxisIndex, $"aux.{Segment(d.Name) ?? d.Id}.{AxisSegment(a) ?? a.AxisIndex.ToString()}"));
            return list;
        }

        /// <summary>A name as one part of a path, or null when nothing of it can be written.</summary>
        public static string? Segment(string? name)
        {
            var s = IoVariableNames.Sanitize(name?.Trim() ?? "").Trim('_');
            return s.Any(char.IsAsciiLetterOrDigit) ? s : null;
        }

        /// <summary>An axis's name, unless it would read as another axis's number or as the device's <c>moving</c>.</summary>
        public static string? AxisSegment(AuxAxisChannelConfig a) =>
            Segment(a.Name) is { } s && !int.TryParse(s, out _) && !s.Equals("moving", StringComparison.OrdinalIgnoreCase) ? s : null;
    }
}
