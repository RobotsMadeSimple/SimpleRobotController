using System.IO;
using Controller.RobotControl.Gcode;
using Controller.RobotControl.Persistence;

namespace Controller.RobotControl.Execution
{
    /// <summary>The GcodeProgram step: checks a stored file or inline G-code, then runs it as moves.</summary>
    internal static class GcodeSteps
    {
        /// <summary>Data-directory subfolder holding uploaded G-code files (relative to cwd).</summary>
        public const string FileDir = "gcode";

        /// <summary>Full path to a stored G-code file, path components stripped for safety.</summary>
        public static string PathFor(string name) => Path.Combine(FileDir, Path.GetFileName(name));

        public static void Register(Dictionary<StepType, IStepHandler> r)
        {
            r[StepType.GcodeProgram] = new GcodeProgramStep();
        }

        /// <summary>Where the G-code's zero goes for these settings (see <see cref="ProgramStep.GcodeZero"/>).
        /// Null with <paramref name="error"/> set when the local frame does not exist.</summary>
        public static GcodeZero? ResolveZero(string? mode, string? localId, string? localName,
            LocalRepository locals, Vector6? activeLocal, Vector6 live, GcodeRotary rotary, out string error)
        {
            error = "";
            bool named = !string.IsNullOrEmpty(localId) || !string.IsNullOrEmpty(localName);
            if (string.IsNullOrEmpty(mode)) mode = named ? "local" : "active";
            switch (mode)
            {
                case "robot":   return new GcodeZero(Vector6.Zero, live) { Rotary = rotary };
                case "current": return GcodeZero.AtTool(live, activeLocal, rotary);
                case "active":  return new GcodeZero(activeLocal ?? Vector6.Zero, live) { Rotary = rotary };
                case "local":
                    var l = locals.GetById(localId) ?? (string.IsNullOrEmpty(localName) ? null : locals.Get(localName));
                    if (l != null) return new GcodeZero(new Vector6(l.X, l.Y, l.Z, l.RX, l.RY, l.RZ), live) { Rotary = rotary };
                    error = named ? $"Local frame not found: {localName ?? localId}" : "No local frame is chosen for the G-code's zero";
                    return null;
                default:
                    error = $"Unknown G-code zero '{mode}' (active, robot, local or current)";
                    return null;
            }
        }

        /// <summary>The check every run does first, against the robot as it is now.</summary>
        public static GcodeCheck Check(RobotController robot, string text, GcodeZero zero, Vector6 live, GcodeTimeline? timeline = null)
        {
            var cfg = robot.Config;
            return GcodeCheck.Run(text, cfg.GcodeOptions(), cfg.GcodeOutputs(), zero, live, robot.MotionParameters.AccelS, timeline);
        }

        // ── The spindle and coolant outputs ───────────────────────────────────

        /// <summary>Turns off whatever the G-code left on (the program ended, failed or was aborted).</summary>
        public static void OutputsOff(ExecutionContext ctx)
        {
            PauseOutputs(ctx);
            ctx.GcodeOutputsOn.Clear();
        }

        public static void PauseOutputs(ExecutionContext ctx) => Apply(ctx, false);

        public static void ResumeOutputs(ExecutionContext ctx) => Apply(ctx, true);

        private static void Apply(ExecutionContext ctx, bool on)
        {
            foreach (var o in ctx.GcodeOutputsOn)
            {
                try { IoSteps.ApplyOutput(ctx.Controller, o.Type, o.Pin, on, null); }
                catch (Exception ex) { Console.WriteLine($"[Gcode] Output {o.Type} {o.Pin} not switched {(on ? "on" : "off")}: {ex.Message}"); }
            }
        }

        private sealed class GcodeProgramStep : IStepHandler
        {
            // A large file is expanded this many steps at a time.
            private const int Batch = 2000;

            public StepOutcome Execute(ProgramStep step, StepListFrame frame, ExecutionContext ctx)
            {
                if (frame.Expansion is not IEnumerator<ProgramStep> lines)
                {
                    var rotary = ctx.Controller.GcodeRotary(step.GcodeAxis, step.AuxDeviceId, step.AuxAxisIndex);
                    ctx.Controller.UseJoint4(rotary.Kind == GcodeRotaryKind.Joint4);
                    if (ctx.Controller.Joint4Changing) return StepOutcome.Yield; // called again once it has
                    if (Open(step, ctx, rotary, out var failed) is not { } opened) return failed;
                    frame.Expansion = lines = opened;
                }

                var batch = new List<ProgramStep>();
                while (lines.MoveNext())
                {
                    var s = lines.Current;
                    batch.Add(s);
                    // Homing decides where the next move starts from, so it ends the batch; moves that
                    // run on into the next one stay together.
                    if (s.Type == StepType.RunHoming || (batch.Count >= Batch && s.Blend != true)) break;
                }
                if (batch.Count > 0)
                {
                    ctx.Frames.Push(StepListFrame.Plain(batch));
                    return StepOutcome.Yield; // back here when the batch is done
                }

                frame.Expansion = null;
                ctx.Controller.ActiveCncToolpath = null;
                ctx.Controller.UseJoint4(null);
                return StepOutcome.Advance;
            }

            private static IEnumerator<ProgramStep>? Open(ProgramStep step, ExecutionContext ctx, GcodeRotary rotary, out StepOutcome failed)
            {
                IEnumerator<ProgramStep>? No(StepOutcome o, out StepOutcome f) { f = o; return null; }
                StepOutcome Invalid(string message) => ctx.Fail(Programs.ErrorCodes.GcodeInvalid, message);
                failed = StepOutcome.Yield;

                string? text = step.GcodeText;
                string  name = "G-code";
                if (!string.IsNullOrWhiteSpace(step.GcodeFile))
                {
                    name = step.GcodeFile!;
                    var path = PathFor(name);
                    if (!File.Exists(path)) return No(Invalid($"G-code file not found: {name}"), out failed);
                    try { text = File.ReadAllText(path); }
                    catch (IOException ex) { return No(Invalid($"Could not read {name}: {ex.Message}"), out failed); }
                }
                if (string.IsNullOrWhiteSpace(text)) return No(Invalid("No G-code file or text is set"), out failed);
                if (ctx.IsTracking) return No(Invalid($"{name}: G-code can't run while tracking a conveyor"), out failed);

                var live = ctx.LivePosition();
                var zero = ResolveZero(step.GcodeZero, step.LocalId, step.LocalName, ctx.Locals, ctx.ActiveLocal, live, rotary, out var error);
                if (zero == null) return No(ctx.Finish(ProgramStatus.Error, error), out failed);

                var check = Check(ctx.Controller, text!, zero, live);
                if (check.Error != null) return No(Invalid($"{name}: {check.Error}"), out failed);

                ctx.Progress.AddSteps(check.Steps);
                ctx.Controller.ActiveCncToolpath = new RobotController.CncToolpathInfo(ctx.Program!.Name, check.CutPathsRobot, []);
                var cfg = ctx.Controller.Config;
                return GcodeToSteps.Generate(text!, cfg.GcodeOptions(), cfg.GcodeOutputs(), zero, live, ctx.LivePosition, idPrefix: step.Id).GetEnumerator();
            }
        }
    }
}
