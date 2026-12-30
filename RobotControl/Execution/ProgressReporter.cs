using Controller.RobotControl.Persistence;

namespace Controller.RobotControl.Execution
{
    /// <summary>
    /// Everything the executor tells <see cref="ProgramCycleManager"/> about a run: step
    /// started/completed progress, the lifecycle transitions (starting, resuming, stopped,
    /// paused, finished) and the human-readable step descriptions they carry.
    /// </summary>
    /// <remarks>
    /// Owns the overall step counter. A completed step only counts while no loop frame is on
    /// the stack (<see cref="FrameStack.LoopDepth"/> is 0), so a loop body adds nothing
    /// however often it runs. Not thread-safe; used under the owning executor's lock only.
    /// </remarks>
    internal sealed class ProgressReporter
    {
        private readonly ProgramCycleManager _programManager;
        private readonly FrameStack          _frames;
        private readonly VariableScope       _vars;

        public ProgressReporter(ProgramCycleManager programManager, FrameStack frames, VariableScope vars)
        {
            _programManager = programManager;
            _frames         = frames;
            _vars           = vars;
        }

        /// <summary>The program status this reporter publishes to (the Prompt step posts its
        /// pending prompt here).</summary>
        internal ProgramCycleManager Programs => _programManager;

        /// <summary>Name of the program being run; set by the executor on Start.</summary>
        public string ProgramName { get; set; } = "";

        /// <summary>True for a background executor (carried by the plugin events).</summary>
        public bool IsBackground { get; init; }

        /// <summary>The plugin manager the lifecycle/step events go to and plugin step labels come
        /// from (docs/plugins.md §4.4); null or returning null: no events.</summary>
        public Func<global::Controller.RobotControl.Plugins.PluginManager?>? Plugins { get; init; }

        /// <summary>The alarm history a program error is recorded in, and the running program's stable
        /// id for the alarm's source; null: no alarms (tests).</summary>
        public Func<global::Controller.RobotControl.Alarms.AlarmHistory?>? Alarms { get; init; }
        public Func<string?>? ProgramId { get; init; }

        /// <summary>Resolves a move step's target into the monitor's POINT label: a named point's name,
        /// or a grid cell / stack slot named with its live (expression-resolved) index. Null for a
        /// relative move. When unset, <see cref="StepStarted"/> falls back to the step's point name.</summary>
        public Func<ProgramStep, string?>? MoveTargetName { get; init; }

        // ── Plugin events ─────────────────────────────────────────────────────

        /// <summary>The manager when some connected plugin subscribes to <paramref name="name"/>, else null —
        /// the zero-cost gate: no payload is built unless someone listens.</summary>
        private global::Controller.RobotControl.Plugins.PluginManager? Subscriber(string name)
        {
            var pm = Plugins?.Invoke();
            return pm != null && pm.HasSubscribers(name) ? pm : null;
        }

        private void PublishProgram(string name, string? error = null)
        {
            if (Subscriber(name) is not { } pm) return;
            var payload = new Dictionary<string, object?>
            {
                ["programName"]  = ProgramName,
                ["isBackground"] = IsBackground,
                ["runCount"]     = RunCount,
            };
            if (error != null) payload["error"] = error;
            pm.PublishEvent(name, payload);
        }

        private void PublishStep(string name, ProgramStep step, string description)
        {
            if (Subscriber(name) is not { } pm) return;
            var payload = new Dictionary<string, object?>
            {
                ["programName"] = ProgramName,
                ["stepId"]      = step.Id,
                ["stepType"]    = step.Type.ToString(),
                ["stepIndex"]   = GlobalStepIndex,
                ["description"] = description,
            };
            if (!string.IsNullOrEmpty(step.Name)) payload["stepName"] = step.Name;
            pm.PublishEvent(name, payload);
        }

        /// <summary><see cref="StepDescription(ProgramStep)"/>, with a Plugin step's plugin name and
        /// step label looked up in the manager.</summary>
        public string Describe(ProgramStep step) =>
            step.Type == StepType.Plugin
                ? StepDescription(step, PluginSteps.Label(step, Plugins?.Invoke()))
                : StepDescription(step);

        /// <summary>A plugin step's <c>step.progress</c>: replaces the monitor's current-step description.</summary>
        public void StepProgress(string description)
        {
            CurrentStepDescription = description;
            Announce(description);
        }

        /// <summary>Completed top-level steps so far.</summary>
        public int GlobalStepIndex { get; private set; }

        /// <summary>Description of the step most recently started (background status list).</summary>
        public string CurrentStepDescription { get; private set; } = "";

        /// <summary>Total steps this run reports (set by <see cref="Starting"/>). 0 when idle.</summary>
        public int StepCount { get; private set; }

        /// <summary>This program's start count since boot, this run included — mirrors the
        /// cycle manager's runCount, which it bumps at the same moment.</summary>
        public int RunCount { get; private set; }

        private long _startTick; // Environment.TickCount64 at Starting; 0 = not running

        /// <summary>Milliseconds since the run started; 0 when idle.</summary>
        public long ElapsedMs => _startTick == 0 ? 0 : Environment.TickCount64 - _startTick;

        // Starts per program name, shared by every executor (main and background) so the
        // count matches the cycle manager's per-program runCount.
        private static readonly System.Collections.Concurrent.ConcurrentDictionary<string, int> RunCounts =
            new(StringComparer.OrdinalIgnoreCase);

        public void Reset()
        {
            // _failStepId / _failCode survive: Finish resets the run state before it reports
            // the terminal status that reads them (they are cleared there and on Starting).
            GlobalStepIndex        = 0;
            CurrentStepDescription = "";
            StepCount              = 0;
            _startTick             = 0;
        }

        /// <summary>"message (at position n in 'expr')" — how a syntax error reads in a run's error text.</summary>
        public static string DescribeParseError(ExpressionParseException ex) =>
            // Not a syntax error at a character (a computed-variable cycle): no position to give.
            ex.Position < 0
                ? (string.IsNullOrEmpty(ex.Expression) ? ex.Message : $"{ex.Message} (in '{ex.Expression}')")
            : string.IsNullOrEmpty(ex.Expression)
                ? $"{ex.Message} (at position {ex.Position})"
                : $"{ex.Message} (at position {ex.Position} in '{ex.Expression}')";

        // ── Step progress ─────────────────────────────────────────────────────

        /// <summary>Emits a "step in progress" update — description shown but count not yet incremented.</summary>
        public void StepStarted(ProgramStep step)
        {
            var isMove = step.Type == StepType.MoveL || step.Type == StepType.MoveJ
                      || step.Type == StepType.JumpL || step.Type == StepType.JumpJ;

            var ev = _vars.Eval;
            double? Off(string key, double? raw) => isMove ? ev.OptionalField(step, key, raw) : null;

            var desc = !string.IsNullOrEmpty(step.StatusMessage) ? step.StatusMessage : Describe(step);
            CurrentStepDescription = desc;
            PublishStep(global::Controller.RobotControl.Plugins.PluginEvents.StepStarted, step, desc);

            _programManager.ApplyStatusUpdate(new ProgramCycleUpdate
            {
                ProgramName          = ProgramName,
                ProgramStatus        = ProgramStatus.Running,
                CurrentStepNumber    = GlobalStepIndex,
                CurrentStepId        = step.Id,
                StepDescription      = desc,
                WarningDescription   = string.IsNullOrEmpty(step.StatusWarning) ? null : step.StatusWarning,
                ErrorDescription     = string.IsNullOrEmpty(step.StatusError)   ? null : step.StatusError,
                // Named point → its name; grid/stack → "<name> · <index>"; a relative move → "".
                // MoveTargetName resolves the live index (it ran the same evaluator the move will),
                // so a grid/stack target driven by a loop counter reads the real cell, not a literal.
                CurrentPointName     = isMove ? (MoveTargetName?.Invoke(step) ?? step.PointName ?? "") : null,
                CurrentOffsetX       = Off("offsetX",       step.OffsetX),
                CurrentOffsetY       = Off("offsetY",       step.OffsetY),
                CurrentOffsetZ       = Off("offsetZ",       step.OffsetZ),
                CurrentOffsetRX      = Off("offsetRX",      step.OffsetRX),
                CurrentOffsetRY      = Off("offsetRY",      step.OffsetRY),
                CurrentOffsetRZ      = Off("offsetRZ",      step.OffsetRZ),
                CurrentToolOffsetX   = Off("toolOffsetX",   step.ToolOffsetX),
                CurrentToolOffsetY   = Off("toolOffsetY",   step.ToolOffsetY),
                CurrentToolOffsetZ   = Off("toolOffsetZ",   step.ToolOffsetZ),
                CurrentToolOffsetRX  = Off("toolOffsetRX",  step.ToolOffsetRX),
                CurrentToolOffsetRY  = Off("toolOffsetRY",  step.ToolOffsetRY),
                CurrentToolOffsetRZ  = Off("toolOffsetRZ",  step.ToolOffsetRZ),
            });
        }

        /// <summary>A path covering many steps is under way: <paramref name="first"/> starts, shown as
        /// <paramref name="description"/>.</summary>
        public void PathStarted(ProgramStep first, string description)
        {
            StepStarted(first);
            StepProgress(description);
        }

        /// <summary>
        /// Increments the completed step count and emits the updated progress. A StatusUpdate
        /// step's completion is its message: interpolated, with its warning/error text.
        /// </summary>
        public void StepCompleted(ProgramStep step)
        {
            if (step.Type == StepType.StatusUpdate)
            {
                StatusUpdateCompleted(step);
                return;
            }

            if (Diag.Enabled) Diag.StepDone(step.Type);
            if (_frames.LoopDepth == 0) GlobalStepIndex++;
            var desc = !string.IsNullOrEmpty(step.StatusMessage) ? step.StatusMessage : Describe(step);
            PublishCompleted(step, desc);
            _programManager.ApplyStatusUpdate(new ProgramCycleUpdate
            {
                ProgramName        = ProgramName,
                ProgramStatus      = ProgramStatus.Running,
                CurrentStepNumber  = GlobalStepIndex,
                CurrentStepId      = step.Id,
                StepDescription    = desc,
                WarningDescription = string.IsNullOrEmpty(step.StatusWarning) ? null : step.StatusWarning,
                ErrorDescription   = string.IsNullOrEmpty(step.StatusError)   ? null : step.StatusError,
                ShouldLog          = true,
            });
        }

        // A skipped step is completed right after (it still counts); its event is step.skipped only.
        private ProgramStep? _skipped;

        private void PublishCompleted(ProgramStep step, string description)
        {
            if (ReferenceEquals(_skipped, step)) { _skipped = null; return; }
            PublishStep(global::Controller.RobotControl.Plugins.PluginEvents.StepCompleted, step, description);
        }

        private void PublishSkipped(ProgramStep step)
        {
            _skipped = step;
            PublishStep(global::Controller.RobotControl.Plugins.PluginEvents.StepSkipped, step, Describe(step));
        }

        private void StatusUpdateCompleted(ProgramStep step)
        {
            if (_frames.LoopDepth == 0) GlobalStepIndex++;
            var desc = !string.IsNullOrEmpty(step.StatusMessage)
                ? _vars.Interpolate(step.StatusMessage)
                : StepDescription(step);
            PublishCompleted(step, desc);
            _programManager.ApplyStatusUpdate(new ProgramCycleUpdate
            {
                ProgramName        = ProgramName,
                ProgramStatus      = ProgramStatus.Running,
                CurrentStepNumber  = GlobalStepIndex,
                StepDescription    = desc,
                WarningDescription = !string.IsNullOrEmpty(step.StatusWarning)
                    ? _vars.Interpolate(step.StatusWarning)
                    : null,
                ErrorDescription   = !string.IsNullOrEmpty(step.StatusError)
                    ? _vars.Interpolate(step.StatusError)
                    : null,
                ShouldLog          = true,
            });
        }

        /// <summary>A step skipped because it is disabled (<c>enabled: false</c>) — logged, then
        /// completed by the caller (so it still counts as a step).</summary>
        public void SkippedDisabled(ProgramStep step)
        {
            PublishSkipped(step);
            _programManager.ApplyStatusUpdate(new ProgramCycleUpdate
            {
                ProgramName     = ProgramName,
                StepDescription = $"[Skipped — disabled] {StepDescription(step)}",
                ShouldLog       = true,
            });
        }

        /// <summary>A Try caught a failure (package B): logged with what happens next
        /// (<paramref name="outcome"/>: "retry 1 of 3", "running the catch steps", "ignored").</summary>
        public void ErrorCaught(ProgramStep tryStep, string code, string message, string outcome) =>
            _programManager.ApplyStatusUpdate(new ProgramCycleUpdate
            {
                ProgramName       = ProgramName,
                ProgramStatus     = ProgramStatus.Running,
                CurrentStepNumber = GlobalStepIndex,
                CurrentStepId     = tryStep.Id,
                StepDescription   = $"[Caught {code}] {message} — {outcome}",
                ShouldLog         = true,
            });

        public void SkippedInBackground(ProgramStep step)
        {
            PublishSkipped(step);
            _programManager.ApplyStatusUpdate(new ProgramCycleUpdate
            {
                ProgramName     = ProgramName,
                StepDescription = $"[Skipped — background] {step.Type}",
                ShouldLog       = true,
            });
        }

        /// <summary>A Running update with a free-form description and the current step number.</summary>
        public void Announce(string description) =>
            _programManager.ApplyStatusUpdate(new ProgramCycleUpdate
            {
                ProgramName       = ProgramName,
                ProgramStatus     = ProgramStatus.Running,
                CurrentStepNumber = GlobalStepIndex,
                StepDescription   = description,
            });

        // ── Lifecycle ─────────────────────────────────────────────────────────

        /// <summary>Registers the program with the cycle manager and reports it Running at step 0.</summary>
        public void Starting(BuiltProgram program, string? imageBase64, int totalSteps)
        {
            // Register program in the cycle manager so the monitor tab can see it
            _programManager.SetAvailablePrograms(new()
            {
                new() { Name = program.Name, Description = program.Description, Image = imageBase64 }
            });

            // Clear any terminal state so the incoming Running update is not blocked by the guard
            _programManager.ResetToReady(program.Name, totalSteps);
            _failStepId = null;
            _failCode   = null;
            _programManager.MarkStarted(program.Name);
            RunCount   = RunCounts.AddOrUpdate(program.Name, 1, (_, n) => n + 1);
            StepCount  = totalSteps;
            _startTick = Math.Max(1, Environment.TickCount64);
            _programManager.ApplyStatusUpdate(new ProgramCycleUpdate
            {
                ProgramName       = program.Name,
                ProgramStatus     = ProgramStatus.Running,
                CurrentStepNumber = 0,
                MaxStepCount      = totalSteps,
                StepDescription   = "Starting…",
            });
            ProgramName = program.Name;
            PublishProgram(global::Controller.RobotControl.Plugins.PluginEvents.ProgramStarted);
        }

        /// <summary>Steps only known once a step runs (a G-code file's lines) join the total. Not inside
        /// a loop, where completed steps do not count either.</summary>
        public void AddSteps(int count)
        {
            if (count <= 0 || _frames.LoopDepth > 0) return;
            StepCount += count;
            _programManager.ApplyStatusUpdate(new ProgramCycleUpdate { ProgramName = ProgramName, MaxStepCount = StepCount });
        }

        public void Resuming()
        {
            // The status guard blocks Running over a terminal Stopped, so the
            // resume transition goes through its dedicated path.
            _programManager.ResumeToRunning(ProgramName);
            Announce("Resuming…");
            PublishProgram(global::Controller.RobotControl.Plugins.PluginEvents.ProgramResumed);
        }

        /// <summary>A user Stop that pauses the main program.</summary>
        public void StoppedByUser()
        {
            _programManager.ApplyStatusUpdate(new ProgramCycleUpdate
            {
                ProgramName       = ProgramName,
                ProgramStatus     = ProgramStatus.Stopped,
                CurrentStepNumber = GlobalStepIndex,
                StepDescription   = "Stopped — Continue resumes from the current step",
            });
            _programManager.SetPauseState(ProgramName, PauseReasons.User, null);
            PublishProgram(global::Controller.RobotControl.Plugins.PluginEvents.ProgramStopped);
        }

        /// <summary>A PauseProgram step: Stopped, with the move display cleared.</summary>
        public void Paused()
        {
            PublishProgram(global::Controller.RobotControl.Plugins.PluginEvents.ProgramPaused);
            _programManager.ApplyStatusUpdate(new ProgramCycleUpdate
            {
                ProgramName         = ProgramName,
                ProgramStatus       = ProgramStatus.Stopped,
                CurrentStepNumber   = GlobalStepIndex,
                StepDescription     = "Paused — press Continue to resume",
                CurrentPointName    = "",
                CurrentOffsetX      = null, CurrentOffsetY   = null, CurrentOffsetZ   = null,
                CurrentOffsetRX     = null, CurrentOffsetRY  = null, CurrentOffsetRZ  = null,
                CurrentToolOffsetX  = null, CurrentToolOffsetY  = null, CurrentToolOffsetZ  = null,
                CurrentToolOffsetRX = null, CurrentToolOffsetRY = null, CurrentToolOffsetRZ = null,
            });
            _programManager.SetPauseState(ProgramName, PauseReasons.PauseStep, null);
        }

        // What the next Error ending is about (package B): the failing step and its error code.
        private string? _failStepId;
        private string? _failCode;

        /// <summary>
        /// Records the step that is failing and its error code, for the Error status that
        /// follows: the monitor marks that step (not the last one that reported progress) and
        /// shows the code. Consumed by the next <see cref="Finished"/>.
        /// </summary>
        public void Failing(ProgramStep? step, string? code)
        {
            _failStepId = step?.Id ?? _failStepId;
            _failCode   = code ?? _failCode;
        }

        /// <summary>The run's terminal status, with the move display cleared.</summary>
        public void Finished(ProgramStatus status, string description, int finalStepIndex)
        {
            string? failStepId = status == ProgramStatus.Error ? _failStepId : null;
            string? failCode   = status == ProgramStatus.Error ? _failCode   : null;
            _failStepId = null;
            _failCode   = null;
            switch (status)
            {
                case ProgramStatus.Error:
                    PublishProgram(global::Controller.RobotControl.Plugins.PluginEvents.ProgramError, description);
                    RecordAlarm(description, failCode, failStepId);
                    break;
                case ProgramStatus.Stopped:
                    PublishProgram(global::Controller.RobotControl.Plugins.PluginEvents.ProgramStopped); break;
                default:
                    PublishProgram(global::Controller.RobotControl.Plugins.PluginEvents.ProgramFinished); break;
            }
            _programManager.ApplyStatusUpdate(new ProgramCycleUpdate
            {
                ProgramName          = ProgramName,
                ProgramStatus        = status,
                CurrentStepNumber    = finalStepIndex,
                StepDescription      = description,
                ErrorDescription     = status == ProgramStatus.Error ? description : null,
                ErrorCode            = failCode,
                CurrentStepId        = failStepId,
                CurrentPointName  = "",
                CurrentOffsetX   = null, CurrentOffsetY  = null, CurrentOffsetZ  = null,
                CurrentOffsetRX  = null, CurrentOffsetRY = null, CurrentOffsetRZ = null,
                CurrentToolOffsetX  = null, CurrentToolOffsetY  = null, CurrentToolOffsetZ  = null,
                CurrentToolOffsetRX = null, CurrentToolOffsetRY = null, CurrentToolOffsetRZ = null,
            });
        }

        /// <summary>A program error goes into the alarm history as a one-off event (it has no lasting
        /// condition, so it is active until acknowledged). The e-stop raises its own alarm.</summary>
        private void RecordAlarm(string description, string? code, string? stepId)
        {
            if (code == global::Controller.RobotControl.Programs.ErrorCodes.EmergencyStop) return;
            try
            {
                Alarms?.Invoke()?.Raise(code ?? global::Controller.RobotControl.Alarms.AlarmCatalog.ProgramError,
                    $"{ProgramName}: {description}",
                    new global::Controller.RobotControl.Alarms.AlarmSource
                    {
                        ProgramId   = ProgramId?.Invoke(),
                        ProgramName = ProgramName,
                        StepId      = stepId,
                        Background  = IsBackground ? true : null,
                    },
                    cleared: true);
            }
            catch (Exception ex) { Console.WriteLine($"[Alarms] Program error not recorded: {ex.Message}"); }
        }

        // ── Descriptions ──────────────────────────────────────────────────────

        /// <summary>
        /// Label for a move's destination, in the same precedence order the executor resolves it.
        /// Static, so variable-backed targets show the variable reference rather than a runtime value.
        /// </summary>
        private static string MoveTargetLabel(ProgramStep step) =>
              step.GridPoint  != null                  ? "grid point"
            : step.StackPoint != null                  ? "stack point"
            : !string.IsNullOrEmpty(step.VarPointName) ? $"${step.VarPointName}[{step.VarPointIndex ?? "0"}]"
            : !string.IsNullOrEmpty(step.PointNameExpr) ? step.PointNameExpr
            : !string.IsNullOrEmpty(step.PointName)    ? step.PointName
            : "current position";

        public static string StepDescription(ProgramStep step) => StepDescription(step, null);

        /// <param name="pluginLabel">For a Plugin step, <c>"&lt;plugin name&gt;: &lt;step label&gt;"</c>
        /// (see <see cref="Describe"/>); null falls back to the ids.</param>
        public static string StepDescription(ProgramStep step, string? pluginLabel)
        {
            if (step.Caption != null) return step.Caption;
            var type = step.Type switch
            {
                StepType.Plugin       => pluginLabel ?? $"{step.PluginId ?? "?"}: {step.PluginStepId ?? "?"}",
                StepType.MoveL        => $"MoveL → {MoveTargetLabel(step)}",
                StepType.MoveJ        => $"MoveJ → {MoveTargetLabel(step)}",
                StepType.JumpL        => $"JumpL → {MoveTargetLabel(step)}",
                StepType.JumpJ        => $"JumpJ → {MoveTargetLabel(step)}",
                StepType.SetOutput    => BuildSetOutputDescription(step),
                StepType.Wait         => $"Wait {step.WaitMs} ms",
                StepType.Loop         => $"Loop ×{(step.LoopCount == 0 ? "∞" : step.LoopCount)}",
                StepType.StatusUpdate => step.StatusMessage ?? "Status update",
                StepType.CallRoutine  => $"Routine → {step.RoutineName}",
                StepType.SetSpeedL    => $"Set Linear Speed → {step.Speed} mm/s",
                StepType.SetSpeedJ    => $"Set Joint Speed → {step.Speed} mm/s",
                StepType.SetVariable  => $"${step.VariableName} = {step.VariableExpr}",
                StepType.PauseProgram => "Pause Program",
                StepType.Label        => $"Label: {step.LabelName ?? step.LabelId}",
                StepType.GoToLabel    => $"Go To: {step.LabelName ?? step.LabelId}",
                StepType.IfCondition  => step.Condition != null
                    ? $"If [{(step.Condition.Items.Exists(i => i.Join != null) ? "AND/OR" : step.Condition.Combinator)} · {step.Condition.Items.Count} condition(s)]"
                    : "If Condition",
                StepType.SetTool      => $"Set Tool → {(string.IsNullOrEmpty(step.ToolName) ? "None" : step.ToolName)}",
                StepType.SetLocal     => $"Set Local → {(string.IsNullOrEmpty(step.LocalName) ? "None" : step.LocalName)}",
                StepType.ClearLocal   => "Clear Local",
                StepType.RunHoming     => "Run Homing",
                StepType.GcodeProgram  => $"G-code → {step.GcodeFile ?? "typed in the step"}",
                StepType.AuxMove       => !string.IsNullOrEmpty(step.AuxUnit) && step.AuxDistance.HasValue
                    ? $"Aux Move · axis {step.AuxAxisIndex} · {step.AuxDistance} {step.AuxUnit}"
                    : $"Aux Move · axis {step.AuxAxisIndex} · {step.AuxSteps} steps",
                StepType.AuxContinuous => $"Aux Continuous · axis {step.AuxAxisIndex}",
                StepType.AuxStop       => $"Aux Stop · device {step.AuxDeviceId ?? "default"}",
                StepType.AuxEnable     => $"Aux Motors {(step.AuxEnable == true ? "ON" : "OFF")}",
                StepType.RunVision          => $"Vision → {step.VisionProgramName ?? step.VisionProgramId ?? "?"}",
                StepType.StartBackground    => $"Start Background → {step.BackgroundProgramName ?? "?"}",
                StepType.StopBackground     => $"Stop Background → {step.BackgroundProgramName ?? "?"}",
                StepType.WaitForBackground  => $"Wait for Background → {step.BackgroundProgramName ?? "?"}",
                StepType.StopwatchControl   => $"Stopwatch {step.StopwatchAction ?? "?"} → ${step.StopwatchVariableName ?? "?"}",
                StepType.SaveImage          => $"Save Image → {step.SaveImagePath ?? "?"}",
                // Program editor v2 (docs/program-language.md §4)
                StepType.Note               => step.NoteStyle == "section"
                    ? $"## {FirstLine(step.Comment) ?? "Section"}"
                    : $"Note: {FirstLine(step.Comment) ?? ""}",
                StepType.LoopControl        => step.LoopControl == "continue" ? "Next iteration" : "Break loop",
                StepType.Return             => "Return",
                StepType.EndProgram         => string.IsNullOrEmpty(step.StatusMessage) ? "End Program" : $"End Program: {step.StatusMessage}",
                StepType.RaiseError         => $"Raise Error {step.ErrorCode ?? "userError"}: {step.ErrorMessage ?? ""}",
                StepType.Switch             => $"Switch {step.SwitchExpr ?? "?"} · {step.SwitchCases?.Count ?? 0} case(s)",
                StepType.Try                => (step.TryRetries ?? 0) > 0 ? $"Try (retry ×{step.TryRetries})" : "Try",
                StepType.SavePosition       => step.SavePositionTo == "point"
                    ? $"Save Position → point {step.PointName ?? step.PointId ?? "?"}"
                    : $"Save Position → ${step.VariableName ?? "?"}",
                StepType.SetSpeedFactor     => $"Set Speed Factor → {step.SpeedFactor ?? 100}%",
                StepType.ListOp             => $"${step.VariableName ?? "?"}.{step.ListAction ?? "?"}",
                StepType.Prompt             => $"Prompt: {step.PromptMessage ?? ""}",
                StepType.MoveC              => $"MoveC → {MoveTargetLabel(step)} via {step.ViaPointName ?? step.ViaPointNameExpr ?? step.ViaPointId ?? "?"}",
                StepType.MoveJoints         => $"MoveJoints → {JointsLabel(step)}",
                _                           => step.Type.ToString(),
            };
            return string.IsNullOrEmpty(step.Name) ? type : $"{step.Name}  ({type})";
        }

        /// <summary>"$home[0]", "J1 90 · J4 45" or both — what a MoveJoints step moves to, as written
        /// (expressions shown as their text).</summary>
        private static string JointsLabel(ProgramStep step)
        {
            var parts = new List<string>();
            if (!string.IsNullOrWhiteSpace(step.JointsExpr)) parts.Add(step.JointsExpr.Trim());
            void Add(string key, double? v)
            {
                if (step.Expressions?.TryGetValue(key, out var e) == true && !string.IsNullOrWhiteSpace(e)) parts.Add($"{key.ToUpperInvariant()} ({e})");
                else if (v is double d) parts.Add($"{key.ToUpperInvariant()} {d.ToString("0.###", System.Globalization.CultureInfo.InvariantCulture)}");
            }
            Add("j1", step.J1); Add("j2", step.J2); Add("j3", step.J3); Add("j4", step.J4);
            return parts.Count == 0 ? "current joints" : string.Join(" · ", parts);
        }

        private static string? FirstLine(string? text)
        {
            if (string.IsNullOrWhiteSpace(text)) return null;
            int nl = text.IndexOf('\n');
            return (nl >= 0 ? text[..nl] : text).Trim();
        }

        private static string BuildSetOutputDescription(ProgramStep step)
        {
            var state = step.OutputValue == true ? "ON" : "OFF";
            var base_ = step.OutputCard switch {
                "relay" => $"Relay {step.OutputNumber} → {state}",
                "io"  => $"IO Output {step.OutputNumber} → {state}",
                _       => $"STB Output {step.OutputNumber} → {state}",
            };
            var pulseSuffix = (step.PulseMs ?? 0) > 0
                ? $"  (pulse {step.PulseMs} ms{(step.PulseBlocking == true ? ", blocking" : "")})"
                : "";
            return $"{base_}{pulseSuffix}";
        }

        /// <summary>
        /// Total steps a program reports as its MaxStepCount: every step, plus routine bodies
        /// (when a repository is given), the bodies of branching blocks (If, Switch, Try — via
        /// <see cref="StepTree"/>) and CNC blocks (estimated from the spec with the same arithmetic
        /// as <see cref="CncStepGenerator.Generate"/>). Loop bodies add nothing (a completed step
        /// only counts outside loops), Notes are not steps, and a disabled step counts once —
        /// its body is skipped with it.
        /// </summary>
        public static int CountSteps(List<ProgramStep> steps, BuiltProgramRepository? repo = null)
        {
            int count = 0;
            foreach (var s in steps)
            {
                if (s == null || s.Type == StepType.Note) continue;
                count++;
                if (!s.IsEnabled) continue;
                if (s.Type == StepType.CallRoutine && repo != null)
                {
                    var routine = !string.IsNullOrEmpty(s.RoutineId) ? repo.GetById(s.RoutineId!) : null;
                    routine ??= repo.Get(s.RoutineName ?? "");
                    if (routine != null) count += CountSteps(routine.Steps, repo);
                }
                if (s.Type != StepType.CncProgram && s.Type != StepType.Loop)
                    foreach (var child in s.ChildLists(executableOnly: true))
                        count += CountSteps(child.Steps, repo);
                if (s.Type == StepType.CncProgram)
                {
                    if (s.CncSpec != null)
                    {
                        // Same arithmetic as GenerateCncSteps (numeric estimate —
                        // structural expressions may shift drill pass counts)
                        int perHole = 2;
                        if (s.CncSpec.HoleOp == "drill")
                        {
                            double depth = Math.Abs(s.CncSpec.HoleDepth ?? 0);
                            double peck  = s.CncSpec.HolePeck == true ? Math.Abs(s.CncSpec.HolePeckDepth ?? 0) : 0;
                            int passes = (peck > 0.0001 && depth > peck) ? (int)Math.Ceiling(depth / peck) : 1;
                            perHole = 1 + passes * 2;
                        }
                        count += perHole * (s.CncSpec.Holes?.Count ?? 0);
                        foreach (var flat in s.CncSpec.Paths ?? [])
                            if (flat is { Count: >= 4 }) count += flat.Count / 2 + 2;
                    }
                    else if (s.CncProgramSteps != null)
                        count += CountSteps(s.CncProgramSteps, repo);
                }
            }
            return count;
        }
    }
}
