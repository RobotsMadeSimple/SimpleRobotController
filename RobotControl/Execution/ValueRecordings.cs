using Controller.RobotControl.Programs;

namespace Controller.RobotControl.Execution
{
    /// <summary>
    /// Start Recording with a value: the value is read and added to the list at an interval while the
    /// program goes on with its next steps. Sampled by the executor's own tick (never while paused), so a
    /// sample is usually less than 15 ms late. Ends with Stop Recording or with the run; the list keeps
    /// what it has.
    /// </summary>
    internal sealed class ValueRecordings
    {
        public const int DefaultIntervalMs = 100;
        /// <summary>A recording stops by itself when its list holds this many.</summary>
        public const int MaxSamples = 100_000;

        private sealed class Recording
        {
            public required string List, Expr;
            public required ProgramStep Step;
            public double IntervalMs;
            public long   StartMs;
            public double NextMs;
        }

        private readonly List<Recording> _active = new();

        public bool Any => _active.Count > 0;

        public void Clear() => _active.Clear();

        /// <summary>Stops the recording into <paramref name="list"/>, or every one when it is empty.</summary>
        public void Stop(string? list) =>
            _active.RemoveAll(r => string.IsNullOrEmpty(list) || r.List.Equals(list, StringComparison.OrdinalIgnoreCase));

        public StepOutcome Start(ProgramStep step, ExecutionContext ctx)
        {
            string desc = ProgressReporter.StepDescription(step);
            string list = step.RecordVariableName?.Trim().TrimStart('$') ?? "";
            if (list.Length == 0) return ctx.Finish(ProgramStatus.Error, $"{desc}: no list variable is selected");
            if (!ctx.Vars.Lists.TryGetValue(list, out var current))
                return ctx.Fail(ErrorCodes.UnknownVariable, $"{desc}: '${list}' is not a list variable");
            if (current.Single)
                return ctx.Fail(ErrorCodes.BadListOperation, $"{desc}: '${list}' is one point, not a list");

            Stop(list); // started again: from now on
            var r = new Recording
            {
                List = list, Expr = step.RecordValueExpr!, Step = step, StartMs = Environment.TickCount64,
                IntervalMs = Math.Max(1, ctx.Eval.EvalField(step, "recordIntervalMs", step.RecordIntervalMs ?? DefaultIntervalMs)),
            };
            // The first sample now, so a value that can't be read fails this step.
            if (Sample(r, 0, ctx) is { } why) return ctx.Fail(ErrorCodes.BadListOperation, $"{desc}: {why}");
            r.NextMs = r.IntervalMs;
            _active.Add(r);
            return StepOutcome.Advance;
        }

        /// <summary>
        /// Takes the samples that are due. False when one failed: the program has ended, or a Try caught it.
        /// </summary>
        public bool Tick(ExecutionContext ctx)
        {
            long now = Environment.TickCount64;
            for (int i = _active.Count - 1; i >= 0; i--)
            {
                var r = _active[i];
                double t = now - r.StartMs;
                if (t < r.NextMs) continue;
                // On the grid of the interval; samples missed (a pause) are left out, not caught up.
                r.NextMs = Math.Max(r.NextMs + r.IntervalMs, t - t % r.IntervalMs + r.IntervalMs);

                string code = ErrorCodes.BadListOperation;
                string? why;
                try { why = Sample(r, t, ctx); }
                catch (UnknownVariableException ex)   { code = ErrorCodes.UnknownVariable; why = $"unknown variable '${ex.VariableName}'"; }
                catch (ExpressionRuntimeException ex) { code = ex.Code; why = ex.Message; }
                if (why == null)
                {
                    if (ctx.Vars.Lists[r.List].Count < MaxSamples) continue;
                    Console.WriteLine($"[Recording] '${r.List}' reached {MaxSamples} samples: recording stopped");
                    _active.RemoveAt(i);
                    continue;
                }
                _active.RemoveAt(i);
                ctx.Fail(code, $"{ProgressReporter.StepDescription(r.Step)}: {why}");
                return false;
            }
            return true;
        }

        /// <summary>Adds one sample; what is wrong with the value, or null.</summary>
        private static string? Sample(Recording r, double t, ExecutionContext ctx)
        {
            if (!ctx.Vars.Lists.TryGetValue(r.List, out var list)) return $"'${r.List}' is no longer a list";
            ObjectRecord element;
            if (list.ElementType is ListElementType.Number or ListElementType.Boolean)
            {
                double v = ctx.Eval.Evaluate(r.Expr);
                element = ObjectRecord.FromScalar(list.ElementType == ListElementType.Boolean ? (v != 0 ? 1 : 0) : v);
            }
            else
            {
                ObjectRecord? whole = null; string kind = "";
                if (HereWord.TryParse(r.Expr, out var source))
                {
                    whole = HereWord.Read(source, ctx);
                    kind  = source == SavePositionStep.JointsSource ? "joints" : "pose";
                }
                else if (ctx.Eval.TryEvaluateValue(r.Expr, out var value, out kind)) whole = value;

                if (list.ElementType == ListElementType.Point)
                {
                    if (whole == null || kind is not ("pose" or nameof(ListElementType.Point)))
                        return $"'${r.List}' is a Points list, so the value must be a position: here, $point or poseOf(…)";
                    element = ObjectRecord.FromPoint(whole.ToPoint());
                }
                else
                {
                    element = new ObjectRecord { ["t"] = t };
                    if (whole == null) element["v"] = ctx.Eval.Evaluate(r.Expr);
                    else foreach (var (k, v) in whole) element[k] = v;
                }
            }
            ListOpStep.Writable(ctx, r.List, list).Items.Add(element);
            return null;
        }
    }
}
