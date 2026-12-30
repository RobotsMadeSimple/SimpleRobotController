namespace Controller.RobotControl.Execution
{
    /// <summary>Robot motion and motion settings: MoveL/J, JumpL/J, ThreadMove, SetSpeedL/J,
    /// SetBlendRadius, SetTool, SetLocal/ClearLocal, RunHoming.</summary>
    internal static class MotionSteps
    {
        public static void Register(Dictionary<StepType, IStepHandler> r)
        {
            r[StepType.MoveL]          = MoveStep.Instance;
            r[StepType.MoveJ]          = MoveStep.Instance;
            r[StepType.JumpL]          = JumpStep.Instance;
            r[StepType.JumpJ]          = JumpStep.Instance;
            r[StepType.ThreadMove]     = ThreadMoveStep.Instance;
            r[StepType.SetSpeedL]      = new SetSpeedStep("SpeedS", "AccelS"); // raw; override applied in MoveL
            r[StepType.SetSpeedJ]      = new SetSpeedStep("SpeedJ", "AccelJ"); // raw; override applied in MoveJ
            r[StepType.SetBlendRadius] = new SetBlendRadiusStep();
            r[StepType.SetTool]        = new SetToolStep();
            r[StepType.SetLocal]       = new SetLocalStep();
            r[StepType.ClearLocal]     = new ClearLocalStep();
            r[StepType.RunHoming]      = new RunHomingStep();
            r[StepType.SetJointPosition] = new SetJointPositionStep();
            r[StepType.MoveJoints]     = MoveJointsStep.Instance;
        }

        // Effective blend radius for a move: its own override if set, else the program default.
        internal static double EffectiveBlendRadius(ProgramStep step, ExecutionContext ctx) =>
            ctx.Eval.OptionalField(step, "blendRadius", step.BlendRadius) is double r
                ? Math.Max(0, r)
                : ctx.Motion.DefaultBlendRadius;

        // A move only actually blends when blending is on AND it has a non-zero radius.
        // Blend-on with a zero radius would round nothing yet still not stop — a jolt — so
        // it's treated as a normal (stopping) move instead.
        internal static bool EffectivelyBlends(ProgramStep step, ExecutionContext ctx) =>
            (step.Blend ?? false) && EffectiveBlendRadius(step, ctx) > 0;
    }

    // ── MoveL / MoveJ ─────────────────────────────────────────────────────────

    internal sealed class MoveStep : IStepHandler
    {
        public static readonly MoveStep Instance = new();

        public StepOutcome Execute(ProgramStep step, StepListFrame frame, ExecutionContext ctx)
        {
            if (ctx.Motion.AwaitingMove) return StepOutcome.Yield;

            if (!ctx.ResolveMoveTarget(step, out Vector6 target)) return StepOutcome.Finished;

            bool hasToolOffset = MoveTargetResolver.HasToolOffset(step);

            // Blended MoveL run: gather consecutive blendable MoveL steps into one
            // continuous path so the robot rounds the corners instead of stopping. A move
            // with a stop condition never blends — its end point is decided mid-move.
            // While tracking a conveyor part every move is dispatched on its own (a blended run is
            // never tracked).
            bool tracking = ctx.IsTracking;
            if (step.Type == StepType.MoveL && MotionSteps.EffectivelyBlends(step, ctx) && !hasToolOffset
                && !MoveStopConditions.HasCondition(step) && !tracking)
            {
                if (TryDispatchBlendedRun(step, target, frame, ctx) is { } outcome) return outcome;
            }

            var ev = ctx.Eval;
            var toolOffset = MoveTargetResolver.ResolveToolOffset(step, ev);

            // Out of reach (no IK solution, or a joint past its soft limit): fail before moving,
            // with the catchable outOfReach. A MoveL checks its whole line, a MoveJ its end.
            var unreachable = step.Type == StepType.MoveL
                ? ctx.FailIfLineUnreachable(step, ctx.LivePosition(), target, toolOffset)
                : ctx.FailIfUnreachable(step, [target], toolOffset);
            if (unreachable is { } failed) return failed;
            // Tracking: the part keeps moving during the move — the end must be reachable where the
            // belt will have carried it.
            if (tracking && ctx.FailIfUnreachable(step, [ctx.PredictTrackedEnd(target, ev.OptionalField(step, "speed", step.Speed),
                                                                              ev.OptionalField(step, "accel", step.Accel))], toolOffset) is { } late)
                return late;

            var cmd = new RobotCommand
            {
                CommandType = step.Type == StepType.MoveL ? "MoveL" : "MoveJ",
                Profile     = step.MotionProfile,
                X  = target.X,
                Y  = target.Y,
                Z  = target.Z,
                RX = target.RX,
                RY = target.RY,
                RZ = target.RZ,
                // Optional local tool offset applied on top of the active tool
                TX  = toolOffset?.X,
                TY  = toolOffset?.Y,
                TZ  = toolOffset?.Z,
                TRX = toolOffset?.RX,
                TRY = toolOffset?.RY,
                TRZ = toolOffset?.RZ,
                // Raw speed — the global override is applied centrally in MoveL/MoveJ.
                Speed = ev.OptionalField(step, "speed", step.Speed),
                Accel = ev.OptionalField(step, "accel", step.Accel),
                Decel = ev.OptionalField(step, "decel", step.Decel),
                ApplySpeedOverride = true,   // program move — subject to the speed override
                Turn = step.GcodeTurn,
            };

            ctx.Motion.Enqueue(cmd);
            ctx.AwaitMove(step, frame);
            ctx.ArmMoveWatch(step);
            return StepOutcome.Yield;
        }

        // Gather a run of consecutive blendable MoveL steps and dispatch one continuous
        // (blended) path. Returns null when there is nothing to blend, so the caller
        // falls back to a normal single move.
        private static StepOutcome? TryDispatchBlendedRun(ProgramStep first, Vector6 firstTarget,
            StepListFrame frame, ExecutionContext ctx)
        {
            var steps     = frame.Steps;
            var run       = new List<ProgramStep> { first };
            var waypoints = new List<Vector6> { firstTarget };

            bool prevBlend = MotionSteps.EffectivelyBlends(first, ctx);
            int j = frame.Index + 1;
            while (prevBlend && j < steps.Count)
            {
                var nxt = steps[j];
                // Only plain MoveL steps without a per-step tool offset or a stop condition can
                // join the path (a watched move must be dispatched on its own).
                // A disabled move is not part of the path (the executor skips it on its own).
                if (nxt.Type != StepType.MoveL || !nxt.IsEnabled || MoveTargetResolver.HasToolOffset(nxt)
                    || MoveStopConditions.HasCondition(nxt)) break;
                // Resolve relative to the previous waypoint so "current position" moves chain
                // off where the robot actually ends up, not where the blend started.
                // A later move whose target does not resolve ends the run before it: the moves
                // up to it still blend, and it then fails on its own turn (where a Try around
                // it, or the error message, points at the right step).
                if (!ctx.TryResolveMoveTarget(nxt, out Vector6 t, out _, waypoints[^1])) break;
                run.Add(nxt);
                waypoints.Add(t);
                // A blend-on move with a zero radius stops here (terminates the run).
                prevBlend = MotionSteps.EffectivelyBlends(nxt, ctx);
                j++;
            }

            if (run.Count < 2) return null; // only one move — nothing to blend
            // The last move of a run cut short above was meant to blend into the next one; it
            // now ends the run, so it is an exact stop (radius 0 below) — as at any run end.

            // Corner radius at waypoint k comes from the move arriving there; the final
            // waypoint is always an exact stop.
            var radii = new List<double>(run.Count);
            for (int k = 0; k < run.Count; k++)
                radii.Add(k < run.Count - 1 ? MotionSteps.EffectiveBlendRadius(run[k], ctx) : 0);

            var ev = ctx.Eval;
            double? speed = ev.OptionalField(first, "speed", first.Speed);
            double? accel = ev.OptionalField(first, "accel", first.Accel);
            double? decel = ev.OptionalField(first, "decel", first.Decel);

            // Every corner of the run must be reachable before any of it moves.
            for (int k = 0; k < run.Count; k++)
                if (ctx.FailIfUnreachable(run[k], [waypoints[k]]) is { } failed) return failed;

            ctx.Motion.StartContinuous(waypoints, radii, speed, accel, decel, first.MotionProfile);
            ctx.AwaitBlendedRun(run, frame);
            return StepOutcome.Yield;
        }
    }

    // ── JumpL / JumpJ ─────────────────────────────────────────────────────────

    /// <summary>A Jump's legs between ticks: lift, traverse, lower.</summary>
    internal sealed class JumpState
    {
        public int     SubStep;          // 0=idle, 1=lift dispatched, 2=transit dispatched, 3=lower dispatched
        public Vector6 Target   = new();
        public Vector6 StartPos = new();
        public double  ZStart;
        public double  ZEnd;
        public string  CmdType  = "MoveL";
        public double? Speed, Accel, Decel;
        public string? Profile;           // the step's own motionProfile (null = the config's)

        public void Reset()
        {
            SubStep  = 0;
            Target   = new();
            StartPos = new();
            ZStart   = 0;
            ZEnd     = 0;
            CmdType  = "MoveL";
            Speed = Accel = Decel = null;
            Profile  = null;
        }
    }

    internal sealed class JumpStep : IStepHandler
    {
        public static readonly JumpStep Instance = new();

        public StepOutcome Execute(ProgramStep step, StepListFrame frame, ExecutionContext ctx)
        {
            if (ctx.Motion.AwaitingMove) return StepOutcome.Yield;
            var jump = ctx.Jump;
            var ev   = ctx.Eval;

            if (jump.SubStep == 0)
            {
                // Resolve final target via the shared resolver — same as MoveL/MoveJ.
                // Supports PointName, GridPoint, StackPoint, variable points, offsets,
                // per-axis overrides, and the active local. Finish(Error) on failure.
                if (!ctx.ResolveMoveTarget(step, out Vector6 resolvedTarget)) return StepOutcome.Finished;

                double? jumpZStart = ev.OptionalField(step, "jumpZStart", step.JumpZStart);
                double? jumpZEnd   = ev.OptionalField(step, "jumpZEnd",   step.JumpZEnd);
                // The shared JumpZ is only a fallback — evaluated when a side needs it.
                double? jumpZ      = jumpZStart.HasValue && jumpZEnd.HasValue ? null : ev.OptionalField(step, "jumpZ", step.JumpZ);

                if (!jumpZ.HasValue && !jumpZStart.HasValue)
                    return ctx.Finish(ProgramStatus.Error, "Jump step: JumpZ must be set");

                var cur = ctx.LivePosition();
                jump.StartPos = cur;
                jump.Target   = resolvedTarget;
                jump.ZStart   = jumpZStart ?? jumpZ ?? 0;
                jump.ZEnd     = jumpZEnd   ?? jumpZ ?? 0;
                jump.CmdType  = step.Type == StepType.JumpJ ? "MoveJ" : "MoveL";
                jump.Speed    = ev.OptionalField(step, "speed", step.Speed); // override applied in MoveL/MoveJ
                jump.Accel    = ev.OptionalField(step, "accel", step.Accel);
                jump.Decel    = ev.OptionalField(step, "decel", step.Decel);
                jump.Profile  = step.MotionProfile;

                // The lift point, the point above the target and the target itself must all be
                // reachable before the jump starts (catchable outOfReach otherwise).
                {
                    var s0 = jump.StartPos;
                    var t0 = jump.Target;
                    if (ctx.FailIfUnreachable(step, [
                            new Vector6(s0.X, s0.Y, jump.ZStart, s0.RX, s0.RY, s0.RZ),
                            new Vector6(t0.X, t0.Y, jump.ZEnd,   t0.RX, t0.RY, t0.RZ),
                            t0]) is { } failed)
                    {
                        jump.Reset();
                        return failed;
                    }
                }

                // The stop condition spans every leg: armed once here, evaluated by the
                // executor until the last leg completes (or the move is stopped).
                ctx.ArmMoveWatch(step);

                // Blended JumpL: run lift → traverse → lower as one continuous path,
                // rounding the two apex corners instead of stopping at each leg. (JumpJ's
                // traverse is a joint move, so it keeps the stepped behaviour for now; a
                // JumpL with a stop condition takes the stepped path too.)
                if (step.Type == StepType.JumpL && MotionSteps.EffectivelyBlends(step, ctx)
                    && !MoveStopConditions.HasCondition(step))
                {
                    double r = MotionSteps.EffectiveBlendRadius(step, ctx);
                    var s = jump.StartPos;
                    var t = jump.Target;
                    var apexUp   = new Vector6(s.X, s.Y, jump.ZStart, s.RX, s.RY, s.RZ);
                    var apexOver = new Vector6(t.X, t.Y, jump.ZEnd,   t.RX, t.RY, t.RZ);
                    ctx.Motion.StartContinuous(
                        new List<Vector6> { apexUp, apexOver, t },
                        new List<double> { r, r, 0 },   // round both apexes; land exactly on target
                        jump.Speed, jump.Accel, jump.Decel, jump.Profile);
                    jump.SubStep = 0;
                    ctx.AwaitMove(step, frame);
                    return StepOutcome.Yield;
                }

                jump.SubStep = 1;

                ctx.Motion.Enqueue(new RobotCommand
                {
                    CommandType = "MoveL",
                    X = jump.StartPos.X, Y = jump.StartPos.Y, Z = jump.ZStart,
                    RX = jump.StartPos.RX, RY = jump.StartPos.RY, RZ = jump.StartPos.RZ,
                    Speed = jump.Speed, Accel = jump.Accel, Decel = jump.Decel,
                    ApplySpeedOverride = true,
                    Profile = jump.Profile,
                });
                ctx.Motion.AwaitingMove = true;
                ctx.Progress.StepStarted(step);
                return StepOutcome.Yield;
            }

            if (jump.SubStep == 1)
            {
                ctx.Motion.Enqueue(new RobotCommand
                {
                    CommandType = jump.CmdType,
                    X = jump.Target.X, Y = jump.Target.Y, Z = jump.ZEnd,
                    RX = jump.Target.RX, RY = jump.Target.RY, RZ = jump.Target.RZ,
                    Speed = jump.Speed, Accel = jump.Accel, Decel = jump.Decel,
                    ApplySpeedOverride = true,
                    Profile = jump.Profile,
                });
                jump.SubStep = 2;
                ctx.Motion.AwaitingMove = true;
                return StepOutcome.Yield;
            }

            if (jump.SubStep == 2)
            {
                ctx.Motion.Enqueue(new RobotCommand
                {
                    CommandType = "MoveL",
                    X = jump.Target.X, Y = jump.Target.Y, Z = jump.Target.Z,
                    RX = jump.Target.RX, RY = jump.Target.RY, RZ = jump.Target.RZ,
                    Speed = jump.Speed, Accel = jump.Accel, Decel = jump.Decel,
                    ApplySpeedOverride = true,
                    Profile = jump.Profile,
                });
                jump.SubStep = 3;
                ctx.Motion.AwaitingMove = true;
                return StepOutcome.Yield;
            }

            // SubStep == 3: all three legs complete
            jump.SubStep = 0;
            return StepOutcome.Advance;
        }
    }

    // ── ThreadMove ────────────────────────────────────────────────────────────

    /// <summary>A ThreadMove's queued strokes between ticks.</summary>
    internal sealed class ThreadMoveState
    {
        public int                  SubStep;
        public Queue<RobotCommand>? Queue;

        public void Reset()
        {
            SubStep = 0;
            Queue   = null;
        }
    }

    internal sealed class ThreadMoveStep : IStepHandler
    {
        public static readonly ThreadMoveStep Instance = new();

        public StepOutcome Execute(ProgramStep step, StepListFrame frame, ExecutionContext ctx)
        {
            if (ctx.Motion.AwaitingMove) return StepOutcome.Yield;
            var state = ctx.ThreadMove;

            if (state.SubStep == 0)
            {
                var ev       = ctx.Eval;
                var start    = ctx.LivePosition();
                ctx.StampTrackingPlan(); // tracking: the strokes ride on the part from here
                double dist  = ev.EvalField(step, "threadDistance",  step.ThreadDistance  ?? 0);
                double pitch = ev.EvalField(step, "threadPitch",     step.ThreadPitch     ?? 1);
                bool   peck  = step.ThreadPeck ?? false;
                double peckD = ev.OptionalField(step, "threadPeckDepth", step.ThreadPeckDepth) ?? Math.Abs(dist);
                // Retract per peck: null = full retract back to the start each peck; a value
                // is a fixed partial retract (chip-break) that may sit above the start.
                double? peckUp = ev.OptionalField(step, "threadPeckRetract", step.ThreadPeckRetract);
                // How far past the start to finish on the way out (exit higher than we began).
                double exitH = Math.Abs(ev.OptionalField(step, "threadExitHeight", step.ThreadExitHeight) ?? 0);
                bool   rev   = step.ThreadReverseOut ?? true;

                if (Math.Abs(pitch) < 0.0001) pitch = 1.0;
                if (peckD <= 0) peckD = Math.Abs(dist);

                double? speed = step.Speed.HasValue ? ev.EvalField(step, "speed", step.Speed ?? 0) : null; // override applied in MoveL
                double? accel = step.Accel;
                double? decel = step.Decel;
                double  sign  = dist >= 0 ? 1.0 : -1.0;
                double  absDist = Math.Abs(dist);

                RobotCommand Move(double dZ, double dRZ) => new RobotCommand
                {
                    CommandType = "MoveL",
                    X  = start.X, Y  = start.Y, Z  = start.Z  + dZ,
                    RX = start.RX, RY = start.RY, RZ = start.RZ + dRZ,
                    Speed = speed, Accel = accel, Decel = decel,
                    ApplySpeedOverride = true,
                };

                var queue = new Queue<RobotCommand>();
                state.Queue = queue;

                // A move to a signed depth along the thread axis (measured from the start),
                // with RZ following the pitch so the helix stays consistent.
                void QueueToDepth(double depth) =>
                    queue.Enqueue(Move(sign * depth, (sign * depth / pitch) * 360.0));

                if (peck && peckD > 0)
                {
                    // Each peck advances peckD deeper, then retracts. With a retract distance
                    // set, we pull back that far (chip-break — can sit above the start); with
                    // none, we fully retract to the start before the next, deeper plunge.
                    double depth = 0;
                    while (depth < absDist - 0.0001)
                    {
                        depth = Math.Min(depth + peckD, absDist);
                        QueueToDepth(depth);                       // plunge to the new depth
                        if (depth >= absDist - 0.0001) break;      // full depth reached
                        QueueToDepth(peckUp.HasValue ? depth - peckUp.Value : 0); // retract
                    }
                }
                else
                {
                    QueueToDepth(absDist);
                }

                // Reverse out to the start, or past it by exitH so the move can end higher
                // than it began. exitH measured opposite the thread direction (i.e. "up").
                if (rev)
                    QueueToDepth(-exitH);

                state.SubStep = 1;
                ctx.Progress.StepStarted(step);
            }

            // Dispatch next queued move (or finish if queue empty)
            if (state.Queue == null || state.Queue.Count == 0)
            {
                state.Reset();
                return StepOutcome.Advance;
            }

            ctx.Motion.Enqueue(state.Queue.Dequeue());
            ctx.Motion.AwaitingMove = true;
            return StepOutcome.Yield;
        }
    }

    // ── Settings ──────────────────────────────────────────────────────────────

    internal sealed class SetSpeedStep(string speedCommand, string accelCommand) : IStepHandler
    {
        public StepOutcome Execute(ProgramStep step, StepListFrame frame, ExecutionContext ctx)
        {
            var ev = ctx.Eval;
            double? speed = ev.OptionalField(step, "speed", step.Speed);
            double? accel = ev.OptionalField(step, "accel", step.Accel);
            double? decel = ev.OptionalField(step, "decel", step.Decel);
            if (speed.HasValue)
                ctx.Motion.EnqueueSetting(new RobotCommand { CommandType = speedCommand, Speed = speed });
            if (accel.HasValue || decel.HasValue)
                ctx.Motion.EnqueueSetting(new RobotCommand { CommandType = accelCommand, Accel = accel, Decel = decel });
            return StepOutcome.Advance;
        }
    }

    internal sealed class SetBlendRadiusStep : IStepHandler
    {
        public StepOutcome Execute(ProgramStep step, StepListFrame frame, ExecutionContext ctx)
        {
            ctx.Motion.DefaultBlendRadius = Math.Max(0, ctx.Eval.EvalField(step, "blendRadius", step.BlendRadius ?? 0));
            return StepOutcome.Advance;
        }
    }

    internal sealed class SetToolStep : IStepHandler
    {
        public StepOutcome Execute(ProgramStep step, StepListFrame frame, ExecutionContext ctx)
        {
            // Resolve by stable id first (rename-proof), fall back to the stored name. Applying by
            // the resolved tool's current name keeps ApplyTool as the single apply primitive.
            var tool = ctx.Controller.toolRepo.GetById(step.ToolId);
            ctx.Controller.ApplyTool(tool?.Name ?? step.ToolName);
            return StepOutcome.Advance;
        }
    }

    // Declares one joint to be at a known value (manual homing of a single joint) — no motion.
    // The value is a literal with optional runtime expression override ("jointValue"), so an
    // external reading captured by an earlier step can drive it. Posted to the motion thread,
    // which drains control actions before queued moves, so a following move sees the new pose.
    internal sealed class SetJointPositionStep : IStepHandler
    {
        public StepOutcome Execute(ProgramStep step, StepListFrame frame, ExecutionContext ctx)
        {
            double value = ctx.Eval.EvalField(step, "jointValue", step.JointValue ?? 0);
            ctx.Controller.RequestSetJointPosition(step.JointIndex, value);
            return StepOutcome.Advance;
        }
    }

    internal sealed class SetLocalStep : IStepHandler
    {
        public StepOutcome Execute(ProgramStep step, StepListFrame frame, ExecutionContext ctx)
        {
            // No id and no name → clear the active local. Otherwise resolve by stable id first,
            // falling back to the stored name (rename-proof link).
            if (string.IsNullOrEmpty(step.LocalId) && string.IsNullOrEmpty(step.LocalName))
            {
                ctx.ActiveLocal = null;
            }
            else
            {
                var local = ctx.Locals.GetById(step.LocalId)
                    ?? (string.IsNullOrEmpty(step.LocalName) ? null : ctx.Locals.Get(step.LocalName));
                if (local is null) return ctx.Finish(ProgramStatus.Error, $"Local not found: {step.LocalName ?? step.LocalId}");
                ctx.ActiveLocal = new Vector6(local.X, local.Y, local.Z, local.RX, local.RY, local.RZ);
            }
            return StepOutcome.Advance;
        }
    }

    internal sealed class ClearLocalStep : IStepHandler
    {
        public StepOutcome Execute(ProgramStep step, StepListFrame frame, ExecutionContext ctx)
        {
            ctx.ActiveLocal = null;
            return StepOutcome.Advance;
        }
    }

    // ── RunHoming ─────────────────────────────────────────────────────────────

    internal sealed class HomingState
    {
        public bool Triggered;
        public bool StartedMoving;

        public void Reset()
        {
            Triggered     = false;
            StartedMoving = false;
        }
    }

    internal sealed class RunHomingStep : IStepHandler
    {
        public StepOutcome Execute(ProgramStep step, StepListFrame frame, ExecutionContext ctx)
        {
            var homing = ctx.Homing;
            if (!homing.Triggered)
            {
                ctx.Controller.TriggerHoming();
                homing.Triggered = true;
                return StepOutcome.Yield;
            }
            // Wait for homing to start, then wait for it to finish
            if (ctx.Controller.HomingState == "WaitingForStart")
            {
                // Either homing completed or hasn't started yet. Only advance after the
                // state has been seen leaving WaitingForStart at least once.
                if (homing.StartedMoving)
                {
                    homing.Reset();
                    return StepOutcome.Advance;
                }
                // else: still waiting for homing state machine to pick up the trigger
            }
            else
            {
                homing.StartedMoving = true;
            }
            return StepOutcome.Yield;
        }
    }
}
