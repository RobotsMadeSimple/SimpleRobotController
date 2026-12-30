using Controller.RobotControl.MotionProfilers;
using Controller.RobotControl.Robots;

namespace Controller.RobotControl
{
    // Motion profiles (trapezoid / S-curve), the joint-target move (MoveJoints) and the pre-move
    // reach checks behind reachable() / jointsOf() / poseOf(). Homing and jogging never come
    // through here: they keep their own (trapezoid) profilers, untouched.
    internal partial class RobotController
    {
        /// <summary>
        /// The speed profile for one move: the move's own <paramref name="moveProfile"/>
        /// ("trapezoid" | "scurve") when set, else the robot config's <c>motionProfile</c>.
        /// Anything unrecognised reads as the trapezoid, the classic behaviour.
        /// </summary>
        internal MotionProfileSettings ResolveProfile(string? moveProfile)
        {
            var c = _config;
            var kind = MotionProfileSettings.ParseKind(moveProfile)
                       ?? MotionProfileSettings.ParseKind(c.MotionProfile)
                       ?? MotionProfileKind.Trapezoid;
            return kind == MotionProfileKind.SCurve
                ? new MotionProfileSettings(MotionProfileKind.SCurve, c.ScurveSmoothness, c.ScurveJerk is > 0 ? c.ScurveJerk : null)
                : MotionProfileSettings.Trapezoid;
        }

        /// <summary>The joint windows the motion thread enforces, or null while joint limits are off.</summary>
        internal (double lo, double hi)[]? ActiveJointLimits => _config.JointLimitsEnabled ? JointLimitWindows() : null;

        /// <summary>The joints' display names for the robot type: J1…J4 (ASTRO) or X, Y, Z, RZ (CNC).</summary>
        internal IReadOnlyList<string> JointNames => _config.RobotType == RobotTypes.Cnc4Axis ? CncJointNames : AstroJointNames;

        /// <summary>Can the robot put <paramref name="tool"/> at the world-frame <paramref name="worldTarget"/>?
        /// The real IK plus the enforced joint windows — nothing moves.</summary>
        internal ReachResult CheckReach(Vector6 worldTarget, Vector6 tool) =>
            Reachability.Check(_kinematics, worldTarget, tool, ActiveJointLimits, JointNames);

        /// <summary>Is the joint target inside the enforced joint windows?</summary>
        internal ReachResult CheckJointTarget(Vector6 joints) =>
            Reachability.CheckJoints(joints, ActiveJointLimits, JointNames);

        /// <summary>The world TCP pose of a joint vector with <paramref name="tool"/> (forward kinematics, no motion).</summary>
        internal Vector6 PoseOfJoints(Vector6 joints, Vector6 tool) => _kinematics.ForwardFromJoints(joints, tool);

        /// <summary>The live joint position (X = J1, Y = J2, Z = J3, RZ = J4) — the joint readouts.</summary>
        internal Vector6 LiveJoints
        {
            get
            {
                var (j1, j2, j3, j4) = _kinematics.GetJointAngles();
                return new Vector6(j1, j2, j3, 0, 0, j4);
            }
        }

        // ── Joint 4 as an axis of its own ────────────────────────────────────────────

        private volatile int  _joint4Program; // what the running G-code step asked for: 0 the configuration, 1 an axis of its own, 2 the tool
        private volatile bool _joint4Separate;   // what is in use

        /// <summary>Joint 4 drives something other than the tool now, from the configuration or for the running G-code step.</summary>
        internal bool Joint4Separate => _joint4Separate;

        private bool WantsJoint4Separate => _joint4Program switch { 1 => true, 2 => false, _ => _config.Joint4Separate };

        /// <summary>A change is waiting for the robot to stand still. No program step may start until then.</summary>
        internal bool Joint4Changing => WantsJoint4Separate != _joint4Separate;

        /// <summary>Whether joint 4 is an axis of its own while a G-code step runs; null goes back to the configuration.</summary>
        internal void UseJoint4(bool? separate) => _joint4Program = separate switch { true => 1, false => 2, null => 0 };

        // Motion thread. Nothing moves; only what RZ means changes.
        internal void ApplyJoint4Use()
        {
            bool separate = WantsJoint4Separate;
            if (separate == _joint4Separate || IsMoving || _homing.IsActive) return;
            _joint4Separate = separate;
            if (_kinematics is not Robots.ASTRO.ASTROKinematics astro) return; // a CNC's RZ is on its own already
            astro.J4Separate = separate;
            CurrentPosition = TargetPosition = astro.ForwardFromJoints(CurrentJointTargets, CurrentTool);
        }

        /// <summary>The kinematics and the position as they are with joint 4 as an axis of its own, or turning the tool. For
        /// checking a program that uses it differently from now.</summary>
        internal (IRobotKinematics Kinematics, Vector6 Live) WithJoint4(bool separate)
        {
            if (separate == _joint4Separate || _kinematics is not Robots.ASTRO.ASTROKinematics astro) return (_kinematics, GetCurrentPosition());
            var other = astro.With(j4Separate: separate);
            return (other, other.ForwardFromJoints(CurrentJointTargets, CurrentTool));
        }

        // The tool's angle in robot coordinates: RZ, or the arm's own when joint 4 drives something else.
        private double ToolYaw(Vector6 pose) =>
            _config.RobotType == RobotTypes.Cnc4Axis ? 0 : -_kinematics.InverseKinematics(pose, CurrentTool).X;

        /// <summary><see cref="ApplyToolOffset"/>, along the way the tool really points.</summary>
        internal Vector6 OffsetByTool(Vector6 pose, Vector6 offset) => WithToolYaw(pose, p => ApplyToolOffset(p, offset));

        private Vector6 ToolJogStep(Vector6 pose) => WithToolYaw(pose, toolJoggingMotionProfiler.Update);

        private Vector6 WithToolYaw(Vector6 pose, Func<Vector6, Vector6> move)
        {
            if (!_joint4Separate) return move(pose);
            double yaw = ToolYaw(pose);
            var p = move(new Vector6(pose.X, pose.Y, pose.Z, pose.RX, pose.RY, yaw));
            return new Vector6(p.X, p.Y, p.Z, p.RX, p.RY, pose.RZ + (p.RZ - yaw));
        }

        // ── A move that drives an auxiliary axis too ───────────────────────────

        /// <summary>What A drives in G-code: a program's own choice (<see cref="ProgramStep.GcodeAxis"/>), else
        /// the configuration.</summary>
        internal Gcode.GcodeRotary GcodeRotary(string? choice = null, string? deviceId = null, int? axisIndex = null)
        {
            var c = _config;
            if (string.IsNullOrEmpty(choice) || choice == "default")
            {
                (deviceId, axisIndex) = (c.GcodeAxisDeviceId, c.GcodeAxisIndex);
                choice = !string.IsNullOrEmpty(deviceId) ? "aux" : c.Joint4Separate ? "joint4" : "tool";
            }
            if (choice == "tool")   return Gcode.GcodeRotary.Tool;
            if (choice == "joint4") return new Gcode.GcodeRotary { Kind = Gcode.GcodeRotaryKind.Joint4 };
            if (choice != "aux")
                return new Gcode.GcodeRotary { Kind = Gcode.GcodeRotaryKind.AuxAxis, Problem = $"Unknown A axis '{choice}' (default, tool, joint4 or aux)" };

            string id = deviceId ?? "";
            int axis  = axisIndex ?? 0;
            var device = AuxAxisManager.GetDevice(id);
            var cfg    = AuxAxisManager.GetAxisConfig(id, axis);
            double spu = cfg?.StepsPerUnit() ?? 0;
            // The tracked position counts motor steps, so an inverted axis counts down as it goes forwards.
            double sign = cfg?.InvertDirection == true ? -1 : 1;
            return new Gcode.GcodeRotary
            {
                Kind = Gcode.GcodeRotaryKind.AuxAxis, DeviceId = id, Axis = axis, Linear = cfg?.AxisType == AuxAxis.AuxAxisType.Linear,
                MaxSpeed = c.GcodeAxisMaxSpeed, Accel = c.GcodeAxisAccel,
                Angle = () => spu > 0 ? sign * AuxAxisManager.GetPosition(id, axis) / spu : 0,
                Problem = device == null || cfg == null ? "The auxiliary axis chosen for A does not exist. Choose it again"
                        : spu <= 0 ? "The auxiliary axis chosen for A has no type yet. Set it to Rotary or Linear, with its steps and gearing"
                        // With no hardware at all it is simulated, like the robot.
                        : stb.connected && !device.Connected ? "The auxiliary axis chosen for A is not connected"
                        : null,
            };
        }

        private volatile string? _turnDevice; // the board driving an axis for the move in progress

        private bool TurnMoving => _turnDevice is { } id && AuxAxisManager.IsDeviceMoving(id);

        private void StopTurn()
        {
            if (_turnDevice is not { } id) return;
            _turnDevice = null;
            try { AuxAxisManager.StopAll(id); }
            catch (Exception ex) { Console.WriteLine($"[Motion] Auxiliary axis not stopped: {ex.Message}"); }
        }

        /// <summary>
        /// A straight move and an auxiliary axis, started together and with matched speeds and ramps so
        /// they finish together. The two run on separate boards, so they agree to within a few
        /// milliseconds, not exactly. The move is over when both have stopped.
        /// </summary>
        private void MoveAndTurn(Vector6 target, RobotCommand cmd, Gcode.AxisTurn turn)
        {
            if (IsMoving || _faulted) return;
            _turnDevice = null;
            var cfg = AuxAxisManager.GetAxisConfig(turn.DeviceId, turn.Axis);
            double spu = cfg?.StepsPerUnit() ?? 0;
            if (cfg == null || spu <= 0) { LatchMotionError("The auxiliary axis for A is no longer set up"); return; }

            double sign  = cfg.InvertDirection ? -1 : 1;
            long   steps = (long)Math.Round(turn.Degrees * spu - sign * AuxAxisManager.GetPosition(turn.DeviceId, turn.Axis));
            double speed = (cmd.Speed ?? SpeedS) * (cmd.ApplySpeedOverride ? SpeedOverrideFactor * ProgramSpeedFactor(cmd.SpeedFactor) : 1.0);
            var plan = turn.Plan((target - CurrentPosition).Length(), steps / spu, speed, cmd.Accel ?? AccelS, cmd.Decel ?? DecelS);

            if (steps != 0)
                StartAuxMove(turn.DeviceId, turn.Axis, steps, plan.AxisSpeed * spu, plan.AxisAccel * spu, plan.AxisDecel * spu);
            // The same shape of ramp as the axis's board makes, whatever the robot's own profile is.
            if (plan.RobotSpeed > 1e-9)
                MoveL(target, plan.RobotSpeed, plan.RobotAccel, plan.RobotDecel, null, profile: MotionProfileSettings.TrapezoidName);
            if (steps != 0) _turnDevice = turn.DeviceId; // last: from here on the robot counts as moving
        }

        /// <summary>
        /// A joint-interpolated move straight to a joint target (MoveJoints / MoveAbsJ): X = J1,
        /// Y = J2, Z = J3, RZ = J4 — degrees or mm per joint (CNC: the axes). Same speed, override
        /// and fault rules as <see cref="MoveJ"/>; the joint-limit clamp still guards every tick.
        /// </summary>
        public void MoveJoints(Vector6 targetJoints, double? Speed, double? Accel, double? Decel,
                               bool applyOverride = false, double programFactor = 1.0, string? profile = null)
        {
            if (IsMoving)
                return;
            if (_faulted)  // no automatic moves while a joint-limit fault is latched
                return;

            double jointSpeed = (Speed ?? this.SpeedJ) * (applyOverride ? SpeedOverrideFactor * ProgramSpeedFactor(programFactor) : 1.0);
            double jointAccel = Accel ?? this.AccelJ;
            double jointDecel = Decel ?? this.DecelJ;

            this.TargetJoints   = new Vector6(targetJoints.X, targetJoints.Y, targetJoints.Z, 0, 0, targetJoints.RZ);
            this.TargetPosition = _kinematics.ForwardFromJoints(this.TargetJoints, this.CurrentTool);

            jointMotionProfiler = new(CurrentJointTargets, this.TargetJoints, jointSpeed, jointAccel, jointDecel, ResolveProfile(profile));
        }
    }
}
