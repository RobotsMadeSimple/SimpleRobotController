using System.Text.Json;

namespace Controller.RobotControl.Commands;

/// <summary>Robot configuration, speed override and joint-limit bypass.</summary>
internal sealed class ConfigCommands
{
    private readonly RobotController _robot;

    public ConfigCommands(RobotController robot) => _robot = robot;

    public void Register(CommandDispatcher d)
    {
        d.Add("GetRobotConfig",   GetRobotConfig);
        d.Add("SetRobotConfig",   SetRobotConfig);
        d.Add("ResetRobotConfig", ResetRobotConfig);
        d.Add("SetSpeedOverride", SetSpeedOverride);
        d.Add("SetLimitBypass",   SetLimitBypass);
    }

    private object? GetRobotConfig(CommandMessage msg) => BuildConfigResponse(_robot.Config);

    private static object BuildConfigResponse(RobotConfig c)
    {
        return new
        {
            robotType                 = c.RobotType,
            motionDriver              = c.MotionDriver,
            homingSpeed               = c.HomingSpeed,
            homingSlowSpeed           = c.HomingSlowSpeed,
            homingBackoffMm           = c.HomingBackoffMm,
            j1HomeOffsetDeg           = c.J1HomeOffsetDeg,
            verticalHomePosition      = c.VerticalHomePosition,
            horizontalHomePosition    = c.HorizontalHomePosition,
            verticalHomingDirection   = c.VerticalHomingDirection,
            horizontalHomingDirection = c.HorizontalHomingDirection,
            j1HomingDirection         = c.J1HomingDirection,
            j4HomeOffsetDeg           = c.J4HomeOffsetDeg,
            m1Direction               = c.M1Direction,
            m2Direction               = c.M2Direction,
            m3Direction               = c.M3Direction,
            m4Direction               = c.M4Direction,
            enableIoDevices           = c.EnableIoDevices,
            enableRelayCard           = c.EnableRelayCard,
            enableAuxAxis             = c.EnableAuxAxis,
            enableCameras             = c.EnableCameras,
            jogSlowSpeed              = c.JogSlowSpeed,
            jogNormalSpeed            = c.JogNormalSpeed,
            jogFastSpeed              = c.JogFastSpeed,
            astroStepsPerRevM1        = c.AstroStepsPerRevM1,
            astroStepsPerRevM2        = c.AstroStepsPerRevM2,
            astroStepsPerRevM3        = c.AstroStepsPerRevM3,
            astroStepsPerRevM4        = c.AstroStepsPerRevM4,
            astroGearRatioM1          = c.AstroGearRatioM1,
            astroGearRatioM2          = c.AstroGearRatioM2,
            astroGearRatioM3          = c.AstroGearRatioM3,
            astroGearRatioM4          = c.AstroGearRatioM4,
            astroJoint1GearRatio      = c.AstroJoint1GearRatio,
            joint4Separate           = c.Joint4Separate,
            astroJoint4GearRatio      = c.AstroJoint4GearRatio,
            astroCoreXyPulleyPcdMm    = c.AstroCoreXyPulleyPcdMm,
            astroVerticalTravelMm     = c.AstroVerticalTravelMm,
            astroRadialTravelMm       = c.AstroRadialTravelMm,
            activeCellId              = c.ActiveCellId,
            cncStepsPerRevX          = c.CncStepsPerRevX,
            cncStepsPerRevY           = c.CncStepsPerRevY,
            cncStepsPerRevZ           = c.CncStepsPerRevZ,
            cncStepsPerRevRZ          = c.CncStepsPerRevRZ,
            cncMmPerRevX              = c.CncMmPerRevX,
            cncMmPerRevY              = c.CncMmPerRevY,
            cncMmPerRevZ              = c.CncMmPerRevZ,
            cncDegPerRevRZ            = c.CncDegPerRevRZ,
            cncXHomePosition          = c.CncXHomePosition,
            cncYHomePosition          = c.CncYHomePosition,
            cncZHomePosition          = c.CncZHomePosition,
            cncRzHomePosition         = c.CncRzHomePosition,
            cncXHomingDirection       = c.CncXHomingDirection,
            cncYHomingDirection       = c.CncYHomingDirection,
            cncZHomingDirection       = c.CncZHomingDirection,
            gcodeSpindleOutputType    = c.GcodeSpindleOutputType,
            gcodeSpindleOutputPin     = c.GcodeSpindleOutputPin,
            gcodeCoolantOutputType    = c.GcodeCoolantOutputType,
            gcodeCoolantOutputPin     = c.GcodeCoolantOutputPin,
            gcodeAxisDeviceId         = c.GcodeAxisDeviceId,
            gcodeAxisIndex            = c.GcodeAxisIndex,
            gcodeAxisMaxSpeed         = c.GcodeAxisMaxSpeed,
            gcodeAxisAccel            = c.GcodeAxisAccel,
            gcodeRapidSpeed           = c.GcodeRapidSpeed,
            gcodeDefaultFeed          = c.GcodeDefaultFeed,
            gcodeArcToleranceMm       = c.GcodeArcToleranceMm,
            gcodeStreamTcpPort        = c.GcodeStreamTcpPort,
            gcodeStreamTcpEnabled     = c.GcodeStreamTcpEnabled,
            jointLimitsEnabled        = c.JointLimitsEnabled,
            joint1Min                 = c.Joint1Min,
            joint1Max                 = c.Joint1Max,
            joint2Min                 = c.Joint2Min,
            joint2Max                 = c.Joint2Max,
            joint3Min                 = c.Joint3Min,
            joint3Max                 = c.Joint3Max,
            joint4Min                 = c.Joint4Min,
            joint4Max                 = c.Joint4Max,
            motionProfile             = c.MotionProfile,
            scurveSmoothness          = c.ScurveSmoothness,
            scurveJerk                = c.ScurveJerk,
        };
    }

    private object? SetRobotConfig(CommandMessage msg)
    {
        var p = CommandJson.LoadParams<SetRobotConfigParams>(msg);
        var c = _robot.Config;

        // Swapping the kinematics model mid-motion or mid-homing would
        // reinterpret live joint targets under a different model.
        if (p.RobotType != null && p.RobotType != c.RobotType
            && (_robot.IsMoving || _robot.MotionBusy || _robot.HomingRequestedOrActive))
        {
            return new { ok = false, error = "Cannot change robot type while the robot is moving or homing." };
        }

        if (p.Joint4Separate is { } separate && separate != c.Joint4Separate
            && (_robot.IsMoving || _robot.MotionBusy || _robot.HomingRequestedOrActive || _robot.ProgramRunning || _robot.GcodeStreamActive))
            return new { ok = false, error = "Stop the robot before changing what joint 4 drives." };
        if (p.GcodeAxisMaxSpeed is <= 0 || p.GcodeAxisAccel is <= 0)
            return new { ok = false, error = "The A axis needs a speed and an acceleration above 0." };

        // activeCellId: present = authoritative (null/"" clears); it must name a stored package.
        // Checked before anything is applied so a bad id rejects the whole patch.
        bool activeCellPresent = false;
        string? activeCellId   = null;
        if (msg.Params is { ValueKind: JsonValueKind.Object } rawActive && rawActive.TryGetProperty("activeCellId", out var acEl))
        {
            activeCellPresent = true;
            activeCellId = acEl.ValueKind == JsonValueKind.String ? acEl.GetString() : null;
            if (string.IsNullOrEmpty(activeCellId)) activeCellId = null;
            if (activeCellId != null && _robot.Cells?.Exists(activeCellId) != true)
                return new { ok = false, error = $"No cell package '{activeCellId}'." };
        }
        string? prevRobotType = c.RobotType;

        // Driver board: saved now, used from the next controller start (its threads own the hardware).
        if (p.MotionDriver != null && !Controllers.MotionDrivers.IsKnown(p.MotionDriver))
            return new { ok = false, error = $"Unknown motionDriver '{p.MotionDriver}' (STB4100 or SerialStepper)." };
        if (p.MotionDriver != null) c.MotionDriver = p.MotionDriver;

        // Motion profile: "trapezoid" | "scurve" — anything else rejects the patch up front.
        var profileKind = p.MotionProfile != null ? MotionProfilers.MotionProfileSettings.ParseKind(p.MotionProfile) : null;
        if (p.MotionProfile != null && profileKind == null)
            return new { ok = false, error = $"Unknown motionProfile '{p.MotionProfile}' (trapezoid or scurve)." };

        // Kinematics / motor-direction reinit runs on the motion thread (it
        // swaps the kinematics and reconfigures the STB motors it drives).
        bool motorDirectionsChanged = false;
        bool kinematicsChanged      = false;
        if (p.HomingSpeed.HasValue)              c.HomingSpeed               = p.HomingSpeed.Value;
        if (p.HomingSlowSpeed.HasValue)           c.HomingSlowSpeed           = p.HomingSlowSpeed.Value;
        if (p.HomingBackoffMm.HasValue)           c.HomingBackoffMm           = p.HomingBackoffMm.Value;
        if (p.J1HomeOffsetDeg.HasValue)           c.J1HomeOffsetDeg           = p.J1HomeOffsetDeg.Value;
        if (p.VerticalHomePosition.HasValue)      c.VerticalHomePosition      = p.VerticalHomePosition.Value;
        if (p.HorizontalHomePosition.HasValue)    c.HorizontalHomePosition    = p.HorizontalHomePosition.Value;
        if (p.VerticalHomingDirection.HasValue)   c.VerticalHomingDirection   = p.VerticalHomingDirection.Value;
        if (p.HorizontalHomingDirection.HasValue) c.HorizontalHomingDirection = p.HorizontalHomingDirection.Value;
        if (p.J1HomingDirection.HasValue)         c.J1HomingDirection         = p.J1HomingDirection.Value;
        if (p.J4HomeOffsetDeg.HasValue)           c.J4HomeOffsetDeg           = p.J4HomeOffsetDeg.Value;
        if (p.M1Direction.HasValue)               { c.M1Direction             = p.M1Direction.Value;   motorDirectionsChanged = true; }
        if (p.M2Direction.HasValue)               { c.M2Direction             = p.M2Direction.Value;   motorDirectionsChanged = true; }
        if (p.M3Direction.HasValue)               { c.M3Direction             = p.M3Direction.Value;   motorDirectionsChanged = true; }
        if (p.M4Direction.HasValue)               { c.M4Direction             = p.M4Direction.Value;   motorDirectionsChanged = true; }
        if (p.EnableIoDevices.HasValue)           c.EnableIoDevices           = p.EnableIoDevices.Value;
        if (p.EnableRelayCard.HasValue)           c.EnableRelayCard           = p.EnableRelayCard.Value;
        if (p.EnableAuxAxis.HasValue)             c.EnableAuxAxis             = p.EnableAuxAxis.Value;
        if (p.EnableCameras.HasValue)             c.EnableCameras             = p.EnableCameras.Value;
        if (p.JogSlowSpeed.HasValue)              c.JogSlowSpeed              = p.JogSlowSpeed.Value;
        if (p.JogNormalSpeed.HasValue)            c.JogNormalSpeed            = p.JogNormalSpeed.Value;
        if (p.JogFastSpeed.HasValue)              c.JogFastSpeed              = p.JogFastSpeed.Value;
        if (p.RobotType != null)
        {
            // A new type starts from that robot's own gearing/steps/lengths (fields later in this
            // same patch still override them).
            if (!string.Equals(p.RobotType, c.RobotType, StringComparison.Ordinal))
                RobotPresets.ApplyMotorSetup(c, p.RobotType, build: true);
            c.RobotType = p.RobotType;
            kinematicsChanged = true;
        }
        bool astroMotorConfigChanged = false;
        if (p.AstroStepsPerRevM1.HasValue) { c.AstroStepsPerRevM1 = p.AstroStepsPerRevM1.Value; astroMotorConfigChanged = true; }
        if (p.AstroStepsPerRevM2.HasValue) { c.AstroStepsPerRevM2 = p.AstroStepsPerRevM2.Value; astroMotorConfigChanged = true; }
        if (p.AstroStepsPerRevM3.HasValue) { c.AstroStepsPerRevM3 = p.AstroStepsPerRevM3.Value; astroMotorConfigChanged = true; }
        if (p.AstroStepsPerRevM4.HasValue) { c.AstroStepsPerRevM4 = p.AstroStepsPerRevM4.Value; astroMotorConfigChanged = true; }
        if (p.AstroGearRatioM1.HasValue)   { c.AstroGearRatioM1   = p.AstroGearRatioM1.Value;   astroMotorConfigChanged = true; }
        if (p.AstroGearRatioM2.HasValue)   { c.AstroGearRatioM2   = p.AstroGearRatioM2.Value;   astroMotorConfigChanged = true; }
        if (p.AstroGearRatioM3.HasValue)   { c.AstroGearRatioM3   = p.AstroGearRatioM3.Value;   astroMotorConfigChanged = true; }
        if (p.AstroGearRatioM4.HasValue)   { c.AstroGearRatioM4   = p.AstroGearRatioM4.Value;   astroMotorConfigChanged = true; }
        if (p.AstroJoint1GearRatio.HasValue)   { c.AstroJoint1GearRatio   = p.AstroJoint1GearRatio.Value;   astroMotorConfigChanged = true; }
        if (p.AstroJoint4GearRatio.HasValue)   { c.AstroJoint4GearRatio   = p.AstroJoint4GearRatio.Value;   astroMotorConfigChanged = true; }
        if (p.AstroCoreXyPulleyPcdMm.HasValue) { c.AstroCoreXyPulleyPcdMm = p.AstroCoreXyPulleyPcdMm.Value; astroMotorConfigChanged = true; }
        if (astroMotorConfigChanged)       kinematicsChanged = true;
        bool cncMotorConfigChanged = false;
        if (p.CncStepsPerRevX.HasValue)  { c.CncStepsPerRevX  = p.CncStepsPerRevX.Value;  cncMotorConfigChanged = true; }
        if (p.CncStepsPerRevY.HasValue)  { c.CncStepsPerRevY  = p.CncStepsPerRevY.Value;  cncMotorConfigChanged = true; }
        if (p.CncStepsPerRevZ.HasValue)  { c.CncStepsPerRevZ  = p.CncStepsPerRevZ.Value;  cncMotorConfigChanged = true; }
        if (p.CncStepsPerRevRZ.HasValue) { c.CncStepsPerRevRZ = p.CncStepsPerRevRZ.Value; cncMotorConfigChanged = true; }
        if (p.CncMmPerRevX.HasValue)     { c.CncMmPerRevX     = p.CncMmPerRevX.Value;     cncMotorConfigChanged = true; }
        if (p.CncMmPerRevY.HasValue)     { c.CncMmPerRevY     = p.CncMmPerRevY.Value;     cncMotorConfigChanged = true; }
        if (p.CncMmPerRevZ.HasValue)     { c.CncMmPerRevZ     = p.CncMmPerRevZ.Value;     cncMotorConfigChanged = true; }
        if (p.CncDegPerRevRZ.HasValue)   { c.CncDegPerRevRZ   = p.CncDegPerRevRZ.Value;   cncMotorConfigChanged = true; }
        if (cncMotorConfigChanged)        kinematicsChanged = true;
        if (p.CncXHomePosition.HasValue)          c.CncXHomePosition          = p.CncXHomePosition.Value;
        if (p.CncYHomePosition.HasValue)          c.CncYHomePosition          = p.CncYHomePosition.Value;
        if (p.CncZHomePosition.HasValue)          c.CncZHomePosition          = p.CncZHomePosition.Value;
        if (p.CncRzHomePosition.HasValue)         c.CncRzHomePosition         = p.CncRzHomePosition.Value;
        if (p.CncXHomingDirection.HasValue)       c.CncXHomingDirection       = p.CncXHomingDirection.Value;
        if (p.CncYHomingDirection.HasValue)       c.CncYHomingDirection       = p.CncYHomingDirection.Value;
        if (p.CncZHomingDirection.HasValue)       c.CncZHomingDirection       = p.CncZHomingDirection.Value;
        if (p.GcodeSpindleOutputType != null)     c.GcodeSpindleOutputType    = p.GcodeSpindleOutputType;
        if (p.GcodeSpindleOutputPin.HasValue)     c.GcodeSpindleOutputPin     = p.GcodeSpindleOutputPin.Value;
        if (p.GcodeCoolantOutputType != null)     c.GcodeCoolantOutputType    = p.GcodeCoolantOutputType;
        if (p.GcodeCoolantOutputPin.HasValue)     c.GcodeCoolantOutputPin     = p.GcodeCoolantOutputPin.Value;
        if (p.GcodeAxisDeviceId != null)          c.GcodeAxisDeviceId         = p.GcodeAxisDeviceId;
        if (p.GcodeAxisIndex.HasValue)            c.GcodeAxisIndex            = p.GcodeAxisIndex.Value;
        if (p.GcodeAxisMaxSpeed.HasValue)         c.GcodeAxisMaxSpeed         = p.GcodeAxisMaxSpeed.Value;
        if (p.GcodeAxisAccel.HasValue)            c.GcodeAxisAccel            = p.GcodeAxisAccel.Value;
        if (p.GcodeRapidSpeed.HasValue)           c.GcodeRapidSpeed           = p.GcodeRapidSpeed.Value;
        if (p.GcodeDefaultFeed.HasValue)          c.GcodeDefaultFeed          = p.GcodeDefaultFeed.Value;
        if (p.GcodeArcToleranceMm.HasValue)       c.GcodeArcToleranceMm       = p.GcodeArcToleranceMm.Value;
        if (p.GcodeStreamTcpPort.HasValue)        c.GcodeStreamTcpPort        = p.GcodeStreamTcpPort.Value;
        if (p.GcodeStreamTcpEnabled.HasValue)     c.GcodeStreamTcpEnabled     = p.GcodeStreamTcpEnabled.Value;
        if (p.JointLimitsEnabled.HasValue)        c.JointLimitsEnabled        = p.JointLimitsEnabled.Value;
        // Joint-limit bounds: a property present in the patch is
        // authoritative, INCLUDING an explicit null which clears the
        // bound (so it is no longer enforced). Absent means unchanged —
        // so we read the raw params rather than the HasValue pattern,
        // which cannot tell "sent null" from "not sent".
        if (msg.Params is { } rawCfg)
        {
            void ApplyLimit(string name, Action<double?> set)
            {
                if (rawCfg.TryGetProperty(name, out var el))
                    set(el.ValueKind == JsonValueKind.Null ? (double?)null : el.GetDouble());
            }
            ApplyLimit("joint1Min", v => c.Joint1Min = v);
            ApplyLimit("joint1Max", v => c.Joint1Max = v);
            ApplyLimit("joint2Min", v => c.Joint2Min = v);
            ApplyLimit("joint2Max", v => c.Joint2Max = v);
            ApplyLimit("joint3Min", v => c.Joint3Min = v);
            ApplyLimit("joint3Max", v => c.Joint3Max = v);
            ApplyLimit("joint4Min", v => c.Joint4Min = v);
            ApplyLimit("joint4Max", v => c.Joint4Max = v);
            // Same present-is-authoritative rule: null (or ≤ 0) = derive the jerk from the smoothness.
            ApplyLimit("scurveJerk", v => c.ScurveJerk = v is > 0 ? v : null);
        }
        if (profileKind is { } kind)
            c.MotionProfile = kind == MotionProfilers.MotionProfileKind.SCurve
                ? MotionProfilers.MotionProfileSettings.SCurveName : MotionProfilers.MotionProfileSettings.TrapezoidName;
        if (p.ScurveSmoothness is { } smooth && double.IsFinite(smooth))
            c.ScurveSmoothness = Math.Clamp(smooth, 1, 100);
        // Cell viewer: build lengths + active package. These never touch kinematics; any change
        // (and a robot-type switch, which swaps the built-in robot) bumps lastCellUpdate.
        bool cellChanged = !string.Equals(prevRobotType, c.RobotType, StringComparison.Ordinal);
        if (p.AstroVerticalTravelMm is { } vt && vt != c.AstroVerticalTravelMm) { c.AstroVerticalTravelMm = vt; cellChanged = true; }
        if (p.AstroRadialTravelMm   is { } rt && rt != c.AstroRadialTravelMm)   { c.AstroRadialTravelMm   = rt; cellChanged = true; }
        if (activeCellPresent && !string.Equals(c.ActiveCellId, activeCellId, StringComparison.Ordinal))
        {
            c.ActiveCellId = activeCellId;
            cellChanged = true;
        }
        if (p.Joint4Separate is { } own) c.Joint4Separate = own; // the motion thread picks it up
        if (motorDirectionsChanged || kinematicsChanged)
            _robot.ReapplyConfigOnMotionThread(motorDirectionsChanged, kinematicsChanged);
        RobotConfigService.Save(c);
        if (cellChanged) _robot.Cells?.Touch();
        return null;
    }

    /// <summary>Resets configuration to defaults. section="motorSetup" resets only the
    /// steps/rev + gear ratios (both ASTRO and CNC); otherwise resets all motion/tuning
    /// settings while preserving robot type and device/topology toggles. Returns the
    /// resulting config so the client can refresh without a second round-trip.</summary>
    private object? ResetRobotConfig(CommandMessage msg)
    {
        var p = CommandJson.LoadParams<ResetRobotConfigParams>(msg);
        var c = _robot.Config;
        var d = new RobotConfig();

        if (string.Equals(p.Section, "motorSetup", System.StringComparison.OrdinalIgnoreCase))
        {
            // ASTRO steps/gear
            c.AstroStepsPerRevM1 = d.AstroStepsPerRevM1;
            c.AstroStepsPerRevM2 = d.AstroStepsPerRevM2;
            c.AstroStepsPerRevM3 = d.AstroStepsPerRevM3;
            c.AstroStepsPerRevM4 = d.AstroStepsPerRevM4;
            c.AstroGearRatioM1   = d.AstroGearRatioM1;
            c.AstroGearRatioM2   = d.AstroGearRatioM2;
            c.AstroGearRatioM3   = d.AstroGearRatioM3;
            c.AstroGearRatioM4   = d.AstroGearRatioM4;
            // ASTRO joint gearing
            c.AstroJoint1GearRatio   = d.AstroJoint1GearRatio;
            c.AstroJoint4GearRatio   = d.AstroJoint4GearRatio;
            c.AstroCoreXyPulleyPcdMm = d.AstroCoreXyPulleyPcdMm;
            // CNC steps/travel
            c.CncStepsPerRevX  = d.CncStepsPerRevX;
            c.CncStepsPerRevY  = d.CncStepsPerRevY;
            c.CncStepsPerRevZ  = d.CncStepsPerRevZ;
            c.CncStepsPerRevRZ = d.CncStepsPerRevRZ;
            c.CncMmPerRevX     = d.CncMmPerRevX;
            c.CncMmPerRevY     = d.CncMmPerRevY;
            c.CncMmPerRevZ     = d.CncMmPerRevZ;
            c.CncDegPerRevRZ   = d.CncDegPerRevRZ;
            // The ASTRO family's defaults depend on which robot it is (ASTRO vs ASTRO Mini).
            RobotPresets.ApplyMotorSetup(c, c.RobotType, build: false);

            _robot.ReapplyConfigOnMotionThread(false, true);
            RobotConfigService.Save(c);
            return BuildConfigResponse(c);
        }

        // Full reset would reinterpret live motion under fresh params — guard it like a type change.
        if (_robot.IsMoving || _robot.MotionBusy || _robot.HomingRequestedOrActive)
            return new { ok = false, error = "Cannot reset configuration while the robot is moving or homing." };

        // Preserve robot type + device/topology toggles; reset everything else to defaults.
        d.RobotType       = c.RobotType;
        d.MotionDriver    = c.MotionDriver;   // hardware wiring, not tuning
        d.Joint4Separate   = c.Joint4Separate;   // what the motors are bolted to, not tuning
        d.GcodeAxisDeviceId = c.GcodeAxisDeviceId;
        d.GcodeAxisIndex    = c.GcodeAxisIndex;
        d.EnableMdns     = c.EnableMdns;
        d.Port            = c.Port;           // network setup, not tuning
        d.EnableIoDevices = c.EnableIoDevices;
        d.EnableRelayCard = c.EnableRelayCard;
        d.EnableAuxAxis   = c.EnableAuxAxis;
        d.EnableCameras   = c.EnableCameras;
        // The robot's physical build lengths and its active cell package are not tuning.
        d.AstroVerticalTravelMm = c.AstroVerticalTravelMm;
        d.AstroRadialTravelMm   = c.AstroRadialTravelMm;
        d.ActiveCellId          = c.ActiveCellId;
        // The e-stop input is safety wiring, not tuning — a settings reset never turns it off.
        d.Estop                 = c.Estop;
        // Motor setup defaults follow the robot (an ASTRO Mini is not reset to ASTRO gearing).
        RobotPresets.ApplyMotorSetup(d, d.RobotType, build: false);

        _robot.ResetConfigOnMotionThread(d);
        RobotConfigService.Save(d);
        return BuildConfigResponse(d);
    }

    private void SetSpeedOverride(CommandMessage msg)
    {
        var p = CommandJson.LoadParams<SetSpeedOverrideParams>(msg);
        _robot.SpeedOverrideFactor = Math.Clamp(p.Percent / 100.0,
            RobotController.MinSpeedOverrideFactor, RobotController.MaxSpeedOverrideFactor);
    }

    private void SetLimitBypass(CommandMessage msg)
    {
        var p = CommandJson.LoadParams<SetLimitBypassParams>(msg);
        _robot.SetLimitBypass(p.Enable);
    }
}
