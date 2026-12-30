using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json;
using System.Text.Json.Serialization;

namespace Controller.RobotControl;

// ── Program builder ───────────────────────────────────────────────────────────

[JsonConverter(typeof(JsonStringEnumConverter))]
public enum StepType { MoveL, MoveJ, JumpL, JumpJ, SetOutput, Wait, Loop, StatusUpdate, CallRoutine, SetSpeedL, SetSpeedJ, SetVariable, PauseProgram, Label, GoToLabel, IfCondition, SetTool, RunHoming, SetJointPosition, AuxMove, AuxContinuous, AuxStop, AuxEnable, GripperAction, ConveyorAction, RotaryIndex, RunVision, SetLocal, ClearLocal, StartBackground, StopBackground, WaitForBackground, StopwatchControl, SaveImage, ThreadMove, CncProgram, SetBlendRadius, HttpRequest, CaptureImage, HttpReceive, Plugin, Tare, ReadLoadCell, StartRecording, StopRecording, ExportData, Unknown,
    // Program editor v2 (docs/program-language.md §4). Appended after Unknown so existing ordinals stay put.
    Note, LoopControl, Return, EndProgram, RaiseError, Switch, Try, SavePosition, SetSpeedFactor, ListOp, Prompt, MoveC,
    MoveJoints,
    // Conveyor tracking (docs/conveyor-tracking.md).
    ConveyorTrack, ConveyorEndTracking, ConveyorAddPart, ConveyorClearQueue,
    // Silo-role aux axis (docs/aux-silo.md).
    SiloAction,
    // Generic serial device — send a named/raw command, optionally wait for a reply (serial-device contract §4).
    SerialCommand,
    // G-code file or inline text (docs/gcode.md).
    GcodeProgram }

/// <summary>6-DOF value stored in a Points-type program variable or written by RunVision.</summary>
public class Vector6Val
{
    [JsonPropertyName("x")]  public double X  { get; set; }
    [JsonPropertyName("y")]  public double Y  { get; set; }
    [JsonPropertyName("z")]  public double Z  { get; set; }
    [JsonPropertyName("rx")] public double RX { get; set; }
    [JsonPropertyName("ry")] public double RY { get; set; }
    [JsonPropertyName("rz")] public double RZ { get; set; }

    public double GetComponent(string name) => name.ToLower() switch {
        "x" or "0" => X, "y" or "1" => Y, "z" or "2" => Z,
        "rx" or "3" => RX, "ry" or "4" => RY, "rz" or "5" => RZ,
        _ => 0
    };
    public double GetComponent(int idx) => idx switch {
        0 => X, 1 => Y, 2 => Z, 3 => RX, 4 => RY, 5 => RZ, _ => 0
    };
}

/// <summary>One key/expression pair for the outbound JSON body of a JsonExchange step.</summary>
public class JsonKeyValue
{
    [JsonPropertyName("key")]      public string  Key      { get; set; } = "";
    [JsonPropertyName("expr")]     public string  Expr     { get; set; } = "";
    /// <summary>When set, this row sends the named image variable as a base64 string instead of evaluating Expr.</summary>
    [JsonPropertyName("imageVar")] public string? ImageVar { get; set; }
    /// <summary>
    /// When set, this row sends the named list variable as a JSON array instead of evaluating Expr.
    /// Takes precedence over <see cref="ImageVar"/>, which in turn takes precedence over Expr — a row
    /// is exactly one of the three, and the order only matters for a malformed row that sets several.
    /// </summary>
    [JsonPropertyName("listVar")]  public string? ListVar  { get; set; }
}

/// <summary>Maps one response JSON key to a program variable for a JsonExchange step.</summary>
public class JsonInboundMapping
{
    [JsonPropertyName("key")]          public string Key          { get; set; } = "";
    [JsonPropertyName("variableName")] public string VariableName { get; set; } = "";
}

/// <summary>Writes one output of a Plugin step into a program variable (docs/plugins.md §6).</summary>
public class PluginOutputMapping
{
    [JsonPropertyName("key")]          public string Key          { get; set; } = "";
    [JsonPropertyName("variableName")] public string VariableName { get; set; } = "";
}

/// <summary>Maps an image variable to a JSON key for the outbound body of a JsonExchange step (sent as a base64 JPEG string).</summary>
public class JsonImageMapping
{
    [JsonPropertyName("key")]          public string Key          { get; set; } = "";
    [JsonPropertyName("variableName")] public string VariableName { get; set; } = "";
}

/// <summary>
/// RunVision → one tool result into one variable. <c>value</c> is a key of the tool's values
/// (a number or a string), or "passed", "cells", "items", "points", "lines" or "pose".
/// See docs/vision-tools.md, "RunVision step".
/// </summary>
public class VisionToolOutput
{
    [JsonPropertyName("toolId")]   public string ToolId   { get; set; } = "";
    [JsonPropertyName("value")]    public string Value    { get; set; } = "";
    [JsonPropertyName("variable")] public string Variable { get; set; } = "";
}

public class ConditionItem
{
    [JsonPropertyName("id")]       public string Id       { get; set; } = "";
    /// <summary>A boolean expression (`$enabled`, `$speed &gt; 5`); true when it evaluates non-zero.
    /// When set, it replaces the legacy left/operator/right below.</summary>
    [JsonPropertyName("expr")]     public string? Expr    { get; set; }
    /// <summary>How this item joins the one BEFORE it: "AND" or "OR". Null falls back to the group's
    /// <see cref="ConditionGroup.Combinator"/>. AND binds tighter than OR (see
    /// <c>VariableScope.EvaluateCondition</c>).</summary>
    [JsonPropertyName("join")]     public string? Join    { get; set; }
    [JsonPropertyName("left")]     public string Left     { get; set; } = "";
    [JsonPropertyName("operator")] public string Operator { get; set; } = "==";
    [JsonPropertyName("right")]    public string Right    { get; set; } = "";
}

public class ConditionGroup
{
    [JsonPropertyName("combinator")] public string Combinator { get; set; } = "ALL";
    [JsonPropertyName("items")]      public List<ConditionItem> Items { get; set; } = new();
}

public class ElseIfBranch
{
    [JsonPropertyName("id")]        public string         Id        { get; set; } = "";
    [JsonPropertyName("condition")] public ConditionGroup Condition { get; set; } = new();
    [JsonPropertyName("steps")]     public List<ProgramStep> Steps  { get; set; } = new();
}

/// <summary>One case of a Switch step (docs/program-language.md §4.2): runs when the switch value
/// equals any of <see cref="Values"/> (each an expression, compared with == within 1e-9).</summary>
public class SwitchCase
{
    [JsonPropertyName("id")]     public string            Id     { get; set; } = "";
    [JsonPropertyName("values")] public List<string>      Values { get; set; } = new();
    [JsonPropertyName("steps")]  public List<ProgramStep> Steps  { get; set; } = new();
}

public class ProgramStep
{
    [JsonPropertyName("id")]
    public string Id { get; set; } = "";

    [JsonPropertyName("name")]
    public string? Name { get; set; }

    /// <summary>Free-text note shown under the step in the editor. Not executed.</summary>
    [JsonPropertyName("comment")]
    public string? Comment { get; set; }

    [JsonPropertyName("type")]
    public StepType Type { get; set; }

    /// <summary>False = the step is skipped (reported as "[Skipped — disabled]"); a disabled block
    /// step skips its whole body. Null means enabled.</summary>
    [JsonPropertyName("enabled")]
    public bool? Enabled { get; set; }

    /// <summary>True unless the step is explicitly disabled.</summary>
    [JsonIgnore] public bool IsEnabled => Enabled != false;

    // MoveL / MoveJ / SetSpeedL / SetSpeedJ
    [JsonPropertyName("pointName")]
    public string? PointName { get; set; }
    /// <summary>
    /// Stable id of the referenced saved point. Preferred over <see cref="PointName"/>
    /// at resolution time so a renamed point keeps resolving. Null on programs saved
    /// before ids existed — those fall back to PointName.
    /// </summary>
    [JsonPropertyName("pointId")]
    // Set Variable on a point variable uses it too: the saved point it copies (variableExpr = its name).
    public string? PointId { get; set; }
    [JsonPropertyName("speed")]
    public double? Speed { get; set; }
    [JsonPropertyName("accel")]
    public double? Accel { get; set; }
    [JsonPropertyName("decel")]
    public double? Decel { get; set; }
    // Move blending — when Blend is true the move rounds its corner into the next
    // move instead of stopping. BlendRadius optionally overrides the program's
    // current default blend radius (set by a SetBlendRadius step).
    [JsonPropertyName("blend")]
    public bool? Blend { get; set; }
    [JsonPropertyName("blendRadius")]
    public double? BlendRadius { get; set; }

    // Optional position offset added to the target point (mm / deg)
    [JsonPropertyName("offsetX")]  public double? OffsetX  { get; set; }
    [JsonPropertyName("offsetY")]  public double? OffsetY  { get; set; }
    [JsonPropertyName("offsetZ")]  public double? OffsetZ  { get; set; }
    [JsonPropertyName("offsetRX")] public double? OffsetRX { get; set; }
    [JsonPropertyName("offsetRY")] public double? OffsetRY { get; set; }
    [JsonPropertyName("offsetRZ")] public double? OffsetRZ { get; set; }

    // Local tool offset applied at execution time (mm / deg)
    [JsonPropertyName("toolOffsetX")]  public double? ToolOffsetX  { get; set; }
    [JsonPropertyName("toolOffsetY")]  public double? ToolOffsetY  { get; set; }
    [JsonPropertyName("toolOffsetZ")]  public double? ToolOffsetZ  { get; set; }
    [JsonPropertyName("toolOffsetRX")] public double? ToolOffsetRX { get; set; }
    [JsonPropertyName("toolOffsetRY")] public double? ToolOffsetRY { get; set; }
    [JsonPropertyName("toolOffsetRZ")] public double? ToolOffsetRZ { get; set; }

    // Per-axis absolute overrides — when set, replace the calculated axis value (base + offset) (mm / deg)
    [JsonPropertyName("overrideX")]  public double? OverrideX  { get; set; }
    [JsonPropertyName("overrideY")]  public double? OverrideY  { get; set; }
    [JsonPropertyName("overrideZ")]  public double? OverrideZ  { get; set; }
    [JsonPropertyName("overrideRX")] public double? OverrideRX { get; set; }
    [JsonPropertyName("overrideRY")] public double? OverrideRY { get; set; }
    [JsonPropertyName("overrideRZ")] public double? OverrideRZ { get; set; }

    // SetOutput
    [JsonPropertyName("outputNumber")]
    public int? OutputNumber { get; set; }
    [JsonPropertyName("outputValue")]
    public bool? OutputValue { get; set; }
    [JsonPropertyName("outputCard")]
    public string? OutputCard { get; set; }
    [JsonPropertyName("outputDeviceId")]
    public string? OutputDeviceId { get; set; }
    // Non-blocking pulse: set to OutputValue for PulseMs, then set to opposite. 0/null = hold.
    [JsonPropertyName("pulseMs")]
    public int? PulseMs { get; set; }
    // When true and PulseMs > 0, block program execution until the pulse completes before advancing.
    [JsonPropertyName("pulseBlocking")]
    public bool? PulseBlocking { get; set; }

    // Load cell (Tare, ReadLoadCell) — which HX711 cell to use.
    [JsonPropertyName("loadCellDeviceId")]
    public string? LoadCellDeviceId { get; set; }
    [JsonPropertyName("loadCellPin")]
    public int? LoadCellPin { get; set; }
    /// <summary>ReadLoadCell: unit to store into the target variable (default grams, the master unit).</summary>
    [JsonPropertyName("loadCellUnit")]
    public string? LoadCellUnit { get; set; }

    // Move stop condition (MoveL / MoveJ / JumpL / JumpJ / AuxMove / GripperAction) — evaluated
    // every executor tick while the move is in flight. A force limit is just the condition
    // `$io.<nano>.<loadcell> >= <grams>` (load cells read in grams). Null / no rows = off.
    /// <summary>Condition watched during the move; same shape as <see cref="WaitCondition"/>.</summary>
    [JsonPropertyName("moveStopCondition")]
    public ConditionGroup? MoveStopCondition { get; set; }
    /// <summary>
    /// "stop" (default): the move ends where it is the first time the condition is true and the
    /// program continues with the next step — no pause, no error. "record": the move runs on to
    /// its target; only the position at the first true evaluation is captured.
    /// </summary>
    [JsonPropertyName("moveStopMode")]
    public string? MoveStopMode { get; set; }
    /// <summary>
    /// Where to write the position at the moment the condition first became true. Robot moves:
    /// a Points list variable, replaced with exactly one element (the live TCP pose), so
    /// <c>$var[0]</c> reads it. Aux moves: a numeric variable receiving the axis position in its
    /// physical unit (mm / deg), or raw steps when the axis has no unit.
    /// </summary>
    [JsonPropertyName("moveStopPositionVariableName")]
    public string? MoveStopPositionVariableName { get; set; }
    /// <summary>Numeric / boolean variable set when the move step completes: 1 if the condition
    /// fired during the move, 0 if not.</summary>
    [JsonPropertyName("moveStopFlagVariableName")]
    public string? MoveStopFlagVariableName { get; set; }

    // Wait
    [JsonPropertyName("waitMs")]
    public int? WaitMs { get; set; }
    // Wait condition mode: "duration" (default) | "condition"
    [JsonPropertyName("waitMode")]
    public string? WaitMode { get; set; }
    [JsonPropertyName("waitCondition")]
    public ConditionGroup? WaitCondition { get; set; }
    [JsonPropertyName("waitTimeoutMs")]
    public int? WaitTimeoutMs { get; set; }
    [JsonPropertyName("waitTimeoutVariableName")]
    public string? WaitTimeoutVariableName { get; set; }

    // Loop
    [JsonPropertyName("loopCount")]
    public int? LoopCount { get; set; }          // 0 = infinite
    [JsonPropertyName("loopSteps")]
    public List<ProgramStep>? LoopSteps { get; set; }
    // Loop mode: "count" (default) | "forEach" | "while"
    [JsonPropertyName("loopMode")]
    public string? LoopMode { get; set; }
    [JsonPropertyName("forEachVariableName")]
    public string? ForEachVariableName { get; set; }
    [JsonPropertyName("forEachValueVariableName")]
    public string? ForEachValueVariableName { get; set; }
    [JsonPropertyName("forEachIndexVariableName")]
    public string? ForEachIndexVariableName { get; set; }
    [JsonPropertyName("loopWhileCondition")]
    public ConditionGroup? LoopWhileCondition { get; set; }

    // StatusUpdate
    [JsonPropertyName("statusMessage")]
    public string? StatusMessage { get; set; }
    [JsonPropertyName("statusWarning")]
    public string? StatusWarning { get; set; }
    [JsonPropertyName("statusError")]
    public string? StatusError { get; set; }
    // "Info" | "Warning" | "Error" — severity hint set by the app
    [JsonPropertyName("statusSeverity")]
    public string? StatusSeverity { get; set; }

    // CallRoutine
    [JsonPropertyName("routineName")]
    public string? RoutineName { get; set; }

    [JsonPropertyName("routineId")]
    public string? RoutineId { get; set; }

    // SetVariable
    [JsonPropertyName("variableName")]
    public string? VariableName { get; set; }
    [JsonPropertyName("variableExpr")]
    public string? VariableExpr { get; set; }

    // Variable expressions — overrides any literal numeric field with a math expression.
    // Keys match JSON property names (camelCase). Evaluated at execution time.
    [JsonPropertyName("expressions")]
    public Dictionary<string, string>? Expressions { get; set; }

    // Grid point reference — when set, overrides pointName with a calculated grid position
    [JsonPropertyName("gridPoint")]
    public GridPointRef? GridPoint { get; set; }

    // Stack point reference — when set, overrides pointName with a 1-D indexed position
    [JsonPropertyName("stackPoint")]
    public StackPointRef? StackPoint { get; set; }

    // Label / GoToLabel
    [JsonPropertyName("labelId")]
    public string? LabelId { get; set; }
    [JsonPropertyName("labelName")]
    public string? LabelName { get; set; }

    // IfCondition
    [JsonPropertyName("condition")]       public ConditionGroup?     Condition      { get; set; }
    [JsonPropertyName("ifSteps")]         public List<ProgramStep>?  IfSteps        { get; set; }
    [JsonPropertyName("elseIfBranches")]  public List<ElseIfBranch>? ElseIfBranches { get; set; }
    [JsonPropertyName("elseSteps")]       public List<ProgramStep>?  ElseSteps      { get; set; }

    // SetTool — ToolId is the stable link (rename-proof); ToolName is a display label / fallback for
    // steps saved before tool ids existed.
    [JsonPropertyName("toolName")]        public string? ToolName { get; set; }
    [JsonPropertyName("toolId")]          public string? ToolId { get; set; }

    // SetJointPosition — manually home one joint by declaring its value (no motion).
    // JointIndex: 0=J1/X, 1=Horizontal/Y, 2=Vertical/Z, 3=J4/RZ. JointValue is the literal;
    // an Expressions["jointValue"] entry overrides it at runtime (e.g. an external reading).
    [JsonPropertyName("jointIndex")]      public int     JointIndex { get; set; }
    [JsonPropertyName("jointValue")]      public double? JointValue { get; set; }

    // SetLocal / ClearLocal — also used as per-step local override on move steps. LocalId is the
    // stable link (rename-proof); LocalName is a display label / fallback for pre-id steps.
    [JsonPropertyName("localName")]       public string? LocalName { get; set; }
    [JsonPropertyName("localId")]         public string? LocalId { get; set; }

    // JumpL / JumpJ — Z height used for lift and lower legs (mm). JumpZStart/JumpZEnd override each leg independently.
    [JsonPropertyName("jumpZ")]      public double? JumpZ      { get; set; }
    [JsonPropertyName("jumpZStart")] public double? JumpZStart { get; set; }
    [JsonPropertyName("jumpZEnd")]   public double? JumpZEnd   { get; set; }

    // RunVision
    [JsonPropertyName("visionProgramId")]   public string? VisionProgramId   { get; set; }
    [JsonPropertyName("visionProgramName")] public string? VisionProgramName { get; set; }
    /// <summary>Optional: variable set to the program's overall pass (1/0).</summary>
    [JsonPropertyName("passVariable")]      public string? PassVariable      { get; set; }
    /// <summary>Tool results written into variables (docs/vision-tools.md, "RunVision step").</summary>
    [JsonPropertyName("toolOutputs")]       public List<VisionToolOutput>? ToolOutputs { get; set; }
    /// <summary>
    /// Coordinate frame of positions written by RunVision (points, item and pose x/y, values
    /// x/y): "pixel" (the default), "normalized" (0–1) or "robot" (mm on the camera's
    /// calibration plane, point Z = planeZ; needs a camera calibration). See docs/camera-calibration.md.
    /// </summary>
    [JsonPropertyName("outputFrame")]       public string? OutputFrame { get; set; }

    // Superseded by pointNameExpr, which expresses the same thing as "$name[index]".
    // Still read so programs saved before the merge keep running; the builder rewrites
    // them to pointNameExpr on save and no longer writes these.
    [JsonPropertyName("varPointName")]  public string? VarPointName  { get; set; }
    [JsonPropertyName("varPointIndex")] public string? VarPointIndex { get; set; }

    // Variable point target for move steps — overrides pointName when set. Resolved two
    // ways: an expression that is only an indexed points variable ("$pts[$i]") yields
    // those coordinates directly, anything else is interpolated to text naming a saved
    // point ("$target", "{$binPrefix}{$index}"). Either way it is re-resolved on every
    // execution, so assigning the variables it references retargets the move.
    [JsonPropertyName("pointNameExpr")] public string? PointNameExpr { get; set; }

    // StartBackground / StopBackground / WaitForBackground
    [JsonPropertyName("backgroundProgramName")]
    public string? BackgroundProgramName { get; set; }
    [JsonPropertyName("backgroundProgramId")]
    public string? BackgroundProgramId { get; set; }

    // StopwatchControl — action: "Start" | "Stop" | "Reset"
    [JsonPropertyName("stopwatchAction")]
    public string? StopwatchAction { get; set; }
    [JsonPropertyName("stopwatchVariableName")]
    public string? StopwatchVariableName { get; set; }

    // SaveImage — path supports $variable interpolation (including built-in $time_ms)
    [JsonPropertyName("saveImagePath")]
    public string? SaveImagePath { get; set; }
    [JsonPropertyName("saveImageCameraId")]
    public string? SaveImageCameraId { get; set; }

    // AuxMove / AuxContinuous / AuxStop
    // auxSteps:    steps to move; sign determines direction (positive=CW, negative=CCW)
    // auxVelocity: peak velocity in steps/sec  (AuxMove + AuxContinuous)
    // auxAccel:    acceleration in steps/sec^2 (AuxMove + AuxContinuous)
    // auxDecel:    deceleration in steps/sec^2 (AuxMove only; AuxStop uses this for ramp-down)
    // auxWaitForDone: when true (default), program blocks until AuxMove finishes
    [JsonPropertyName("auxDeviceId")]    public string? AuxDeviceId    { get; set; }
    [JsonPropertyName("auxAxisIndex")]   public int?    AuxAxisIndex   { get; set; }
    [JsonPropertyName("auxSteps")]       public long?   AuxSteps       { get; set; }
    // Physical-unit move: distance in mm (Linear) or degrees (Rotary). Null = use auxSteps.
    [JsonPropertyName("auxDistance")]    public double? AuxDistance    { get; set; }
    // "mm" | "deg" — indicates auxDistance is in physical units; velocity/accel/decel also in those units.
    [JsonPropertyName("auxUnit")]        public string? AuxUnit        { get; set; }
    [JsonPropertyName("auxVelocity")]    public double? AuxVelocity    { get; set; }
    [JsonPropertyName("auxAccel")]       public double? AuxAccel       { get; set; }
    [JsonPropertyName("auxDecel")]       public double? AuxDecel       { get; set; }
    [JsonPropertyName("auxWaitForDone")] public bool?   AuxWaitForDone { get; set; }
    [JsonPropertyName("auxImmediate")]   public bool?   AuxImmediate   { get; set; }
    [JsonPropertyName("auxAbsolute")]    public bool?   AuxAbsolute    { get; set; }
    // AuxEnable — enable or disable motor drivers
    [JsonPropertyName("auxEnable")]      public bool?   AuxEnable      { get; set; }

    // Role-specific aux steps (reuse auxDeviceId/auxAxisIndex above). These use the axis's
    // configured actionDistance/actionVelocity unless overridden by the aux* fields above.
    // GripperAction: "Open" | "Close" | "GripTo". Open/Close drive to the configured
    // gap limits; GripTo drives to gripTargetMm. auxVelocity (mm/s) and auxAccel (mm/s²)
    // optionally override the gripper's time-derived speed and configured accel.
    [JsonPropertyName("gripperAction")]  public string? GripperAction  { get; set; }
    // GripperAction == "GripTo": absolute jaw-gap target (mm), clamped to [closed, open].
    [JsonPropertyName("gripTargetMm")]   public double? GripTargetMm   { get; set; }
    // ConveyorAction: "RunForward" | "RunReverse" | "Stop" (continuous; a later Stop ends a run).
    [JsonPropertyName("conveyorAction")] public string? ConveyorAction { get; set; }
    // SiloAction (docs/aux-silo.md): "Home" | "Present" | "Refill" | "SetCount". siloCount is the
    // part count for SetCount only (expression key siloCount; clamped to 0…capacity).
    [JsonPropertyName("siloAction")]     public string? SiloAction     { get; set; }
    [JsonPropertyName("siloCount")]      public int?    SiloCount      { get; set; }

    // Conveyor tracking (docs/conveyor-tracking.md) — ConveyorTrack / ConveyorEndTracking /
    // ConveyorAddPart / ConveyorClearQueue. conveyorId links the conveyor by its stable id
    // (ConveyorEndTracking: empty = the one being tracked). trackWait (default true) waits for a
    // part to enter the window, up to trackTimeoutMs (null/0 = forever; then fails conveyorTimeout).
    // partOffsetMm: the part's X in the conveyor frame now (expression key partOffsetMm).
    // conveyorRelease: EndTracking leaves the part on the belt (released) instead of counting it picked.
    [JsonPropertyName("conveyorId")]      public string? ConveyorId      { get; set; }
    [JsonPropertyName("trackWait")]       public bool?   TrackWait       { get; set; }
    [JsonPropertyName("trackTimeoutMs")]  public int?    TrackTimeoutMs  { get; set; }
    [JsonPropertyName("partOffsetMm")]    public double? PartOffsetMm    { get; set; }
    [JsonPropertyName("conveyorRelease")] public bool?   ConveyorRelease { get; set; }
    // RotaryIndex: direction +1 / -1, and how many index increments to advance.
    [JsonPropertyName("rotaryDirection")] public int? RotaryDirection { get; set; }
    [JsonPropertyName("rotaryCount")]     public int? RotaryCount     { get; set; }

    // ThreadMove
    [JsonPropertyName("threadDistance")]   public double? ThreadDistance   { get; set; }
    [JsonPropertyName("threadPitch")]      public double? ThreadPitch      { get; set; }
    [JsonPropertyName("threadPeck")]       public bool?   ThreadPeck       { get; set; }
    [JsonPropertyName("threadPeckDepth")]  public double? ThreadPeckDepth  { get; set; }
    /// <summary>How far to retract (toward the start) after each peck. Null = full retract
    /// to the start each peck; a value gives a fixed partial retract (chip-break style).</summary>
    [JsonPropertyName("threadPeckRetract")] public double? ThreadPeckRetract { get; set; }
    /// <summary>Extra distance past the start to end at on the way out, so the move can exit
    /// higher than it began (null/0 = exit at the start). Applied to the reverse-out move.</summary>
    [JsonPropertyName("threadExitHeight")]  public double? ThreadExitHeight  { get; set; }
    [JsonPropertyName("threadReverseOut")] public bool?   ThreadReverseOut { get; set; }

    // CncProgram — toolpath spec built by the CNC builder. Steps are generated
    // at runtime from CncSpec; CncProgramSteps remains for programs saved by
    // older app versions that baked the steps in.
    [JsonPropertyName("cncDxfFile")]    public string?           CncDxfFile    { get; set; }
    [JsonPropertyName("cncSafeZ")]      public double?           CncSafeZ      { get; set; }
    [JsonPropertyName("cncProgramSteps")] public List<ProgramStep>? CncProgramSteps { get; set; }
    [JsonPropertyName("cncSpec")]       public CncSpec?          CncSpec       { get; set; }

    // GcodeProgram — runs G-code expanded to moves at runtime. GcodeFile names a stored file
    // (uploaded via /gcode); GcodeText is inline G-code. GcodeFile wins when both are set.
    [JsonPropertyName("gcodeFile")] public string? GcodeFile { get; set; }
    [JsonPropertyName("gcodeText")] public string? GcodeText { get; set; }
    // Where the file's X0 Y0 Z0 is: "active" (default: the active local, else the robot's zero),
    // "robot", "local" (LocalId / LocalName) or "current" (where the tool is when the step starts).
    [JsonPropertyName("gcodeZero")] public string? GcodeZero { get; set; }
    // What the file's A drives: "default" (the robot's setting), "tool", "joint4" (joint 4 is an axis
    // of its own while the step runs) or "aux" (the auxiliary axis AuxDeviceId / AuxAxisIndex).
    [JsonPropertyName("gcodeAxis")] public string? GcodeAxis { get; set; }

    // Set only on the steps a GcodeProgram expands to while it runs; never saved or sent.
    /// <summary>A move's final target in robot coordinates; nothing else is applied to it.</summary>
    internal Vector6? WorldTarget;
    /// <summary>A G-code move that also drives an auxiliary axis.</summary>
    internal Gcode.AxisTurn? GcodeTurn;
    /// <summary>Replaces the generated step description.</summary>
    internal string? Caption;
    internal int  GcodeLine;
    internal bool GcodeRapid, GcodeOutput, GcodePositionKnown;

    // JsonExchange — POST a JSON body to a URL; optionally load numeric values from the response
    [JsonPropertyName("jsonUrl")]             public string?                   JsonUrl             { get; set; }
    [JsonPropertyName("jsonWaitForResponse")] public bool?                     JsonWaitForResponse { get; set; }
    [JsonPropertyName("jsonTimeoutMs")]       public int?                      JsonTimeoutMs       { get; set; }
    [JsonPropertyName("jsonOutbound")]        public List<JsonKeyValue>?       JsonOutbound        { get; set; }
    [JsonPropertyName("jsonInbound")]         public List<JsonInboundMapping>? JsonInbound         { get; set; }
    [JsonPropertyName("jsonImageOutbound")]   public List<JsonImageMapping>?   JsonImageOutbound   { get; set; }

    // StartRecording — captures a load cell (loadCellDeviceId/loadCellPin above) into this list variable
    // (filled on StopRecording as a Record list of {t,v,r}). StopRecording reuses the load-cell fields.
    [JsonPropertyName("recordVariableName")] public string? RecordVariableName { get; set; }
    // … or a value: recordValueExpr is added to the list every recordIntervalMs (expressions["recordIntervalMs"]
    // wins; default 100) until StopRecording. StopRecording's recordVariableName: which one (none = all).
    [JsonPropertyName("recordValueExpr")]  public string? RecordValueExpr  { get; set; }
    [JsonPropertyName("recordIntervalMs")] public int?    RecordIntervalMs { get; set; }

    // ExportData — write one or more variables to a file. exportColumns reuses the HttpRequest outbound
    // row shape (key + expr/listVar/imageVar). exportPath supports $variable / $time_ms interpolation.
    [JsonPropertyName("exportFormat")]   public string?             ExportFormat  { get; set; } // "csv" | "json"
    [JsonPropertyName("exportPath")]     public string?             ExportPath    { get; set; }
    [JsonPropertyName("exportColumns")]  public List<JsonKeyValue>? ExportColumns { get; set; }

    // CaptureImage
    [JsonPropertyName("captureImageVariableName")] public string? CaptureImageVariableName { get; set; }
    [JsonPropertyName("captureImageCameraId")]     public string? CaptureImageCameraId     { get; set; }
    // HttpReceive
    [JsonPropertyName("httpReceiveName")]      public string?                   HttpReceiveName      { get; set; }
    [JsonPropertyName("httpReceiveTimeoutMs")] public int?                      HttpReceiveTimeoutMs { get; set; }
    [JsonPropertyName("httpReceiveInbound")]   public List<JsonInboundMapping>? HttpReceiveInbound   { get; set; }

    // Plugin — a step a plugin provides (docs/plugins.md §6)
    /// <summary>The plugin's manifest id.</summary>
    [JsonPropertyName("pluginId")]        public string?                     PluginId        { get; set; }
    /// <summary>The manifest's <c>steps[].id</c>.</summary>
    [JsonPropertyName("pluginStepId")]    public string?                     PluginStepId    { get; set; }
    /// <summary>One text per declared param, interpreted by the param's type; absent → the manifest default.</summary>
    [JsonPropertyName("pluginParams")]    public Dictionary<string, string>? PluginParams    { get; set; }
    /// <summary>Which outputs to write, and into which variables.</summary>
    [JsonPropertyName("pluginOutputs")]   public List<PluginOutputMapping>?  PluginOutputs   { get; set; }
    /// <summary>Overrides the manifest step's timeoutMs (0 = none).</summary>
    [JsonPropertyName("pluginTimeoutMs")] public int?                        PluginTimeoutMs { get; set; }

    // ── Program editor v2 (docs/program-language.md §4.1–4.3) ──────────────────

    // Note — the text lives in Comment. "note" (default) | "section" (a header that can collapse).
    [JsonPropertyName("noteStyle")]   public string? NoteStyle   { get; set; }

    // LoopControl — "break" (default) | "continue"
    [JsonPropertyName("loopControl")] public string? LoopControl { get; set; }

    // RaiseError — message template (required) and an identifier code (default "userError").
    // EndProgram uses StatusMessage for its optional finishing message.
    [JsonPropertyName("errorMessage")] public string? ErrorMessage { get; set; }
    [JsonPropertyName("errorCode")]    public string? ErrorCode    { get; set; }

    // Switch — evaluates SwitchExpr once; the first case with an equal value runs, else SwitchDefault.
    [JsonPropertyName("switchExpr")]    public string?            SwitchExpr    { get; set; }
    [JsonPropertyName("switchCases")]   public List<SwitchCase>?  SwitchCases   { get; set; }
    [JsonPropertyName("switchDefault")] public List<ProgramStep>? SwitchDefault { get; set; }

    // Try — run TrySteps; a catchable failure retries TryRetries times (TryRetryDelayMs apart), then
    // runs CatchSteps. CatchCodes empty = every catchable code. The error variables are string variables.
    [JsonPropertyName("trySteps")]              public List<ProgramStep>? TrySteps              { get; set; }
    [JsonPropertyName("catchSteps")]            public List<ProgramStep>? CatchSteps            { get; set; }
    [JsonPropertyName("tryRetries")]            public int?               TryRetries            { get; set; }
    [JsonPropertyName("tryRetryDelayMs")]       public int?               TryRetryDelayMs       { get; set; }
    [JsonPropertyName("catchCodes")]            public List<string>?      CatchCodes            { get; set; }
    [JsonPropertyName("errorVariableName")]     public string?            ErrorVariableName     { get; set; }
    [JsonPropertyName("errorCodeVariableName")] public string?            ErrorCodeVariableName { get; set; }

    // Wait — what a condition wait does on timeout: "continue" (default) | "error" (fails waitTimeout).
    [JsonPropertyName("waitTimeoutAction")] public string? WaitTimeoutAction { get; set; }

    // CallRoutine parameters — routineArgs: param name → expression (template for a string param),
    // evaluated in the caller's scope; routineOutputs: out/inOut param (key) → caller variable.
    [JsonPropertyName("routineArgs")]    public Dictionary<string, string>? RoutineArgs    { get; set; }
    [JsonPropertyName("routineOutputs")] public List<PluginOutputMapping>?  RoutineOutputs { get; set; }

    // SetOutput — "set" (default; outputValue, or expressions.outputValue non-zero = on) | "toggle".
    [JsonPropertyName("outputAction")] public string? OutputAction { get; set; }

    // SavePosition — the TCP pose (in the active local) into a Points list (VariableName) or a saved
    // point (PointId / PointName). Mode "replace" (default) | "append" | "insert" | "set"; the index
    // (insert/set) may be an expression under expressions.savePositionIndex. Source "actual" | "target".
    [JsonPropertyName("savePositionTo")]     public string? SavePositionTo     { get; set; }
    [JsonPropertyName("savePositionMode")]   public string? SavePositionMode   { get; set; }
    [JsonPropertyName("savePositionIndex")]  public int?    SavePositionIndex  { get; set; }
    [JsonPropertyName("savePositionSource")] public string? SavePositionSource { get; set; }

    // SetSpeedFactor — program speed percentage 1–100 (expression key speedFactor).
    [JsonPropertyName("speedFactor")] public double? SpeedFactor { get; set; }

    // MoveC — the via point (end target uses the standard target fields); arcTolerance = max chord error (mm).
    [JsonPropertyName("viaPointId")]       public string? ViaPointId       { get; set; }
    [JsonPropertyName("viaPointName")]     public string? ViaPointName     { get; set; }
    [JsonPropertyName("viaPointNameExpr")] public string? ViaPointNameExpr { get; set; }
    [JsonPropertyName("arcTolerance")]     public double? ArcTolerance     { get; set; }

    // MoveJoints (alias MoveAbsJ) — a joint target. JointsExpr is an expression giving a joints value
    // (an Objects-list element with fields j1…j4, e.g. "$home[0]", or "jointsOf($pts[0])"); J1…J4
    // (each also an expression under expressions.j1…j4) set single joints on top of it. A joint left
    // empty keeps its current value. ASTRO: J1 °, J2 radial mm, J3 vertical mm, J4 °; CNC: X, Y, Z, RZ.
    [JsonPropertyName("jointsExpr")] public string? JointsExpr { get; set; }
    [JsonPropertyName("j1")]         public double? J1         { get; set; }
    [JsonPropertyName("j2")]         public double? J2         { get; set; }
    [JsonPropertyName("j3")]         public double? J3         { get; set; }
    [JsonPropertyName("j4")]         public double? J4         { get; set; }

    // MoveL / MoveJ / MoveJoints / JumpL / JumpJ — this move's speed profile: "trapezoid" | "scurve".
    // Null = the robot config's motionProfile.
    [JsonPropertyName("motionProfile")] public string? MotionProfile { get; set; }

    // ListOp — mutates the list in VariableName. listAction: append | insert | removeAt | clear | set |
    // setField | sort | reverse | copyFrom. listIndex may be an expression (expressions.listIndex).
    [JsonPropertyName("listAction")]         public string?                     ListAction         { get; set; }
    [JsonPropertyName("listIndex")]          public int?                        ListIndex          { get; set; }
    [JsonPropertyName("listValueExpr")]      public string?                     ListValueExpr      { get; set; }
    [JsonPropertyName("listFields")]         public Dictionary<string, string>? ListFields         { get; set; }
    [JsonPropertyName("listSourceVariable")] public string?                     ListSourceVariable { get; set; }
    [JsonPropertyName("listSortField")]      public string?                     ListSortField      { get; set; }
    [JsonPropertyName("listSortDescending")] public bool?                       ListSortDescending { get; set; }

    // Prompt — an operator dialog published in the program status and answered with AnswerPrompt.
    // promptInput: "none" (default) | "number" | "text". promptTimeoutMs 0/null = wait forever;
    // promptTimeoutButton = the button index chosen on timeout (null = fail promptTimeout).
    [JsonPropertyName("promptTitle")]              public string?       PromptTitle              { get; set; }
    [JsonPropertyName("promptMessage")]            public string?       PromptMessage            { get; set; }
    [JsonPropertyName("promptButtons")]            public List<string>? PromptButtons            { get; set; }
    [JsonPropertyName("promptInput")]              public string?       PromptInput              { get; set; }
    [JsonPropertyName("promptDefault")]            public string?       PromptDefault            { get; set; }
    [JsonPropertyName("promptMin")]                public double?       PromptMin                { get; set; }
    [JsonPropertyName("promptMax")]                public double?       PromptMax                { get; set; }
    [JsonPropertyName("promptResultVariableName")] public string?       PromptResultVariableName { get; set; }
    [JsonPropertyName("promptInputVariableName")]  public string?       PromptInputVariableName  { get; set; }
    [JsonPropertyName("promptTimeoutMs")]          public int?          PromptTimeoutMs          { get; set; }
    [JsonPropertyName("promptTimeoutButton")]      public int?          PromptTimeoutButton      { get; set; }

    // SerialCommand (serial-device contract §4) — send to a generic serial device.
    // serialDeviceId is the stable DeviceRef; serialDeviceName a display cache. Use a saved
    // command (serialCommandId) OR raw serialText (supports {{expr}} interpolation). When
    // serialExpectReply, the first reply line is stored into serialResultVariable; serialTimeoutMs
    // bounds the wait (default 1000).
    [JsonPropertyName("serialDeviceId")]     public string? SerialDeviceId     { get; set; }
    [JsonPropertyName("serialDeviceName")]   public string? SerialDeviceName   { get; set; }
    [JsonPropertyName("serialCommandId")]    public string? SerialCommandId    { get; set; }
    [JsonPropertyName("serialText")]         public string? SerialText         { get; set; }
    [JsonPropertyName("serialExpectReply")]  public bool?   SerialExpectReply  { get; set; }
    [JsonPropertyName("serialResultVariable")] public string? SerialResultVariable { get; set; }
    [JsonPropertyName("serialTimeoutMs")]    public int?    SerialTimeoutMs    { get; set; }

    // Unknown — placeholder for steps whose type string could not be parsed
    [JsonPropertyName("unknownStepType")]
    public string? UnknownStepType { get; set; }
}


