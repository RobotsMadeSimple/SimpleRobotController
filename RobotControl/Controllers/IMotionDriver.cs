using Controller.RobotControl.Controllers.STB4100;

namespace Controller.RobotControl.Controllers;

/// <summary>
/// The board that turns the controller's motor targets into steps. The motion thread writes
/// absolute motor angles every tick (<see cref="SetMotorTargets"/>); the driver gets them to the
/// motors on its own thread and reports the four digital inputs (homing sensors / e-stop) back.
///
/// Implementations:
///   - <see cref="STB4100.STB4100"/>               — the STB4100 USB HID board (default).
///   - <see cref="SerialStepper.SerialStepperDriver"/> — an Arduino-class board (Anet V1.5, Uno +
///     CNC Shield) running SimpleArduino's StepStreamDriver firmware over USB serial.
/// Chosen by <see cref="RobotConfig.MotionDriver"/> when the controller starts.
/// </summary>
public interface IMotionDriver
{
    /// <summary>Config value that selects this driver (see <see cref="MotionDrivers"/>).</summary>
    string Kind { get; }

    bool connected { get; }

    /// <summary>0 = fault, 1 = idle, anything else = moving (the STB4100's status byte).</summary>
    int status { get; }

    /// <summary>Set by the motion thread every tick: a move (or tracking hold) is running.</summary>
    bool moving { get; set; }

    StepperMotor Motor1 { get; }
    StepperMotor Motor2 { get; }
    StepperMotor Motor3 { get; }
    StepperMotor Motor4 { get; }

    bool Input1 { get; }
    bool Input2 { get; }
    bool Input3 { get; }
    bool Input4 { get; }

    bool Output1 { get; }
    bool Output2 { get; }
    bool Output3 { get; }
    bool Output4 { get; }

    void SetOutput(int output, bool value);

    /// <summary>New absolute motor angles (degrees); the board drives toward them.</summary>
    void SetMotorTargets(double? m1Deg = null, double? m2Deg = null, double? m3Deg = null, double? m4Deg = null);

    /// <summary>Redefine where the motors are (homing) without moving them.</summary>
    void OverwriteMotorTargets(double? m1Deg = null, double? m2Deg = null, double? m3Deg = null, double? m4Deg = null);

    void Start();

    /// <summary>Clear a driver fault.</summary>
    void Reset();
}

/// <summary>Values of <see cref="RobotConfig.MotionDriver"/>.</summary>
public static class MotionDrivers
{
    public const string Stb4100       = "STB4100";
    public const string SerialStepper = "SerialStepper";

    public static bool IsKnown(string? kind) => kind is Stb4100 or SerialStepper;

    public static IMotionDriver Create(string? kind) => kind switch
    {
        SerialStepper => new SerialStepper.SerialStepperDriver(),
        _             => new STB4100.STB4100(),
    };
}
