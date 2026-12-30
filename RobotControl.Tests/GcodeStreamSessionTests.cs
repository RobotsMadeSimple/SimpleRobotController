using System;
using System.Collections.Concurrent;
using System.Threading;
using System.Threading.Tasks;
using Controller.RobotControl;
using Controller.RobotControl.Gcode;

namespace RobotControl.Tests;

/// <summary>The streaming session translates lines to queued moves and guards the motion queue.
/// The controller is constructed but not Start()ed, so no motion thread drains the queue.</summary>
public class GcodeStreamSessionTests
{
    private static readonly CancellationToken None = CancellationToken.None;

    private static GcodeStreamSession Open(out RobotController robot, Action<RobotController>? setup = null)
    {
        robot = new RobotController().WithIdentityKinematics();
        robot.Config.GcodeSpindleOutputType = "stb";
        setup?.Invoke(robot);
        Assert.True(GcodeStreamSession.TryCreate(robot, out var session, out var err), err);
        return session!;
    }

    [Fact]
    public void A_line_becomes_a_queued_move()
    {
        using var s = Open(out var robot);
        Assert.Equal("ok", s.Feed("G21 G90", None));
        Assert.True(robot.QueuedCommands.IsEmpty);
        Assert.Equal("ok", s.Feed("G1 X10 Y5 F600", None));
        Assert.True(robot.QueuedCommands.TryDequeue(out var cmd));
        Assert.Equal(("MoveL", 10.0, 5.0), (cmd!.CommandType, cmd.X, cmd.Y));
        Assert.Equal(10.0, cmd.Speed!.Value, 6);
    }

    [Fact]
    public void An_arc_goes_out_as_one_path()
    {
        using var s = Open(out var robot);
        s.Feed("G1 X10 Y0 F600", None);
        Assert.Equal("ok", s.Feed("G3 X0 Y10 I-10 J0", None));
        Assert.Equal(2, robot.QueuedCommands.Count);
        robot.QueuedCommands.TryDequeue(out _);
        robot.QueuedCommands.TryDequeue(out var arc);
        Assert.Equal("StartContinuous", arc!.CommandType);
        Assert.Equal(0, arc.Waypoints![^1].X);
    }

    [Fact]
    public void A_bad_line_is_an_error_and_the_next_one_still_runs()
    {
        using var s = Open(out _);
        Assert.StartsWith("error:G55", s.Feed("G55 X1", None));
        Assert.Equal("ok", s.Feed("G1 X1 F60", None));
    }

    [Fact]
    public async Task The_spindle_waits_for_the_moves_before_it()
    {
        using var s = Open(out var robot);
        s.Feed("G1 X10 F600", None);
        var m3 = Task.Run(() => s.Feed("M3 S1", None));
        await Task.Delay(100);
        Assert.False(m3.IsCompleted);
        Assert.False(robot.stb.Output1);
        robot.QueuedCommands.TryDequeue(out _); // the move is done
        Assert.Equal("ok", await m3.WaitAsync(TimeSpan.FromSeconds(5)));
        Assert.True(robot.stb.Output1);
    }

    [Fact]
    public void A_stop_switches_the_torch_off()
    {
        using var s = Open(out var robot, r => { r.Config.GcodeCoolantOutputType = "stb"; r.Config.GcodeCoolantOutputPin = 2; });
        Assert.Equal("ok", s.Feed("M7", None));
        Assert.True(robot.stb.Output2);
        s.Stop();
        Assert.False(robot.stb.Output2);
        Assert.Equal("ok", s.Feed("$X", None));
        Assert.Equal("ok", s.Feed("M7", None)); // on again, not taken to be on still
        Assert.True(robot.stb.Output2);
        s.Dispose();
        Assert.False(robot.stb.Output2);
    }

    [Fact]
    public async Task Stop_gets_through_a_full_queue_and_locks_until_X()
    {
        using var s = Open(out var robot);
        var replies = new BlockingCollection<string>();
        s.Start(replies.Add);
        s.Submit("M3 S1");
        for (int i = 1; i <= 30; i++) s.Submit($"G1 X{i} F600");
        for (int i = 0; i < 17; i++) Assert.Equal("ok", Take(replies)); // M3, then the 16 that fit
        await Task.Delay(50);
        Assert.Equal(16, robot.QueuedCommands.Count);

        s.Stop();
        Assert.False(robot.stb.Output1);
        for (int i = 0; i < 14; i++) Assert.StartsWith("error:Stopped", Take(replies)); // every waiting line is answered
        Assert.StartsWith("<Alarm", s.Status());

        robot.QueuedCommands.Clear(); // what the motion thread does on a hard stop
        s.Submit("G1 X5");
        Assert.StartsWith("error:Stopped", Take(replies));
        s.Submit("$X");
        Assert.Equal("ok", Take(replies));
        s.Submit("G91 G1 X5"); // relative to where the robot really is (0), not to line 16
        Assert.Equal("ok", Take(replies));
        Assert.True(robot.QueuedCommands.TryDequeue(out var cmd));
        Assert.Equal(5, cmd!.X);
    }

    [Fact]
    public void A_pause_holds_until_continue()
    {
        using var s = Open(out _);
        var replies = new BlockingCollection<string>();
        s.Start(replies.Add);
        s.Submit("M0");
        Assert.False(replies.TryTake(out _, 100));
        Assert.StartsWith("<Hold", s.Status());
        s.Continue();
        Assert.Equal("ok", Take(replies));
    }

    private static string Take(BlockingCollection<string> replies)
    {
        Assert.True(replies.TryTake(out var r, 5000), "no reply");
        return r!;
    }

    [Fact]
    public void A_second_session_is_refused_until_the_first_closes()
    {
        var first = Open(out var robot);
        Assert.False(GcodeStreamSession.TryCreate(robot, out var second, out var err));
        Assert.Null(second);
        Assert.Contains("active", err);
        first.Dispose();
        Assert.False(robot.GcodeStreamActive);
        Assert.True(GcodeStreamSession.TryCreate(robot, out var third, out _));
        third!.Dispose();
    }
}
