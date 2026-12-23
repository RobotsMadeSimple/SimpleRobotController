using System.IO;
using System.IO.Ports;
using System.Runtime.Versioning;
using System.Text;
using Microsoft.Win32;

namespace Controller.RobotControl.Serial
{
    /// <summary>
    /// Shared plumbing for a device that talks ASCII newline-terminated lines over a
    /// serial port and is discovered by probing candidate ports with "ID?" until one
    /// answers "ID:&lt;id&gt;" (optionally followed by ";fw=&lt;ver&gt;;caps=&lt;a,b,c&gt;" — see
    /// <see cref="FirmwareInfo"/>). Both <c>NanoDevice</c> and <c>AuxAxisDevice</c> are
    /// this shape: auto-discover on a background thread, reconnect every 3s while
    /// disconnected, drain an outbound command queue every read-loop tick, and parse
    /// inbound lines with a device-specific protocol.
    ///
    /// What differs between devices is expressed through the abstract/virtual members
    /// below rather than subclasses re-implementing the loop:
    ///   - <see cref="ProbeAttempts"/> / <see cref="ProbeResponseDelayMs"/> — how hard
    ///     to retry the "ID?" probe on a candidate port.
    ///   - <see cref="KeepProbePortOpenForSession"/> — AuxAxisDevice keeps the probe's
    ///     SerialPort open and reuses it for the session (avoids a second DTR reset);
    ///     NanoDevice closes the probe and reopens a fresh SerialPort for the session
    ///     (its original behaviour, preserved as-is).
    ///   - <see cref="CatchIOException"/> — AuxAxisDevice treats a mid-session
    ///     IOException (USB unplugged) as a normal disconnect; NanoDevice does not
    ///     catch it here, so it propagates to the connection loop's catch-all instead
    ///     (this was NanoDevice's original behaviour and is preserved, not "fixed").
    ///   - <see cref="OnSessionStarted"/> / <see cref="OnLine"/> / <see cref="OnSessionEnded"/>
    ///     — device-specific handshake, protocol parsing, and disconnect cleanup.
    /// </summary>
    public abstract class SerialLineDevice : IDisposable
    {
        // ── Shared timing constants — identical across every current subclass ──────
        protected const int BaudRate             = 115200;
        protected const int ProbeWriteTimeoutMs   = 1000;

        /// <summary>Delay between reconnect attempts. A const for the probing devices; overridable
        /// so a fixed-port device (no boot window to respect) can retry its one port more snappily.</summary>
        protected virtual int ReconnectDelayMs    => 3000;

        // ── Fixed-port (no ID? probe) hooks — GenericSerialDevice ──────────────────
        /// <summary>True (default) to discover the device by probing candidate ports with "ID?".
        /// Nano/Aux keep this true. A subclass that sets it false + a <see cref="FixedPortName"/>
        /// opens that one user-chosen port directly, with no handshake.</summary>
        protected virtual bool UsesIdProbe => true;

        /// <summary>When <see cref="UsesIdProbe"/> is false, the single port to open. Null = none.</summary>
        protected virtual string? FixedPortName => null;

        /// <summary>Baud for the fixed-port path (the probing path always uses <see cref="BaudRate"/>).</summary>
        protected virtual int ConfiguredBaud => BaudRate;

        /// <summary>Fixed-port path only: whether a connection is currently wanted (manual connect/disconnect).</summary>
        protected virtual bool WantConnection => true;

        /// <summary>Session read timeout — the longest a queued command waits for an idle read loop
        /// to come round and send it. Short so the write queue is serviced promptly.</summary>
        protected virtual int SessionReadTimeoutMs => 100;

        // ── Probe timing — overridable per device ─────────────────────────────────
        /// <summary>Read timeout for one "ID?" probe attempt. Short + many attempts = poll across
        /// the boot window (catch the device the instant it answers); long + one attempt = a single
        /// shot at a fixed offset (races a slow boot).</summary>
        protected virtual int ProbeReadTimeoutMs   => 2500;

        /// <summary>Initial grace after opening a port before the first probe — the Arduino reboots on
        /// the DTR toggle that opening causes, so give it a head start before pinging.</summary>
        protected virtual int PostOpenResetDelayMs => 2000;

        // ── Per-device knobs ────────────────────────────────────────────────────
        /// <summary>Log prefix tag, e.g. "Nano" / "AuxAxis" — lines read "[{DeviceTag}:{Id}] ...".</summary>
        protected abstract string DeviceTag { get; }

        /// <summary>Background thread Name prefix (kept distinct from <see cref="DeviceTag"/> to match original naming).</summary>
        protected abstract string ThreadNamePrefix { get; }

        /// <summary>Number of "ID?" probe attempts per candidate port before giving up on it.</summary>
        protected abstract int ProbeAttempts { get; }

        /// <summary>Delay after writing "ID?" before reading the response.</summary>
        protected abstract int ProbeResponseDelayMs { get; }

        /// <summary>
        /// True to keep the probe's already-open SerialPort for the session (AuxAxisDevice —
        /// avoids a second reset). False to close the probe and open a fresh SerialPort for
        /// the session (NanoDevice's original behaviour).
        /// </summary>
        protected abstract bool KeepProbePortOpenForSession { get; }

        /// <summary>
        /// True to treat a mid-session IOException (e.g. USB unplugged) as a normal
        /// disconnect. False leaves it uncaught here — it propagates to the connection
        /// loop's catch-all, matching NanoDevice's original (unhandled) behaviour.
        /// </summary>
        protected virtual bool CatchIOException => false;

        /// <summary>Verb used in the connection loop's unhandled-error log line.</summary>
        protected virtual string UnhandledErrorLogVerb => "Unhandled error";

        /// <summary>WriteTimeout applied when NanoDevice-style subclasses reopen a fresh session port.</summary>
        protected virtual int SessionWriteTimeoutMs => 2000;

        /// <summary>Name of the Arduino sketch this device runs (e.g. "NanoEdgeDevice") — quoted in
        /// capability-refusal errors so the operator knows what to flash.</summary>
        public abstract string SketchName { get; }

        // ── Identity / public state ────────────────────────────────────────────
        public string  Id        { get; }
        public string  Name      { get; }
        public string? PortName  { get; private set; }
        public bool    Connected { get; private set; }

        /// <summary>
        /// Firmware version + capabilities from the board's "ID?" reply. <see cref="FirmwareInfo.Unknown"/>
        /// before the first handshake, for a legacy board, and again after a disconnect. Settable from
        /// tests only.
        /// </summary>
        public FirmwareInfo Firmware { get; internal set; } = FirmwareInfo.Unknown;

        /// <summary>
        /// Refuse <paramref name="feature"/> when this board is known to lack <paramref name="capability"/>
        /// (see <see cref="FirmwareGate.Require"/>). A legacy board (capabilities unknown) is never refused.
        /// </summary>
        public void RequireCapability(string capability, string feature) =>
            FirmwareGate.Require(Firmware, Id, capability, feature, SketchName);

        /// <summary>Fired on the device thread when the connection is established or lost.</summary>
        public event Action<bool>? ConnectionChanged;

        protected string LogPrefix => $"{DeviceTag}:{Id}";

        // ── Shared mutable state ───────────────────────────────────────────────
        protected readonly object        _lock         = new();
        protected readonly Queue<string> _commandQueue = new();

        private SerialPort? _port;
        private Thread?     _thread;
        private volatile bool _running;

        // Port that last answered our ID probe — tried first on reconnect.
        private string? _lastGoodPort;

        protected SerialLineDevice(string id, string name)
        {
            Id   = id;
            Name = name;
        }

        // ── Lifecycle ──────────────────────────────────────────────────────────

        public void Start()
        {
            _running = true;
            _thread  = new Thread(ConnectionLoop)
            {
                IsBackground = true,
                Name         = $"{ThreadNamePrefix}-{Id}"
            };
            _thread.Start();
        }

        public void Stop()
        {
            _running = false;
            try { _port?.Close(); } catch { }
        }

        public void Dispose() => Stop();

        // ── Connection loop ────────────────────────────────────────────────────

        private void ConnectionLoop()
        {
            while (_running)
            {
                SerialPort? port = null;
                try
                {
                    port = ScanForDevice();
                    if (port == null) { Thread.Sleep(ReconnectDelayMs); continue; }
                    RunSession(port);
                }
                catch (Exception ex)
                {
                    Console.WriteLine($"[{LogPrefix}] {UnhandledErrorLogVerb}: {ex.Message}");
                }
                finally
                {
                    if (port != null) SerialPortRegistry.Release(port.PortName, Id);
                }

                if (Connected)
                {
                    Connected = false;
                    PortName  = null;
                    Firmware  = FirmwareInfo.Unknown;   // re-learned on the next handshake
                    ConnectionChanged?.Invoke(false);
                }

                if (_running) Thread.Sleep(ReconnectDelayMs);
            }
        }

        /// <summary>
        /// Candidate ports in probe order. The OS knows each port's adapter type but not which
        /// device's firmware is on it (every CH340 shares one USB VID/PID), so we still send "ID?"
        /// to confirm identity — but we only probe ports that could plausibly be ours, and the most
        /// likely first. Built-in UARTs (COM1) and Bluetooth SPP ports look identical to a silent
        /// device while probing and each costs a full boot-window, so they go last (Windows) or are
        /// dropped entirely (Linux, where only ttyUSB/ttyACM carry our devices). The last known-good
        /// port is always tried first so reconnects are near-instant.
        /// </summary>
        private IEnumerable<string> CandidatePorts()
        {
            var all = SerialPort.GetPortNames();
            IEnumerable<string> ports = all;

            if (OperatingSystem.IsWindows())
            {
                // Our devices are USB-serial adapters (CH340). Windows lumps every port into "COMx"
                // with no naming hint, and the CH340's SERIALCOMM device name ("\Device\Serial3") is
                // indistinguishable from a built-in UART's — so identify USB ports by their presence
                // under Enum\USB and probe those first; built-in UARTs (COM1) and Bluetooth go last.
                var usb = WindowsUsbComPorts();
                if (usb.Count > 0)
                    ports = ports.OrderBy(p => usb.Contains(p) ? 0 : 1).ToList();
            }
            else
            {
                // Linux names make the distinction directly: USB adapters are ttyUSB*/ttyACM*,
                // built-in UARTs are ttyS* (dropped). Equivalent to the Windows Enum\USB filter.
                var usb = all.Where(p => p.Contains("ttyUSB") || p.Contains("ttyACM")).ToArray();
                if (usb.Length > 0) ports = usb;
            }

            if (_lastGoodPort != null)
                ports = ports.OrderByDescending(p => p == _lastGoodPort);

            return ports.ToList();
        }

        /// <summary>
        /// The set of COM ports that belong to a USB device, read from the Windows registry
        /// (HKLM\SYSTEM\CurrentControlSet\Enum\USB\&lt;vid&amp;pid&gt;\&lt;instance&gt;\Device Parameters\PortName).
        /// A USB-serial adapter (CH340 etc.) appears here; a built-in 16550 UART (ACPI) and a
        /// Bluetooth SPP port (BTHENUM) do not. Stale entries for ports not currently present are
        /// harmless — they're intersected against the live port list by the caller. Empty on any
        /// error, which degrades to "probe every port" (the prior behaviour).
        /// </summary>
        [SupportedOSPlatform("windows")]
        private static HashSet<string> WindowsUsbComPorts()
        {
            var ports = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
            try
            {
                using var usb = Registry.LocalMachine.OpenSubKey(@"SYSTEM\CurrentControlSet\Enum\USB");
                if (usb == null) return ports;
                foreach (var vidPid in usb.GetSubKeyNames())
                {
                    using var dev = usb.OpenSubKey(vidPid);
                    if (dev == null) continue;
                    foreach (var instance in dev.GetSubKeyNames())
                    {
                        using var parms = dev.OpenSubKey($@"{instance}\Device Parameters");
                        if (parms?.GetValue("PortName") is string com && !string.IsNullOrEmpty(com))
                            ports.Add(com);
                    }
                }
            }
            catch { }
            return ports;
        }

        /// <summary>
        /// Probes candidate ports for our device. Returns an OPEN SerialPort ready for
        /// the session on a match (either the reused probe port, or a freshly reopened
        /// one — see <see cref="KeepProbePortOpenForSession"/>), or null if not found.
        /// </summary>
        private SerialPort? ScanForDevice()
        {
            // Fixed-port path (GenericSerialDevice): no ID? probe, no candidate scan — just open the
            // one user-chosen port at the configured framing and run the normal session/reconnect loop.
            if (!UsesIdProbe && FixedPortName is { } fixedPort)
                return ScanFixedPort(fixedPort);

            foreach (string portName in CandidatePorts())
            {
                if (!_running) return null;
                // Skip ports another device already owns — opening one would
                // DTR-reset that device's Arduino.
                if (SerialPortRegistry.IsClaimedByOther(portName, Id)) continue;

                SerialPort? probe = null;
                bool matched = false;
                try
                {
                    // Serialize probes on this port so two scanners can't open it at once.
                    lock (SerialPortRegistry.LockFor(portName))
                    {
                        if (SerialPortRegistry.IsClaimedByOther(portName, Id)) continue;

                        probe = new SerialPort(portName, BaudRate)
                        {
                            ReadTimeout  = ProbeReadTimeoutMs,
                            WriteTimeout = ProbeWriteTimeoutMs,
                            NewLine      = "\n",
                        };
                        probe.Open();

                        // Arduino resets on DTR toggle when the port opens — wait for boot
                        Thread.Sleep(PostOpenResetDelayMs);
                        probe.DiscardInBuffer();

                        for (int attempt = 0; attempt < ProbeAttempts && _running; attempt++)
                        {
                            probe.WriteLine("ID?");
                            Thread.Sleep(ProbeResponseDelayMs);

                            string line;
                            try { line = probe.ReadLine().Trim(); }
                            catch (TimeoutException) { continue; }

                            // Legacy boards answer "ID:<id>"; 1.1.0+ append ";fw=<ver>;caps=<a,b,c>".
                            if (FirmwareInfo.TryParseHandshake(line, Id, out var firmware))
                            {
                                matched       = true;
                                Firmware      = firmware;
                                _lastGoodPort = portName;
                                SerialPortRegistry.Claim(portName, Id);

                                if (KeepProbePortOpenForSession)
                                {
                                    probe.ReadTimeout = SessionReadTimeoutMs; // fast servicing during the session
                                    return probe;
                                }

                                try { probe.Close(); probe.Dispose(); } catch { }
                                var session = OpenSessionPort(portName);
                                Thread.Sleep(PostOpenResetDelayMs); // second reset delay after the real open
                                return session;
                            }
                        }
                    }
                }
                catch { }
                finally
                {
                    if (!matched) { try { probe?.Close(); probe?.Dispose(); } catch { } }
                }
            }

            return null;
        }

        /// <summary>
        /// Fixed-port open: respects <see cref="SerialPortRegistry"/> and <see cref="WantConnection"/>,
        /// opens the port via <see cref="CreateFixedPort"/>, claims it, and returns it ready for the
        /// session. Null (then the loop retries after <see cref="ReconnectDelayMs"/>) when a connection
        /// isn't wanted, the port is owned by another device, or the open failed (port absent/in use).
        /// </summary>
        private SerialPort? ScanFixedPort(string portName)
        {
            if (!_running || !WantConnection) return null;
            if (SerialPortRegistry.IsClaimedByOther(portName, Id)) return null;

            lock (SerialPortRegistry.LockFor(portName))
            {
                if (SerialPortRegistry.IsClaimedByOther(portName, Id)) return null;
                SerialPort? port = null;
                try
                {
                    port = CreateFixedPort(portName);
                    port.Open();
                    SerialPortRegistry.Claim(portName, Id);
                    return port;
                }
                catch
                {
                    try { port?.Close(); port?.Dispose(); } catch { }
                    return null;
                }
            }
        }

        /// <summary>Builds the SerialPort for the fixed-port path. Overridden by GenericSerialDevice to
        /// apply the configured baud/parity/stop/data framing and line ending.</summary>
        protected virtual SerialPort CreateFixedPort(string portName) =>
            new(portName, ConfiguredBaud)
            {
                ReadTimeout  = SessionReadTimeoutMs,
                WriteTimeout = SessionWriteTimeoutMs,
                NewLine      = "\n",
            };

        /// <summary>Closes the current session port (if any), ending the read/write loop so the
        /// connection loop reconnects (or stays idle while a connection isn't wanted).</summary>
        protected void DropConnection()
        {
            try { _port?.Close(); } catch { }
        }

        /// <summary>Writes raw text to the port with no appended terminator (the caller supplies any).</summary>
        protected void WriteRaw(string text)
        {
            try { _port?.Write(text); }
            catch (Exception ex) { Console.WriteLine($"[{LogPrefix}] Write error: {ex.Message}"); }
        }

        /// <summary>How one queued command is written during the session. Default = WriteLine (appends
        /// the port's NewLine). Overridden to apply a configurable line ending.</summary>
        protected virtual void WriteOutbound(string line) => SafeWrite(line);

        /// <summary>Opens a fresh session SerialPort for devices that don't keep the probe port open.</summary>
        protected virtual SerialPort OpenSessionPort(string portName)
        {
            var port = new SerialPort(portName, BaudRate)
            {
                ReadTimeout  = SessionReadTimeoutMs,
                WriteTimeout = SessionWriteTimeoutMs,
                NewLine      = "\n",
            };
            port.Open();
            return port;
        }

        /// <summary>Runs the connected session: handshake, then the read/write loop until disconnect.</summary>
        private void RunSession(SerialPort port)
        {
            _port     = port;
            PortName  = port.PortName;
            Connected = true;
            Console.WriteLine($"[{LogPrefix}] Connected on {port.PortName} — {Firmware.Describe()}");
            ConnectionChanged?.Invoke(true);

            OnSessionStarted(port);

            var readBuf  = new StringBuilder();
            var outgoing = new List<string>();

            while (_running && port.IsOpen)
            {
                // Drain outbound command queue. Dequeue under the lock, write outside it, so a
                // slow port write never holds _lock (readers of device state — the motion thread
                // sampling a live aux position — must not wait on serial I/O). Order is preserved.
                lock (_lock)
                {
                    while (_commandQueue.Count > 0)
                        outgoing.Add(_commandQueue.Dequeue());
                }
                foreach (var cmd in outgoing) WriteOutbound(cmd);
                outgoing.Clear();

                // Read one byte; ReadTimeout=SessionReadTimeoutMs means we spin back to flush the queue
                try
                {
                    int b = port.ReadByte();
                    if (b == '\n')
                    {
                        OnLine(readBuf.ToString().Trim());
                        readBuf.Clear();
                    }
                    else if (b != '\r' && b >= 0)
                    {
                        readBuf.Append((char)b);
                    }
                }
                catch (TimeoutException) { /* normal — no data this tick */ }
                catch (InvalidOperationException) { break; /* port closed */ }
                // USB unplugged / device gone. On Windows a yanked USB-serial adapter can surface as
                // OperationCanceledException ("The operation was canceled") instead of an IOException.
                catch (Exception ex) when (CatchIOException && ex is IOException or OperationCanceledException) { break; }
            }

            try { _port.Close(); } catch { }
            _port = null;

            OnSessionEnded();
        }

        protected void SafeWrite(string line)
        {
            try { _port?.WriteLine(line); }
            catch (Exception ex) { Console.WriteLine($"[{LogPrefix}] Write error: {ex.Message}"); }
        }

        // ── Hooks for subclasses ───────────────────────────────────────────────

        /// <summary>Called once the session port is open and Connected/PortName/ConnectionChanged are set. Send the handshake here.</summary>
        protected abstract void OnSessionStarted(SerialPort port);

        /// <summary>Called for each newline-terminated, trimmed line received during the session.</summary>
        protected abstract void OnLine(string line);

        /// <summary>Called after the session port is closed. Do device-specific cleanup (and logging) here.</summary>
        protected abstract void OnSessionEnded();
    }
}
