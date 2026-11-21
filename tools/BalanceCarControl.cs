using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Globalization;
using System.IO;
using System.IO.Ports;
using System.Linq;
using System.Runtime.InteropServices.WindowsRuntime;
using System.Text;
using System.Text.RegularExpressions;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using Windows.Devices.Bluetooth;
using Windows.Devices.Bluetooth.Advertisement;
using Windows.Devices.Bluetooth.GenericAttributeProfile;
using Windows.Storage.Streams;

internal sealed class BalanceCarControl : Form
{
    private enum Operation { Scan, Connect, Disconnect, Upload, Start, Stop, StartLine, StopLine, Status, Pid }
    private enum LineRun { Off, Starting, Running, Stopping }
    private const string HelpPrefix = "HELP: GET|";

    private static readonly Color Canvas = Color.FromArgb(237, 242, 246);
    private static readonly Color Ink = Color.FromArgb(27, 43, 57);
    private static readonly Color Muted = Color.FromArgb(83, 103, 119);
    private static readonly Color Border = Color.FromArgb(214, 224, 232);
    private static readonly Color Accent = Color.FromArgb(11, 105, 94);
    private static readonly Color Danger = Color.FromArgb(154, 49, 53);
    private static readonly string[] PidNames = { "角度环", "速度环", "转向环" };
    private static readonly string[] PidUnits = { "°", "计数/10 ms", "计数/10 ms" };

    private readonly string appPath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "..", "App");
    private readonly ComboBox devicePicker = new ComboBox();
    private readonly Button scanButton = new Button();
    private readonly Button connectButton = new Button();
    private readonly Button uploadButton = new Button();
    private readonly Button startButton = new Button();
    private readonly Button stopButton = new Button();
    private readonly Button startLineButton = new Button();
    private readonly Button stopLineButton = new Button();
    private readonly Button statusButton = new Button();
    private readonly Label state = new Label();
    private readonly Label feedback = new Label();
    private readonly StatusPanel statusPanel;
    private readonly System.Windows.Forms.Timer poll = new System.Windows.Forms.Timer();
    private readonly Stopwatch statusPoll = Stopwatch.StartNew();
    private HashSet<ulong> previousScan;
    private BleLink ble;
    private SerialPort serial;
    private StatusCapture capture;
    private CancellationTokenSource request;
    private Operation activeOperation;
    private Operation? pendingOperation;
    private bool running;
    private LineRun lineRun;
    private bool legacyStatus;
    private bool pidUnavailable;
    private bool closing;
    private bool allowClose;

    private bool Connected { get { return ble != null || serial != null; } }
    private bool Collecting { get { return capture != null && capture.Collecting; } }

    [STAThread]
    private static void Main()
    {
        Application.EnableVisualStyles();
        Application.SetCompatibleTextRenderingDefault(false);
        Application.Run(new BalanceCarControl());
    }

    internal BalanceCarControl()
    {
        Text = "BalanceCar 蓝牙控制";
        StartPosition = FormStartPosition.CenterScreen;
        Font = new Font("Microsoft YaHei UI", 10F);
        AutoScaleMode = AutoScaleMode.Font;
        AutoScaleDimensions = CurrentAutoScaleDimensions;
        ClientSize = new Size(1000, 620);
        MinimumSize = SizeFromClientSize(new Size(850, 566));
        BackColor = Canvas;
        ForeColor = Ink;

        var page = Grid(1, 3);
        page.Padding = new Padding(24, 16, 24, 24);
        page.RowStyles.Add(new RowStyle(SizeType.Absolute, 62));
        page.RowStyles.Add(new RowStyle(SizeType.Absolute, 68));
        page.RowStyles.Add(new RowStyle(SizeType.Percent, 100));

        var header = Grid(2, 1);
        header.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
        header.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 318));
        var title = TextLabel("BalanceCar 控制台");
        title.Font = new Font(Font.FontFamily, 22F, FontStyle.Bold);
        header.Controls.Add(title, 0, 0);
        state.Text = "未连接";
        state.Dock = DockStyle.Fill;
        state.TextAlign = ContentAlignment.MiddleRight;
        state.AutoEllipsis = true;
        header.Controls.Add(state, 1, 0);
        page.Controls.Add(header, 0, 0);

        var connection = Grid(4, 1);
        StyleSurface(connection, new Padding(16, 9, 16, 9));
        connection.Margin = new Padding(0, 0, 0, 14);
        connection.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 50));
        connection.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
        connection.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 94));
        connection.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 94));
        connection.Controls.Add(TextLabel("设备"), 0, 0);

        devicePicker.Anchor = AnchorStyles.Left | AnchorStyles.Right;
        devicePicker.Margin = Padding.Empty;
        devicePicker.DropDownWidth = 550;
        devicePicker.DropDownStyle = ComboBoxStyle.DropDownList;
        devicePicker.SelectedIndexChanged += (sender, args) => UpdateButtons();

        SetButton(scanButton, "扫描", Color.White, Ink, () => PerformAsync(Operation.Scan));
        SetButton(connectButton, "连接", Accent, Color.White, ToggleConnectionAsync);
        scanButton.Margin = connectButton.Margin = new Padding(8, 0, 0, 0);
        connection.Controls.Add(devicePicker, 1, 0);
        connection.Controls.Add(scanButton, 2, 0);
        connection.Controls.Add(connectButton, 3, 0);
        page.Controls.Add(connection, 0, 1);

        var body = Grid(2, 1);
        body.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 246));
        body.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
        body.Controls.Add(BuildControls(), 0, 0);
        SetButton(statusButton, "获取状态", Accent, Color.White, ToggleCaptureAsync);
        statusPanel = new StatusPanel(statusButton);
        body.Controls.Add(statusPanel, 1, 0);
        page.Controls.Add(body, 0, 2);
        Controls.Add(page);

        RefreshDevices(new BleTarget[0]);
        UpdateButtons();

        poll.Interval = 50;
        poll.Tick += async (sender, args) =>
        {
            if (closing || request != null || (!running && !Collecting)) return;

            if (statusPoll.ElapsedMilliseconds >= 500) await PerformAsync(Operation.Status);
            else if (Collecting && !pidUnavailable) await PerformAsync(Operation.Pid);
        };
        poll.Start();
    }

    private TableLayoutPanel BuildControls()
    {
        var actions = Grid(2, 5);
        StyleSurface(actions, new Padding(16));
        actions.Margin = new Padding(0, 0, 14, 0);
        actions.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50));
        actions.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50));
        actions.RowStyles.Add(new RowStyle(SizeType.Absolute, 38));
        for (int row = 1; row <= 3; row++) actions.RowStyles.Add(new RowStyle(SizeType.Absolute, 46));
        actions.RowStyles.Add(new RowStyle(SizeType.Percent, 100));

        var title = SectionTitle("车辆控制");
        actions.Controls.Add(title, 0, 0);
        actions.SetColumnSpan(title, 2);
        SetButton(startButton, "开启平衡", Color.White, Ink, () => PerformAsync(Operation.Start));
        SetButton(stopButton, "停止平衡", Color.FromArgb(252, 236, 236), Danger, () => PerformAsync(Operation.Stop));
        SetButton(startLineButton, "开始循迹", Color.FromArgb(228, 243, 239), Accent, () => PerformAsync(Operation.StartLine));
        SetButton(stopLineButton, "停止循迹", Color.White, Ink, () => PerformAsync(Operation.StopLine));
        SetButton(uploadButton, "下发配置", Color.White, Ink, () => PerformAsync(Operation.Upload));
        startButton.Margin = startLineButton.Margin = new Padding(0, 0, 4, 8);
        stopButton.Margin = stopLineButton.Margin = new Padding(4, 0, 0, 8);
        uploadButton.Margin = new Padding(0, 0, 0, 8);
        actions.Controls.Add(startButton, 0, 1);
        actions.Controls.Add(stopButton, 1, 1);
        actions.Controls.Add(startLineButton, 0, 2);
        actions.Controls.Add(stopLineButton, 1, 2);
        actions.Controls.Add(uploadButton, 0, 3);
        actions.SetColumnSpan(uploadButton, 2);

        feedback.Dock = DockStyle.Fill;
        feedback.ForeColor = Muted;
        feedback.Margin = new Padding(0, 12, 0, 0);
        feedback.Text = "首次识别小车时，先断电扫描，再上电重扫，核对新出现的设备地址。";
        actions.Controls.Add(feedback, 0, 4);
        actions.SetColumnSpan(feedback, 2);
        return actions;
    }

    private static TableLayoutPanel Grid(int columns, int rows)
    {
        return new TableLayoutPanel
        {
            Dock = DockStyle.Fill, Margin = Padding.Empty,
            ColumnCount = columns, RowCount = rows, GrowStyle = TableLayoutPanelGrowStyle.FixedSize
        };
    }

    private static Label TextLabel(string text)
    {
        return new Label
        {
            Text = text, Dock = DockStyle.Fill, Margin = Padding.Empty,
            TextAlign = ContentAlignment.MiddleLeft, AutoEllipsis = true
        };
    }

    private static Label SectionTitle(string text)
    {
        var title = TextLabel(text);
        title.Font = new Font("Microsoft YaHei UI", 14F, FontStyle.Bold);
        return title;
    }

    private static void StyleSurface(TableLayoutPanel table, Padding padding)
    {
        table.BackColor = Color.White;
        table.Padding = padding;
        table.Paint += (sender, args) =>
            ControlPaint.DrawBorder(args.Graphics, table.ClientRectangle, Border, ButtonBorderStyle.Solid);
    }

    private static void SetButton(Button button, string text, Color background, Color foreground, Func<Task> action)
    {
        button.Text = text;
        button.Dock = DockStyle.Fill;
        button.Margin = Padding.Empty;
        button.Cursor = Cursors.Hand;
        button.FlatStyle = FlatStyle.Flat;
        button.UseVisualStyleBackColor = false;
        button.FlatAppearance.BorderColor = background == Color.White ? Border : background;
        button.FlatAppearance.MouseOverBackColor = ControlPaint.Light(background, 0.17F);
        if (background == Color.White) button.FlatAppearance.MouseOverBackColor = Canvas;
        button.BackColor = background;
        button.ForeColor = foreground;
        button.EnabledChanged += (sender, args) =>
        {
            button.BackColor = button.Enabled ? background : Color.FromArgb(244, 247, 249);
            button.FlatAppearance.BorderColor = button.Enabled && background != Color.White ? background : Border;
        };
        button.Click += async (sender, args) => await action();
    }

    private Task ToggleConnectionAsync()
    {
        return PerformAsync(Connected ? Operation.Disconnect : Operation.Connect);
    }

    private async Task ToggleCaptureAsync()
    {
        if (capture != null)
        {
            if (request != null && !pendingOperation.HasValue &&
                (activeOperation == Operation.Pid || (!running && activeOperation == Operation.Status)))
                request.Cancel();
            SaveCapture();
            UpdateButtons();
            return;
        }
        if (!Connected) return;

        BeginCapture();
        if (lineRun != LineRun.Off) statusPanel.ShowPid();
        UpdateButtons();
        if (request == null) await PerformAsync(Operation.Pid);
    }

    private void BeginCapture()
    {
        pidUnavailable = false;
        legacyStatus = false;
        statusPoll.Restart();
        var target = devicePicker.SelectedItem as BleTarget;
        string device = target == null ? Convert.ToString(devicePicker.SelectedItem) : target.AddressText;
        capture = new StatusCapture(device);
        statusPanel.BeginCapture();
    }

    private void RefreshDevices(BleTarget[] devices)
    {
        object previous = devicePicker.SelectedItem;
        var previousBle = previous as BleTarget;
        string[] ports = SerialPort.GetPortNames().Distinct().OrderBy(p => p.Length).ThenBy(p => p).ToArray();
        devicePicker.Items.Clear();
        devicePicker.Items.AddRange(devices);
        devicePicker.Items.AddRange(ports);
        devicePicker.SelectedItem = previousBle == null ? previous :
            devices.FirstOrDefault(device => device.Address == previousBle.Address);
    }

    private async Task ScanAsync(CancellationToken token)
    {
        feedback.Text = "正在扫描附近的 BLE 设备…";
        BleTarget[] devices = await BleTarget.ScanAsync(token);
        if (previousScan != null)
            foreach (var device in devices) device.NewSinceScan = !previousScan.Contains(device.Address);
        previousScan = new HashSet<ulong>(devices.Select(device => device.Address));

        RefreshDevices(devices.OrderByDescending(device => device.MatchesModule)
            .ThenByDescending(device => device.NewSinceScan).ThenByDescending(device => device.Signal).ToArray());
        feedback.Text = devices.Length == 0 ? "没有扫描到 BLE 设备。请检查小车电源和电脑蓝牙。"
            : "按地址确认你的小车。出厂 BLE 名称为 XLBLE，可通过断电和上电重扫确认。";
    }

    private static readonly string[,] BalanceParameters =
    {
        { "A_KP", "angle_kp" }, { "A_KI", "angle_ki" }, { "A_KD", "angle_kd" },
        { "A_IMAX", "angle_integral_max" }, { "A_OFFSET", "angle_out_offset" }, { "A_SOFT", "angle_out_soft_zone" },
        { "S_KP", "speed_kp" }, { "S_KI", "speed_ki" }, { "S_KD", "speed_kd" }, { "S_IMAX", "speed_integral_max" },
        { "TURN", "turn_kp" }, { "T_KI", "turn_ki" }, { "T_KD", "turn_kd" },
        { "FALL", "fall_angle_deg" }, { "PZERO", "pitch_zero_deg" }, { "PSIGN", "pitch_sign" }, { "PAXIS", "pitch_axis" }
    };

    private static readonly string[,] LineParameters =
    {
        { "L_KP", "kp" }, { "L_KD", "kd" }, { "L_POSA", "pos_alpha" }, { "L_DA", "d_alpha" },
        { "L_DEAD", "pos_dead" }, { "L_STEERMAX", "steer_max" }, { "L_RAMP", "steer_ramp" },
        { "L_BASE", "speed_base" }, { "L_STRAIGHT", "speed_straight" }, { "L_STRAIGHTMS", "straight_ms" },
        { "L_LOSTMS", "lost_ms" }, { "L_SEARCH", "search_steer" }, { "L_SEARCHMS", "search_timeout_ms" },
        { "L_STARTMS", "start_ramp_ms" }, { "L_STOPMS", "stop_ramp_ms" }
    };

    private static IEnumerable<string> ReadSettings(string path, string variable, string[,] pairs)
    {
        string content = Regex.Replace(File.ReadAllText(path, Encoding.UTF8), @"/\*[\s\S]*?\*/|//[^\r\n]*", "");
        for (int index = 0; index < pairs.GetLength(0); index++)
        {
            string field = pairs[index, 1];
            Match match = Regex.Match(content, @"(?m)^[ \t]*" + variable + @"\." + field + @"[ \t]*=[ \t]*([^;]+);");
            string literal = match.Groups[1].Value.Trim();
            while (literal.StartsWith("(") && literal.EndsWith(")"))
                literal = literal.Substring(1, literal.Length - 2).Trim();
            Match number = Regex.Match(literal, @"^([+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?)[fFuUlL]*$");
            float value;
            if (!number.Success || !float.TryParse(number.Groups[1].Value, NumberStyles.Float,
                CultureInfo.InvariantCulture, out value) || float.IsInfinity(value))
                throw new FormatException(Path.GetFileName(path) + " 中的 " + field + " 需要填写数值。");
            yield return "SET " + pairs[index, 0] + " " + value.ToString("R", CultureInfo.InvariantCulture);
        }
    }

    private void UpdateButtons()
    {
        bool busy = request != null;
        bool connected = Connected;
        devicePicker.Enabled = scanButton.Enabled = !busy && !connected;
        connectButton.Text = connected ? "断开" : "连接";
        bool controlReady = connected && (!busy || (IsTelemetry(activeOperation) && !pendingOperation.HasValue));
        connectButton.Enabled = !running && (controlReady || (!busy && devicePicker.SelectedItem != null));
        uploadButton.Enabled = controlReady;
        startButton.Enabled = controlReady && !running;
        startLineButton.Enabled = controlReady && lineRun == LineRun.Off;
        stopLineButton.Enabled = controlReady && (lineRun == LineRun.Starting || lineRun == LineRun.Running);
        statusButton.Text = Collecting ? "停止采集" : capture != null ? "重试保存" : "获取状态";
        statusButton.Enabled = !closing && (capture != null || (connected && (!busy || activeOperation != Operation.Connect)));
        stopButton.Enabled = connected && (!busy ||
            (activeOperation != Operation.Connect && activeOperation != Operation.Stop && pendingOperation != Operation.Stop));
        state.ForeColor = running ? Accent : connected ? Ink : Muted;
    }

    private static bool IsTelemetry(Operation operation)
    {
        return operation == Operation.Status || operation == Operation.Pid;
    }

    private void QueueOperation(Operation operation)
    {
        if (pendingOperation == Operation.Stop || activeOperation == Operation.Stop) return;
        pendingOperation = operation;
        request.Cancel();
        if (operation == Operation.Stop) feedback.Text = "正在停止小车…";
        UpdateButtons();
    }

    private async Task PerformAsync(Operation operation)
    {
        if (request != null)
        {
            if ((operation == Operation.Stop && stopButton.Enabled) ||
                (IsTelemetry(activeOperation) && !IsTelemetry(operation) && !pendingOperation.HasValue))
                QueueOperation(operation);
            return;
        }
        if (!Connected && operation != Operation.Scan && operation != Operation.Connect) return;

        while (true)
        {
            pendingOperation = null;
            await ExecuteAsync(operation);
            if (!Connected || !pendingOperation.HasValue) break;
            operation = pendingOperation.Value;
        }

        UpdateButtons();
        if (closing)
        {
            allowClose = true;
            Close();
        }
    }

    private async Task ExecuteAsync(Operation operation)
    {
        var requestedCapture = IsTelemetry(operation) && Collecting ? capture : null;
        using (var source = new CancellationTokenSource())
        {
            request = source;
            activeOperation = operation;
            UpdateButtons();
            try
            {
                CancellationToken token = source.Token;
                if (operation == Operation.Scan)
                {
                    await ScanAsync(token);
                    return;
                }
                if (operation == Operation.Disconnect)
                {
                    Disconnect();
                    state.Text = "未连接";
                    feedback.Text = "";
                    return;
                }
                if (operation == Operation.Pid)
                {
                    await ReadPidAsync(requestedCapture, token);
                    return;
                }
                if (operation == Operation.Upload)
                {
                    await UploadSettingsAsync(token);
                    return;
                }
                if (operation == Operation.Connect)
                {
                    object target = devicePicker.SelectedItem;
                    if (target == null) return;
                    feedback.Text = "正在连接并读取小车状态…";
                    var device = target as BleTarget;
                    if (device != null) ble = await BleLink.OpenAsync(device, token);
                    else serial = await Task.Run(() => OpenSerial((string)target));
                }

                if (operation == Operation.Connect || operation == Operation.Status)
                {
                    StatusReport report = await ReadStatusAsync(token);
                    token.ThrowIfCancellationRequested();
                    ApplyStatus(report, operation == Operation.Connect);
                    if (requestedCapture != null && capture == requestedCapture && Collecting)
                    {
                        DateTimeOffset receivedAt = DateTimeOffset.Now;
                        capture.Add(receivedAt, report.Raw);
                        statusPanel.ShowReading(report, receivedAt, capture.Count);
                    }
                }
                else await ControlAsync(operation, token);
            }
            catch (OperationCanceledException) { }
            catch (Exception error)
            {
                if (operation == Operation.Pid)
                {
                    if (requestedCapture == capture && Collecting)
                        statusPanel.SetPidHint("PID 回执暂未收到，正在重试。");
                    return;
                }
                if (operation == Operation.Scan)
                {
                    RefreshDevices(new BleTarget[0]);
                    feedback.Text = error.Message;
                    return;
                }
                if (operation == Operation.Status && Collecting &&
                    (error is TimeoutException || error is InvalidDataException))
                {
                    state.Text = "车辆状态待确认";
                    return;
                }
                bool incompleteLegacy = error is TimeoutException && operation == Operation.Connect && legacyStatus;
                running = running || operation == Operation.Start || operation == Operation.StartLine;
                // 保留可能仍在运行的车辆连接，方便重试停止平衡。
                if (!pendingOperation.HasValue)
                {
                    if (!running) Disconnect();
                    else SaveCapture();
                }
                state.Text = running ? "车辆状态未知" : "未连接";
                feedback.Text = incompleteLegacy ? "旧固件的 GET 回执不完整。请烧录本项目的新版固件后重连。"
                    : ExchangeError(error);
            }
            finally
            {
                if (operation == Operation.Status || operation == Operation.Connect) statusPoll.Restart();
                request = null;
            }
        }
    }

    private async Task UploadSettingsAsync(CancellationToken token)
    {
        string[] commands;
        try
        {
            commands = ReadSettings(Path.Combine(appPath, "param.c"), "g_params", BalanceParameters)
                .Concat(ReadSettings(Path.Combine(appPath, "line_track.c"), "s_p", LineParameters)).ToArray();
        }
        catch (Exception error)
        {
            feedback.Text = error is FileNotFoundException || error is DirectoryNotFoundException
                ? "找不到 BalanceCar 的参数源文件，请从项目 tools 目录打开程序。" : error.Message;
            return;
        }

        int applied = 0;
        foreach (string command in commands)
        {
            string name = command.Split(' ')[1];
            feedback.Text = "正在下发 " + name + " · " + (applied + 1) + "/" + commands.Length;
            try
            {
                string reply = await ExchangeCommandAsync(command, "OK SET", token);
                token.ThrowIfCancellationRequested();
                if (reply == "OK SET")
                {
                    ++applied;
                    continue;
                }
                feedback.Text = name + " 被拒绝，已确认 " + applied + " 项。\r\n" + reply;
            }
            catch (OperationCanceledException) { throw; }
            catch (Exception error)
            {
                feedback.Text = name + " 未确认，已确认 " + applied + " 项。\r\n" + ExchangeError(error);
            }
            return;
        }
        feedback.Text = "已确认 " + applied + " 项参数，本次上电生效。";
    }

    private async Task ControlAsync(Operation operation, CancellationToken token)
    {
        string command;
        string expected;
        switch (operation)
        {
            case Operation.Start:
                command = "ENABLE";
                expected = "OK ENABLE";
                feedback.Text = "正在开启平衡…";
                break;
            case Operation.StartLine:
                command = "START";
                expected = "OK START";
                feedback.Text = "正在开始循迹…";
                break;
            case Operation.StopLine:
                command = "STOP";
                expected = "OK STOP ";
                feedback.Text = "正在停止循迹…";
                break;
            default:
                command = "DISABLE";
                expected = "OK DISABLE";
                feedback.Text = "正在停止平衡…";
                break;
        }

        string reply = await ExchangeCommandAsync(command, expected, token);
        token.ThrowIfCancellationRequested();
        ApplyControlReply(operation, reply);
    }

    private Task<string> ExchangeCommandAsync(string command, string expected, CancellationToken token)
    {
        bool matchPrefix = expected.EndsWith(" ", StringComparison.Ordinal);
        return ExchangeAsync(command, line =>
        {
            if (line == expected || (matchPrefix && line.StartsWith(expected, StringComparison.Ordinal))) return line;
            return command != "DISABLE" && line.StartsWith("ERR ", StringComparison.Ordinal) ? line : null;
        }, token);
    }

    private Task<string> ExchangeAsync(string command, Func<string, string> accept, CancellationToken token, int replyTimeout = 1100)
    {
        return ble != null ? ble.ExchangeAsync(command, accept, token, replyTimeout)
            : Task.Run(() => ExchangeSerial(serial, command, accept, token, replyTimeout));
    }

    private static string CommandText(string command)
    {
        return command == "DISABLE" ? "\r\nDISABLE\r\n" : command + "\r\n";
    }

    private async Task<StatusReport> ReadStatusAsync(CancellationToken token)
    {
        // 即使查询被串口误读，新固件回的帮助也会列出它支持的命令。
        for (int attempt = 0; attempt < 2 && !legacyStatus; attempt++)
        {
            string compact = await ExchangeAsync("STATUS", line =>
                line.StartsWith("STATUS ", StringComparison.Ordinal) || line.StartsWith(HelpPrefix, StringComparison.Ordinal) ||
                line.StartsWith("ERR STATUS ", StringComparison.Ordinal) ? line : null, token);
            if (compact.StartsWith("STATUS ", StringComparison.Ordinal)) return new StatusReport(compact);
            if (compact.StartsWith("ERR STATUS ", StringComparison.Ordinal)) throw new InvalidDataException(compact);
            legacyStatus = !AdvertisesCommand(compact, "STATUS");
        }

        string[] prefixes = { "PHOTO RAW=", "IMU ST=", "IMU A=", "ATT P=", "ENC L=", "BAL EN=", "OUT L=", "LINE EN=" };
        var lines = new string[prefixes.Length];
        int next = 0;
        string report = await ExchangeAsync("GET", line =>
        {
            if (line.StartsWith(prefixes[0], StringComparison.Ordinal)) next = 0;
            if (!line.StartsWith(prefixes[next], StringComparison.Ordinal)) return null;
            lines[next++] = line;
            return next == lines.Length ? string.Join("\n", lines) : null;
        }, token);
        return new StatusReport(report);
    }

    private static bool AdvertisesCommand(string help, string command)
    {
        return help.Split('|').Contains(command, StringComparer.Ordinal);
    }

    private async Task ReadPidAsync(StatusCapture session, CancellationToken token)
    {
        if (session == null) return;
        string reply = await ExchangeAsync("PID", line =>
            line.StartsWith("PID ", StringComparison.Ordinal) || line.StartsWith(HelpPrefix, StringComparison.Ordinal) ||
            line.StartsWith("ERR PID ", StringComparison.Ordinal)
                ? line : null, token, 500);
        token.ThrowIfCancellationRequested();
        if (capture != session || !Collecting) return;
        if (reply.StartsWith(HelpPrefix, StringComparison.Ordinal))
        {
            if (AdvertisesCommand(reply, "PID")) statusPanel.SetPidHint("PID 查询收到了帮助回执，正在重试。");
            else
            {
                pidUnavailable = true;
                statusPanel.ShowPidUnavailable();
            }
            return;
        }

        PidSample sample;
        if (PidSample.TryParse(reply, out sample))
        {
            session.AddPid(DateTimeOffset.Now, reply, sample);
            statusPanel.AddPid(sample);
        }
        else statusPanel.SetPidHint("PID 回执不完整，正在重试。");
    }

    private static string ExchangeError(Exception error)
    {
        return error is TimeoutException ? "未收到小车回执，请检查连接和小车供电。" : error.Message;
    }

    private static SerialPort OpenSerial(string portName)
    {
        var port = new SerialPort(portName, 115200, Parity.None, 8, StopBits.One)
        {
            ReadTimeout = 100,
            WriteTimeout = 400,
            NewLine = "\n"
        };
        try { port.Open(); }
        catch (UnauthorizedAccessException)
        {
            port.Dispose();
            throw new IOException("串口无法打开，请关闭占用该串口的程序。");
        }
        catch { port.Dispose(); throw; }
        return port;
    }

    private static string ExchangeSerial(SerialPort port, string command, Func<string, string> accept,
        CancellationToken token, int replyTimeout)
    {
        token.ThrowIfCancellationRequested();
        port.DiscardInBuffer();
        port.Write(CommandText(command));
        var wait = Stopwatch.StartNew();
        while (wait.ElapsedMilliseconds < replyTimeout)
        {
            token.ThrowIfCancellationRequested();
            string line;
            try { line = port.ReadLine().TrimEnd('\r'); }
            catch (TimeoutException) { continue; }
            string reply = accept(line);
            if (reply != null) return reply;
        }
        throw new TimeoutException();
    }

    private static string StatusValue(string reply, string field)
    {
        Match value = Regex.Match(reply, @"(?:^| )" + field + @"=([^\s]+)");
        return value.Success ? value.Groups[1].Value : "—";
    }

    private void Disconnect()
    {
        running = false;
        lineRun = LineRun.Off;
        if (ble != null) ble.Dispose();
        if (serial != null) serial.Dispose();
        ble = null;
        serial = null;
        SaveCapture();
        legacyStatus = false;
        pidUnavailable = false;
    }

    private void ApplyControlReply(Operation operation, string reply)
    {
        if (reply.StartsWith("ERR ", StringComparison.Ordinal))
        {
            if (reply.StartsWith("ERR IMU", StringComparison.Ordinal)) feedback.Text = "IMU 未就绪，小车拒绝启动。";
            else if (reply == "ERR already running, STOP first") feedback.Text = "小车正在循迹，请先停止循迹。";
            else feedback.Text = reply;
            return;
        }

        switch (operation)
        {
            case Operation.Start:
                running = true;
                feedback.Text = "小车已开启平衡。";
                break;
            case Operation.Stop:
                running = false;
                lineRun = LineRun.Off;
                feedback.Text = "小车已停止平衡并关闭电机输出。";
                break;
            case Operation.StartLine:
                running = true;
                lineRun = LineRun.Starting;
                feedback.Text = "小车开始循迹起步。";
                if (capture == null) BeginCapture();
                statusPanel.ShowPid();
                break;
            case Operation.StopLine:
                lineRun = running && reply.StartsWith("OK STOP ramping", StringComparison.Ordinal) ? LineRun.Stopping : LineRun.Off;
                feedback.Text = lineRun == LineRun.Stopping ? "正在减速，停车后保持平衡。" : "循迹已结束。";
                break;
        }
        ShowVehicleState();
    }

    private void ApplyStatus(StatusReport report, bool connecting)
    {
        bool wasRunning = running;
        LineRun previousLineRun = lineRun;
        running = report.Balancing;
        lineRun = running ? report.Line : LineRun.Off;
        ShowVehicleState();
        if (connecting)
            feedback.Text = "已连接 BalanceCar。";
        if (wasRunning && !running)
            feedback.Text = "平衡已停止 · " + report.StopReason;
        else if (previousLineRun == LineRun.Stopping && lineRun == LineRun.Off)
            feedback.Text = "已停止循迹，平衡保持开启。";
    }

    private void ShowVehicleState()
    {
        state.Text = running ? "平衡已开启" : "平衡已停止";
        if (lineRun != LineRun.Off) state.Text += " · " + LineName(lineRun);
    }

    private static string LineName(LineRun value)
    {
        switch (value)
        {
            case LineRun.Off: return "循迹已关闭";
            case LineRun.Starting: return "循迹起步中";
            case LineRun.Running: return "循迹中";
            default: return "循迹减速中";
        }
    }

    private sealed class StatusReport
    {
        internal readonly string Raw;
        internal readonly bool Balancing;
        internal readonly LineRun Line;
        private readonly Dictionary<string, string> legacyValues;

        internal StatusReport(string report)
        {
            Raw = report.Replace("\n", " | ");
            if (!report.StartsWith("STATUS ", StringComparison.Ordinal))
            {
                string[] lines = report.Split('\n');
                legacyValues = new Dictionary<string, string>
                {
                    { "B", StatusValue(lines[0], "M") }, { "IMU", StatusValue(lines[1], "ST") },
                    { "RDY", StatusValue(lines[1], "RDY") }, { "P", StatusValue(lines[3], "P") },
                    { "SL", StatusValue(lines[4], "SL") }, { "SR", StatusValue(lines[4], "SR") },
                    { "L", StatusValue(lines[4], "L") }, { "R", StatusValue(lines[4], "R") },
                    { "EN", StatusValue(lines[5], "EN") }, { "WHY", StatusValue(lines[5], "WHY") },
                    { "PL", StatusValue(lines[6], "L") }, { "PR", StatusValue(lines[6], "R") },
                    { "RUN", StatusValue(lines[7], "RUN") }, { "STA", StatusValue(lines[7], "STA") },
                    { "POS", StatusValue(lines[7], "P") }, { "SP", StatusValue(lines[7], "SP") },
                    { "STEER", StatusValue(lines[7], "ST") }
                };
            }

            string enabled = Get("EN");
            int run;
            if ((enabled != "0" && enabled != "1") ||
                !int.TryParse(Get("RUN"), NumberStyles.None, CultureInfo.InvariantCulture, out run) ||
                run > (int)LineRun.Stopping || Get("WHY") == "—" || Get("STEER") == "—")
                throw new InvalidDataException("小车状态回执不完整。");
            Balancing = enabled == "1";
            Line = (LineRun)run;
        }

        internal string Get(string field)
        {
            if (legacyValues == null) return StatusValue(Raw, field);
            string value;
            return legacyValues.TryGetValue(field, out value) ? value : "—";
        }

        internal string StopReason
        {
            get
            {
                string reason = Get("WHY");
                switch (reason)
                {
                    case "0": return "—";
                    case "1": return "手动停止";
                    case "2": return "倾角超限";
                    case "3": return "IMU 失联";
                    case "4": return "电机堵转";
                    default: return "代码 " + reason;
                }
            }
        }
    }


    protected override void OnFormClosing(FormClosingEventArgs e)
    {
        if (!allowClose && (running || request != null))
        {
            e.Cancel = true;
            if (closing) return;
            closing = true;
            if (request == null) BeginInvoke(new Action(async () => await PerformAsync(Operation.Stop)));
            else if (activeOperation == Operation.Scan || activeOperation == Operation.Connect ||
                (IsTelemetry(activeOperation) && !running))
            {
                pendingOperation = null;
                request.Cancel();
            }
            else QueueOperation(Operation.Stop);
            return;
        }
        if (!SaveCapture() && MessageBox.Show(this, "本次采集日志尚未保存。关闭程序并丢弃这些数据？",
            "日志写入失败", MessageBoxButtons.YesNo, MessageBoxIcon.Warning, MessageBoxDefaultButton.Button2) != DialogResult.Yes)
        {
            closing = allowClose = false;
            e.Cancel = true;
            UpdateButtons();
            return;
        }
        capture = null;
        poll.Dispose();
        Disconnect();
        base.OnFormClosing(e);
    }

    private bool SaveCapture()
    {
        if (capture == null) return true;
        capture.Collecting = false;
        statusPanel.EndCapture(pidUnavailable);
        if (capture.Count == 0)
        {
            statusPanel.SetActivity("采集结束 · 本次未收到状态", Muted);
            capture = null;
            return true;
        }

        try
        {
            string path = capture.Save();
            statusPanel.ShowSaved(path, capture.Count, capture.PidCsvPath);
            capture = null;
            return true;
        }
        catch (IOException) { statusPanel.SetActivity("日志写入失败，请检查日志目录或磁盘空间。", Danger); }
        catch (UnauthorizedAccessException) { statusPanel.SetActivity("日志写入失败，请检查目录写入权限。", Danger); }
        return false;
    }

    private sealed class StatusCapture
    {
        private const string CsvHeader = "电脑接收时间,设备,时间段,回执时刻_ms,控制时刻_ms,曲线时间_ms,控制环,单位,有效,目标值,实测值,误差";
        private readonly string device;
        private readonly DateTimeOffset startedAt = DateTimeOffset.Now;
        private readonly StringBuilder log = new StringBuilder();
        private StringBuilder pidCsv;
        private uint? previousTick;
        private long elapsedMs;
        private int segment = 1;
        private string logPath;
        internal string PidCsvPath { get; private set; }
        internal bool Collecting = true;
        internal int Count { get; private set; }

        internal StatusCapture(string device)
        {
            this.device = device;
        }

        internal void Add(DateTimeOffset time, string reply)
        {
            log.Append(FormatTime(time))
                .Append('\t').Append(device).Append('\t').AppendLine(reply);
            ++Count;
        }

        internal void AddPid(DateTimeOffset time, string reply, PidSample sample)
        {
            if (previousTick.HasValue)
            {
                uint delta = unchecked(sample.Tick - previousTick.Value);
                if (delta > int.MaxValue)
                {
                    ++segment;
                    elapsedMs = sample.OldestReadingAgeMs();
                }
                else elapsedMs += delta;
            }
            else elapsedMs = sample.OldestReadingAgeMs();
            previousTick = sample.Tick;
            sample.ElapsedMs = elapsedMs;
            sample.Segment = segment;
            Add(time, reply);

            if (pidCsv == null) pidCsv = new StringBuilder().AppendLine(CsvHeader);
            string prefix = FormatTime(time) + ",\"" + device.Replace("\"", "\"\"") + "\"," +
                segment.ToString(CultureInfo.InvariantCulture) + "," + sample.Tick.ToString(CultureInfo.InvariantCulture) + ",";
            for (int loop = 0; loop < PidNames.Length; loop++)
            {
                bool valid = sample.HasLoop(loop);
                uint? controlTick = valid ? sample.ControlTick(loop) : null;
                pidCsv.Append(prefix).Append(controlTick.HasValue ? controlTick.Value.ToString(CultureInfo.InvariantCulture) : "")
                    .Append(',').Append(sample.TimeMs(loop).ToString(CultureInfo.InvariantCulture))
                    .Append(',').Append(PidNames[loop]).Append(',').Append(PidUnits[loop]).Append(',');
                if (valid)
                    pidCsv.AppendFormat(CultureInfo.InvariantCulture, "1,{0:G},{1:G},{2:G12}",
                        sample.Target[loop], sample.Actual[loop], sample.Target[loop] - sample.Actual[loop]).AppendLine();
                else pidCsv.AppendLine("0,,,");
            }
        }

        private static string FormatTime(DateTimeOffset time)
        {
            return time.ToString("yyyy-MM-dd HH:mm:ss.fff zzz", CultureInfo.InvariantCulture);
        }

        internal string Save()
        {
            string directory = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "logs");
            Directory.CreateDirectory(directory);
            if (logPath == null)
            {
                string name = "status-" + startedAt.ToString("yyyyMMdd-HHmmss-fff", CultureInfo.InvariantCulture);
                string path = Path.Combine(directory, name);
                if (File.Exists(path + ".log") || File.Exists(path + "-pid.csv"))
                    path += "-" + Path.GetFileNameWithoutExtension(Path.GetRandomFileName());
                logPath = path + ".log";
            }
            if (pidCsv != null && PidCsvPath == null)
            {
                string path = Path.Combine(directory, Path.GetFileNameWithoutExtension(logPath) + "-pid.csv");
                SaveText(path, pidCsv);
                PidCsvPath = path;
            }
            SaveText(logPath, log);
            return logPath;
        }

        private static void SaveText(string path, StringBuilder text)
        {
            // 先写入同目录的临时文件，写完再改名，避免把半截日志显示为已保存。
            string tempPath = Path.Combine(Path.GetDirectoryName(path), Path.GetRandomFileName());
            try
            {
                File.WriteAllText(tempPath, text.ToString(), Encoding.UTF8);
                File.Move(tempPath, path);
            }
            finally { File.Delete(tempPath); }
        }
    }

    private sealed class PidSample
    {
        internal uint Tick { get; private set; }
        internal int Valid { get; private set; }
        internal int Segment { get; set; }
        internal long ElapsedMs { get; set; }
        internal readonly double[] Target = new double[3];
        internal readonly double[] Actual = new double[3];
        private uint? angleTick;
        private uint? speedTick;

        internal bool HasLoop(int loop)
        {
            return (Valid & (1 << loop)) != 0;
        }

        internal uint? ControlTick(int loop)
        {
            return loop == 0 ? angleTick : speedTick;
        }

        internal long TimeMs(int loop)
        {
            uint? controlTick = ControlTick(loop);
            if (!HasLoop(loop) || !controlTick.HasValue) return ElapsedMs;
            return Math.Max(0L, ElapsedMs - unchecked(Tick - controlTick.Value));
        }

        internal uint OldestReadingAgeMs()
        {
            uint angleAge = HasLoop(0) && angleTick.HasValue ? unchecked(Tick - angleTick.Value) : 0U;
            uint speedAge = (HasLoop(1) || HasLoop(2)) && speedTick.HasValue ? unchecked(Tick - speedTick.Value) : 0U;
            return Math.Max(angleAge, speedAge);
        }

        internal static bool TryParse(string reply, out PidSample sample)
        {
            sample = null;
            uint tick;
            int valid;
            if (!uint.TryParse(StatusValue(reply, "T"), NumberStyles.None, CultureInfo.InvariantCulture, out tick) ||
                !int.TryParse(StatusValue(reply, "V"), NumberStyles.None, CultureInfo.InvariantCulture, out valid) ||
                valid > 7) return false;

            var reading = new PidSample { Tick = tick, Valid = valid };
            if (!ReadTick(reply, "AT", tick, (valid & 1) != 0, out reading.angleTick) ||
                !ReadTick(reply, "ST", tick, (valid & 6) != 0, out reading.speedTick)) return false;
            string[] fields = { "A", "S", "D" };
            for (int loop = 0; loop < fields.Length; loop++)
            {
                string[] pair = StatusValue(reply, fields[loop]).Split(',');
                if (pair.Length != 2 || !ReadNumber(pair[0], out reading.Target[loop]) ||
                    !ReadNumber(pair[1], out reading.Actual[loop])) return false;
            }
            sample = reading;
            return true;
        }

        private static bool ReadTick(string reply, string field, uint tick, bool valid, out uint? value)
        {
            value = null;
            string text = StatusValue(reply, field);
            if (text == "" || text == "—") return true;
            uint number;
            if (!uint.TryParse(text, NumberStyles.None, CultureInfo.InvariantCulture, out number) ||
                (valid && unchecked(tick - number) > int.MaxValue)) return false;
            value = number;
            return true;
        }

        private static bool ReadNumber(string text, out double value)
        {
            return double.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out value) &&
                !double.IsNaN(value) && Math.Abs(value) <= float.MaxValue;
        }
    }

    private sealed class StatusPanel : TableLayoutPanel
    {
        private readonly Label activity = TextLabel("待采集");
        private readonly Label[] metrics = new Label[3];
        private readonly Label[] detailValues = new Label[12];
        private readonly LinkLabel logLink = new LinkLabel();
        private readonly TabControl tabs = new TabControl { Dock = DockStyle.Fill, Margin = Padding.Empty };
        private readonly PidPanel pidPanel = new PidPanel();

        internal StatusPanel(Button captureButton)
        {
            Dock = DockStyle.Fill;
            Margin = Padding.Empty;
            ColumnCount = 1;
            RowCount = 4;
            StyleSurface(this, new Padding(17, 15, 17, 13));
            RowStyles.Add(new RowStyle(SizeType.Absolute, 39));
            RowStyles.Add(new RowStyle(SizeType.Absolute, 30));
            RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            RowStyles.Add(new RowStyle(SizeType.Absolute, 31));

            var header = Grid(2, 1);
            header.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            header.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 111));
            header.Controls.Add(SectionTitle("实时状态"), 0, 0);
            header.Controls.Add(captureButton, 1, 0);
            Controls.Add(header, 0, 0);
            activity.ForeColor = Muted;
            Controls.Add(activity, 0, 1);

            var overviewPage = new TabPage("车辆概览") { BackColor = Color.White, Padding = new Padding(5) };
            var pidPage = new TabPage("PID 曲线") { BackColor = Color.White, Padding = new Padding(9, 7, 9, 3) };
            tabs.TabPages.Add(overviewPage);
            tabs.TabPages.Add(pidPage);
            Controls.Add(tabs, 0, 2);
            pidPage.Controls.Add(pidPanel);

            var overview = Grid(1, 2);
            overview.RowStyles.Add(new RowStyle(SizeType.Absolute, 88));
            overview.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            overviewPage.Controls.Add(overview);

            var metricRow = Grid(3, 1);
            metricRow.Margin = new Padding(0, 4, 0, 12);
            string[] titles = { "车身倾角 (°)", "左轮速 (计数/10 ms)", "右轮速 (计数/10 ms)" };
            var metricFont = new Font("Consolas", 21F, FontStyle.Bold);
            for (int column = 0; column < metrics.Length; column++)
            {
                metricRow.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 1));
                var tile = Grid(1, 2);
                tile.Margin = new Padding(column == 0 ? 0 : 6, 0, column == metrics.Length - 1 ? 0 : 6, 0);
                tile.Padding = new Padding(11, 8, 11, 7);
                tile.BackColor = Color.FromArgb(240, 246, 248);
                tile.RowStyles.Add(new RowStyle(SizeType.Absolute, 23));
                tile.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
                var label = TextLabel(titles[column]);
                label.ForeColor = Muted;
                tile.Controls.Add(label, 0, 0);
                metrics[column] = TextLabel("—");
                metrics[column].Font = metricFont;
                metrics[column].ForeColor = Accent;
                tile.Controls.Add(metrics[column], 0, 1);
                metricRow.Controls.Add(tile, column, 0);
            }
            overview.Controls.Add(metricRow, 0, 0);

            string[] names = { "平衡状态", "循迹状态", "目标速度", "目标速差", "左 / 右 PWM", "俯仰角速度",
                "循迹位置", "探头位图", "左轮累计计数", "右轮累计计数", "停机原因", "IMU" };
            var details = Grid(4, names.Length / 2);
            for (int column = 0; column < 4; column++)
                details.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, column % 2 == 0 ? 21 : 29));
            for (int row = 0; row < details.RowCount; row++)
                details.RowStyles.Add(new RowStyle(SizeType.Percent, 1));
            for (int index = 0; index < names.Length; index++)
            {
                int column = index % 2 * 2;
                int row = index / 2;
                Color background = row % 2 == 0 ? Color.FromArgb(247, 250, 252) : Color.White;
                var label = TextLabel(names[index]);
                label.ForeColor = Muted;
                label.Padding = new Padding(8, 0, 0, 0);
                label.BackColor = background;
                details.Controls.Add(label, column, row);
                detailValues[index] = TextLabel("—");
                detailValues[index].BackColor = background;
                details.Controls.Add(detailValues[index], column + 1, row);
            }
            overview.Controls.Add(details, 0, 1);

            logLink.Dock = DockStyle.Fill;
            logLink.TextAlign = ContentAlignment.MiddleLeft;
            logLink.LinkColor = Accent;
            logLink.ActiveLinkColor = Ink;
            logLink.Margin = new Padding(0, 4, 0, 0);
            logLink.Visible = false;
            logLink.LinkClicked += (sender, args) =>
            {
                string path = (string)args.Link.LinkData;
                try { Process.Start("explorer.exe", "/select,\"" + path + "\""); }
                catch (System.ComponentModel.Win32Exception) { SetActivity("日志已保存到 " + path, Muted); }
            };
            Controls.Add(logLink, 0, 3);
        }

        internal void ShowPid()
        {
            tabs.SelectedIndex = 1;
        }

        internal void BeginCapture()
        {
            foreach (var metric in metrics) metric.Text = "—";
            foreach (var value in detailValues) value.Text = "—";
            logLink.Visible = false;
            SetActivity("等待小车回执…", Accent);
            pidPanel.BeginCapture();
        }

        internal void ShowPidUnavailable()
        {
            pidPanel.SetHint("当前固件没有 PID 反馈数据。烧录新版 BalanceCar 固件后可采集。");
        }

        internal void EndCapture(bool unavailable)
        {
            if (unavailable) ShowPidUnavailable();
            else pidPanel.EndCapture();
        }

        internal void SetPidHint(string message)
        {
            pidPanel.SetHint(message);
        }

        internal void AddPid(PidSample sample)
        {
            pidPanel.Add(sample);
        }

        internal void SetActivity(string text, Color color)
        {
            activity.Text = text;
            activity.ForeColor = color;
        }

        internal void ShowSaved(string path, int count, string csv)
        {
            SetActivity("已停止采集 · 已保存 " + count + " 条", Accent);
            const string statusText = "状态日志";
            const string csvText = "PID 曲线 CSV";
            const string separator = "   |   ";
            logLink.Text = csv == null ? statusText : statusText + separator + csvText;
            logLink.Links.Clear();
            logLink.Links.Add(0, statusText.Length, path);
            if (csv != null) logLink.Links.Add(statusText.Length + separator.Length, csvText.Length, csv);
            logLink.Visible = true;
        }

        internal void ShowReading(StatusReport report, DateTimeOffset time, int count)
        {
            SetActivity("采集中 · " + count + " 条 · " + time.ToString("HH:mm:ss.fff", CultureInfo.InvariantCulture), Accent);
            metrics[0].Text = report.Get("P");
            metrics[1].Text = report.Get("SL");
            metrics[2].Text = report.Get("SR");
            string tracking = LineName(report.Line);
            if (report.Line == LineRun.Running && report.Get("STA") == "1") tracking = "丢线";
            string imu = report.Get("RDY") == "1" ? "有数据" : "无数据";
            string[] values =
            {
                report.Balancing ? "已开启" : "已停止", tracking,
                WithUnit(report.Get("SP"), " 计数/10 ms"), WithUnit(report.Get("STEER"), " 计数/10 ms"),
                report.Get("PL") + " / " + report.Get("PR") + " %", WithUnit(report.Get("W"), " °/s"),
                report.Get("POS"), WithMaskPrefix(report.Get("B")),
                report.Get("L"), report.Get("R"), report.StopReason, imu + " · 初始化码 " + report.Get("IMU")
            };
            for (int index = 0; index < values.Length; index++) detailValues[index].Text = values[index];
        }

        private static string WithUnit(string value, string unit)
        {
            return value == "—" ? value : value + unit;
        }

        private static string WithMaskPrefix(string value)
        {
            return value == "—" ? value : "0x" + value;
        }
    }

    private sealed class PidPanel : TableLayoutPanel
    {
        private const int WindowSeconds = 10;
        private const int PlotGapMs = 500;
        private static readonly string Legend = "近 " + WindowSeconds + " 秒  ·  虚线为目标，实线为实测";
        private static readonly Color TargetColor = Color.FromArgb(157, 92, 30);
        private readonly ComboBox loops = new ComboBox();
        private readonly Label target = TextLabel("目标  —");
        private readonly Label actual = TextLabel("实测  —");
        private readonly Label error = TextLabel("误差  —");
        private readonly Label hint = TextLabel("点击「获取状态」开始绘图。");
        private readonly PidPlot plot = new PidPlot();

        internal PidPanel()
        {
            Dock = DockStyle.Fill;
            RowCount = 3;
            ColumnCount = 1;
            RowStyles.Add(new RowStyle(SizeType.Absolute, 39));
            RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            RowStyles.Add(new RowStyle(SizeType.Absolute, 25));

            var readings = Grid(4, 1);
            readings.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 148));
            for (int index = 1; index < 4; index++) readings.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 1));
            loops.DropDownStyle = ComboBoxStyle.DropDownList;
            loops.Anchor = AnchorStyles.Left | AnchorStyles.Right;
            loops.Margin = new Padding(0, 0, 12, 0);
            for (int loop = 0; loop < PidNames.Length; loop++)
                loops.Items.Add(PidNames[loop] + " (" + PidUnits[loop] + ")");
            loops.SelectedIndex = 0;
            loops.SelectedIndexChanged += (sender, args) =>
            {
                plot.Loop = loops.SelectedIndex;
                plot.Invalidate();
                ShowValues();
            };
            target.ForeColor = TargetColor;
            actual.ForeColor = Accent;
            readings.Controls.Add(loops, 0, 0);
            readings.Controls.Add(target, 1, 0);
            readings.Controls.Add(actual, 2, 0);
            readings.Controls.Add(error, 3, 0);
            hint.ForeColor = Muted;
            Controls.Add(readings, 0, 0);
            Controls.Add(plot, 0, 1);
            Controls.Add(hint, 0, 2);
        }

        internal void BeginCapture()
        {
            plot.Clear();
            ShowValues();
            SetHint("等待 PID 数据…");
        }

        internal void EndCapture()
        {
            SetHint(plot.Latest == null ? "本次采集没有收到 PID 数据。" : Legend);
        }

        internal void Add(PidSample sample)
        {
            plot.Add(sample);
            ShowValues();
            SetHint(sample.Valid == 0 ? "等待平衡控制运行。" : Legend);
        }

        internal void SetHint(string message)
        {
            hint.Text = message;
        }

        private void ShowValues()
        {
            int loop = loops.SelectedIndex;
            var latest = plot.Latest;
            bool valid = loop >= 0 && latest != null && latest.HasLoop(loop);
            target.Text = "目标  " + (valid ? Display(latest.Target[loop]) : "—");
            actual.Text = "实测  " + (valid ? Display(latest.Actual[loop]) : "—");
            error.Text = "误差  " + (valid ? Display(latest.Target[loop] - latest.Actual[loop]) : "—");
        }

        private static string Display(double value)
        {
            return value.ToString(Math.Abs(value) >= 10000 ? "G4" : "0.###", CultureInfo.InvariantCulture);
        }

        private sealed class PidPlot : Control
        {
            private readonly Queue<PidSample> points = new Queue<PidSample>();
            internal int Loop { get; set; }
            internal PidSample Latest { get; private set; }

            internal PidPlot()
            {
                Dock = DockStyle.Fill;
                Margin = Padding.Empty;
                BackColor = Color.White;
                DoubleBuffered = true;
                ResizeRedraw = true;
            }

            internal void Clear()
            {
                Latest = null;
                points.Clear();
                Invalidate();
            }

            internal void Add(PidSample sample)
            {
                if (Latest != null && sample.Segment != Latest.Segment) Clear();
                Latest = sample;
                points.Enqueue(sample);
                while (points.Peek().ElapsedMs < sample.ElapsedMs - WindowSeconds * 1000 - PlotGapMs) points.Dequeue();
                Invalidate();
            }

            protected override void OnPaint(PaintEventArgs e)
            {
                base.OnPaint(e);
                float scale = e.Graphics.DpiX / 96F;
                var plot = new RectangleF(53 * scale, 8 * scale, Width - 68 * scale, Height - 46 * scale);
                if (plot.Width <= 0 || plot.Height <= 0) return;

                double low = double.PositiveInfinity;
                double high = double.NegativeInfinity;
                foreach (var point in points)
                {
                    if (!point.HasLoop(Loop)) continue;
                    double setpoint = point.Target[Loop];
                    double measured = point.Actual[Loop];
                    low = Math.Min(low, Math.Min(setpoint, measured));
                    high = Math.Max(high, Math.Max(setpoint, measured));
                }
                if (double.IsInfinity(low)) { low = -1; high = 1; }
                double minimumPadding = Math.Max(0.25, Math.Max(Math.Abs(low), Math.Abs(high)) * 1e-8);
                double padding = Math.Max(minimumPadding, (high - low) * 0.12);
                double desiredStep = (high - low + 2 * padding) / 4;
                double decade = Math.Pow(10, Math.Floor(Math.Log10(desiredStep)));
                double normalized = desiredStep / decade;
                double step = decade * (normalized <= 1 ? 1 : normalized <= 2 ? 2 : normalized <= 5 ? 5 : 10);
                double firstTick = Math.Floor((low - padding) / step);
                double lastTick = Math.Ceiling((high + padding) / step);
                low = firstTick * step;
                high = lastTick * step;
                double start = Latest == null ? 0 : Math.Max(0, Latest.ElapsedMs / 1000.0 - WindowSeconds);
                Func<double, float> mapX = value => plot.Left + (float)((value - start) / WindowSeconds * plot.Width);
                Func<double, float> mapY = value => plot.Bottom - (float)((value - low) / (high - low) * plot.Height);

                Graphics graphics = e.Graphics;
                using (var grid = new Pen(Color.FromArgb(223, 232, 238)))
                using (var labels = new SolidBrush(Muted))
                using (var center = new StringFormat { Alignment = StringAlignment.Center })
                using (var right = new StringFormat { Alignment = StringAlignment.Far, LineAlignment = StringAlignment.Center })
                {
                    for (double tick = firstTick; tick <= lastTick; tick++)
                    {
                        double value = tick * step;
                        float y = mapY(value);
                        graphics.DrawLine(grid, plot.Left, y, plot.Right, y);
                        graphics.DrawString(Display(value), Font, labels, plot.Left - 5 * scale, y, right);
                    }
                    for (double time = Math.Ceiling(start / 2) * 2; time <= start + WindowSeconds; time += 2)
                    {
                        float x = mapX(time);
                        graphics.DrawLine(grid, x, plot.Top, x, plot.Bottom);
                        graphics.DrawString(time.ToString(CultureInfo.InvariantCulture), Font, labels, x, plot.Bottom + 4 * scale, center);
                    }
                    graphics.DrawString("采集时间 (s)", Font, labels,
                        plot.Left + plot.Width / 2, plot.Bottom + 20 * scale, center);
                }

                GraphicsState previous = graphics.Save();
                graphics.SetClip(plot);
                graphics.SmoothingMode = SmoothingMode.AntiAlias;
                using (var targetPen = new Pen(TargetColor, 2 * scale) { DashStyle = DashStyle.Dash })
                using (var actualPen = new Pen(Accent, 2 * scale))
                {
                    DrawSeries(graphics, actualPen, mapX, mapY, false);
                    DrawSeries(graphics, targetPen, mapX, mapY, true);
                }
                graphics.Restore(previous);
            }

            private void DrawSeries(Graphics graphics, Pen pen, Func<double, float> mapX, Func<double, float> mapY, bool setpoint)
            {
                var segment = new List<PointF>();
                long previousTime = -1;
                long previousFrame = 0;
                foreach (var point in points)
                {
                    bool valid = point.HasLoop(Loop);
                    if (!valid || point.ElapsedMs - previousFrame > PlotGapMs)
                    {
                        DrawSegment(graphics, pen, segment);
                        previousTime = -1;
                    }
                    previousFrame = point.ElapsedMs;
                    if (!valid) continue;

                    long time = point.TimeMs(Loop);
                    if (time <= previousTime) continue;
                    float x = mapX(time / 1000.0);
                    float y = mapY(setpoint ? point.Target[Loop] : point.Actual[Loop]);
                    // 目标在相邻采样之间保持上一点的值，到新采样时再跳变。
                    if (setpoint && segment.Count != 0)
                        segment.Add(new PointF(x, segment[segment.Count - 1].Y));
                    segment.Add(new PointF(x, y));
                    previousTime = time;
                }
                DrawSegment(graphics, pen, segment);
            }

            private static void DrawSegment(Graphics graphics, Pen pen, List<PointF> segment)
            {
                if (segment.Count == 1) graphics.DrawEllipse(pen, segment[0].X - 1, segment[0].Y - 1, 2, 2);
                else if (segment.Count > 1) graphics.DrawLines(pen, segment.ToArray());
                segment.Clear();
            }
        }
    }

    private sealed class BleTarget
    {
        internal readonly ulong Address;
        internal readonly BluetoothAddressType AddressType;
        internal short Signal;
        internal bool NewSinceScan;
        private string name = "";
        private bool hasService;
        private bool connectable;

        private BleTarget(ulong address, BluetoothAddressType addressType)
        {
            Address = address;
            AddressType = addressType;
        }

        internal bool MatchesModule
        {
            get { return hasService || name.StartsWith("XLBLE", StringComparison.OrdinalIgnoreCase); }
        }

        public override string ToString()
        {
            return (name.Length == 0 ? "未广播名称" : name) + " · " + AddressText + " · " + Signal + " dBm" +
                (NewSinceScan ? " · 新出现" : "");
        }

        internal string AddressText
        {
            get { return Regex.Replace(Address.ToString("X12", CultureInfo.InvariantCulture), @"(..)(?!$)", "$1:"); }
        }

        internal static async Task<BleTarget[]> ScanAsync(CancellationToken token)
        {
            var devices = new Dictionary<ulong, BleTarget>();
            bool acceptingAdvertisements = true;
            var watcher = new BluetoothLEAdvertisementWatcher { ScanningMode = BluetoothLEScanningMode.Active };
            var stopped = new TaskCompletionSource<BluetoothError>(TaskCreationOptions.RunContinuationsAsynchronously);
            Windows.Foundation.TypedEventHandler<BluetoothLEAdvertisementWatcher, BluetoothLEAdvertisementReceivedEventArgs> receive =
                (sender, args) =>
                {
                    if (args.BluetoothAddress == 0 || args.RawSignalStrengthInDBm == -127) return;
                    lock (devices)
                    {
                        if (!acceptingAdvertisements) return;
                        BleTarget target;
                        if (!devices.TryGetValue(args.BluetoothAddress, out target))
                        {
                            target = new BleTarget(args.BluetoothAddress, args.BluetoothAddressType);
                            devices.Add(target.Address, target);
                        }
                        // 名称和 UUID 可能分布在广播包与扫描响应里，按地址合并。
                        string name = args.Advertisement.LocalName;
                        if (!string.IsNullOrWhiteSpace(name)) target.name = name;
                        target.hasService |= args.Advertisement.ServiceUuids.Contains(BleLink.ServiceId);
                        target.connectable |= args.IsConnectable;
                        target.Signal = args.RawSignalStrengthInDBm;
                    }
                };
            Windows.Foundation.TypedEventHandler<BluetoothLEAdvertisementWatcher, BluetoothLEAdvertisementWatcherStoppedEventArgs> stop =
                (sender, args) => stopped.TrySetResult(args.Error);
            watcher.Received += receive;
            watcher.Stopped += stop;
            try
            {
                watcher.Start();
                Task window = Task.Delay(4000, token);
                Task finished = await Task.WhenAny(window, stopped.Task);
                token.ThrowIfCancellationRequested();
                if (finished == stopped.Task && stopped.Task.Result == BluetoothError.DisabledByPolicy)
                    throw new IOException("Windows 策略禁用了蓝牙扫描。");
                if (finished == stopped.Task || watcher.Status != BluetoothLEAdvertisementWatcherStatus.Started)
                    throw new IOException("BLE 扫描无法完成，请检查电脑蓝牙是否已开启。");
            }
            finally
            {
                lock (devices) acceptingAdvertisements = false;
                watcher.Received -= receive;
                watcher.Stopped -= stop;
                watcher.Stop();
            }
            lock (devices) return devices.Values.Where(device => device.connectable || device.MatchesModule).ToArray();
        }
    }

    private sealed class BleLink : IDisposable
    {
        internal static readonly Guid ServiceId = new Guid("0000ffe0-0000-1000-8000-00805f9b34fb");
        private static readonly Guid WriteId = new Guid("0000ffe1-0000-1000-8000-00805f9b34fb");
        private static readonly Guid NotifyId = new Guid("0000ffe2-0000-1000-8000-00805f9b34fb");

        private BluetoothLEDevice device;
        private GattDeviceService service;
        private GattCharacteristic write;
        private GattCharacteristic notify;
        private readonly object receiveLock = new object();
        private readonly StringBuilder line = new StringBuilder();
        private bool dropLine;
        private Action<string> onLine;

        internal static async Task<BleLink> OpenAsync(BleTarget target, CancellationToken token)
        {
            var link = new BleLink();
            using (var timeout = CancellationTokenSource.CreateLinkedTokenSource(token))
            {
                timeout.CancelAfter(12000);
                try
                {
                    link.device = await BluetoothLEDevice.FromBluetoothAddressAsync(target.Address, target.AddressType)
                        .AsTask(timeout.Token);
                    if (link.device == null) throw new IOException("设备已不在扫描范围内，请重新扫描。");
                    var services = await link.device.GetGattServicesForUuidAsync(ServiceId, BluetoothCacheMode.Uncached)
                        .AsTask(timeout.Token);
                    if (services.Status != GattCommunicationStatus.Success)
                        throw new IOException("蓝牙连接失败，请检查小车供电和其他蓝牙软件的连接。");
                    link.service = services.Services.FirstOrDefault();
                    foreach (var extra in services.Services.Skip(1)) extra.Dispose();
                    if (link.service == null) throw new IOException("该设备没有小车的 FFE0 透传服务，请核对地址。");

                    var characteristics = await link.service.GetCharacteristicsAsync(BluetoothCacheMode.Uncached)
                        .AsTask(timeout.Token);
                    if (characteristics.Status != GattCommunicationStatus.Success)
                        throw new IOException("读取小车的 BLE 特征失败，请重新连接。");
                    link.write = characteristics.Characteristics.FirstOrDefault(item => item.Uuid == WriteId &&
                        (item.CharacteristicProperties & GattCharacteristicProperties.WriteWithoutResponse) != 0);
                    link.notify = characteristics.Characteristics.FirstOrDefault(item => item.Uuid == NotifyId &&
                        (item.CharacteristicProperties & GattCharacteristicProperties.Notify) != 0);
                    if (link.write == null || link.notify == null)
                        throw new IOException("该设备缺少 FFE1 写入或 FFE2 通知特征，请核对地址。");

                    link.notify.ValueChanged += link.OnNotification;
                    var status = await link.notify.WriteClientCharacteristicConfigurationDescriptorAsync(
                        GattClientCharacteristicConfigurationDescriptorValue.Notify).AsTask(timeout.Token);
                    if (status != GattCommunicationStatus.Success) throw new IOException("开启小车的 BLE 通知失败。");
                    return link;
                }
                catch
                {
                    link.Dispose();
                    if (timeout.IsCancellationRequested && !token.IsCancellationRequested)
                        throw new IOException("蓝牙连接超时，请确认小车已上电并重新扫描。");
                    throw;
                }
            }
        }

        internal async Task<string> ExchangeAsync(string command, Func<string, string> accept,
            CancellationToken token, int replyTimeout)
        {
            token.ThrowIfCancellationRequested();
            var reply = new TaskCompletionSource<string>(TaskCreationOptions.RunContinuationsAsynchronously);
            lock (receiveLock)
            {
                line.Clear();
                dropLine = false;
                onLine = value =>
                {
                    if (reply.Task.IsCompleted) return;
                    string result = accept(value);
                    if (result != null) reply.TrySetResult(result);
                };
            }
            try
            {
                // 停止请求可以打断等待回执。已经开始写入的命令先按序发完。
                await WriteAsync(Encoding.ASCII.GetBytes(CommandText(command)));
                if (await Task.WhenAny(reply.Task, Task.Delay(replyTimeout, token)) == reply.Task) return await reply.Task;
                token.ThrowIfCancellationRequested();
                throw new TimeoutException();
            }
            finally
            {
                lock (receiveLock) onLine = null;
            }
        }

        private async Task WriteAsync(byte[] data)
        {
            // ATT 写命令占用 3 字节，按连接的 MTU 分包。
            GattSession session = service.Session;
            int payload = session == null ? 20 : Math.Max(20, session.MaxPduSize - 3);
            using (var timeout = new CancellationTokenSource(800))
            {
                try
                {
                    for (int offset = 0; offset < data.Length; offset += payload)
                    {
                        var packet = data.AsBuffer(offset, Math.Min(payload, data.Length - offset));
                        var status = await write.WriteValueAsync(packet, GattWriteOption.WriteWithoutResponse)
                            .AsTask(timeout.Token);
                        if (status != GattCommunicationStatus.Success) throw new IOException("蓝牙写入失败，请重新连接小车。");
                    }
                }
                catch (OperationCanceledException) { throw new IOException("蓝牙写入超时，请重新连接小车。"); }
            }
        }

        private void OnNotification(GattCharacteristic sender, GattValueChangedEventArgs args)
        {
            var bytes = new byte[args.CharacteristicValue.Length];
            using (var reader = DataReader.FromBuffer(args.CharacteristicValue)) reader.ReadBytes(bytes);
            ReceiveBytes(bytes);
        }

        private void ReceiveBytes(byte[] bytes)
        {
            lock (receiveLock)
            {
                if (onLine == null) return;
                foreach (byte value in bytes)
                {
                    if (value == '\r' || value == '\n')
                    {
                        if (!dropLine && line.Length > 0) onLine(line.ToString());
                        line.Clear();
                        dropLine = false;
                    }
                    else if (line.Length < 256) line.Append((char)value);
                    else dropLine = true;
                }
            }
        }

        public void Dispose()
        {
            if (notify != null) notify.ValueChanged -= OnNotification;
            if (service != null) service.Dispose();
            if (device != null) device.Dispose();
        }
    }
}
