using System;
using System.Diagnostics;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.IO.Ports;
using System.Text;
using System.Windows.Forms;

internal static class Program
{
    [STAThread]
    private static void Main()
    {
        Application.EnableVisualStyles();
        Application.SetCompatibleTextRenderingDefault(false);
        Application.Run(new MotorForm());
    }
}

internal sealed class MotorForm : Form
{
    private const int PollIntervalMs = 200;
    private const int StateTimeoutMs = 1000;
    private const int MaxSpeedMilliRps = 4000;
    private const int MaxLineLength = 80;

    private readonly ComboBox portList = new ComboBox();
    private readonly Button refreshButton = new Button();
    private readonly Button connectButton = new Button();
    private readonly Label connectionText = new Label();
    private readonly NumericUpDown speedInput = new NumericUpDown();
    private readonly RadioButton forward = new RadioButton();
    private readonly RadioButton reverse = new RadioButton();
    private readonly Button startButton = new Button();
    private readonly Button stopButton = new Button();
    private readonly NumericUpDown angleInput = new NumericUpDown();
    private readonly Button angleButton = new Button();
    private readonly Label commandFeedbackText = new Label();
    private readonly Label targetText = new Label();
    private readonly Label actualText = new Label();
    private readonly Label currentAngleText = new Label();
    private readonly Label positionTargetText = new Label();
    private readonly Label runningText = new Label();
    private readonly Label motorText = new Label();
    private readonly Timer timer = new Timer();
    private readonly Stopwatch clock = Stopwatch.StartNew();
    private readonly StringBuilder receiveLine = new StringBuilder(MaxLineLength);

    private SerialPort port;
    private bool discardLine;
    private bool hasBoardState;
    private bool boardRunning;
    private bool angleRequestPending;
    private int pendingAngleTarget;
    private long lastStateAt;

    internal MotorForm()
    {
        Text = "Bache6020 电机控制";
        Font = new Font("Microsoft YaHei UI", 9F);
        ClientSize = new Size(520, 480);
        MinimumSize = SizeFromClientSize(ClientSize);
        StartPosition = FormStartPosition.CenterScreen;
        AutoScaleMode = AutoScaleMode.Dpi;

        var layout = new TableLayoutPanel
        {
            ColumnCount = 1,
            RowCount = 3,
            Dock = DockStyle.Fill,
            Padding = new Padding(12)
        };
        layout.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
        for (int row = 0; row < layout.RowCount; row++)
        {
            layout.RowStyles.Add(new RowStyle(SizeType.Percent, 100F / layout.RowCount));
        }
        layout.Controls.Add(BuildPortGroup(), 0, 0);
        layout.Controls.Add(BuildCommandGroup(), 0, 1);
        layout.Controls.Add(BuildStateGroup(), 0, 2);
        Controls.Add(layout);

        portList.SelectedIndexChanged += delegate { UpdateButtons(); };
        refreshButton.Click += delegate { RefreshPorts(); };
        connectButton.Click += delegate { ToggleConnection(); };
        startButton.Click += delegate { StartMotor(); };
        stopButton.Click += delegate { SendCommand("STOP"); };
        angleButton.Click += delegate { MoveToAngle(); };
        timer.Interval = PollIntervalMs;
        timer.Tick += delegate { PollPort(); };
        ClearBoardState();
        RefreshPorts();
    }

    private GroupBox BuildPortGroup()
    {
        var grid = new TableLayoutPanel { ColumnCount = 4, RowCount = 2, Dock = DockStyle.Fill };
        grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 58F));
        grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
        grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 76F));
        grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 82F));
        grid.RowStyles.Add(new RowStyle(SizeType.Percent, 56F));
        grid.RowStyles.Add(new RowStyle(SizeType.Percent, 44F));

        grid.Controls.Add(NewCaption("串口"), 0, 0);
        portList.DropDownStyle = ComboBoxStyle.DropDownList;
        portList.AccessibleName = "USB 串口";
        portList.Anchor = AnchorStyles.Left | AnchorStyles.Right;
        grid.Controls.Add(portList, 1, 0);
        SetButton(refreshButton, "刷新");
        grid.Controls.Add(refreshButton, 2, 0);
        SetButton(connectButton, "连接");
        grid.Controls.Add(connectButton, 3, 0);
        SetCaption(connectionText, "未连接");
        grid.Controls.Add(connectionText, 0, 1);
        grid.SetColumnSpan(connectionText, 4);
        return NewGroup("USB 串口", grid);
    }

    private GroupBox BuildCommandGroup()
    {
        var grid = new TableLayoutPanel { ColumnCount = 4, RowCount = 4, Dock = DockStyle.Fill };
        grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 76F));
        grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 94F));
        grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 53F));
        grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
        grid.RowStyles.Add(new RowStyle(SizeType.Percent, 25F));
        grid.RowStyles.Add(new RowStyle(SizeType.Percent, 25F));
        grid.RowStyles.Add(new RowStyle(SizeType.Percent, 25F));
        grid.RowStyles.Add(new RowStyle(SizeType.Percent, 25F));

        grid.Controls.Add(NewCaption("转速设定"), 0, 0);
        speedInput.DecimalPlaces = 3;
        speedInput.Increment = 0.1M;
        speedInput.Maximum = MaxSpeedMilliRps / 1000M;
        speedInput.Value = 1M;
        speedInput.AccessibleName = "转速设定，单位转每秒";
        speedInput.Anchor = AnchorStyles.Left | AnchorStyles.Right;
        grid.Controls.Add(speedInput, 1, 0);
        grid.Controls.Add(NewCaption("转/秒"), 2, 0);

        var directions = new FlowLayoutPanel { Anchor = AnchorStyles.Left, AutoSize = true, WrapContents = false };
        forward.Text = "正转";
        forward.AutoSize = true;
        forward.Checked = true;
        reverse.Text = "反转";
        reverse.AutoSize = true;
        directions.Controls.Add(forward);
        directions.Controls.Add(reverse);
        grid.Controls.Add(directions, 3, 0);

        var buttons = new FlowLayoutPanel { Dock = DockStyle.Fill, WrapContents = false };
        SetButton(startButton, "启动 / 应用");
        startButton.Width = 105;
        buttons.Controls.Add(startButton);
        SetButton(stopButton, "停止");
        stopButton.Width = 84;
        buttons.Controls.Add(stopButton);
        grid.Controls.Add(buttons, 0, 1);
        grid.SetColumnSpan(buttons, 4);

        grid.Controls.Add(NewCaption("目标角度"), 0, 2);
        angleInput.DecimalPlaces = 3;
        angleInput.Increment = 1M;
        angleInput.Maximum = 360M;
        angleInput.AccessibleName = "目标角度，单位度";
        angleInput.Anchor = AnchorStyles.Left | AnchorStyles.Right;
        grid.Controls.Add(angleInput, 1, 2);
        grid.Controls.Add(NewCaption("度"), 2, 2);
        SetButton(angleButton, "转到角度");
        grid.Controls.Add(angleButton, 3, 2);
        SetCaption(commandFeedbackText, "定位仅沿当前方向；反方向目标将被 C 板忽略。");
        commandFeedbackText.AutoEllipsis = true;
        commandFeedbackText.Font = new Font(Font.FontFamily, 8F);
        grid.Controls.Add(commandFeedbackText, 0, 3);
        grid.SetColumnSpan(commandFeedbackText, 4);
        return NewGroup("电机控制", grid);
    }

    private GroupBox BuildStateGroup()
    {
        var grid = new TableLayoutPanel { ColumnCount = 4, RowCount = 3, Dock = DockStyle.Fill };
        grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 76F));
        grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50F));
        grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 76F));
        grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50F));
        grid.RowStyles.Add(new RowStyle(SizeType.Percent, 34F));
        grid.RowStyles.Add(new RowStyle(SizeType.Percent, 33F));
        grid.RowStyles.Add(new RowStyle(SizeType.Percent, 33F));

        grid.Controls.Add(NewCaption("目标转速"), 0, 0);
        SetCaption(targetText, "未知");
        grid.Controls.Add(targetText, 1, 0);
        grid.Controls.Add(NewCaption("实际转速"), 2, 0);
        SetCaption(actualText, "未知");
        grid.Controls.Add(actualText, 3, 0);
        grid.Controls.Add(NewCaption("当前角度"), 0, 1);
        SetCaption(currentAngleText, "未知");
        grid.Controls.Add(currentAngleText, 1, 1);
        grid.Controls.Add(NewCaption("位置目标"), 2, 1);
        SetCaption(positionTargetText, "未知");
        grid.Controls.Add(positionTargetText, 3, 1);
        grid.Controls.Add(NewCaption("运行状态"), 0, 2);
        SetCaption(runningText, "未知");
        grid.Controls.Add(runningText, 1, 2);
        grid.Controls.Add(NewCaption("电机反馈"), 2, 2);
        SetCaption(motorText, "未知");
        grid.Controls.Add(motorText, 3, 2);
        return NewGroup("C 板状态", grid);
    }

    private static GroupBox NewGroup(string text, Control content)
    {
        var group = new GroupBox
        {
            Text = text,
            Dock = DockStyle.Fill,
            Padding = new Padding(8, 4, 8, 6),
            Margin = new Padding(0, 0, 0, 6)
        };
        group.Controls.Add(content);
        return group;
    }

    private static Label NewCaption(string text)
    {
        var label = new Label();
        SetCaption(label, text);
        return label;
    }

    private static void SetCaption(Label label, string text)
    {
        label.Text = text;
        label.Dock = DockStyle.Fill;
        label.TextAlign = ContentAlignment.MiddleLeft;
    }

    private static void SetButton(Button button, string text)
    {
        button.Text = text;
        button.Height = 30;
        button.Anchor = AnchorStyles.Left | AnchorStyles.Right;
    }

    private void RefreshPorts()
    {
        string previous = portList.SelectedItem as string;
        string[] ports = SerialPort.GetPortNames();
        Array.Sort(ports, StringComparer.OrdinalIgnoreCase);
        portList.Items.Clear();
        portList.Items.AddRange(ports);
        int previousIndex = Array.IndexOf(ports, previous);
        portList.SelectedIndex = previousIndex >= 0 ? previousIndex : (ports.Length > 0 ? 0 : -1);
        connectionText.Text = ports.Length > 0 ? "未连接" : "未检测到串口";
        UpdateButtons();
    }

    private void ToggleConnection()
    {
        if (port != null)
        {
            ClosePort("已断开串口");
            return;
        }

        string portName = portList.SelectedItem as string;
        if (portName == null)
        {
            return;
        }

        var candidate = new SerialPort(portName, 115200)
        {
            DtrEnable = true,
            WriteTimeout = 150,
            Encoding = Encoding.ASCII
        };
        try
        {
            candidate.Open();
        }
        catch (Exception error)
        {
            candidate.Dispose();
            if (!IsPortError(error))
            {
                throw;
            }
            connectionText.Text = "无法打开 " + portName + "，请检查串口是否被占用";
            return;
        }

        port = candidate;
        lastStateAt = clock.ElapsedMilliseconds;
        connectionText.Text = "已连接 " + portName + "，正在读取 C 板状态";
        ClearBoardState();
        timer.Start();
        SendCommand("STATUS");
    }

    private void ClosePort(string status)
    {
        // 关闭、掉线和状态超时只影响显示。只有用户点击停止才发送 STOP。
        timer.Stop();
        SerialPort closing = port;
        port = null;
        if (closing != null)
        {
            try
            {
                closing.Dispose();
            }
            catch (Exception error)
            {
                if (!IsPortError(error))
                {
                    throw;
                }
            }
        }
        receiveLine.Clear();
        discardLine = false;
        angleRequestPending = false;
        connectionText.Text = status;
        ClearBoardState();
    }

    protected override void OnFormClosed(FormClosedEventArgs e)
    {
        ClosePort("已断开串口");
        timer.Dispose();
        base.OnFormClosed(e);
    }

    private void StartMotor()
    {
        if (!hasBoardState)
        {
            return;
        }

        int speed = (int)Math.Round(speedInput.Value * 1000M, MidpointRounding.AwayFromZero);
        if (reverse.Checked)
        {
            speed = -speed;
        }
        SendCommand("START " + speed.ToString(CultureInfo.InvariantCulture));
    }

    private void MoveToAngle()
    {
        if (!hasBoardState || !boardRunning)
        {
            return;
        }

        int angle = (int)Math.Round(angleInput.Value * 1000M, MidpointRounding.AwayFromZero);
        SendCommand("ANGLE " + angle.ToString(CultureInfo.InvariantCulture));
        if (port != null)
        {
            pendingAngleTarget = angle;
            angleRequestPending = true;
            commandFeedbackText.Text = "定位请求已发送，等待 C 板状态确认；反方向目标将被忽略。";
        }
    }

    private void SendCommand(string command)
    {
        if (port == null)
        {
            return;
        }

        try
        {
            port.Write(command + "\n");
        }
        catch (Exception error)
        {
            if (!IsPortError(error))
            {
                throw;
            }
            ClosePort("串口通信中断");
        }
    }

    private void PollPort()
    {
        try
        {
            ReceiveStatus(port.ReadExisting());
        }
        catch (Exception error)
        {
            if (!IsPortError(error))
            {
                throw;
            }
            ClosePort("串口通信中断");
            return;
        }

        if (clock.ElapsedMilliseconds - lastStateAt >= StateTimeoutMs)
        {
            connectionText.Text = "已连接 " + port.PortName + "，未收到 C 板状态";
            ClearBoardState();
        }
        SendCommand("STATUS");
    }

    private void ReceiveStatus(string data)
    {
        // 串口的一次读取可能含有半行或多行，按换行符拼接完整状态。
        foreach (char character in data)
        {
            if (character == '\n')
            {
                if (!discardLine)
                {
                    ApplyStatus(receiveLine.ToString().TrimEnd('\r'));
                }
                receiveLine.Clear();
                discardLine = false;
            }
            else if (!discardLine)
            {
                if (receiveLine.Length < MaxLineLength)
                {
                    receiveLine.Append(character);
                }
                else
                {
                    discardLine = true;
                }
            }
        }
    }

    private void ApplyStatus(string line)
    {
        string[] fields = line.Split(' ');
        int target;
        short actual;
        int mode = 0;
        int angleTarget = -1;
        int currentAngle = -1;
        if ((fields.Length != 5 && fields.Length != 7 && fields.Length != 8) || fields[0] != "STATE" ||
            (fields[1] != "0" && fields[1] != "1") ||
            (fields[2] != "0" && fields[2] != "1") ||
            !int.TryParse(fields[3], NumberStyles.Integer, CultureInfo.InvariantCulture, out target) ||
            target < -MaxSpeedMilliRps || target > MaxSpeedMilliRps ||
            !short.TryParse(fields[4], NumberStyles.Integer, CultureInfo.InvariantCulture, out actual))
        {
            return;
        }

        if (fields.Length >= 7 &&
            (!int.TryParse(fields[5], NumberStyles.Integer, CultureInfo.InvariantCulture, out mode) ||
             (mode != 0 && mode != 1) ||
             !int.TryParse(fields[6], NumberStyles.Integer, CultureInfo.InvariantCulture, out angleTarget) ||
             (angleTarget != -1 && (angleTarget < 0 || angleTarget > 360000))))
        {
            return;
        }

        if (fields.Length == 8 &&
            (!int.TryParse(fields[7], NumberStyles.Integer, CultureInfo.InvariantCulture, out currentAngle) ||
             currentAngle < 0 || currentAngle > 360000))
        {
            return;
        }

        bool online = fields[2] == "1";
        lastStateAt = clock.ElapsedMilliseconds;
        hasBoardState = true;
        boardRunning = fields[1] == "1";
        connectionText.Text = "已连接 " + port.PortName;
        targetText.Text = FormatSpeed(target / 1000M);
        actualText.Text = online ? FormatSpeed(actual / 60M) : "—";
        currentAngleText.Text = fields.Length == 8 && online ? FormatDegrees(currentAngle) : "未知";
        positionTargetText.Text = mode == 1 && angleTarget >= 0 ? FormatDegrees(angleTarget) : "无目标";
        if (fields.Length >= 7 && angleRequestPending)
        {
            if (mode == 1 && angleTarget >= 0)
            {
                if (angleTarget == pendingAngleTarget)
                {
                    commandFeedbackText.Text = "C 板已报告位置目标 " + FormatDegrees(angleTarget) + "。";
                }
                else
                {
                    commandFeedbackText.Text = "C 板仍报告目标 " + FormatDegrees(angleTarget) + "，新请求未确认，可能受到方向限制。";
                }
                angleRequestPending = false;
            }
            else if (mode == 0 && angleTarget == -1)
            {
                if (!online)
                {
                    commandFeedbackText.Text = "C 板电机反馈离线，角度命令未执行。";
                }
                else if (!boardRunning)
                {
                    commandFeedbackText.Text = "电机未运行，角度命令未执行。";
                }
                else if (fields.Length == 8 && currentAngle >= 0)
                {
                    int angleDifference = Math.Abs(pendingAngleTarget - currentAngle);
                    if (angleDifference > 180000)
                    {
                        angleDifference = 360000 - angleDifference;
                    }

                    commandFeedbackText.Text = angleDifference <= 1000
                        ? "当前位置已在目标 ±1°范围内，无需额外定位。"
                        : "C 板未进入定位模式，目标未确认。请检查当前转向是否允许到达该角度。";
                }
                else
                {
                    commandFeedbackText.Text = "C 板未进入定位模式，角度命令未执行。";
                }
                angleRequestPending = false;
            }
        }
        else if (mode == 1 && angleTarget >= 0)
        {
            commandFeedbackText.Text = "C 板报告位置目标 " + FormatDegrees(angleTarget) + "。";
        }
        runningText.Text = boardRunning ? "运行中" : "已停止";
        motorText.Text = online ? "在线" : "离线";
        UpdateButtons();
    }

    private void ClearBoardState()
    {
        hasBoardState = false;
        boardRunning = false;
        targetText.Text = "未知";
        actualText.Text = "未知";
        currentAngleText.Text = "未知";
        positionTargetText.Text = "未知";
        runningText.Text = "未知";
        motorText.Text = "未知";
        UpdateButtons();
    }

    private void UpdateButtons()
    {
        bool connected = port != null;
        portList.Enabled = !connected;
        refreshButton.Enabled = !connected;
        connectButton.Enabled = connected || portList.SelectedIndex >= 0;
        connectButton.Text = connected ? "断开" : "连接";
        startButton.Enabled = connected && hasBoardState;
        stopButton.Enabled = connected;
        angleButton.Enabled = connected && hasBoardState && boardRunning;
    }

    private static bool IsPortError(Exception error)
    {
        return error is IOException || error is UnauthorizedAccessException ||
               error is InvalidOperationException || error is TimeoutException;
    }

    private static string FormatSpeed(decimal speed)
    {
        return speed.ToString("0.000", CultureInfo.InvariantCulture) + " 转/秒";
    }

    private static string FormatDegrees(int milliDegrees)
    {
        return (milliDegrees / 1000M).ToString("0.000", CultureInfo.InvariantCulture) + "°";
    }
}
