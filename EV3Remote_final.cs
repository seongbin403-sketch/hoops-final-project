// EV3 Remote - EV3 Simple Remote 동작(Direct Command over Bluetooth SPP)을 재구현 + 차동(피벗) 회전
// 빌드: build.bat  (Windows 기본 .NET Framework csc 사용, 설치 불필요)
using System;
using System.Collections.Generic;
using System.Drawing;
using System.IO.Ports;
using System.Text;
using Microsoft.Win32;
using System.Windows.Forms;
 
static class Ev3
{
    public const byte OP_POWER = 0xA4, OP_SPEED = 0xA5, OP_START = 0xA6, OP_STOP = 0xA3;
 
    // 헤더: [길이 2B][카운터 2B][0x80 = 응답없는 direct cmd][변수할당 2B] + 명령들
    public static byte[] Wrap(List<byte> ops)
    {
        int len = ops.Count + 5;
        var b = new List<byte> { (byte)len, (byte)(len >> 8), 0, 0, 0x80, 0, 0 };
        b.AddRange(ops);
        return b.ToArray();
    }
 
    // opOUTPUT_SPEED/POWER  layer=0  ports  LC1(값 -100~100)
    public static void Set(List<byte> ops, byte op, byte port, int v)
    {
        ops.AddRange(new byte[] { op, 0, port, 0x81, (byte)(sbyte)v });
    }
 
    public static byte[] Drive(byte op, byte portL, int l, byte portR, int r)
    {
        var ops = new List<byte>();
        Set(ops, op, portL, l);
        Set(ops, op, portR, r);
        ops.AddRange(new byte[] { OP_START, 0, (byte)(portL | portR) });
        return Wrap(ops);
    }
 
    public static byte[] Stop(byte ports, bool brake)
    {
        return Wrap(new List<byte> { OP_STOP, 0, ports, (byte)(brake ? 1 : 0) });
    }
 
    // 좌/우 바퀴 출력 계산. f: 전진(+1)/후진(-1), t: 오른쪽(+1)/왼쪽(-1)
    // 제자리 회전이면 한쪽 +, 한쪽 - (원본은 한쪽 바퀴만 돌았음)
    // 직진 보정: 왼쪽이 무거워 왼쪽으로 틀어짐 → 실측 3~4 사이에서 직진 → 3.5 고정
    // +1 = 왼쪽 바퀴 +1%, 오른쪽 바퀴 -1%. 전진/후진 중에만 적용 (제자리 회전엔 없음)
    public const double CAL = 3.5;
    public static void Mix(int f, int t, int power, int turn, bool rev, out int l, out int r) { Mix(f, t, power, turn, rev, 0, out l, out r); }
    public static void Mix(int f, int t, int power, int turn, bool rev, double cal, out int l, out int r)
    {
        int pl = (int)Math.Round(power * (1 + cal / 100.0)), pr = (int)Math.Round(power * (1 - cal / 100.0));
        l = Clamp(f * pl + t * turn);
        r = Clamp(f * pr - t * turn);
        if (rev) { l = -l; r = -r; }
    }
 
    static int Clamp(int v) { return Math.Max(-100, Math.Min(100, v)); }
 
    // 자가검사: 원본 디컴파일에서 얻은 바이트 형식과 일치하는지
    public static bool SelfTest()
    {
        // 원본 stopEngine(port=1, brake) = 09 00 00 00 80 00 00 A3 00 01 01
        if (BitConverter.ToString(Stop(1, true)) != "09-00-00-00-80-00-00-A3-00-01-01") return false;
        // A=-50, B=+50, start AB
        if (BitConverter.ToString(Drive(OP_SPEED, 1, -50, 2, 50)) !=
            "12-00-00-00-80-00-00-A5-00-01-81-CE-A5-00-02-81-32-A6-00-03") return false;
        int l, r;
        Mix(0, -1, 80, 70, false, out l, out r); if (l != -70 || r != 70) return false; // 왼쪽 피벗
        Mix(1, 0, 80, 70, true, out l, out r); if (l != -80 || r != -80) return false;  // 반전 전진
        Mix(1, 1, 100, 100, false, out l, out r); if (l != 100 || r != 0) return false; // 클램프
        Mix(1, 0, 80, 50, false, CAL, out l, out r); if (l != 83 || r != 77) return false;  // 보정 3.5 전진
        Mix(-1, 0, 80, 50, false, CAL, out l, out r); if (l != -83 || r != -77) return false; // 보정 3.5 후진
        Mix(0, 1, 80, 50, false, CAL, out l, out r); if (l != 50 || r != -50) return false;  // 제자리 회전엔 보정 없음
        return true;
    }
}
 
public class MainForm : Form
{
    SerialPort sp;
    ComboBox cbCom = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Width = 190 };
    ComboBox cbPair = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Width = 70 };
    Button btnConn = new Button { Text = "연결", Width = 70 };
    Label lblStatus = new Label { Text = "연결 안 됨", AutoSize = true, ForeColor = Color.Gray };
    CheckBox chkRev = new CheckBox { Text = "전후 반전", AutoSize = true };
    CheckBox chkSwap = new CheckBox { Text = "좌우 바꾸기", AutoSize = true };
    CheckBox chkBrake = new CheckBox { Text = "브레이크 정지", AutoSize = true, Checked = true };
    RadioButton rbSpeed = new RadioButton { Text = "정속 (SPEED)", AutoSize = true, Checked = true };
    RadioButton rbPower = new RadioButton { Text = "최대출력 (POWER)", AutoSize = true };
    TrackBar tbPower = new TrackBar { Minimum = 0, Maximum = 100, Value = 80, TickFrequency = 10, Width = 220 };
    TrackBar tbTurn = new TrackBar { Minimum = 0, Maximum = 100, Value = 50, TickFrequency = 10, Width = 220 };
    Label lblMode = new Label { AutoSize = true, Font = new Font("맑은 고딕", 11, FontStyle.Bold) };
    int mode; // 0=주행(80/50) 1=주차(10/7, * 키) 2=저속(30/30, / 키)
    Label lblPower = new Label { AutoSize = true }, lblTurn = new Label { AutoSize = true }, lblOut = new Label { AutoSize = true };
 
    bool up, down, left, right;
    string lastSent = "";
 
    public MainForm()
    {
        Text = "EV3 Remote (차동 회전)";
        FormBorderStyle = FormBorderStyle.FixedSingle; MaximizeBox = false;
        KeyPreview = true;
        Font = new Font("맑은 고딕", 9);
 
        cbPair.Items.AddRange(new object[] { "A+B", "B+C", "C+D" }); cbPair.SelectedIndex = 0;
        var btnRefresh = new Button { Text = "↻", Width = 30 };
        btnRefresh.Click += delegate { RefreshPorts(); };
        btnConn.Click += delegate { ToggleConnect(); };
        RefreshPorts();
 
        // 전체를 위→아래 자동 배치 (DPI 배율에 상관없이 안 겹치게)
        var root = new FlowLayoutPanel { FlowDirection = FlowDirection.TopDown, WrapContents = false, AutoSize = true,
                                         AutoSizeMode = AutoSizeMode.GrowAndShrink, Padding = new Padding(8) };
        root.Controls.Add(Row(new Control[] { new Label { Text = "COM", AutoSize = true }, cbCom, btnRefresh, btnConn, lblStatus }));
        root.Controls.Add(Row(new Control[] { new Label { Text = "바퀴 포트(좌+우)", AutoSize = true }, cbPair, chkRev, chkSwap }));
        root.Controls.Add(Row(new Control[] { rbSpeed, rbPower, chkBrake }));
        root.Controls.Add(Row(new Control[] { new Label { Text = "주행 파워", AutoSize = true, Width = 70 }, tbPower, lblPower }));
        root.Controls.Add(Row(new Control[] { new Label { Text = "회전 파워", AutoSize = true, Width = 70 }, tbTurn, lblTurn }));
        root.Controls.Add(lblMode);
        root.Controls.Add(new Label { Text = "키보드: 방향키 / WASD, Space=정지, +/- 파워, *=주행/주차, /=저속", AutoSize = true, ForeColor = Color.DimGray });
 
        // 방향 버튼 3x3 (누르고 있는 동안만 동작)
        var pad = new TableLayoutPanel { ColumnCount = 3, RowCount = 3, AutoSize = true, Margin = new Padding(90, 8, 0, 8) };
        pad.Controls.Add(Pad("▲", () => up = true, () => up = false), 1, 0);
        pad.Controls.Add(Pad("◀", () => left = true, () => left = false), 0, 1);
        pad.Controls.Add(Pad("■", () => { up = down = left = right = false; }, null), 1, 1);
        pad.Controls.Add(Pad("▶", () => right = true, () => right = false), 2, 1);
        pad.Controls.Add(Pad("▼", () => down = true, () => down = false), 1, 2);
        root.Controls.Add(pad);
        root.Controls.Add(lblOut);
        Controls.Add(root);
        AutoSize = true; AutoSizeMode = AutoSizeMode.GrowAndShrink;
 
        EventHandler upd = delegate { Update2(); };
        tbPower.ValueChanged += upd; tbTurn.ValueChanged += upd; chkRev.CheckedChanged += upd; chkSwap.CheckedChanged += upd;
        rbSpeed.CheckedChanged += upd; cbPair.SelectedIndexChanged += delegate { StopAll(); Update2(); };
        KeyUp += (o, e) => { SetKey(e.KeyCode, false); };
        Deactivate += delegate { up = down = left = right = false; Update2(); }; // 포커스 잃으면 정지(안전)
        FormClosing += delegate { StopAll(); if (sp != null) sp.Close(); };
        SetMode(0); // 첫 시작은 주행모드
        Update2();
    }
 
    void SetMode(int m)
    {
        mode = m;
        int[] pw = { 80, 10, 30 }, tn = { 50, 7, 30 };
        string[] nm = { "주행", "주차", "저속" };
        Color[] col = { Color.RoyalBlue, Color.DarkOrange, Color.SeaGreen };
        tbPower.Value = pw[m]; tbTurn.Value = tn[m];
        lblMode.Text = string.Format("모드: {0} (속도 {1} / 회전 {2})", nm[m], pw[m], tn[m]);
        lblMode.ForeColor = col[m];
        Update2();
    }
 
    FlowLayoutPanel Row(Control[] cs)
    {
        var p = new FlowLayoutPanel { AutoSize = true, AutoSizeMode = AutoSizeMode.GrowAndShrink, WrapContents = false, Margin = new Padding(0) };
        foreach (var c in cs) c.Margin = new Padding(3, 6, 3, 0);
        p.Controls.AddRange(cs);
        return p;
    }
 
    Button Pad(string t, Action down_, Action up_)
    {
        var b = new Button { Text = t, Size = new Size(70, 70), Font = new Font("맑은 고딕", 18), TabStop = false };
        b.MouseDown += delegate { down_(); Update2(); };
        if (up_ != null) b.MouseUp += delegate { up_(); Update2(); };
        return b;
    }
 
    // 방향키가 버튼 포커스 이동에 먹히지 않도록 여기서 가로챔
    protected override bool ProcessCmdKey(ref Message msg, Keys keyData)
    {
        // * (텐키 * 또는 Shift+8): 주행<->주차, / (텐키 / 또는 ?키): 주행<->저속. 꾹 눌러도 첫 입력만
        bool first = ((long)msg.LParam & 0x40000000) == 0;
        if (msg.Msg == 0x100 && (keyData == Keys.Multiply || keyData == (Keys.Shift | Keys.D8)))
        {
            if (first) SetMode(mode == 1 ? 0 : 1);
            return true;
        }
        if (msg.Msg == 0x100 && (keyData == Keys.Divide || keyData == Keys.OemQuestion))
        {
            if (first) SetMode(mode == 2 ? 0 : 2);
            return true;
        }
        if (msg.Msg == 0x100 && SetKey(keyData, true)) return true; // WM_KEYDOWN
        return base.ProcessCmdKey(ref msg, keyData);
    }
 
    bool SetKey(Keys k, bool on)
    {
        switch (k)
        {
            case Keys.Up: case Keys.W: up = on; break;
            case Keys.Down: case Keys.S: down = on; break;
            case Keys.Left: case Keys.A: left = on; break;
            case Keys.Right: case Keys.D: right = on; break;
            case Keys.Space: if (on) { up = down = left = right = false; } break;
            case Keys.Oemplus: case Keys.Add: if (on) tbPower.Value = Math.Min(100, tbPower.Value + 10); return true;
            case Keys.OemMinus: case Keys.Subtract: if (on) tbPower.Value = Math.Max(0, tbPower.Value - 10); return true;
            default: return false;
        }
        Update2();
        return true;
    }
 
    void Ports(out byte l, out byte r)
    {
        byte[] m = { 1, 2, 4, 8 }; // A B C D 비트마스크
        int i = cbPair.SelectedIndex;
        l = m[i]; r = m[i + 1];
        if (chkSwap.Checked) { byte t = l; l = r; r = t; }
    }
 
    void Update2()
    {
        lblPower.Text = tbPower.Value.ToString();
        lblTurn.Text = tbTurn.Value.ToString();
        int f = (up ? 1 : 0) - (down ? 1 : 0), t = (right ? 1 : 0) - (left ? 1 : 0);
        int l, r;
        Ev3.Mix(f, t, tbPower.Value, tbTurn.Value, chkRev.Checked, Ev3.CAL, out l, out r);
        lblOut.Text = string.Format("출력  왼쪽 {0,4}   오른쪽 {1,4}", l, r);
 
        byte pl, pr; Ports(out pl, out pr);
        byte[] cmd = (l == 0 && r == 0) ? Ev3.Stop((byte)(pl | pr), chkBrake.Checked)
                   : Ev3.Drive(rbPower.Checked ? Ev3.OP_POWER : Ev3.OP_SPEED, pl, l, pr, r);
        string key = BitConverter.ToString(cmd);
        if (key == lastSent) return; // 키 자동반복 시 중복 전송 방지
        if (Send(cmd)) lastSent = key;
    }
 
    void StopAll() { Send(Ev3.Stop(0x0F, chkBrake.Checked)); lastSent = ""; }
 
    bool Send(byte[] cmd)
    {
        if (sp == null || !sp.IsOpen) return false;
        try { sp.Write(cmd, 0, cmd.Length); return true; }
        catch (Exception ex) { Disconnect("전송 오류: " + ex.Message); return false; }
    }
 
    // 블루투스 시리얼(SPP, UUID 00001101) 포트를 장치 이름과 함께 표시. EV3는 맨 위 + 자동 선택
    void RefreshPorts()
    {
        var names = new Dictionary<string, string>(); // COMx -> 표시 이름
        foreach (var c in SerialPort.GetPortNames()) names[c] = c;
        try
        {
            using (var bth = Registry.LocalMachine.OpenSubKey(@"SYSTEM\CurrentControlSet\Enum\BTHENUM"))
                foreach (var svc in bth.GetSubKeyNames())
                {
                    if (svc.IndexOf("00001101", StringComparison.OrdinalIgnoreCase) < 0) continue;
                    using (var sk = bth.OpenSubKey(svc))
                        foreach (var inst in sk.GetSubKeyNames())
                            using (var dp = sk.OpenSubKey(inst + @"\Device Parameters"))
                            {
                                var port = dp == null ? null : dp.GetValue("PortName") as string;
                                if (port == null || !names.ContainsKey(port)) continue;
                                string mac = inst.Split('&')[3].Split('_')[0];
                                names[port] = port + (mac == "000000000000" ? " - (수신용, 사용X)" : " - " + BtName(mac) + " (블루투스)");
                            }
                }
        }
        catch { } // 레지스트리 못 읽어도 포트 이름만으로 동작
 
        var list = new List<string>(names.Values);
        list.Sort((x, y) => Rank(x) != Rank(y) ? Rank(x) - Rank(y) : string.CompareOrdinal(x, y));
        cbCom.Items.Clear();
        cbCom.Items.AddRange(list.ToArray());
        if (list.Count > 0) cbCom.SelectedIndex = 0;
    }
 
    static int Rank(string s) { return s.Contains("EV3") ? 0 : s.Contains("블루투스") ? 1 : s.Contains("수신용") ? 3 : 2; }
 
    static string BtName(string mac)
    {
        using (var k = Registry.LocalMachine.OpenSubKey(@"SYSTEM\CurrentControlSet\Services\BTHPORT\Parameters\Devices\" + mac.ToLower()))
        {
            var b = k == null ? null : k.GetValue("Name") as byte[];
            return b == null ? mac : Encoding.UTF8.GetString(b).TrimEnd('\0');
        }
    }
 
    void ToggleConnect()
    {
        if (sp != null && sp.IsOpen) { StopAll(); Disconnect("연결 안 됨"); return; }
        if (cbCom.SelectedItem == null) { MessageBox.Show("COM 포트가 없습니다. EV3를 Windows 블루투스에 먼저 페어링하세요."); return; }
        lblStatus.Text = "연결 중..."; lblStatus.ForeColor = Color.DarkOrange; Refresh();
        try
        {
            sp = new SerialPort(((string)cbCom.SelectedItem).Split(' ')[0], 115200) { WriteTimeout = 1000 };
            sp.Open();
            lblStatus.Text = "연결됨 " + sp.PortName; lblStatus.ForeColor = Color.Green; btnConn.Text = "끊기";
            lastSent = ""; Update2();
        }
        catch (Exception ex) { Disconnect("실패: " + ex.Message); }
        ActiveControl = null;
    }
 
    void Disconnect(string msg)
    {
        try { if (sp != null) sp.Close(); } catch { }
        sp = null; btnConn.Text = "연결"; lblStatus.Text = msg; lblStatus.ForeColor = Color.Red;
    }
 
    [STAThread]
    public static int Main(string[] args)
    {
        if (args.Length > 0 && args[0] == "--test") return Ev3.SelfTest() ? 0 : 1;
        Application.EnableVisualStyles();
        Application.Run(new MainForm());
        return 0;
    }
}
