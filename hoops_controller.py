"""
Hoops 로봇 조종 프로그램 (노트북용)
2026-12-09
 
설치:  pip install pyserial
실행:  python hoops_controller.py
 
1) BT04를 윈도우 블루투스 설정에서 먼저 페어링 (PIN 1234 또는 0000)
2) 포트 목록에서 [블루투스 발신] 표시가 붙은 COM 포트(또는 USB 포트)를 골라 [연결]
3) 코너 3점·코너 2점·중앙 2점·중앙 3점 버튼 / 키보드 1~4 : 각도 모터를 저장된 각도(X1~X4)로 이동
   발사부 버튼 / 스페이스바   : 발사부 ON/OFF
   Esc                       : 비상 정지 (언제나 F0 전송)
 
무선으로는 동작 명령만 보낸다. 아두이노 코드를 고치거나 업로드하는 기능은 없다 (대회 규정).
"""
 
import json
import os
import queue
import re
import threading
import time
import tkinter as tk
import tkinter.font as tkfont
from datetime import datetime
from tkinter import ttk
from tkinter.scrolledtext import ScrolledText
 
import serial
import serial.tools.list_ports
 
BAUD = 9600
FONT = "Malgun Gothic"
DEFAULT_ANGLES = [33, 42, 40, 10]   # 아두이노 코드의 X1~X4 서보 각도 (메모칸 초기값). 실제 63/72/70/40°
# 화면에 보이는 X1~X4 이름 (키보드 1~4, 아두이노 명령 1~4와 같은 순서)
POINT_NAMES = ["코너 3점", "코너 2점", "중앙 2점", "중앙 3점"]
STOP_US_DEFAULT = 1500
LOG_MAX_LINES = 2000
# 실제 각도 보정값 저장 파일 (프로그램과 같은 폴더). 로봇마다 다르므로 공유하지 않는다
CAL_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hoops_calibration.json")
 
# 색
C_BG_BTN = "#e0e0e0"
C_SELECTED = "#1565c0"
C_LAUNCH_ON = "#2e7d32"
C_LAUNCH_OFF = "#9e9e9e"
C_LAUNCH_UNKNOWN = "#f9a825"
C_ESTOP = "#c62828"
C_OK = "#2e7d32"
C_WARN = "#ef6c00"
C_ERR = "#c62828"
C_IDLE = "#616161"
 
 
# ---------------------------------------------------------------- 포트 도우미
 
def port_sort_key(device):
    digits = re.sub(r"\D", "", device)
    return (int(digits) if digits else 0, device)
 
 
def bt_direction(hwid):
    """윈도우 블루투스 COM 포트가 발신인지 수신인지 hwid로 추정한다.
    발신 포트에는 상대 기기 주소(12자리)가 들어 있고, 수신 포트는 0으로 채워져 있다."""
    if not hwid or "BTHENUM" not in hwid.upper():
        return ""
    m = re.search(r"&([0-9A-F]{12})_", hwid, re.IGNORECASE)
    if not m:
        return ""
    return "블루투스 수신" if set(m.group(1)) == {"0"} else "블루투스 발신"
 
 
def explain_open_error(e):
    msg = str(e)
    low = msg.lower()
    if "permissionerror" in low or "access is denied" in low or "액세스가 거부" in msg:
        return ("포트를 열 수 없음: 다른 프로그램이 포트를 쓰고 있을 수 있음 "
                "(아두이노 IDE 시리얼 모니터 등을 닫고 다시 시도)")
    if "filenotfounderror" in low or "찾을 수 없" in msg or "cannot find" in low:
        return "포트를 찾을 수 없음 (새로고침 후 다시 선택)"
    if "semaphore" in low or "세마포" in msg or "timeout" in low or "시간" in msg:
        return "블루투스 기기에 연결하지 못함 (로봇 전원, 페어링, 발신 포트인지 확인)"
    return f"연결 실패: {msg}"
 
 
# ---------------------------------------------------------------- 시리얼 연결
 
class SerialLink:
    """포트 하나와의 연결. 열기·읽기·쓰기는 모두 별도 스레드에서 하고,
    GUI에는 events 큐로만 알린다. GUI는 root.after()로 큐를 꺼내 메인 스레드에서 처리한다.
 
    events에 들어가는 것: (link, 종류, 내용)
      opened / open_failed(오류문) / sent(명령) / line(받은 줄) / lost(오류문) / closed
    """
 
    def __init__(self, port, events):
        self.port = port
        self.events = events
        self.ser = None
        self.out = queue.Queue()
        self.alive = False
        self.closing = False
        self.cancelled = False
        self._lock = threading.Lock()
        self._writer_thread = None
 
    # --- GUI 쪽에서 부르는 것 ---
    def start(self):
        threading.Thread(target=self._open, daemon=True).start()
 
    def send(self, cmd):
        if self.alive and not self.closing:
            self.out.put(cmd)
            return True
        return False
 
    def emergency_stop(self):
        """밀려 있는 명령을 버리고 F0을 바로 보낸다."""
        if not self.alive:
            return False
        if self.closing:       # 끊는 중이면 F0이 이미 맨 앞에 들어가 있다
            return True
        try:
            while True:
                self.out.get_nowait()
        except queue.Empty:
            pass
        self.out.put("F0")
        return True
 
    def close(self):
        """F0을 보낸 뒤 포트를 닫는다. 끝나면 closed(실패하면 lost) 이벤트가 온다."""
        with self._lock:
            self.cancelled = True
            if not self.alive or self.closing:
                return False
            self.closing = True
        try:
            while True:
                self.out.get_nowait()
        except queue.Empty:
            pass
        self.out.put("F0")
        self.out.put(None)
        return True
 
    def cancel(self):
        """아직 열리는 중인 연결을 취소한다 (열리면 바로 닫는다)."""
        with self._lock:
            self.cancelled = True
 
    def wait_closed(self, timeout):
        if self._writer_thread:
            self._writer_thread.join(timeout)
 
    # --- 스레드 ---
    def _emit(self, kind, data=None):
        self.events.put((self, kind, data))
 
    def _open(self):
        try:
            ser = serial.Serial(self.port, BAUD, timeout=0.2, write_timeout=2)
        except Exception as e:
            if not self.cancelled:
                self._emit("open_failed", explain_open_error(e))
            return
        with self._lock:
            if self.cancelled:
                try:
                    ser.close()
                except Exception:
                    pass
                return
            self.ser = ser
            self.alive = True
        self._writer_thread = threading.Thread(target=self._writer, daemon=True)
        self._writer_thread.start()
        threading.Thread(target=self._reader, daemon=True).start()
        self._emit("opened")
 
    def _reader(self):
        buf = bytearray()
        while self.alive:
            try:
                data = self.ser.read(self.ser.in_waiting or 1)
            except Exception as e:
                self._shutdown("lost", f"수신 오류: {e}")
                return
            if not data:
                continue
            buf += data
            while b"\n" in buf:
                raw, _, rest = buf.partition(b"\n")
                buf = bytearray(rest)
                text = raw.decode("ascii", errors="replace").strip()
                if text:
                    self._emit("line", text)
            if len(buf) > 256:          # 줄바꿈 없이 쓰레기만 계속 오는 경우
                buf.clear()
 
    def _writer(self):
        while True:
            cmd = self.out.get()
            if cmd is None:
                self._drain_output()
                self._shutdown("closed", None)
                return
            if not self.alive:
                return
            try:
                self.ser.write((cmd + "\n").encode("ascii"))
            except Exception as e:
                self._shutdown("lost", f"전송 오류 ({cmd}): {e}")
                return
            self._emit("sent", cmd)
 
    def _drain_output(self):
        """닫기 전에 F0이 실제로 나갈 때까지 잠깐 기다린다 (최대 0.5초)."""
        end = time.monotonic() + 0.5
        try:
            while self.ser.out_waiting and time.monotonic() < end:
                time.sleep(0.02)
        except Exception:
            pass
        time.sleep(0.05)
 
    def _shutdown(self, kind, msg):
        with self._lock:
            if not self.alive:
                return
            self.alive = False
            ser = self.ser
        try:
            ser.close()
        except Exception:
            pass
        self.out.put(None)          # 쓰기 스레드가 기다리고 있으면 깨운다
        self._emit(kind, msg)
 
 
# ---------------------------------------------------------------- 화면
 
class App:
    def __init__(self, root):
        self.root = root
        self.events = queue.Queue()
        self.link = None
        self.state = "idle"            # idle / connecting / connected / closing
        self.launcher_on = False       # True / False / None(모름)
        self.selected_point = None
        self.ports = {}                # 표시 문자열 → 장치 이름
        self.held_keys = set()
        self.angle_state = None        # (서보 각도, 설명) — 마지막으로 아두이노가 알려준 각도
        self.cal_win = None
        self.cal, cal_msg = self._load_cal()   # 실제 각도 보정 {s1, r1, s2, r2} 또는 None
 
        root.title("Hoops 로봇 조종")
        self._setup_fonts()
        self._build_ui()
        self._bind_keys()
        root.protocol("WM_DELETE_WINDOW", self.on_close)
 
        self.refresh_ports()
        self.set_conn_status("idle", "○ 연결 안 됨")
        self.log("info", "프로그램 시작. 포트를 고르고 [연결]을 누르세요.")
        if cal_msg:
            self.log("warn", cal_msg)
        elif self.cal:
            self.log("info", "실제 각도 보정값 불러옴: " + self._cal_summary())
        self._refresh_cal_views()
        self._poll_id = root.after(30, self._poll_events)
 
    # ---------- 화면 구성 ----------
    def _setup_fonts(self):
        for name in ("TkDefaultFont", "TkTextFont", "TkMenuFont", "TkHeadingFont",
                     "TkCaptionFont", "TkSmallCaptionFont", "TkIconFont", "TkTooltipFont"):
            try:
                tkfont.nametofont(name).configure(family=FONT)
            except tk.TclError:
                pass
        tkfont.nametofont("TkDefaultFont").configure(size=10)
        self.root.option_add("*TCombobox*Listbox.font", (FONT, 10))
 
    def _build_ui(self):
        root = self.root
        outer = ttk.Frame(root, padding=10)
        outer.pack(fill="both", expand=True)
        self.outer = outer
 
        # --- 1. 연결 ---
        conn = ttk.LabelFrame(outer, text="연결", padding=8)
        conn.pack(fill="x")
        row = ttk.Frame(conn)
        row.pack(fill="x")
        ttk.Label(row, text="포트").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(row, textvariable=self.port_var, width=52, state="readonly",
                                     postcommand=lambda: self.refresh_ports(quiet=True))
        self.port_box.pack(side="left", padx=6)
        self.port_box.bind("<<ComboboxSelected>>", lambda e: self.root.focus_set())
        self.refresh_btn = ttk.Button(row, text="새로고침", command=self.refresh_ports, takefocus=0)
        self.refresh_btn.pack(side="left")
        self.conn_btn = ttk.Button(row, text="연결", width=8, command=self.toggle_connect, takefocus=0)
        self.conn_btn.pack(side="left", padx=(6, 0))
        self.conn_label = tk.Label(conn, text="", font=(FONT, 11, "bold"), anchor="w")
        self.conn_label.pack(fill="x", pady=(6, 0))
 
        # --- 2. 각도 ---
        aim = ttk.LabelFrame(outer, text="각도 (키보드 1 2 3 4)", padding=8)
        aim.pack(fill="x", pady=(8, 0))
        btn_row = ttk.Frame(aim)
        btn_row.pack()
        self.point_btns = []
        for i in range(4):
            b = tk.Button(btn_row, text=f"{POINT_NAMES[i]}\n[{i + 1}]", font=(FONT, 15, "bold"),
                          width=8, height=2,
                          bg=C_BG_BTN, activebackground=C_BG_BTN, relief="raised", bd=3,
                          takefocus=0, command=lambda n=i + 1: self.go_point(n))
            b.grid(row=0, column=i, padx=6, pady=2)
            self.point_btns.append(b)
        self.angle_label = ttk.Label(aim, text="현재 각도: -")
        self.angle_label.pack(pady=(6, 0))
 
        # --- 3. 발사부 ---
        fire = ttk.LabelFrame(outer, text="발사부 (스페이스바 = 켜기/끄기,  Esc = 비상 정지)", padding=8)
        fire.pack(fill="x", pady=(8, 0))
        fire_row = ttk.Frame(fire)
        fire_row.pack()
        self.launch_btn = tk.Button(fire_row, font=(FONT, 16, "bold"), width=22, height=2, bd=3,
                                    takefocus=0, command=self.toggle_launcher)
        self.launch_btn.pack(side="left", padx=6)
        self.estop_btn = tk.Button(fire_row, text="비상 정지\n(Esc)", font=(FONT, 12, "bold"),
                                   width=9, height=2, bd=3, bg=C_ESTOP, fg="white",
                                   activebackground="#8e0000", activeforeground="white",
                                   takefocus=0, command=self.emergency_stop)
        self.estop_btn.pack(side="left", padx=6)
        self._draw_launcher()
 
        # 발사부 속도 (켤 때 이 속도로 켜고, 켜져 있을 때 바꾸면 바로 적용)
        speed_row = ttk.Frame(fire)
        speed_row.pack(pady=(8, 0))
        ttk.Label(speed_row, text="속도 (%)").pack(side="left")
        self.speed_var = tk.IntVar(value=100)
        self.speed_scale = tk.Scale(speed_row, from_=0, to=100, orient="horizontal", resolution=1,
                                    length=300, variable=self.speed_var, font=(FONT, 9), takefocus=0)
        self.speed_scale.pack(side="left", padx=6)
        self.speed_scale.bind("<ButtonRelease-1>", lambda e: self.send_speed())
        ttk.Button(speed_row, text="−5", width=3, takefocus=0,
                   command=lambda: self._nudge_speed(-5)).pack(side="left")
        ttk.Button(speed_row, text="+5", width=3, takefocus=0,
                   command=lambda: self._nudge_speed(+5)).pack(side="left", padx=(2, 8))
        self.speed_label = ttk.Label(speed_row, text="아두이노 속도: 모름", foreground=C_IDLE, width=22)
        self.speed_label.pack(side="left")
 
        # --- 4. 연습용 보정 (접기) ---
        self.cal_toggle_btn = ttk.Button(outer, text="▶ 연습용 보정 열기", takefocus=0,
                                         command=self.toggle_calibration)
        self.cal_toggle_btn.pack(anchor="w", pady=(8, 0))
        self.cal_frame = self._build_calibration(outer)
        self.cal_open = False
 
        # --- 5. 로그 ---
        self.log_frame = ttk.LabelFrame(outer, text="로그", padding=6)
        self.log_frame.pack(fill="both", expand=True, pady=(8, 0))
        self.log_text = ScrolledText(self.log_frame, height=6, width=70, font=(FONT, 9),
                                     state="disabled", takefocus=0, wrap="word")
        self.log_text.pack(fill="both", expand=True)
        self.log_text.tag_configure("sent", foreground="#1565c0")
        self.log_text.tag_configure("recv", foreground="#000000")
        self.log_text.tag_configure("bt", foreground="#9e9e9e")
        self.log_text.tag_configure("info", foreground="#616161")
        self.log_text.tag_configure("warn", foreground=C_WARN)
        self.log_text.tag_configure("err", foreground=C_ERR)
        self.log_text.tag_configure("time", foreground="#9e9e9e")
 
    def _build_calibration(self, parent):
        f = ttk.LabelFrame(parent, text="연습용 보정", padding=8)
        f.columnconfigure(1, weight=1)
 
        # 각도 슬라이더 (서보 각도)
        ttk.Label(f, text="서보 각도 (0~180°)").grid(row=0, column=0, sticky="w")
        self.ang_var = tk.IntVar(value=45)
        self.ang_var.trace_add("write", lambda *a: self._refresh_cal_views())
        tk.Scale(f, from_=0, to=180, orient="horizontal", resolution=1, length=330,
                 variable=self.ang_var, font=(FONT, 9), takefocus=0
                 ).grid(row=0, column=1, sticky="we", padx=6)
        ttk.Button(f, text="−1", width=3, takefocus=0,
                   command=lambda: self._nudge(self.ang_var, -1, 0, 180)).grid(row=0, column=2)
        ttk.Button(f, text="+1", width=3, takefocus=0,
                   command=lambda: self._nudge(self.ang_var, +1, 0, 180)).grid(row=0, column=3)
        ttk.Button(f, text="이동", takefocus=0,
                   command=self.send_angle).grid(row=0, column=4, padx=(6, 0))
 
        # 실제 각도 표시 + 실제 각도로 이동
        real_row = ttk.Frame(f)
        real_row.grid(row=1, column=1, columnspan=4, sticky="we", padx=6)
        self.ang_real_label = ttk.Label(real_row, text="", foreground=C_IDLE)
        self.ang_real_label.pack(side="left")
        self.real_move_btn = ttk.Button(real_row, text="이동", takefocus=0, command=self.send_real_angle)
        self.real_move_btn.pack(side="right")
        ttk.Label(real_row, text="°").pack(side="right")
        self.real_var = tk.StringVar()
        self.real_entry = ttk.Entry(real_row, width=6, justify="center", textvariable=self.real_var)
        self.real_entry.pack(side="right", padx=2)
        self.real_entry.bind("<Return>", lambda ev: self.send_real_angle())
        ttk.Label(real_row, text="실제 각도").pack(side="right")
 
        # 정지값 슬라이더
        ttk.Label(f, text="정지값 (1400~1600us)").grid(row=2, column=0, sticky="w", pady=(6, 0))
        self.stop_var = tk.IntVar(value=STOP_US_DEFAULT)
        tk.Scale(f, from_=1400, to=1600, orient="horizontal", resolution=1, length=330,
                 variable=self.stop_var, font=(FONT, 9), takefocus=0
                 ).grid(row=2, column=1, sticky="we", padx=6, pady=(6, 0))
        ttk.Button(f, text="−1", width=3, takefocus=0,
                   command=lambda: self._nudge(self.stop_var, -1, 1400, 1600)).grid(row=2, column=2)
        ttk.Button(f, text="+1", width=3, takefocus=0,
                   command=lambda: self._nudge(self.stop_var, +1, 1400, 1600)).grid(row=2, column=3)
        ttk.Button(f, text="적용", takefocus=0,
                   command=self.send_stop).grid(row=2, column=4, padx=(6, 0))
        self.stop_label = ttk.Label(f, text="아두이노 정지값: 모름 (기본 1500us)", foreground=C_IDLE)
        self.stop_label.grid(row=3, column=1, sticky="w", padx=6)
 
        # 메모 (서보 각도로 적는다: 아두이노 코드에 들어가는 값)
        memo = ttk.LabelFrame(f, text="찾은 서보 각도 메모 (아두이노로 보내지 않음. 코드에 직접 적을 때 참고)",
                              padding=6)
        memo.grid(row=4, column=0, columnspan=5, sticky="we", pady=(8, 0))
        memo_row = ttk.Frame(memo)
        memo_row.pack(fill="x")
        self.memo_entries = []
        self.memo_vars = []            # 참조를 들고 있어야 값이 사라지지 않음
        for i in range(4):             # 2×2: 위 = 코너 3점·코너 2점, 아래 = 중앙 2점·중앙 3점
            cell = ttk.Frame(memo_row)
            cell.grid(row=i // 2, column=i % 2, sticky="w", padx=(0, 14), pady=2)
            ttk.Label(cell, text=POINT_NAMES[i], width=8).pack(side="left")
            v = tk.StringVar(value=str(DEFAULT_ANGLES[i]))
            self.memo_vars.append(v)
            v.trace_add("write", lambda *a: self._refresh_cal_views())
            e = ttk.Entry(cell, width=5, justify="center", textvariable=v)
            e.pack(side="left", padx=2)
            e.bind("<Return>", lambda ev: self.root.focus_set())
            ttk.Button(cell, text="←현재", width=5, takefocus=0,
                       command=lambda ent=e: self._memo_from_slider(ent)).pack(side="left")
            self.memo_entries.append(e)
        ttk.Button(memo_row, text="코드용 복사", takefocus=0,
                   command=self.copy_memo).grid(row=0, column=2, rowspan=2, padx=(6, 0), sticky="ns")
        self.memo_real_label = ttk.Label(memo, text="", foreground=C_IDLE)
        self.memo_real_label.pack(anchor="w", pady=(4, 0))
 
        # 실제 각도 보정
        cal_row = ttk.Frame(f)
        cal_row.grid(row=5, column=0, columnspan=5, sticky="we", pady=(8, 0))
        ttk.Button(cal_row, text="실제 각도 보정…", takefocus=0,
                   command=self.open_cal_dialog).pack(side="left")
        self.cal_status_label = ttk.Label(cal_row, text="", foreground=C_IDLE)
        self.cal_status_label.pack(side="left", padx=8)
        return f
 
    # ---------- 키보드 ----------
    def _bind_keys(self):
        r = self.root
        for n in "1234":
            r.bind_all(f"<KeyPress-{n}>", lambda e, n=n: self._on_key(e, n))
            r.bind_all(f"<KeyRelease-{n}>", lambda e, n=n: self.held_keys.discard(n))
            r.bind_all(f"<KeyPress-KP_{n}>", lambda e, n=n: self._on_key(e, n))
            r.bind_all(f"<KeyRelease-KP_{n}>", lambda e, n=n: self.held_keys.discard(n))
        r.bind_all("<KeyPress-space>", lambda e: self._on_key(e, "space"))
        r.bind_all("<KeyRelease-space>", lambda e: self.held_keys.discard("space"))
        r.bind_all("<KeyPress-Escape>", self._on_escape)
        # 스페이스바가 포커스 받은 버튼(예: [연결])을 누르지 않게 버튼의 기본 스페이스 동작을 끈다
        r.bind_class("TButton", "<KeyPress-space>", lambda e: None)
        r.bind_class("Button", "<KeyPress-space>", lambda e: None)
        # 창 밖으로 포커스가 나가면 KeyRelease를 못 받을 수 있으므로 그때 초기화
        r.bind("<FocusOut>", lambda e: self.root.after(50, self._check_app_focus))
 
    def _check_app_focus(self):
        try:
            focused = self.root.focus_get()
        except (KeyError, tk.TclError):
            focused = True
        if focused is None:
            self.held_keys.clear()
 
    @staticmethod
    def _is_text_input(widget):
        if isinstance(widget, ttk.Combobox):          # 읽기 전용 드롭다운은 글자 입력칸이 아님
            return False
        return isinstance(widget, (tk.Entry, ttk.Entry, tk.Spinbox, ttk.Spinbox))
 
    def _on_key(self, e, key):
        if self._is_text_input(e.widget):
            return None                                # 메모칸에 숫자 입력 중
        if key in self.held_keys:                      # 키를 누르고 있어서 생기는 반복 입력 무시
            return "break"
        self.held_keys.add(key)
        if key == "space":
            self.toggle_launcher()
        else:
            self.go_point(int(key))
        return "break"
 
    def _on_escape(self, e=None):
        self.emergency_stop()
        return "break"
 
    # ---------- 연결 ----------
    def refresh_ports(self, quiet=False):
        """quiet=True: 드롭다운을 열 때마다 조용히 목록만 다시 읽는다 (USB를 나중에 꽂아도 보이게)"""
        prev_device = self.ports.get(self.port_var.get())
        items = []
        for p in sorted(serial.tools.list_ports.comports(), key=lambda p: port_sort_key(p.device)):
            desc = re.sub(r"\s*\(COM\d+\)\s*$", "", p.description or "").strip() or "설명 없음"
            label = f"{p.device} - {desc}"
            hint = bt_direction(p.hwid)
            if hint:
                label += f"  [{hint}]"
            items.append((label, p.device))
        self.ports = dict(items)
        labels = [label for label, _ in items]
        self.port_box["values"] = labels
 
        keep = [label for label, dev in items if dev == prev_device]
        if keep:
            self.port_var.set(keep[0])
        elif labels:
            outgoing = [label for label in labels if "블루투스 발신" in label]
            self.port_var.set(outgoing[0] if outgoing else labels[0])
        else:
            self.port_var.set("")
        if not quiet:
            self.log("info", f"포트 {len(labels)}개 찾음" + ("" if labels else " — 페어링/USB 연결을 확인하세요"))
 
    def toggle_connect(self):
        if self.state == "idle":
            self.connect()
        elif self.state == "connecting":
            self.link.cancel()
            self.link = None
            self._set_state("idle")
            self.set_conn_status("idle", "○ 연결 취소함")
            self.log("info", "연결 시도 취소")
        elif self.state == "connected":
            self.disconnect()
 
    def connect(self):
        port = self.ports.get(self.port_var.get())
        if not port:
            self.set_conn_status("err", "✕ 포트를 먼저 고르세요")
            return
        self.link = SerialLink(port, self.events)
        self._set_state("connecting")
        bt = "블루투스" in self.port_var.get()
        self.set_conn_status("warn", f"… {port} 연결 중" + (" (블루투스는 몇 초 걸릴 수 있음)" if bt else ""))
        self.log("info", f"{port} 연결 시도")
        self.link.start()
 
    def disconnect(self):
        if self.link and self.link.close():
            self._set_state("closing")
            self.set_conn_status("warn", "… 발사부 정지(F0) 보내고 끊는 중")
            self.log("info", "연결 끊기: F0 먼저 전송")
 
    def _set_state(self, state):
        self.state = state
        text = {"idle": "연결", "connecting": "취소", "connected": "끊기", "closing": "끊는 중"}[state]
        self.conn_btn.config(text=text, state="disabled" if state == "closing" else "normal")
        busy = state in ("connecting", "connected", "closing")
        self.port_box.config(state="disabled" if busy else "readonly")
        self.refresh_btn.config(state="disabled" if busy else "normal")
 
    def set_conn_status(self, kind, text):
        color = {"ok": C_OK, "warn": C_WARN, "err": C_ERR, "idle": C_IDLE}[kind]
        self.conn_label.config(text=text, fg=color)
 
    # ---------- 이벤트 처리 (메인 스레드) ----------
    def _poll_events(self):
        try:
            while True:
                link, kind, data = self.events.get_nowait()
                self._handle_event(link, kind, data)
        except queue.Empty:
            pass
        self._poll_id = self.root.after(30, self._poll_events)
 
    def _handle_event(self, link, kind, data):
        if kind == "sent":
            self.log("sent", f"→ {data}")
            return
        if link is not self.link:
            return                                     # 이미 버린 연결에서 온 이벤트
        port = link.port
        if kind == "opened":
            self._set_state("connected")
            self.set_conn_status("ok", f"● {port} 연결됨")
            self.log("info", f"{port} 연결됨")
        elif kind == "open_failed":
            self.link = None
            self._set_state("idle")
            self.set_conn_status("err", f"✕ {port} {data}")
            self.log("err", f"{port} {data}")
        elif kind == "line":
            self._on_line(data)
        elif kind == "lost":
            self.link = None
            self._set_state("idle")
            self.set_conn_status("err", f"✕ 연결 끊김 ({port})")
            self.log("err", f"연결 끊김: {data}")
            if self.launcher_on is not False:
                self.set_launcher(None)
                self.log("warn", "발사부가 켜진 채로 연결이 끊겼을 수 있음 — 로봇을 직접 확인하세요")
        elif kind == "closed":
            self.link = None
            self._set_state("idle")
            self.set_conn_status("idle", f"○ 연결 끊음 ({port})")
            self.log("info", f"{port} 연결 끊음")
            self.set_launcher(False)
 
    def _on_line(self, line):
        if line.startswith("+"):
            self.log("bt", f"[BT04] {line}")
            return
        self.log("recv", f"← {line}")
 
        if line == "READY":
            self.set_launcher(False)
            self.select_point(None)
            self.angle_state = None
            self.angle_label.config(text="현재 각도: - (보드 재시작됨)")
            self.speed_label.config(text="아두이노 속도: 100% (재시작됨)", foreground=C_IDLE)
            self.log("info", "아두이노 준비됨")
            return
        m = re.fullmatch(r"OK SPEED (\d+)", line)
        if m:
            self.speed_label.config(text=f"아두이노 속도: {m.group(1)}%", foreground=C_OK)
            return
        m = re.fullmatch(r"OK X([1-4]) (-?\d+)", line)
        if m:
            self.select_point(int(m.group(1)))
            self._show_angle(int(m.group(2)), POINT_NAMES[int(m.group(1)) - 1])
            return
        m = re.fullmatch(r"OK A (-?\d+)", line)
        if m:
            self.select_point(None)
            self._show_angle(int(m.group(1)), "직접 지정")
            return
        m = re.fullmatch(r"OK LAUNCH (ON|OFF)", line)
        if m:
            self.set_launcher(m.group(1) == "ON")
            return
        m = re.fullmatch(r"OK STOP (\d+)", line)
        if m:
            self.stop_label.config(text=f"아두이노 정지값: {m.group(1)}us", foreground=C_OK)
            return
        if line == "ERR range":
            self.log("warn", "아두이노: 범위를 벗어난 값")
            return
        if line.startswith("ERR"):
            bad = line[3:].strip()
            self.log("warn", f"아두이노가 모르는 명령: {bad}")
            if bad[:1] in ("F", "S", "V"):
                self.log("warn", "→ 이 발사부 명령이 없는 예전 아두이노 코드가 올라가 있을 수 있음 (USB로 새 코드 업로드)")
                if bad.startswith("F"):
                    self.set_launcher(False)
 
    # ---------- 동작 ----------
    def send(self, cmd):
        if self.state != "connected" or not self.link or not self.link.send(cmd):
            self.log("err", f"보내지 못함 (연결 안 됨): {cmd}")
            return False
        return True
 
    def go_point(self, n):
        self.root.focus_set()
        if self.send(str(n)):
            self.select_point(n)
 
    def select_point(self, n):
        self.selected_point = n
        for i, b in enumerate(self.point_btns):
            if i + 1 == n:
                b.config(bg=C_SELECTED, fg="white", activebackground=C_SELECTED,
                         activeforeground="white", relief="sunken")
            else:
                b.config(bg=C_BG_BTN, fg="black", activebackground=C_BG_BTN,
                         activeforeground="black", relief="raised")
 
    def toggle_launcher(self):
        self.root.focus_set()
        turn_on = self.launcher_on is not True         # 모름 상태에서 누르면 켜기 (Esc로 끄기)
        if turn_on:
            # 아두이노가 재시작해서 속도가 100%로 돌아갔을 수 있으니, 켤 때마다 화면의 속도를 먼저 보낸다
            if self.send(f"V{self.speed_var.get()}") and self.send("F1"):
                self.set_launcher(True)
        elif self.send("F0"):
            self.set_launcher(False)
 
    def send_speed(self):
        """속도 슬라이더를 놓거나 ±5를 누르면 보낸다. 연결 안 됐으면 켤 때 같이 보낸다."""
        self.root.focus_set()
        if self.state == "connected":
            self.send(f"V{self.speed_var.get()}")
 
    def _nudge_speed(self, delta):
        self._nudge(self.speed_var, delta, 0, 100)
        self.send_speed()
 
    def emergency_stop(self):
        if self.link and self.state in ("connected", "closing") and self.link.emergency_stop():
            self.log("warn", "비상 정지 (Esc): F0 전송")
            self.set_launcher(False)
        else:
            self.log("err", "비상 정지 실패: 연결 안 됨 — 로봇 전원을 직접 끄세요!")
            self.set_conn_status("err", "✕ 연결 안 됨 — 비상 정지 명령을 보낼 수 없음")
 
    def set_launcher(self, on):
        self.launcher_on = on
        self._draw_launcher()
 
    def _draw_launcher(self):
        if self.launcher_on is True:
            text, bg, fg = "● 발사부 ON — 회전 중\n(누르면 끄기)", C_LAUNCH_ON, "white"
        elif self.launcher_on is False:
            text, bg, fg = "○ 발사부 OFF — 정지\n(누르면 켜기)", C_LAUNCH_OFF, "white"
        else:
            text, bg, fg = "? 발사부 상태 모름\n(Esc로 정지 권장)", C_LAUNCH_UNKNOWN, "black"
        self.launch_btn.config(text=text, bg=bg, fg=fg, activebackground=bg, activeforeground=fg)
 
    def toggle_calibration(self):
        if self.cal_open:
            self.cal_frame.pack_forget()
            self.cal_toggle_btn.config(text="▶ 연습용 보정 열기")
        else:
            self.cal_frame.pack(fill="x", pady=(4, 0), before=self.log_frame)
            self.cal_toggle_btn.config(text="▼ 연습용 보정 닫기")
        self.cal_open = not self.cal_open
 
    @staticmethod
    def _nudge(var, delta, lo, hi):
        var.set(max(lo, min(hi, var.get() + delta)))
 
    def send_angle(self):
        self.root.focus_set()
        self.send(f"A{self.ang_var.get()}")
 
    def send_stop(self):
        self.root.focus_set()
        self.send(f"S{self.stop_var.get()}")
 
    def _memo_from_slider(self, entry):
        entry.delete(0, "end")
        entry.insert(0, str(self.ang_var.get()))
        self.root.focus_set()
 
    def copy_memo(self):
        self.root.focus_set()
        vals = []
        for i, e in enumerate(self.memo_entries):
            t = e.get().strip()
            if not t.isdigit() or not 0 <= int(t) <= 180:
                self.log("warn", f"메모 {POINT_NAMES[i]} 값이 0~180 숫자가 아님: '{t}'")
                return
            vals.append(t)
        line = f"int ANGLE[4] = {{{', '.join(vals)}}};   // {', '.join(POINT_NAMES)}"
        self.root.clipboard_clear()
        self.root.clipboard_append(line)
        self.log("info", f"클립보드에 복사함: {line}")
 
    # ---------- 실제 각도 보정 ----------
    # 서보 각도 두 곳(s1, s2)에서 실제로 잰 각도(r1, r2)를 받아 직선으로 이어
    # 서보 각도 ↔ 실제 각도를 바꾼다. 아두이노에는 여전히 서보 각도만 보낸다.
    @staticmethod
    def _load_cal():
        try:
            with open(CAL_FILE, encoding="utf-8") as fp:
                d = json.load(fp)
            cal = {k: float(d[k]) for k in ("s1", "r1", "s2", "r2")}
            if cal["s1"] == cal["s2"] or cal["r1"] == cal["r2"]:
                raise ValueError("두 점의 값이 같음")
            return cal, None
        except FileNotFoundError:
            return None, None
        except Exception as e:
            return None, f"실제 각도 보정 파일을 읽지 못해 보정 없이 시작함 ({e})"
 
    def to_real(self, servo):
        c = self.cal
        return c["r1"] + (servo - c["s1"]) * (c["r2"] - c["r1"]) / (c["s2"] - c["s1"])
 
    def to_servo(self, real):
        c = self.cal
        return c["s1"] + (real - c["r1"]) * (c["s2"] - c["s1"]) / (c["r2"] - c["r1"])
 
    def _real_range(self):
        lo, hi = sorted((self.to_real(0), self.to_real(180)))
        return lo, hi
 
    def _cal_summary(self):
        c = self.cal
        lo, hi = self._real_range()
        return (f"서보 {c['s1']:g}° = 실제 {c['r1']:g}°,  서보 {c['s2']:g}° = 실제 {c['r2']:g}°  "
                f"(갈 수 있는 실제 각도 {lo:.1f}~{hi:.1f}°)")
 
    def angle_text(self, servo):
        if self.cal is None:
            return f"{servo}°"
        return f"서보 {servo}°  →  실제 {self.to_real(servo):.1f}°"
 
    def _show_angle(self, servo, tag):
        self.angle_state = (servo, tag)
        self.angle_label.config(text=f"현재 각도: {self.angle_text(servo)}  ({tag})")
 
    def _refresh_cal_views(self):
        """보정값·슬라이더·메모가 바뀔 때 실제 각도 표시를 모두 다시 그린다."""
        if not hasattr(self, "cal_status_label"):
            return                                     # 화면을 만드는 중
        on = self.cal is not None
        try:
            servo = self.ang_var.get()
        except tk.TclError:
            servo = None
        if on and servo is not None:
            self.ang_real_label.config(text=f"→ 실제 약 {self.to_real(servo):.1f}°", foreground=C_OK)
        else:
            self.ang_real_label.config(text="실제 각도: 보정 안 됨 (아래 [실제 각도 보정…])",
                                       foreground=C_IDLE)
        state = "normal" if on else "disabled"
        self.real_entry.config(state=state)
        self.real_move_btn.config(state=state)
 
        if on:
            parts = []
            for i, e in enumerate(self.memo_entries):
                t = e.get().strip()
                parts.append(f"{POINT_NAMES[i]} {self.to_real(int(t)):.1f}°" if t.isdigit()
                             else f"{POINT_NAMES[i]} -")
            self.memo_real_label.config(text="실제 각도:  " + "   ".join(parts))
            self.cal_status_label.config(text="보정됨: " + self._cal_summary(), foreground=C_OK)
        else:
            self.memo_real_label.config(text="")
            self.cal_status_label.config(text="보정 안 됨 — 화면의 각도는 서보 각도입니다", foreground=C_IDLE)
        if self.angle_state:
            self._show_angle(*self.angle_state)
 
    def send_real_angle(self):
        self.root.focus_set()
        if self.cal is None:
            self.log("warn", "실제 각도 보정을 먼저 하세요 ([실제 각도 보정…])")
            return
        try:
            real = float(self.real_var.get().strip())
        except ValueError:
            self.log("warn", f"실제 각도는 숫자로 입력하세요: '{self.real_var.get()}'")
            return
        servo = round(self.to_servo(real))
        if not 0 <= servo <= 180:
            lo, hi = self._real_range()
            self.log("warn", f"실제 {real:g}°는 서보로 갈 수 없음 (갈 수 있는 실제 각도 {lo:.1f}~{hi:.1f}°)")
            return
        self.ang_var.set(servo)
        if self.send(f"A{servo}"):
            self.log("info", f"실제 {real:g}° → 서보 {servo}°로 이동")
 
    def open_cal_dialog(self):
        if self.cal_win is not None and self.cal_win.winfo_exists():
            self.cal_win.lift()
            return
        w = tk.Toplevel(self.root)
        w.title("실제 각도 보정")
        w.transient(self.root)
        w.resizable(False, False)
        self.cal_win = w
        f = ttk.Frame(w, padding=14)
        f.pack()
 
        help_text = (
            "프로그램이 보내는 서보 각도와 발사대의 실제 각도가 다를 때 맞추는 창입니다.\n"
            "1) 점 1의 서보 각도를 정하고 [이 각도로 이동]을 누른 뒤, 발사대의 실제 각도를 재서 적습니다.\n"
            "   (각도기나 휴대폰 수평계 앱으로 발사대가 바닥과 이루는 각을 잽니다)\n"
            "2) 점 2도 똑같이 합니다. 두 점은 서로 멀리 떨어질수록 정확합니다.\n"
            "3) [저장]을 누르면 화면에 실제 각도가 같이 나오고, 실제 각도로 이동할 수 있습니다.\n"
            "※ 서보 혼을 다시 끼우거나 발사대가 밀리면 보정을 다시 하세요.")
        ttk.Label(f, text=help_text, justify="left").grid(row=0, column=0, columnspan=5, sticky="w")
 
        ttk.Label(f, text="서보 각도 (0~180)").grid(row=1, column=1, pady=(12, 2))
        ttk.Label(f, text="실제로 잰 각도").grid(row=1, column=3, pady=(12, 2))
        c = self.cal or {"s1": 20, "r1": "", "s2": 80, "r2": ""}
        self.cal_vars = {}
        for i, p in enumerate((1, 2)):
            r = 2 + i
            ttk.Label(f, text=f"점 {p}").grid(row=r, column=0, padx=(0, 8))
            sv = tk.StringVar(value=f"{c[f's{p}']:g}" if c[f"s{p}"] != "" else "")
            rv = tk.StringVar(value=f"{c[f'r{p}']:g}" if c[f"r{p}"] != "" else "")
            ttk.Spinbox(f, from_=0, to=180, width=6, justify="center", textvariable=sv
                        ).grid(row=r, column=1, pady=3)
            ttk.Button(f, text="이 각도로 이동", takefocus=0,
                       command=lambda sv=sv: self._cal_move(sv)).grid(row=r, column=2, padx=6)
            ttk.Entry(f, width=8, justify="center", textvariable=rv).grid(row=r, column=3)
            ttk.Label(f, text="°").grid(row=r, column=4, sticky="w")
            self.cal_vars[f"s{p}"] = sv
            self.cal_vars[f"r{p}"] = rv
            sv.trace_add("write", lambda *a: self._cal_preview())
            rv.trace_add("write", lambda *a: self._cal_preview())
 
        self.cal_preview_label = ttk.Label(f, text="", justify="left")
        self.cal_preview_label.grid(row=4, column=0, columnspan=5, sticky="w", pady=(10, 0))
 
        btns = ttk.Frame(f)
        btns.grid(row=5, column=0, columnspan=5, sticky="e", pady=(12, 0))
        ttk.Button(btns, text="저장", takefocus=0, command=self._cal_save).pack(side="left", padx=3)
        ttk.Button(btns, text="보정 지우기", takefocus=0, command=self._cal_clear).pack(side="left", padx=3)
        ttk.Button(btns, text="닫기", takefocus=0, command=w.destroy).pack(side="left", padx=3)
        self._cal_preview()
 
    def _cal_read(self):
        """창의 입력값을 검사해서 (보정값, 오류문) 을 돌려준다."""
        v = {k: var.get().strip() for k, var in self.cal_vars.items()}
        cal = {}
        for p in (1, 2):
            s = v[f"s{p}"]
            if not s.isdigit() or not 0 <= int(s) <= 180:
                return None, f"점 {p}의 서보 각도는 0~180 정수여야 함"
            try:
                cal[f"r{p}"] = float(v[f"r{p}"])
            except ValueError:
                return None, f"점 {p}의 실제 각도를 숫자로 입력하세요"
            cal[f"s{p}"] = float(s)
        if cal["s1"] == cal["s2"]:
            return None, "두 점의 서보 각도가 달라야 함"
        if cal["r1"] == cal["r2"]:
            return None, "두 점의 실제 각도가 같음 — 다시 재 보세요"
        return cal, None
 
    def _cal_preview(self):
        cal, err = self._cal_read()
        if err:
            self.cal_preview_label.config(text=err, foreground=C_IDLE)
            return
        slope = (cal["r2"] - cal["r1"]) / (cal["s2"] - cal["s1"])
        r0 = cal["r1"] - cal["s1"] * slope
        lo, hi = sorted((r0, r0 + 180 * slope))
        self.cal_preview_label.config(
            text=(f"서보 1°당 실제 {slope:+.2f}°,  서보 0° = 실제 {r0:.1f}°\n"
                  f"갈 수 있는 실제 각도: {lo:.1f}° ~ {hi:.1f}°"),
            foreground=C_OK)
 
    def _cal_move(self, sv):
        t = sv.get().strip()
        if not t.isdigit() or not 0 <= int(t) <= 180:
            self.log("warn", f"서보 각도는 0~180 정수: '{t}'")
            return
        self.ang_var.set(int(t))
        self.send(f"A{int(t)}")
 
    def _cal_save(self):
        cal, err = self._cal_read()
        if err:
            self.log("warn", "실제 각도 보정 저장 안 됨: " + err)
            return
        self.cal = cal
        try:
            with open(CAL_FILE, "w", encoding="utf-8") as fp:
                json.dump(cal, fp, ensure_ascii=False, indent=2)
            self.log("info", "실제 각도 보정 저장: " + self._cal_summary())
        except OSError as e:
            self.log("warn", f"보정은 적용했지만 파일 저장 실패 (프로그램을 닫으면 사라짐): {e}")
        self._refresh_cal_views()
 
    def _cal_clear(self):
        self.cal = None
        try:
            os.remove(CAL_FILE)
        except FileNotFoundError:
            pass
        except OSError as e:
            self.log("warn", f"보정 파일 삭제 실패: {e}")
        self.log("info", "실제 각도 보정을 지움 — 서보 각도만 표시")
        self._refresh_cal_views()
 
    # ---------- 로그 ----------
    def log(self, kind, text):
        stamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        t = self.log_text
        t.config(state="normal")
        t.insert("end", stamp + "  ", "time")
        t.insert("end", text + "\n", kind)
        lines = int(t.index("end-1c").split(".")[0])
        if lines > LOG_MAX_LINES:
            t.delete("1.0", f"{lines - LOG_MAX_LINES}.0")
        t.see("end")
        t.config(state="disabled")
 
    # ---------- 종료 ----------
    def on_close(self):
        if self.link:
            if self.state == "connected":
                self.link.close()                      # F0 보내고 닫기
            elif self.state == "connecting":
                self.link.cancel()
            self.link.wait_closed(3)
        try:
            self.root.after_cancel(self._poll_id)
        except (tk.TclError, AttributeError):
            pass
        self.root.destroy()
 
 
def main():
    try:                                               # 고해상도 화면에서 글자가 흐려지지 않게
        import ctypes
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass
    root = tk.Tk()
    App(root)
    root.mainloop()
 
 
if __name__ == "__main__":
    main()
