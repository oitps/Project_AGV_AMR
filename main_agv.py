import tkinter as tk
from tkinter import ttk
import serial
import serial.tools.list_ports
import threading
import time
import math
from datetime import datetime

try:
    import pygame
    PYGAME_AVAILABLE = True
except Exception:
    pygame = None
    PYGAME_AVAILABLE = False

try:
    from rplidar import RPLidar, RPLidarException
    RPLIDAR_AVAILABLE = True
    RPLIDAR_IMPORT_ERROR = None
except Exception as exc:
    RPLidar = None
    RPLIDAR_AVAILABLE = False
    RPLIDAR_IMPORT_ERROR = exc

    class RPLidarException(Exception):
        pass


class AgvLidarJoystickDashboard:
    def __init__(self, root):
        self.root = root
        self.root.title("PT. Otics Indonesia | AGV Auto Pilot + Joystick + RPLidar Dashboard | 40cm Safety")

        screen_w = self.root.winfo_screenwidth()
        screen_h = self.root.winfo_screenheight()
        self.compact_ui = screen_h <= 600 or screen_w <= 900

        win_w = min(1024, max(760, screen_w - 8))
        win_h = min(600, max(420, screen_h - 40))
        self.root.geometry(f"{win_w}x{win_h}+0+0")
        self.root.minsize(760, 420)

        try:
            self.root.tk.call("tk", "scaling", 0.90 if self.compact_ui else 1.0)
        except tk.TclError:
            pass

        self.root.bind("<F11>", lambda event: self.toggle_fullscreen())
        self.root.bind("<Escape>", lambda event: self.exit_fullscreen())
        self.root.bind("<space>", lambda event: self.user_stop_agv())
        self.root.bind("<Control-j>", lambda event: self.toggle_joystick_from_keyboard())
        self.root.bind("<Control-a>", lambda event: self.toggle_auto_mode())

        self.is_fullscreen = False
        self.closing = False

        # ESP32 / AGV serial state
        self.ser = None
        self.serial_running = False
        self.serial_thread = None
        self.serial_lock = threading.Lock()

        # LiDAR state. Optimized so the scanner can recover by itself.
        self.lidar = None
        self.lidar_running = False
        self.lidar_thread = None
        self.lidar_lock = threading.RLock()
        self.lidar_stop_event = threading.Event()
        self.scan_lock = threading.Lock()
        self.latest_scan = []
        self.scan_count = 0
        self.point_count = 0
        self.last_scan_timestamp = 0.0
        self.lidar_retry_count = 0
        self.lidar_port_cache = ""
        self.lidar_baud_cache = 115200
        self.lidar_frame_skip = 2
        self.lidar_min_len = 15
        self.lidar_max_buf_meas = 12000
        self.lidar_retry_delay_min = 1.5
        self.lidar_retry_delay_max = 6.0

        # Safety state: AGV must not move when an obstacle is closer than 40 cm.
        self.safety_state_lock = threading.Lock()
        self.danger_distance_mm = 400.0
        # Release lock only after the danger zone is clear.
        # 420 mm gives a small hysteresis so the AGV does not flicker LOCK/AMAN around exactly 40 cm.
        self.danger_release_distance_mm = 420.0
        self.safety_clear_delay_sec = 0.75
        self.lidar_data_timeout_sec = 2.0
        self.require_lidar_for_motion = True
        self.safety_danger_active = False
        self.safety_locked = True
        self.safety_reason = "LiDAR belum siap"
        self.nearest_obstacle_mm = None
        self.last_danger_timestamp = 0.0
        self.last_safety_stop_sent = 0.0
        self.last_safety_clear_log = 0.0
        self.last_motion_block_log = 0.0

        # Auto movement / reactive obstacle avoidance.
        # This is not map navigation; it is a conservative LiDAR-based autopilot.
        self.auto_enabled = tk.BooleanVar(value=False)
        self.auto_active = False
        self.auto_thread = None
        self.auto_running = False
        self.auto_mode_text = "OFF"
        self.auto_detail_text = "Manual mode"
        self.auto_last_command = None
        self.auto_last_command_time = 0.0
        self.auto_last_ui_update = 0.0
        self.auto_loop_delay = 0.10
        self.auto_command_interval = 0.16
        self.auto_front_clear_mm = 900.0
        self.auto_turn_release_mm = 1100.0
        self.auto_side_clear_mm = 650.0

        # AUTO PWM tuning.
        # Revisi: versi sebelumnya terlalu konservatif: auto_max_pwm=110 dan
        # auto_cruise_factor=0.78 membuat PWM maju efektif hanya sekitar 85,
        # walaupun slider diset tinggi. Pada AGV berbeban, angka ini sering
        # terasa seperti kekurangan tenaga. Nilai di bawah dibuat lebih kuat,
        # tetapi tetap dibatasi oleh slider utama dan safety LiDAR 40 cm.
        self.auto_max_pwm = 220
        self.auto_min_pwm = 95
        self.auto_turn_pwm = 235
        self.auto_turn_min_pwm = 145
        self.auto_start_boost_pwm = 155
        self.auto_turn_start_boost_pwm = 195

        # Adaptive AUTO speed.
        # Slider tetap menjadi batas permintaan PWM, tetapi mode AUTO akan
        # menurunkan PWM saat ruang depan makin dekat.
        self.auto_slow_distance_mm = 1600.0
        self.auto_turn_slow_distance_mm = 1050.0
        self.auto_speed_smoothing = 0.55
        self.auto_turn_speed_smoothing = 0.82
        self.auto_cruise_factor = 1.00
        self.auto_current_pwm = 0
        self.auto_current_turn_pwm = 0

        self.auto_sector_max_distance_mm = 3000.0
        self.auto_front_sector_deg = 35.0
        self.auto_side_sector_width_deg = 75.0
        self.auto_toggle_button = 2
        self.joystick_last_auto_button_state = False
        self.joystick_last_auto_toggle = 0.0

        # Joystick state
        self.joystick = None
        self.joystick_running = False
        self.joystick_thread = None
        self.joystick_enabled = tk.BooleanVar(value=True)
        self.joystick_active = True
        self.joystick_name = "Not detected"
        self.joystick_deadzone = 0.20
        self.joystick_poll_delay = 0.05
        self.joystick_last_command = None
        self.joystick_last_sent = 0
        self.joystick_stop_buttons = {0, 1}
        # PWM can be changed from joystick/stick without touching the display.
        # D-pad UP = +5, D-pad DOWN = -5, RB/button 5 = +5, LB/button 4 = -5.
        self.joystick_pwm_step = 5
        self.joystick_pwm_repeat_delay = 0.25
        self.joystick_last_pwm_adjust = 0.0
        self.joystick_last_pwm_direction = 0

        # Variables
        self.esp_port_var = tk.StringVar()
        self.lidar_port_var = tk.StringVar()
        self.lidar_baud_var = tk.StringVar(value="115200")
        self.speed_value = tk.IntVar(value=244)
        self._speed_update_in_progress = False
        self.max_distance_var = tk.StringVar(value="6000")
        self.lidar_autoreconnect_var = tk.BooleanVar(value=True)
        self.lidar_auto_reconnect = True

        self.colors = {
            "bg": "#F4F7FB",
            "sidebar": "#0F172A",
            "header": "#111827",
            "card": "#FFFFFF",
            "primary": "#2563EB",
            "primary_dark": "#1D4ED8",
            "success": "#16A34A",
            "danger": "#DC2626",
            "warning": "#F59E0B",
            "text": "#111827",
            "muted": "#6B7280",
            "border": "#E5E7EB",
            "soft": "#F9FAFB",
            "canvas_bg": "#020617",
            "grid": "#1E293B",
            "point": "#38BDF8",
            "center": "#F97316",
        }

        self.setup_style()
        self.create_layout()
        self.refresh_ports()
        self.init_joystick()
        self.update_clock()
        self.update_canvas_loop()
        self.watchdog_loop()
        self.update_safety_ui()
        self.enforce_joystick_always_enabled(log_message=False)

        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

    # =========================================================
    # THREAD-SAFE UI HELPERS
    # =========================================================
    def ui_call(self, func, *args, **kwargs):
        if self.closing:
            return
        try:
            self.root.after(0, lambda: func(*args, **kwargs))
        except tk.TclError:
            pass

    def ui_log(self, message):
        self.ui_call(self.log, message)

    def ui_lidar_status(self, text):
        self.ui_call(self.lidar_status.config, text=text)

    # =========================================================
    # STYLE
    # =========================================================
    def setup_style(self):
        self.root.configure(bg=self.colors["bg"])
        style = ttk.Style()
        style.theme_use("clam")

        style.configure("TFrame", background=self.colors["bg"])
        style.configure("Card.TFrame", background=self.colors["card"], relief="flat")
        style.configure("Header.TFrame", background=self.colors["header"])
        style.configure("Sidebar.TFrame", background=self.colors["sidebar"])

        style.configure("TLabel", background=self.colors["bg"], foreground=self.colors["text"], font=("Segoe UI", 9))
        style.configure("HeaderTitle.TLabel", background=self.colors["header"], foreground="#FFFFFF", font=("Segoe UI", 14, "bold"))
        style.configure("HeaderSub.TLabel", background=self.colors["header"], foreground="#D1D5DB", font=("Segoe UI", 8))
        style.configure("SidebarTitle.TLabel", background=self.colors["sidebar"], foreground="#FFFFFF", font=("Segoe UI", 11, "bold"))
        style.configure("SidebarSub.TLabel", background=self.colors["sidebar"], foreground="#CBD5E1", font=("Segoe UI", 8))
        style.configure("CardTitle.TLabel", background=self.colors["card"], foreground=self.colors["text"], font=("Segoe UI", 10, "bold"))
        style.configure("CardSub.TLabel", background=self.colors["card"], foreground=self.colors["muted"], font=("Segoe UI", 8))
        style.configure("Value.TLabel", background=self.colors["card"], foreground=self.colors["primary"], font=("Segoe UI", 14, "bold"))
        style.configure("Muted.TLabel", background=self.colors["card"], foreground=self.colors["muted"], font=("Segoe UI", 8))

        style.configure("TButton", font=("Segoe UI", 8, "bold"), padding=(7, 5), borderwidth=0)
        style.configure("Primary.TButton", background=self.colors["primary"], foreground="#FFFFFF")
        style.configure("Success.TButton", background=self.colors["success"], foreground="#FFFFFF")
        style.configure("Danger.TButton", background=self.colors["danger"], foreground="#FFFFFF")
        style.configure("Warning.TButton", background=self.colors["warning"], foreground="#FFFFFF")
        style.configure("Outline.TButton", background="#E5E7EB", foreground=self.colors["text"])

        style.map("Primary.TButton", background=[("active", self.colors["primary_dark"])])
        style.map("Success.TButton", background=[("active", "#15803D")])
        style.map("Danger.TButton", background=[("active", "#B91C1C")])
        style.map("Warning.TButton", background=[("active", "#D97706")])
        style.map("Outline.TButton", background=[("active", "#D1D5DB")])

        style.configure("Sidebar.TCheckbutton", background=self.colors["sidebar"], foreground="#CBD5E1", font=("Segoe UI", 8))
        style.map("Sidebar.TCheckbutton", background=[("active", self.colors["sidebar"])], foreground=[("active", "#FFFFFF")])
        style.configure("Card.TCheckbutton", background=self.colors["card"], foreground=self.colors["text"], font=("Segoe UI", 8, "bold"))
        style.map("Card.TCheckbutton", background=[("active", self.colors["card"])], foreground=[("active", self.colors["primary"])])

        style.configure("TEntry", padding=4, fieldbackground="#FFFFFF", bordercolor=self.colors["border"])
        style.configure("TCombobox", padding=4, fieldbackground="#FFFFFF")
        style.configure("Horizontal.TScale", background=self.colors["card"])
        style.configure("TNotebook", background=self.colors["bg"], borderwidth=0)
        style.configure("TNotebook.Tab", font=("Segoe UI", 8, "bold"), padding=[12, 5])

    # =========================================================
    # LAYOUT
    # =========================================================
    def create_layout(self):
        self.create_header()
        body = ttk.Frame(self.root)
        body.pack(fill="both", expand=True)
        self.create_sidebar(body)
        self.create_main_content(body)

    def create_header(self):
        pad_y = 4 if self.compact_ui else 8
        header = ttk.Frame(self.root, style="Header.TFrame", padding=(10, pad_y))
        header.pack(fill="x")

        left = ttk.Frame(header, style="Header.TFrame")
        left.pack(side="left", fill="x", expand=True)

        ttk.Label(left, text="PT. OTICS INDONESIA", style="HeaderTitle.TLabel").pack(anchor="w")
        ttk.Label(left, text="AGV Auto Movement + Joystick + RPLidar Live Scan", style="HeaderSub.TLabel").pack(anchor="w", pady=(1, 0))

        right = ttk.Frame(header, style="Header.TFrame")
        right.pack(side="right")
        self.clock_label = ttk.Label(right, text="", style="HeaderSub.TLabel")
        self.clock_label.pack(anchor="e")

    def create_sidebar(self, parent):
        sidebar_w = 190 if self.compact_ui else 220
        sidebar_pad = (8, 8) if self.compact_ui else (12, 12)
        sidebar = ttk.Frame(parent, style="Sidebar.TFrame", width=sidebar_w, padding=sidebar_pad)
        sidebar.pack(side="left", fill="y")
        sidebar.pack_propagate(False)

        ttk.Label(sidebar, text="AGV + LIDAR", style="SidebarTitle.TLabel").pack(anchor="w")
        ttk.Label(sidebar, text="Manual + Auto control", style="SidebarSub.TLabel").pack(anchor="w", pady=(2, 10))

        ttk.Label(sidebar, text="ESP32 Port", style="SidebarSub.TLabel").pack(anchor="w", pady=(0, 4))
        self.esp_port_combo = ttk.Combobox(sidebar, textvariable=self.esp_port_var, width=18, state="readonly")
        self.esp_port_combo.pack(fill="x", pady=(0, 6))

        ttk.Label(sidebar, text="LiDAR Port", style="SidebarSub.TLabel").pack(anchor="w", pady=(0, 4))
        self.lidar_port_combo = ttk.Combobox(sidebar, textvariable=self.lidar_port_var, width=18, state="readonly")
        self.lidar_port_combo.pack(fill="x", pady=(0, 6))

        ttk.Label(sidebar, text="LiDAR Baudrate", style="SidebarSub.TLabel").pack(anchor="w", pady=(0, 4))
        self.lidar_baud_combo = ttk.Combobox(sidebar, textvariable=self.lidar_baud_var, width=18, state="readonly", values=["115200", "256000"])
        self.lidar_baud_combo.pack(fill="x", pady=(0, 6))

        ttk.Button(sidebar, text="Refresh Ports", style="Outline.TButton", command=self.refresh_ports).pack(fill="x", pady=2)
        ttk.Button(sidebar, text="Connect All", style="Success.TButton", command=self.connect_all).pack(fill="x", pady=2)
        ttk.Button(sidebar, text="Start LiDAR", style="Primary.TButton", command=self.start_lidar).pack(fill="x", pady=2)
        ttk.Button(sidebar, text="Stop LiDAR", style="Outline.TButton", command=self.stop_lidar).pack(fill="x", pady=2)
        ttk.Button(sidebar, text="STOP AGV", style="Danger.TButton", command=self.user_stop_agv).pack(fill="x", pady=2)
        ttk.Button(sidebar, text="Disconnect All", style="Warning.TButton", command=self.disconnect_all).pack(fill="x", pady=2)

        ttk.Separator(sidebar).pack(fill="x", pady=10)

        self.esp_status = ttk.Label(sidebar, text="ESP32: disconnected", style="SidebarSub.TLabel")
        self.esp_status.pack(anchor="w", pady=(0, 4))

        self.lidar_status = ttk.Label(sidebar, text="LiDAR: disconnected", style="SidebarSub.TLabel")
        self.lidar_status.pack(anchor="w", pady=(0, 4))

        self.safety_sidebar_status = ttk.Label(sidebar, text="Safety: waiting LiDAR", style="SidebarSub.TLabel")
        self.safety_sidebar_status.pack(anchor="w", pady=(0, 4))

        self.joystick_status = ttk.Label(sidebar, text="Joystick: checking...", style="SidebarSub.TLabel")
        self.joystick_status.pack(anchor="w", pady=(0, 4))

        ttk.Separator(sidebar).pack(fill="x", pady=10)

        self.joystick_check_sidebar = ttk.Checkbutton(
            sidebar,
            text="Joystick Always ON",
            variable=self.joystick_enabled,
            command=self.toggle_joystick,
            style="Sidebar.TCheckbutton",
        )
        self.joystick_check_sidebar.pack(anchor="w", pady=(0, 5))
        self.joystick_check_sidebar.state(["disabled"])

        ttk.Checkbutton(
            sidebar,
            text="AUTO Movement",
            variable=self.auto_enabled,
            command=self.toggle_auto_mode,
            style="Sidebar.TCheckbutton",
        ).pack(anchor="w", pady=(0, 5))

        ttk.Button(sidebar, text="AUTO ON/OFF", style="Primary.TButton", command=self.toggle_auto_mode).pack(fill="x", pady=2)

        ttk.Checkbutton(
            sidebar,
            text="Auto-reconnect LiDAR",
            variable=self.lidar_autoreconnect_var,
            command=self.update_lidar_autoreconnect,
            style="Sidebar.TCheckbutton",
        ).pack(anchor="w", pady=(0, 5))

        ttk.Button(sidebar, text="Refresh Joystick", style="Outline.TButton", command=self.init_joystick).pack(fill="x", pady=2)

        ttk.Label(sidebar, text="Safety Lock", style="SidebarSub.TLabel").pack(anchor="w", pady=(8, 3))
        self.safety_limit_label = ttk.Label(sidebar, text="Bahaya < 40 cm | release >= 42 cm", style="SidebarSub.TLabel")
        self.safety_limit_label.pack(anchor="w", pady=(0, 5))

        ttk.Label(sidebar, text="Max PWM / Speed", style="SidebarSub.TLabel").pack(anchor="w", pady=(8, 3))
        self.speed_label_sidebar = tk.Label(
            sidebar,
            text=f"PWM {self.speed_value.get()}",
            bg=self.colors["sidebar"],
            fg="#FFFFFF",
            font=("Segoe UI", 18 if self.compact_ui else 20, "bold"),
            anchor="center",
            relief="ridge",
            bd=1,
            padx=4,
            pady=3,
        )
        self.speed_label_sidebar.pack(fill="x", pady=(0, 5))

        self.speed_scale = ttk.Scale(sidebar, from_=0, to=255, orient="horizontal", command=self.update_speed_value)
        self.speed_scale.set(self.speed_value.get())
        self.speed_scale.pack(fill="x", pady=(0, 2))
        ttk.Label(sidebar, text="Geser slider untuk ubah PWM 0-255", style="SidebarSub.TLabel").pack(anchor="w", pady=(0, 2))

        ttk.Label(sidebar, text="LiDAR Max Distance", style="SidebarSub.TLabel").pack(anchor="w", pady=(8, 3))
        ttk.Entry(sidebar, textvariable=self.max_distance_var).pack(fill="x", pady=(0, 6))

        help_text = (
            "Joystick:\n"
            "Axis 0 = kiri/kanan\n"
            "Axis 1 = maju/mundur\n"
            "D-pad atas = PWM +5\n"
            "D-pad bawah = PWM -5\n"
            "D-pad kiri/kanan = belok\n"
            "RB/LB = PWM +/-5\n"
            "Button 2 = AUTO on/off\n"
            "Button 0/1 = STOP\n\n"
            "Shortcut:\n"
            "Space = STOP AGV\n"
            "Ctrl+J = joystick on/off\n"
            "Ctrl+A = AUTO on/off\n"
            "F11 = fullscreen"
        )
        help_label = tk.Label(
            sidebar,
            text=help_text,
            bg=self.colors["sidebar"],
            fg="#CBD5E1",
            justify="left",
            font=("Consolas", 8),
        )
        help_label.pack(anchor="w", fill="x", pady=(6, 0))

    def create_main_content(self, parent):
        main_pad = (6, 6) if self.compact_ui else (10, 10)
        main = ttk.Frame(parent, padding=main_pad)
        main.pack(side="left", fill="both", expand=True)

        self.create_pwm_control_bar(main)
        self.create_auto_mode_bar(main)
        self.create_joystick_bar(main)
        self.create_status_cards(main)

        self.notebook = ttk.Notebook(main)
        self.notebook.pack(fill="both", expand=True, pady=(5, 0))

        self.scan_tab = ttk.Frame(self.notebook)
        self.log_tab = ttk.Frame(self.notebook)
        self.notebook.add(self.scan_tab, text="Live LiDAR")
        self.notebook.add(self.log_tab, text="Serial Log")

        self.create_scan_tab()
        self.create_log_tab()

    def create_pwm_control_bar(self, parent):
        """Large, always-visible PWM slider for small AGV displays."""
        bar_bg = "#0B1220"
        value_bg = "#F59E0B"
        bar = tk.Frame(
            parent,
            bg=bar_bg,
            highlightbackground="#F59E0B",
            highlightthickness=2,
            padx=8,
            pady=6,
        )
        bar.pack(fill="x", pady=(0, 6))

        title_row = tk.Frame(bar, bg=bar_bg)
        title_row.pack(fill="x")

        title_font = ("Segoe UI", 13 if self.compact_ui else 15, "bold")
        value_font = ("Segoe UI", 26 if self.compact_ui else 32, "bold")

        tk.Label(
            title_row,
            text="SETTING PWM / SPEED",
            bg=bar_bg,
            fg="#FFFFFF",
            font=title_font,
            anchor="w",
        ).pack(side="left", fill="x", expand=True)

        self.speed_label_main = tk.Label(
            title_row,
            text=f"PWM {self.speed_value.get()}",
            bg=value_bg,
            fg="#111827",
            font=value_font,
            anchor="center",
            padx=14,
            pady=2,
        )
        self.speed_label_main.pack(side="right", padx=(8, 0))

        self.speed_scale_main = tk.Scale(
            bar,
            from_=0,
            to=255,
            orient="horizontal",
            showvalue=False,
            command=self.update_speed_value,
            bg=bar_bg,
            fg="#FFFFFF",
            activebackground="#FFFFFF",
            troughcolor="#CBD5E1",
            highlightthickness=0,
            bd=0,
            sliderlength=34 if self.compact_ui else 42,
            width=22 if self.compact_ui else 28,
        )
        self.speed_scale_main.set(self.speed_value.get())
        self.speed_scale_main.pack(fill="x", pady=(5, 0))

        tk.Label(
            bar,
            text="Slider atau stik: D-pad atas/bawah = PWM +/-5 | RB/LB juga bisa",
            bg=bar_bg,
            fg="#CBD5E1",
            font=("Segoe UI", 9 if self.compact_ui else 10, "bold"),
            anchor="w",
        ).pack(fill="x", pady=(2, 0))

    def create_auto_mode_bar(self, parent):
        """Large auto-mode indicator and toggle for small AGV displays."""
        bar_bg = "#111827"
        bar = tk.Frame(
            parent,
            bg=bar_bg,
            highlightbackground="#38BDF8",
            highlightthickness=2,
            padx=8,
            pady=5,
        )
        bar.pack(fill="x", pady=(0, 6))

        left = tk.Frame(bar, bg=bar_bg)
        left.pack(side="left", fill="x", expand=True)

        tk.Label(
            left,
            text="AUTO MOVEMENT",
            bg=bar_bg,
            fg="#FFFFFF",
            font=("Segoe UI", 12 if self.compact_ui else 14, "bold"),
            anchor="w",
        ).pack(anchor="w")

        self.auto_detail_label = tk.Label(
            left,
            text="OFF - manual joystick",
            bg=bar_bg,
            fg="#CBD5E1",
            font=("Segoe UI", 9 if self.compact_ui else 10, "bold"),
            anchor="w",
        )
        self.auto_detail_label.pack(anchor="w")

        self.auto_status_label = tk.Label(
            bar,
            text="AUTO OFF",
            bg="#374151",
            fg="#FFFFFF",
            font=("Segoe UI", 20 if self.compact_ui else 24, "bold"),
            anchor="center",
            padx=12,
            pady=3,
        )
        self.auto_status_label.pack(side="right", padx=(8, 0))

    def update_auto_ui(self):
        if not hasattr(self, "auto_status_label"):
            return

        text = self.auto_mode_text
        detail = self.auto_detail_text

        if not self.auto_active:
            bg = "#374151"
            status_text = "AUTO OFF"
            detail = detail or "OFF - manual joystick"
        elif text in {"MAJU", "JALAN"}:
            bg = self.colors["success"]
            status_text = "AUTO MAJU"
        elif text in {"BELOK KIRI", "BELOK KANAN"}:
            bg = self.colors["primary"]
            status_text = text
        elif text in {"LOCK", "WAIT", "STOP", "TERKEPUNG"}:
            bg = self.colors["warning"] if text != "LOCK" else self.colors["danger"]
            status_text = f"AUTO {text}"
        else:
            bg = self.colors["warning"]
            status_text = f"AUTO {text}"

        self.auto_status_label.config(text=status_text, bg=bg)
        self.auto_detail_label.config(text=detail)

    def create_joystick_bar(self, parent):
        bar = ttk.Frame(parent, style="Card.TFrame", padding=(8, 5))
        bar.pack(fill="x", pady=(0, 5))

        ttk.Label(bar, text="Joystick", style="CardTitle.TLabel").pack(side="left", padx=(0, 8))
        self.joystick_status_top = ttk.Label(bar, text="checking...", style="CardSub.TLabel")
        self.joystick_status_top.pack(side="left", fill="x", expand=True)

        self.joystick_check_top = ttk.Checkbutton(
            bar,
            text="Always ON",
            variable=self.joystick_enabled,
            command=self.toggle_joystick,
            style="Card.TCheckbutton",
        )
        self.joystick_check_top.pack(side="right", padx=(6, 0))
        self.joystick_check_top.state(["disabled"])

        ttk.Button(bar, text="STOP", style="Danger.TButton", command=self.user_stop_agv).pack(side="right", padx=(6, 0))

    def create_status_cards(self, parent):
        cards = ttk.Frame(parent)
        cards.pack(fill="x")

        self.mode_card = self.create_card(cards, 0, "Mode", "IDLE", "AGV mode")
        self.motor_card = self.create_card(cards, 1, "Motor", "STOP", "AGV status")
        self.left_pwm_card = self.create_card(cards, 2, "Left PWM", "0", "Motor A")
        self.right_pwm_card = self.create_card(cards, 3, "Right PWM", "0", "Motor B")
        self.scan_card = self.create_card(cards, 4, "Scan", "0", "LiDAR frame")
        self.points_card = self.create_card(cards, 5, "Points", "0", "Last scan")
        self.safety_card = self.create_card(cards, 6, "Safety", "WAIT", "auto release")
        self.nearest_card = self.create_card(cards, 7, "Nearest", "--", "Object")

        for i in range(8):
            cards.columnconfigure(i, weight=1, uniform="status")

    def create_card(self, parent, column, title, value, subtitle):
        card_pad = (6, 4) if self.compact_ui else (9, 7)
        frame = ttk.Frame(parent, style="Card.TFrame", padding=card_pad)
        frame.grid(row=0, column=column, sticky="ew", padx=2)

        ttk.Label(frame, text=title, style="CardTitle.TLabel").pack(anchor="w")
        value_label = ttk.Label(frame, text=value, style="Value.TLabel")
        value_label.pack(anchor="w", pady=(2, 0))
        ttk.Label(frame, text=subtitle, style="Muted.TLabel").pack(anchor="w")
        return value_label

    def create_scan_tab(self):
        container = ttk.Frame(self.scan_tab, padding=(8, 8))
        container.pack(fill="both", expand=True)
        self.canvas = tk.Canvas(container, bg=self.colors["canvas_bg"], highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)

    def create_log_tab(self):
        container = ttk.Frame(self.log_tab, padding=(8, 8))
        container.pack(fill="both", expand=True)

        top = ttk.Frame(container, style="Card.TFrame", padding=(10, 8))
        top.pack(fill="x", pady=(0, 8))
        ttk.Label(top, text="Communication Log", style="CardTitle.TLabel").pack(side="left")
        ttk.Button(top, text="Clear Log", style="Outline.TButton", command=self.clear_log).pack(side="right")

        log_frame = ttk.Frame(container, style="Card.TFrame", padding=(8, 8))
        log_frame.pack(fill="both", expand=True)

        self.log_text = tk.Text(
            log_frame,
            bg="#0B1120",
            fg="#E5E7EB",
            insertbackground="#FFFFFF",
            font=("Consolas", 8),
            relief="flat",
            padx=8,
            pady=8,
            wrap="word",
        )
        self.log_text.pack(side="left", fill="both", expand=True)

        scrollbar = ttk.Scrollbar(log_frame, orient="vertical", command=self.log_text.yview)
        scrollbar.pack(side="right", fill="y")
        self.log_text.configure(yscrollcommand=scrollbar.set)

    # =========================================================
    # PORTS / CONNECT
    # =========================================================
    def refresh_ports(self):
        ports = serial.tools.list_ports.comports()
        port_list = [port.device for port in ports]

        self.esp_port_combo["values"] = port_list
        self.lidar_port_combo["values"] = port_list

        if port_list:
            if self.esp_port_var.get() not in port_list:
                self.esp_port_var.set(port_list[0])

            if self.lidar_port_var.get() not in port_list:
                self.lidar_port_var.set(port_list[1] if len(port_list) >= 2 else port_list[0])
        else:
            self.esp_port_var.set("")
            self.lidar_port_var.set("")

        self.log(f"Ports refreshed: {port_list}")

    def connect_all(self):
        self.connect_esp32()
        self.start_lidar()

    def disconnect_all(self):
        self.stop_agv()
        self.disconnect_esp32()
        self.disconnect_lidar()

    # =========================================================
    # ESP32 / AGV SERIAL
    # =========================================================
    def connect_esp32(self):
        if self.ser and self.ser.is_open:
            self.log("ESP32 already connected")
            return

        port = self.esp_port_var.get()
        if not port:
            self.esp_status.config(text="ESP32: port belum dipilih")
            self.log("ESP32 Port Error: Port ESP32 belum dipilih.")
            return

        try:
            self.ser = serial.Serial(port, 115200, timeout=0.3, write_timeout=0.3)
            time.sleep(1.5)
            try:
                self.ser.reset_input_buffer()
                self.ser.reset_output_buffer()
            except Exception:
                pass

            self.serial_running = True
            self.serial_thread = threading.Thread(target=self.read_esp32_loop, daemon=True)
            self.serial_thread.start()

            self.esp_status.config(text=f"ESP32: {port}")
            self.log(f"ESP32 connected to {port}")
            self.send_command("STATUS", show_warning=False)

        except Exception as e:
            self.esp_status.config(text="ESP32: error")
            self.log(f"ESP32 connection error: {e}")

    def disconnect_esp32(self):
        self.serial_running = False
        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        self.esp_status.config(text="ESP32: disconnected")
        self.mode_card.config(text="IDLE")
        self.motor_card.config(text="STOP")
        self.left_pwm_card.config(text="0")
        self.right_pwm_card.config(text="0")
        self.log("ESP32 disconnected")

    def send_command(self, command, show_warning=True):
        command = (command or "").strip()
        if not command:
            return False

        if not self.ser or not self.ser.is_open:
            if show_warning:
                self.log("Serial Warning: ESP32 belum terhubung.")
            return False

        if self.is_motion_command(command):
            blocked, reason = self.get_motion_block_reason()
            if blocked:
                now = time.time()
                if now - self.last_motion_block_log >= 0.8:
                    self.last_motion_block_log = now
                    self.log(f"SAFETY BLOCK: command '{command}' ditolak. Alasan: {reason}")

                # Fail-safe: force STOP whenever a movement command is rejected.
                return self.write_serial_command("STOP", log_prefix=">> STOP (safety block)")

        return self.write_serial_command(command, log_prefix=f">> {command}")

    def write_serial_command(self, command, log_prefix=None):
        try:
            with self.serial_lock:
                self.ser.write((command + "\n").encode("utf-8"))
                self.ser.flush()
            self.log(log_prefix or f">> {command}")
            return True
        except Exception as e:
            self.log(f"Serial write error: {e}")
            return False

    def is_motion_command(self, command):
        cmd = command.strip().upper()
        # STOP and STATUS are always safe. Any other command is treated as potential motion.
        if cmd in {"STOP", "STATUS"}:
            return False
        return True

    def get_motion_block_reason(self):
        with self.safety_state_lock:
            if self.safety_danger_active or self.safety_locked:
                return True, self.safety_reason or "Safety lock aktif"

        if self.require_lidar_for_motion:
            if not self.is_lidar_data_fresh():
                return True, "LiDAR belum siap / data scan tidak fresh"

        return False, ""

    def is_lidar_data_fresh(self):
        if not self.lidar_running or not self.last_scan_timestamp:
            return False
        return (time.time() - self.last_scan_timestamp) <= self.lidar_data_timeout_sec

    def read_esp32_loop(self):
        while self.serial_running and not self.closing:
            try:
                if self.ser and self.ser.is_open:
                    line = self.ser.readline().decode("utf-8", errors="ignore").strip()
                    if line:
                        self.ui_call(self.handle_esp32_line, line)
                else:
                    time.sleep(0.1)
            except Exception as e:
                self.ui_log(f"ESP32 read error: {e}")
                time.sleep(0.25)
                break

    def handle_esp32_line(self, line):
        self.log(f"<< {line}")

        if line.startswith("READY"):
            self.esp_status.config(text="ESP32: ready")
            return

        if line.startswith("ERR"):
            self.motor_card.config(text="ERR")
            self.log(f"ESP32 Response Error: {line}")
            return

        if line.startswith("DATA,"):
            parts = line.split(",")
            if len(parts) >= 5:
                mode = parts[1]
                status = parts[2]
                pwm_l = parts[3]
                pwm_r = parts[4]

                self.mode_card.config(text=mode)
                self.motor_card.config(text=status)
                self.left_pwm_card.config(text=pwm_l)
                self.right_pwm_card.config(text=pwm_r)

                blocked, _reason = self.get_motion_block_reason()
                if blocked and status == "RUN":
                    self.stop_agv()
                    self.motor_card.config(text="LOCKED", foreground=self.colors["danger"])
                    return

                if status == "RUN":
                    self.motor_card.config(foreground=self.colors["success"])
                else:
                    self.motor_card.config(foreground=self.colors["danger"])

    def stop_agv(self):
        self.send_command("STOP", show_warning=False)
        if hasattr(self, "motor_card"):
            self.motor_card.config(text="STOP")
            self.left_pwm_card.config(text="0")
            self.right_pwm_card.config(text="0")

    def user_stop_agv(self):
        """Manual/operator STOP: stop AGV and also turn off auto mode."""
        if self.auto_active:
            self.set_auto_mode(False, reason="Operator STOP")
        self.stop_agv()

    # =========================================================
    # AUTO MOVEMENT / REACTIVE OBSTACLE AVOIDANCE
    # =========================================================
    def toggle_auto_mode(self):
        self.set_auto_mode(not self.auto_active)

    def set_auto_mode(self, active, reason=None):
        active = bool(active)
        self.auto_active = active

        try:
            if self.auto_enabled.get() != active:
                self.auto_enabled.set(active)
        except Exception:
            pass

        if active:
            # Joystick setting must remain enabled at all times.
            # In AUTO mode, joystick movement is ignored, but STOP, PWM adjustment,
            # and AUTO toggle buttons are still processed in joystick_loop().
            self.joystick_active = True
            self.auto_current_pwm = 0
            self.auto_current_turn_pwm = 0
            try:
                self.joystick_enabled.set(True)
            except Exception:
                pass
            self.set_joystick_checkbuttons_locked()

            self.auto_mode_text = "WAIT"
            self.auto_detail_text = "AUTO aktif - joystick tetap enable; menunggu LiDAR aman"
            self.log("AUTO movement enabled; joystick remains enabled")

            if not self.auto_running:
                self.auto_running = True
                self.auto_thread = threading.Thread(target=self.auto_movement_loop, daemon=True)
                self.auto_thread.start()
        else:
            self.auto_current_pwm = 0
            self.auto_current_turn_pwm = 0
            self.auto_mode_text = "OFF"
            self.auto_detail_text = reason or "OFF - manual joystick"
            self.log(f"AUTO movement disabled: {self.auto_detail_text}")
            self.stop_agv()

        self.update_auto_ui()

    def handle_joystick_auto_toggle(self):
        if self.joystick is None:
            return

        try:
            button_count = self.joystick.get_numbuttons()
            pressed = button_count > self.auto_toggle_button and self.joystick.get_button(self.auto_toggle_button)
        except Exception:
            pressed = False

        now = time.time()
        if pressed and not self.joystick_last_auto_button_state and (now - self.joystick_last_auto_toggle) > 0.6:
            self.joystick_last_auto_toggle = now
            self.root.after(0, self.toggle_auto_mode)

        self.joystick_last_auto_button_state = bool(pressed)

    def auto_movement_loop(self):
        while self.auto_running and not self.closing:
            try:
                if not self.auto_active:
                    time.sleep(0.15)
                    continue

                command, mode_text, detail_text = self.compute_auto_command()
                self.auto_mode_text = mode_text
                self.auto_detail_text = detail_text

                now = time.time()
                if now - self.auto_last_ui_update >= 0.20:
                    self.auto_last_ui_update = now
                    self.ui_call(self.update_auto_ui)

                if command and (command != self.auto_last_command or (now - self.auto_last_command_time) >= self.auto_command_interval):
                    self.auto_last_command = command
                    self.auto_last_command_time = now
                    self.root.after(0, lambda cmd=command: self.send_command(cmd, show_warning=False))

                time.sleep(self.auto_loop_delay)

            except Exception as e:
                self.ui_log(f"AUTO loop error: {e}")
                self.root.after(0, lambda: self.send_command("STOP", show_warning=False))
                time.sleep(0.25)

    def reset_auto_pwm_state(self):
        self.auto_current_pwm = 0
        self.auto_current_turn_pwm = 0

    def compute_adaptive_auto_pwm(
        self,
        clearance_mm,
        requested_pwm,
        stop_distance_mm,
        slow_distance_mm,
        min_pwm,
        max_pwm,
        current_attr,
        smoothing,
        cruise_factor=1.0,
        start_boost_pwm=0,
    ):
        """Return an AUTO PWM that slows down as clearance gets smaller.

        start_boost_pwm memberi torsi awal ketika PWM sebelumnya 0. Ini penting
        untuk AGV yang berat atau motor gearbox yang butuh PWM lebih tinggi saat
        mulai bergerak dibanding saat sudah rolling.
        """
        try:
            clearance_mm = float(clearance_mm)
            requested_pwm = int(requested_pwm)
        except Exception:
            setattr(self, current_attr, 0)
            return 0

        requested_pwm = max(0, min(255, requested_pwm))
        max_allowed_pwm = max(0, min(int(max_pwm), requested_pwm))
        min_pwm = max(0, min(255, int(min_pwm)))
        start_boost_pwm = max(0, min(255, int(start_boost_pwm or 0)))
        if start_boost_pwm > 0:
            start_boost_pwm = min(max_allowed_pwm, max(min_pwm, start_boost_pwm))

        if max_allowed_pwm < min_pwm or clearance_mm < stop_distance_mm:
            setattr(self, current_attr, 0)
            return 0

        high_pwm = int(max_allowed_pwm * float(cruise_factor))
        high_pwm = max(min_pwm, min(max_allowed_pwm, high_pwm))

        if slow_distance_mm <= stop_distance_mm or clearance_mm >= slow_distance_mm:
            ratio = 1.0
        else:
            ratio = (clearance_mm - stop_distance_mm) / (slow_distance_mm - stop_distance_mm)
            ratio = max(0.0, min(1.0, ratio))

        target_pwm = int(min_pwm + (high_pwm - min_pwm) * ratio)
        current_pwm = int(getattr(self, current_attr, 0) or 0)

        if current_pwm <= 0:
            smoothed_pwm = max(target_pwm, start_boost_pwm)
        else:
            smoothing = max(0.05, min(1.0, float(smoothing)))
            smoothed_pwm = int(current_pwm + (target_pwm - current_pwm) * smoothing)

        if smoothed_pwm > 0 and smoothed_pwm < min_pwm:
            smoothed_pwm = min_pwm

        setattr(self, current_attr, smoothed_pwm)
        return smoothed_pwm

    def compute_direct_auto_turn_pwm(self, requested_pwm):
        """Return a stronger pivot-turn PWM for AUTO mode.

        Pada mode belok/putar, AGV harus melawan gesekan statis roda dan lantai.
        Karena itu PWM belok tidak lagi diturunkan berdasarkan jarak depan.
        Safety LiDAR <40 cm tetap ditangani oleh get_motion_block_reason().
        """
        try:
            requested_pwm = int(requested_pwm)
        except Exception:
            requested_pwm = 0

        requested_pwm = max(0, min(255, requested_pwm))
        max_allowed_pwm = max(0, min(int(self.auto_turn_pwm), requested_pwm))
        min_turn_pwm = max(0, min(255, int(getattr(self, "auto_turn_min_pwm", self.auto_min_pwm))))
        start_boost_pwm = max(0, min(255, int(self.auto_turn_start_boost_pwm or 0)))

        if max_allowed_pwm < min_turn_pwm:
            self.auto_current_turn_pwm = 0
            return 0

        target_pwm = max(min_turn_pwm, max_allowed_pwm)
        current_pwm = int(self.auto_current_turn_pwm or 0)

        if current_pwm <= 0:
            turn_pwm = max(target_pwm, min(max_allowed_pwm, start_boost_pwm))
        else:
            smoothing = max(0.05, min(1.0, float(self.auto_turn_speed_smoothing)))
            turn_pwm = int(current_pwm + (target_pwm - current_pwm) * smoothing)

        if turn_pwm > 0 and turn_pwm < min_turn_pwm:
            turn_pwm = min_turn_pwm

        turn_pwm = max(-255, min(255, int(turn_pwm)))
        self.auto_current_turn_pwm = turn_pwm
        return turn_pwm

    def compute_auto_command(self):
        blocked, reason = self.get_motion_block_reason()
        if blocked:
            self.reset_auto_pwm_state()
            return "STOP", "LOCK", reason

        with self.scan_lock:
            scan = list(self.latest_scan)

        if not scan:
            self.reset_auto_pwm_state()
            return "STOP", "WAIT", "Menunggu data scan LiDAR"

        front = self.get_sector_clearance(scan, -self.auto_front_sector_deg, self.auto_front_sector_deg)
        left = self.get_sector_clearance(scan, 240, 330)
        right = self.get_sector_clearance(scan, 30, 120)

        try:
            requested_pwm = int(self.speed_value.get())
        except Exception:
            requested_pwm = 0

        if requested_pwm < self.auto_min_pwm:
            self.reset_auto_pwm_state()
            return "STOP", "STOP", f"PWM terlalu kecil ({requested_pwm}); naikkan minimal {self.auto_min_pwm}"

        front_cm = front / 10.0
        left_cm = left / 10.0
        right_cm = right / 10.0

        if front >= self.auto_front_clear_mm:
            self.auto_current_turn_pwm = 0
            cruise_pwm = self.compute_adaptive_auto_pwm(
                clearance_mm=front,
                requested_pwm=requested_pwm,
                stop_distance_mm=self.auto_front_clear_mm,
                slow_distance_mm=self.auto_slow_distance_mm,
                min_pwm=self.auto_min_pwm,
                max_pwm=self.auto_max_pwm,
                current_attr="auto_current_pwm",
                smoothing=self.auto_speed_smoothing,
                cruise_factor=self.auto_cruise_factor,
                start_boost_pwm=self.auto_start_boost_pwm,
            )

            if cruise_pwm <= 0:
                return "STOP", "STOP", f"Depan {front_cm:.0f} cm; PWM auto belum aman"

            # Mild steering: keep more distance from the closer side.
            # Roda yang lebih cepat tidak melewati cruise_pwm.
            steer = max(-0.32, min(0.32, (right - left) / 2200.0))
            left_pwm = max(-cruise_pwm, min(cruise_pwm, int((1.0 + steer) * cruise_pwm)))
            right_pwm = max(-cruise_pwm, min(cruise_pwm, int((1.0 - steer) * cruise_pwm)))
            detail = (
                f"Depan {front_cm:.0f} cm | kiri {left_cm:.0f} cm | "
                f"kanan {right_cm:.0f} cm | PWM auto {cruise_pwm} / req {requested_pwm}"
            )
            return f"MANUAL,{left_pwm},{right_pwm}", "MAJU", detail

        self.auto_current_pwm = 0

        if left < self.auto_side_clear_mm and right < self.auto_side_clear_mm:
            self.auto_current_turn_pwm = 0
            detail = f"Ruang sempit: depan {front_cm:.0f} cm, kiri {left_cm:.0f} cm, kanan {right_cm:.0f} cm"
            return "STOP", "TERKEPUNG", detail

        turn_pwm = self.compute_direct_auto_turn_pwm(requested_pwm)

        if turn_pwm <= 0:
            detail = (
                f"PWM belok terlalu kecil ({requested_pwm}); "
                f"naikkan minimal {self.auto_turn_min_pwm} untuk putar/belok"
            )
            return "STOP", "WAIT", detail

        if left >= right:
            detail = (
                f"Depan {front_cm:.0f} cm; pilih kiri {left_cm:.0f} cm > "
                f"kanan {right_cm:.0f} cm | PWM putar {turn_pwm} / req {requested_pwm}"
            )
            return f"MANUAL,{-turn_pwm},{turn_pwm}", "BELOK KIRI", detail

        detail = (
            f"Depan {front_cm:.0f} cm; pilih kanan {right_cm:.0f} cm > "
            f"kiri {left_cm:.0f} cm | PWM putar {turn_pwm} / req {requested_pwm}"
        )
        return f"MANUAL,{turn_pwm},{-turn_pwm}", "BELOK KANAN", detail

    def get_sector_clearance(self, scan, start_deg, end_deg):
        """Return robust clearance in mm for an angular sector. 0 deg is forward."""
        start = start_deg % 360.0
        end = end_deg % 360.0
        distances = []

        for item in scan:
            try:
                _quality, angle, distance = item
                angle = float(angle) % 360.0
                distance = float(distance)
            except Exception:
                continue

            if distance <= 0 or distance > self.auto_sector_max_distance_mm:
                continue

            if start <= end:
                inside = start <= angle <= end
            else:
                inside = angle >= start or angle <= end

            if inside:
                distances.append(distance)

        if not distances:
            return self.auto_sector_max_distance_mm

        distances.sort()
        # Use a low percentile rather than the absolute minimum to reduce single-point noise.
        index = min(len(distances) - 1, max(0, int(len(distances) * 0.20)))
        return distances[index]

    # =========================================================
    # JOYSTICK
    # =========================================================
    def set_joystick_status(self, text):
        if hasattr(self, "joystick_status"):
            self.joystick_status.config(text=text)
        if hasattr(self, "joystick_status_top"):
            self.joystick_status_top.config(text=text.replace("Joystick: ", ""))

    def init_joystick(self):
        if not PYGAME_AVAILABLE:
            self.set_joystick_status("Joystick: pygame missing")
            self.log("pygame belum terpasang. Jalankan: python -m pip install pygame")
            return

        try:
            pygame.init()
            pygame.joystick.init()
            count = pygame.joystick.get_count()

            if count < 1:
                self.joystick = None
                self.joystick_name = "Not detected"
                self.set_joystick_status("Joystick: not detected")
                self.log("Joystick tidak terdeteksi")
                return

            self.joystick = pygame.joystick.Joystick(0)
            self.joystick.init()
            self.joystick_name = self.joystick.get_name()

            axis_count = self.joystick.get_numaxes()
            button_count = self.joystick.get_numbuttons()
            hat_count = self.joystick.get_numhats()

            short_name = self.joystick_name[:18]
            self.set_joystick_status(f"Joystick: {short_name}")
            self.log(f"Joystick detected: {self.joystick_name} | axis={axis_count}, buttons={button_count}, hats={hat_count}")

            if not self.joystick_running:
                self.joystick_running = True
                self.joystick_thread = threading.Thread(target=self.joystick_loop, daemon=True)
                self.joystick_thread.start()

        except Exception as e:
            self.joystick = None
            self.set_joystick_status("Joystick: error")
            self.log(f"Joystick init error: {e}")

    def set_joystick_checkbuttons_locked(self):
        """Keep joystick checkboxes checked and locked so the setting is always enabled."""
        try:
            self.joystick_enabled.set(True)
        except Exception:
            pass

        for attr_name in ("joystick_check_sidebar", "joystick_check_top"):
            widget = getattr(self, attr_name, None)
            if widget is None:
                continue
            try:
                widget.state(["disabled"])
            except Exception:
                pass

    def enforce_joystick_always_enabled(self, log_message=True):
        """Force joystick control to stay enabled for the whole dashboard session."""
        try:
            self.joystick_enabled.set(True)
        except Exception:
            pass

        self.joystick_active = True
        self.set_joystick_checkbuttons_locked()

        if self.joystick is None:
            self.init_joystick()

        if log_message:
            self.log("Joystick setting forced ON; disable command ignored")

    def toggle_joystick(self):
        # Joystick is intentionally non-disableable. The checkbox and Ctrl+J only
        # re-assert ON state. This prevents the operator from accidentally running
        # the dashboard with joystick setting OFF.
        self.enforce_joystick_always_enabled(log_message=True)

    def toggle_joystick_from_keyboard(self):
        self.enforce_joystick_always_enabled(log_message=True)

    def set_speed_value(self, speed, update_scale=True):
        """Set PWM speed safely without recursively triggering ttk.Scale callbacks."""
        if getattr(self, "_speed_update_in_progress", False):
            try:
                return max(0, min(255, int(float(speed))))
            except Exception:
                return max(0, min(255, int(self.speed_value.get())))

        self._speed_update_in_progress = True
        try:
            try:
                speed = int(float(speed))
            except Exception:
                speed = int(self.speed_value.get())

            speed = max(0, min(255, speed))

            if self.speed_value.get() != speed:
                self.speed_value.set(speed)

            if hasattr(self, "speed_label_sidebar"):
                self.speed_label_sidebar.config(text=f"PWM {speed}")
            if hasattr(self, "speed_label_main"):
                self.speed_label_main.config(text=f"PWM {speed}")

            # Update every visible slider while using a guard to prevent recursive callbacks.
            if update_scale:
                for scale_name in ("speed_scale", "speed_scale_main"):
                    scale = getattr(self, scale_name, None)
                    if scale is None:
                        continue
                    try:
                        current = int(float(scale.get()))
                        if current != speed:
                            scale.set(speed)
                    except Exception:
                        pass

            return speed
        finally:
            self._speed_update_in_progress = False

    def update_speed_value(self, value):
        # Safe because set_speed_value() has a recursion guard.
        self.set_speed_value(value, update_scale=True)

    def apply_deadzone(self, value):
        if abs(value) < self.joystick_deadzone:
            return 0.0
        return float(value)

    def clamp_pwm(self, value):
        return max(-255, min(255, int(value)))

    def read_joystick_motion(self):
        if self.joystick is None:
            return 0.0, 0.0

        axis_count = self.joystick.get_numaxes()
        x_axis = self.apply_deadzone(self.joystick.get_axis(0)) if axis_count > 0 else 0.0
        y_axis = self.apply_deadzone(self.joystick.get_axis(1)) if axis_count > 1 else 0.0

        if self.joystick.get_numhats() > 0:
            hat_x, hat_y = self.joystick.get_hat(0)
            # D-pad UP/DOWN is reserved for PWM setting so the AGV does not move
            # while the operator is changing speed. D-pad LEFT/RIGHT may still turn.
            if hat_y != 0:
                return 0.0, 0.0
            if hat_x != 0:
                return float(hat_x), 0.0

        return x_axis, -y_axis

    def read_joystick_pwm_delta(self):
        """Return +step/-step when the stick requests PWM adjustment."""
        if self.joystick is None:
            return 0

        delta = 0
        step = int(self.joystick_pwm_step)

        # Most gamepads expose D-pad as a hat. UP increases PWM, DOWN decreases PWM.
        try:
            if self.joystick.get_numhats() > 0:
                _hat_x, hat_y = self.joystick.get_hat(0)
                if hat_y > 0:
                    delta = step
                elif hat_y < 0:
                    delta = -step
        except Exception:
            pass

        # Also support common shoulder mapping: LB/button 4 decreases, RB/button 5 increases.
        try:
            button_count = self.joystick.get_numbuttons()
            rb_pressed = button_count > 5 and self.joystick.get_button(5)
            lb_pressed = button_count > 4 and self.joystick.get_button(4)
            if rb_pressed and not lb_pressed:
                delta = step
            elif lb_pressed and not rb_pressed:
                delta = -step
        except Exception:
            pass

        return delta

    def queue_joystick_pwm_adjust(self, delta):
        """Throttle PWM adjustment while a joystick button/D-pad is held."""
        if delta == 0:
            self.joystick_last_pwm_direction = 0
            return False

        now = time.time()
        direction = 1 if delta > 0 else -1

        if (
            direction == self.joystick_last_pwm_direction
            and (now - self.joystick_last_pwm_adjust) < self.joystick_pwm_repeat_delay
        ):
            return False

        # Short guard so a quick direction change does not generate too many UI events.
        if (now - self.joystick_last_pwm_adjust) < 0.10:
            return False

        self.joystick_last_pwm_adjust = now
        self.joystick_last_pwm_direction = direction
        self.root.after(0, lambda d=delta: self.apply_joystick_pwm_delta(d))
        return True

    def apply_joystick_pwm_delta(self, delta):
        try:
            old_speed = int(self.speed_value.get())
        except Exception:
            old_speed = 0

        new_speed = self.set_speed_value(old_speed + int(delta), update_scale=True)

        if new_speed != old_speed:
            sign = "+" if delta > 0 else ""
            self.log(f"PWM joystick {sign}{delta}: {new_speed}")

    def joystick_to_command(self, x_axis, y_axis):
        speed = max(0, min(255, int(self.speed_value.get())))

        if x_axis == 0 and y_axis == 0:
            return "STOP"

        left_pwm = self.clamp_pwm((y_axis + x_axis) * speed)
        right_pwm = self.clamp_pwm((y_axis - x_axis) * speed)

        if left_pwm == 0 and right_pwm == 0:
            return "STOP"

        return f"MANUAL,{left_pwm},{right_pwm}"

    def queue_joystick_command(self, command, force=False):
        now = time.time()

        if not force:
            if command == self.joystick_last_command and (now - self.joystick_last_sent) < 0.25:
                return
            if (now - self.joystick_last_sent) < 0.08:
                return

        self.joystick_last_command = command
        self.joystick_last_sent = now
        self.root.after(0, lambda cmd=command: self.send_command(cmd, show_warning=False))

    def joystick_loop(self):
        while self.joystick_running and not self.closing:
            try:
                if self.joystick is None:
                    time.sleep(0.25)
                    continue

                pygame.event.pump()
                self.handle_joystick_auto_toggle()

                if self.auto_active:
                    # In AUTO mode, joystick movement is ignored except STOP, PWM, and AUTO toggle.
                    button_count = self.joystick.get_numbuttons()
                    stop_pressed = any(
                        btn < button_count and self.joystick.get_button(btn)
                        for btn in self.joystick_stop_buttons
                    )
                    if stop_pressed:
                        self.root.after(0, self.user_stop_agv)
                    else:
                        pwm_delta = self.read_joystick_pwm_delta()
                        if pwm_delta != 0:
                            adjusted = self.queue_joystick_pwm_adjust(pwm_delta)
                            if adjusted:
                                self.queue_joystick_command("STOP", force=True)
                    time.sleep(self.joystick_poll_delay)
                    continue

                if not self.joystick_active:
                    time.sleep(0.10)
                    continue

                button_count = self.joystick.get_numbuttons()
                stop_pressed = any(
                    btn < button_count and self.joystick.get_button(btn)
                    for btn in self.joystick_stop_buttons
                )

                if stop_pressed:
                    self.root.after(0, self.user_stop_agv)
                    time.sleep(self.joystick_poll_delay)
                    continue

                pwm_delta = self.read_joystick_pwm_delta()
                if pwm_delta != 0:
                    # While changing PWM from the stick, keep the AGV stopped so speed setting
                    # never becomes an accidental movement command.
                    adjusted = self.queue_joystick_pwm_adjust(pwm_delta)
                    if adjusted:
                        self.queue_joystick_command("STOP", force=True)
                    time.sleep(self.joystick_poll_delay)
                    continue

                x_axis, y_axis = self.read_joystick_motion()
                command = self.joystick_to_command(x_axis, y_axis)
                self.queue_joystick_command(command)

                time.sleep(self.joystick_poll_delay)

            except Exception as e:
                self.ui_log(f"Joystick loop error: {e}")
                time.sleep(0.25)

    # =========================================================
    # LIDAR - ROBUST / AUTO RECONNECT
    # =========================================================
    def update_lidar_autoreconnect(self):
        self.lidar_auto_reconnect = bool(self.lidar_autoreconnect_var.get())
        self.log(f"LiDAR auto-reconnect: {'ON' if self.lidar_auto_reconnect else 'OFF'}")

    def _read_lidar_params_from_ui(self):
        port = self.lidar_port_var.get().strip()
        if not port:
            self.lidar_status.config(text="LiDAR: port belum dipilih")
            self.log("LiDAR Port Error: Port LiDAR belum dipilih.")
            return None

        try:
            baudrate = int(self.lidar_baud_var.get())
        except ValueError:
            self.lidar_status.config(text="LiDAR: baudrate invalid")
            self.log("Input Error: Baudrate LiDAR tidak valid.")
            return None

        self.lidar_port_cache = port
        self.lidar_baud_cache = baudrate
        return port, baudrate

    def connect_lidar(self):
        # Kept for compatibility with older button flow.
        self.start_lidar()

    def start_lidar(self):
        if not RPLIDAR_AVAILABLE:
            self.lidar_status.config(text="LiDAR: library missing")
            self.log(f"rplidar belum terpasang/terbaca: {RPLIDAR_IMPORT_ERROR}")
            self.log("Install ulang: python -m pip install rplidar-roboticia")
            return

        params = self._read_lidar_params_from_ui()
        if params is None:
            return

        if self.lidar_thread and self.lidar_thread.is_alive():
            self.log("LiDAR scan already running")
            return

        self.lidar_stop_event.clear()
        self.lidar_running = True
        self.lidar_retry_count = 0
        with self.safety_state_lock:
            self.safety_locked = True
            self.safety_reason = "LiDAR starting"
            self.nearest_obstacle_mm = None
        self.lidar_status.config(text="LiDAR: starting")
        self.update_safety_ui()
        self.lidar_thread = threading.Thread(target=self.lidar_supervisor_loop, daemon=True)
        self.lidar_thread.start()
        self.log("LiDAR supervisor started")

    def lidar_supervisor_loop(self):
        while not self.lidar_stop_event.is_set() and not self.closing:
            try:
                self.ui_lidar_status("LiDAR: connecting")
                self.open_lidar_device()
                self.lidar_retry_count = 0
                self.ui_lidar_status("LiDAR: scanning")
                self.ui_log("LiDAR scan started")
                self.lidar_scan_loop()

                if not self.lidar_stop_event.is_set():
                    raise RPLidarException("LiDAR scan stream ended unexpectedly")
                break

            except Exception as e:
                if self.lidar_stop_event.is_set() or self.closing:
                    break

                self.lidar_retry_count += 1
                error_text = f"LiDAR error #{self.lidar_retry_count}: {e}"
                with self.safety_state_lock:
                    self.safety_locked = True
                    self.safety_reason = "LiDAR reconnecting"
                self.ui_call(self.update_safety_ui)
                self.ui_call(self.stop_agv)
                self.ui_log(error_text)
                self.ui_lidar_status(f"LiDAR: reconnect {self.lidar_retry_count}")
                self.safe_lidar_disconnect()

                if not self.lidar_auto_reconnect:
                    self.ui_lidar_status("LiDAR: error")
                    self.ui_log("LiDAR auto-reconnect OFF: periksa kabel USB, power LiDAR, dan baudrate. Tidak ada popup yang ditampilkan.")
                    break

                delay = min(self.lidar_retry_delay_max, self.lidar_retry_delay_min * self.lidar_retry_count)
                self.ui_log(f"LiDAR auto-reconnect in {delay:.1f}s")
                self.lidar_stop_event.wait(delay)

        self.lidar_running = False
        with self.safety_state_lock:
            self.safety_locked = True
            self.safety_reason = "LiDAR stopped" if not self.closing else "LiDAR disconnected"
            self.nearest_obstacle_mm = None
        self.ui_call(self.update_safety_ui)
        if self.lidar_stop_event.is_set() or self.closing:
            self.safe_lidar_disconnect()
            self.ui_lidar_status("LiDAR: stopped" if not self.closing else "LiDAR: disconnected")
        self.ui_log("LiDAR supervisor stopped")

    def open_lidar_device(self):
        with self.lidar_lock:
            self.safe_lidar_disconnect()
            port = self.lidar_port_cache
            baudrate = self.lidar_baud_cache

            self.lidar = RPLidar(port, baudrate=baudrate, timeout=3)
            time.sleep(0.8)
            self.flush_lidar_input()

            info = self.lidar.get_info()
            health = self.lidar.get_health()
            self.ui_log(f"LiDAR connected to {port} baudrate={baudrate}")
            self.ui_log(f"LiDAR info: {info}")
            self.ui_log(f"LiDAR health: {health}")

            # Health is commonly ('Good', 0). If the device reports Error, do not scan.
            if isinstance(health, (tuple, list)) and health and str(health[0]).lower() == "error":
                raise RPLidarException(f"LiDAR health error: {health}")

            try:
                self.lidar.start_motor()
                time.sleep(0.4)
            except Exception as motor_error:
                self.ui_log(f"LiDAR motor start warning: {motor_error}")

    def lidar_scan_loop(self):
        frame_skip = 0
        last_card_update = 0.0
        self.last_scan_timestamp = time.time()
        with self.safety_state_lock:
            self.safety_locked = True
            self.safety_reason = "Menunggu scan LiDAR"
        self.ui_call(self.update_safety_ui)

        for scan in self.lidar.iter_scans(max_buf_meas=self.lidar_max_buf_meas, min_len=self.lidar_min_len):
            if self.lidar_stop_event.is_set() or self.closing:
                break

            now = time.time()
            if not scan:
                if now - self.last_scan_timestamp > 3.0:
                    raise RPLidarException("No LiDAR scan data for more than 3 seconds")
                continue

            self.last_scan_timestamp = now
            frame_skip += 1
            if frame_skip % self.lidar_frame_skip != 0:
                continue

            # Copy the scan so the RPLidar iterator can continue without holding references.
            scan_copy = list(scan)
            with self.scan_lock:
                self.latest_scan = scan_copy
                self.scan_count += 1
                self.point_count = len(scan_copy)

            self.evaluate_safety_from_scan(scan_copy)

            # Do not flood Tk with thousands of after() calls.
            if now - last_card_update >= 0.15:
                last_card_update = now
                self.ui_call(self.update_lidar_cards)

    def flush_lidar_input(self):
        try:
            if self.lidar and hasattr(self.lidar, "_serial") and self.lidar._serial:
                self.lidar._serial.reset_input_buffer()
                self.lidar._serial.reset_output_buffer()
        except Exception as e:
            self.ui_log(f"LiDAR buffer flush warning: {e}")

    def stop_lidar(self):
        self.lidar_stop_event.set()
        self.lidar_running = False
        with self.safety_state_lock:
            self.safety_locked = True
            self.safety_reason = "LiDAR stopped"
        with self.lidar_lock:
            if self.lidar is not None:
                try:
                    self.lidar.stop()
                except Exception:
                    pass
                try:
                    self.lidar.stop_motor()
                except Exception:
                    pass
        self.lidar_status.config(text="LiDAR: stopping")
        self.update_safety_ui()
        self.log("LiDAR scan stopping")

    def disconnect_lidar(self):
        self.lidar_stop_event.set()
        self.lidar_running = False
        with self.safety_state_lock:
            self.safety_locked = True
            self.safety_reason = "LiDAR disconnected"
            self.nearest_obstacle_mm = None
        self.safe_lidar_disconnect()
        self.lidar_status.config(text="LiDAR: disconnected")
        self.update_safety_ui()
        self.log("LiDAR disconnected")

    def safe_lidar_disconnect(self):
        with self.lidar_lock:
            lidar = self.lidar
            self.lidar = None

        if lidar is not None:
            try:
                lidar.stop()
            except Exception:
                pass
            try:
                lidar.stop_motor()
            except Exception:
                pass
            try:
                lidar.disconnect()
            except Exception:
                pass

    def show_lidar_popup_once(self, message):
        # Popup disabled: AGV dashboard may run without mouse/keyboard.
        self.ui_log(f"LiDAR Error: {message}")

    def evaluate_safety_from_scan(self, scan):
        nearest = None
        for item in scan:
            try:
                _quality, _angle, distance = item
                distance = float(distance)
            except Exception:
                continue

            # RPLidar distance is reported in millimeters. 0 or negative means invalid.
            if distance <= 0:
                continue

            if nearest is None or distance < nearest:
                nearest = distance

        now = time.time()
        should_stop = False
        should_log_clear = False

        with self.safety_state_lock:
            self.nearest_obstacle_mm = nearest

            if nearest is not None and nearest < self.danger_distance_mm:
                was_danger = self.safety_danger_active
                self.safety_danger_active = True
                self.safety_locked = True
                self.safety_reason = f"BAHAYA: objek {nearest / 10.0:.1f} cm (<40 cm)"
                self.last_danger_timestamp = now

                if now - self.last_safety_stop_sent >= 0.25:
                    self.last_safety_stop_sent = now
                    should_stop = True

                if not was_danger:
                    should_log_clear = False

            else:
                clear_by_distance = nearest is not None and nearest >= self.danger_release_distance_mm
                clear_by_no_point = nearest is None
                clear_by_time = now - self.last_danger_timestamp >= self.safety_clear_delay_sec

                self.safety_danger_active = False

                if clear_by_time and (clear_by_distance or clear_by_no_point):
                    was_locked = self.safety_locked
                    self.safety_locked = False
                    self.safety_reason = "AMAN - AGV boleh bergerak"

                    # Log only when the lock actually transitions from locked to safe.
                    if was_locked and now - self.last_safety_clear_log >= 1.0:
                        self.last_safety_clear_log = now
                        should_log_clear = True
                else:
                    # Keep the AGV locked briefly after danger disappears to avoid rapid stop-go flicker.
                    self.safety_locked = True
                    if nearest is None:
                        self.safety_reason = "Menunggu area aman stabil"
                    else:
                        self.safety_reason = f"Menunggu aman: objek {nearest / 10.0:.1f} cm"

        if should_stop:
            self.ui_call(self.stop_agv)
            self.ui_log("SAFETY STOP: objek terdeteksi kurang dari 40 cm")

        if should_log_clear:
            self.ui_log("SAFETY CLEAR: objek tidak lagi berada di zona <40 cm; manual/joystick aktif kembali")

        self.ui_call(self.update_safety_ui)

    def show_danger_popup_once(self):
        # Popup disabled: danger is shown in dashboard cards and serial log only.
        self.ui_log("BAHAYA - AGV DIKUNCI: objek <40 cm. Popup dinonaktifkan.")

    def update_safety_ui(self):
        if not hasattr(self, "safety_card"):
            return

        with self.safety_state_lock:
            danger = self.safety_danger_active
            locked = self.safety_locked
            reason = self.safety_reason
            nearest = self.nearest_obstacle_mm

        if nearest is None:
            nearest_text = "--"
        else:
            nearest_text = f"{nearest / 10.0:.1f} cm"

        self.nearest_card.config(text=nearest_text)

        if danger:
            self.safety_card.config(text="BAHAYA", foreground=self.colors["danger"])
            self.nearest_card.config(foreground=self.colors["danger"])
            self.motor_card.config(text="LOCKED", foreground=self.colors["danger"])
            self.left_pwm_card.config(text="0")
            self.right_pwm_card.config(text="0")
            if hasattr(self, "safety_sidebar_status"):
                self.safety_sidebar_status.config(text=f"Safety: BAHAYA {nearest_text}")
        elif locked:
            self.safety_card.config(text="LOCK", foreground=self.colors["warning"])
            self.nearest_card.config(foreground=self.colors["warning"])
            if hasattr(self, "safety_sidebar_status"):
                self.safety_sidebar_status.config(text=f"Safety: {reason}")
        elif self.require_lidar_for_motion and not self.is_lidar_data_fresh():
            self.safety_card.config(text="WAIT", foreground=self.colors["warning"])
            self.nearest_card.config(foreground=self.colors["warning"])
            if hasattr(self, "safety_sidebar_status"):
                self.safety_sidebar_status.config(text="Safety: waiting LiDAR")
        else:
            self.safety_card.config(text="AMAN", foreground=self.colors["success"])
            self.nearest_card.config(foreground=self.colors["primary"])
            if hasattr(self, "safety_sidebar_status"):
                self.safety_sidebar_status.config(text=f"Safety: AMAN {nearest_text} | manual aktif")

    def update_lidar_cards(self):
        self.scan_card.config(text=str(self.scan_count))
        self.points_card.config(text=str(self.point_count))
        self.update_safety_ui()

    def watchdog_loop(self):
        # UI watchdog: detects a stalled scanner even when the thread is still alive.
        if not self.closing:
            if self.lidar_running and self.last_scan_timestamp:
                stalled_for = time.time() - self.last_scan_timestamp
                if stalled_for > 5.0 and self.lidar_thread and self.lidar_thread.is_alive():
                    self.lidar_status.config(text="LiDAR: stalled")
                    with self.safety_state_lock:
                        self.safety_locked = True
                        self.safety_reason = "LiDAR stalled"
                    self.update_safety_ui()
                    self.log(f"LiDAR watchdog: no new scan for {stalled_for:.1f}s; forcing reconnect")
                    self.safe_lidar_disconnect()
                    self.last_scan_timestamp = 0.0
            self.root.after(2500, self.watchdog_loop)

    # =========================================================
    # CANVAS
    # =========================================================
    def update_canvas_loop(self):
        self.draw_lidar_scan()
        if not self.closing:
            self.root.after(100, self.update_canvas_loop)

    def draw_lidar_scan(self):
        if not hasattr(self, "canvas"):
            return

        w = self.canvas.winfo_width()
        h = self.canvas.winfo_height()
        if w <= 10 or h <= 10:
            return

        self.canvas.delete("all")

        cx = w / 2
        cy = h / 2
        radius = min(w, h) * 0.43

        try:
            max_distance = float(self.max_distance_var.get())
            if max_distance <= 0:
                max_distance = 6000
        except ValueError:
            max_distance = 6000

        for i in range(1, 5):
            r = radius * i / 4
            self.canvas.create_oval(cx - r, cy - r, cx + r, cy + r, outline=self.colors["grid"])

        self.canvas.create_line(cx, cy - radius, cx, cy + radius, fill=self.colors["grid"])
        self.canvas.create_line(cx - radius, cy, cx + radius, cy, fill=self.colors["grid"])

        self.canvas.create_text(cx, cy - radius - 10, text="0°", fill="#94A3B8", font=("Consolas", 8))
        self.canvas.create_text(cx + radius + 18, cy, text="90°", fill="#94A3B8", font=("Consolas", 8))
        self.canvas.create_text(cx, cy + radius + 10, text="180°", fill="#94A3B8", font=("Consolas", 8))
        self.canvas.create_text(cx - radius - 20, cy, text="270°", fill="#94A3B8", font=("Consolas", 8))

        with self.scan_lock:
            scan = list(self.latest_scan)

        if not scan:
            self.canvas.create_text(cx, cy, text="No LiDAR data", fill="#94A3B8", font=("Segoe UI", 12, "bold"))
            return

        with self.safety_state_lock:
            danger_active = self.safety_danger_active
            nearest = self.nearest_obstacle_mm

        size = 2 if self.compact_ui else 3
        for quality, angle, distance in scan:
            if distance <= 0 or distance > max_distance:
                continue

            rad = math.radians(angle)
            r = (distance / max_distance) * radius
            x = cx + r * math.sin(rad)
            y = cy - r * math.cos(rad)

            fill = self.colors["danger"] if distance < self.danger_distance_mm else self.colors["point"]
            point_size = size + 1 if distance < self.danger_distance_mm else size
            self.canvas.create_oval(x - point_size, y - point_size, x + point_size, y + point_size, fill=fill, outline="")

        self.canvas.create_oval(cx - 4, cy - 4, cx + 4, cy + 4, fill=self.colors["center"], outline="")

        # Draw danger radius circle corresponding to 40 cm.
        danger_r = min(self.danger_distance_mm / max_distance, 1.0) * radius
        self.canvas.create_oval(cx - danger_r, cy - danger_r, cx + danger_r, cy + danger_r, outline=self.colors["danger"], width=2)

        if danger_active:
            nearest_text = "--" if nearest is None else f"{nearest / 10.0:.1f} cm"
            self.canvas.create_rectangle(10, 10, w - 10, 54, fill=self.colors["danger"], outline="")
            self.canvas.create_text(
                w / 2,
                32,
                text=f"BAHAYA < 40 CM | AGV LOCKED | NEAREST {nearest_text}",
                fill="#FFFFFF",
                font=("Segoe UI", 13, "bold"),
            )

    # =========================================================
    # LOG / CLOCK / CLOSE
    # =========================================================
    def log(self, message):
        if not hasattr(self, "log_text"):
            return
        timestamp = datetime.now().strftime("%H:%M:%S")
        self.log_text.insert("end", f"[{timestamp}] {message}\n")
        self.log_text.see("end")

    def clear_log(self):
        self.log_text.delete("1.0", "end")

    def update_clock(self):
        now = datetime.now().strftime("%d %b %Y | %H:%M:%S")
        self.clock_label.config(text=now)
        if not self.closing:
            self.root.after(1000, self.update_clock)

    def toggle_fullscreen(self):
        self.is_fullscreen = not self.is_fullscreen
        self.root.attributes("-fullscreen", self.is_fullscreen)

    def exit_fullscreen(self):
        self.is_fullscreen = False
        self.root.attributes("-fullscreen", False)

    def on_close(self):
        self.closing = True
        self.auto_running = False
        self.auto_active = False
        self.joystick_running = False
        self.joystick_active = False
        self.lidar_stop_event.set()
        self.lidar_running = False
        self.serial_running = False

        try:
            self.stop_agv()
        except Exception:
            pass

        try:
            if PYGAME_AVAILABLE:
                pygame.joystick.quit()
                pygame.quit()
        except Exception:
            pass

        self.safe_lidar_disconnect()

        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except Exception:
                pass

        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = AgvLidarJoystickDashboard(root)
    root.mainloop()