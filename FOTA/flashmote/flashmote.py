import os
import time
import json
import queue
import shutil
import socket
import hashlib
import threading
import urllib.parse
import urllib.request
import urllib.error
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

APP_DIR = os.path.dirname(os.path.abspath(__file__))
CONFIG_FILE = os.path.join(APP_DIR, "smart_outlet_config.json")

DEFAULT_CONFIG = {
    # Cấu hình FOTA HTTP Server
    "bind_ip": "0.0.0.0",
    "server_port": 8000,
    "serve_dir": APP_DIR,
    "keep_original_name": True,
    "fallback_filename": "app_v2.bin",
    "selected_bin_path": "",
    # Cấu hình ESP8266 HTTP API
    "esp_ip": "192.168.1.139",
    "esp_port": 80,
    "auto_detect_esp_ip": True,
    "poll_interval_ms": 1000,
    "http_timeout_sec": 1.5,
    "status_endpoint": "/api/status",
    "relay_endpoint": "/api/relay",
    "cmd_param_name": "cmd",
    "cmd_on_value": "on",
    "cmd_off_value": "off",
    "cmd_toggle_value": "toggle",
    "ota_endpoint": "/api/ota",
    "ota_url_param": "url",
    # Cấu hình Serial dự phòng
    "serial_port": "",
    "serial_baud": 115200,
    "serial_line_ending": "\n",
    "serial_cmd_get": "GET_DATA",
    "serial_cmd_on": "RELAY_ON",
    "serial_cmd_off": "RELAY_OFF",
    "serial_cmd_toggle": "RELAY_TOGGLE",
    "serial_cmd_ota": "OTA_READY",
}


def get_local_ipv4_list():
    ips = ["0.0.0.0"]
    try:
        hostname = socket.gethostname()
        for info in socket.getaddrinfo(hostname, None, socket.AF_INET):
            ip = info[4][0]
            if ip not in ips and not ip.startswith("127."):
                ips.append(ip)
    except Exception:
        pass
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        primary_ip = s.getsockname()[0]
        s.close()
        if primary_ip not in ips:
            ips.insert(1, primary_ip)
    except Exception:
        pass
    return ips


class ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True


class FOTAHttpHandler(SimpleHTTPRequestHandler):
    def __init__(self, *args, serve_directory=APP_DIR, log_queue=None, esp_ip_callback=None, **kwargs):
        self.log_queue = log_queue
        self.esp_ip_callback = esp_ip_callback
        super().__init__(*args, directory=serve_directory, **kwargs)

    def log_message(self, format, *args):
        client_ip = self.client_address[0]
        if client_ip.startswith("::ffff:"):
            client_ip = client_ip.replace("::ffff:", "")
        if self.esp_ip_callback:
            self.esp_ip_callback(client_ip)
        if self.log_queue:
            ts = time.strftime("%H:%M:%S")
            self.log_queue.put(f"[{ts}] [HTTP] {client_ip} -> {format % args}")


class SmartOutletGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("2kW Smart Outlet - Manual FOTA & Remote Control")
        self.root.geometry("900x700")
        self.root.minsize(850, 640)

        self.config = self._load_config()
        self.log_queue = queue.Queue()
        self.com_log_queue = queue.Queue()

        self.httpd = None
        self.server_thread = None
        self.server_running = False

        self.serial_conn = None
        self.serial_running = False
        self.is_flashing_locked = False

        self._init_tk_vars()
        self._build_ui()

        self._update_selected_file_info()
        self._update_url_preview()
        self.start_http_server()

        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(100, self._drain_log_queues)
        self.root.after(600, self._telemetry_poll_tick)

    def _load_config(self):
        cfg = dict(DEFAULT_CONFIG)
        if os.path.exists(CONFIG_FILE):
            try:
                with open(CONFIG_FILE, "r", encoding="utf-8") as f:
                    loaded = json.load(f)
                if isinstance(loaded, dict):
                    cfg.update(loaded)
            except Exception:
                pass
        return cfg

    def _save_config_to_disk(self):
        try:
            with open(CONFIG_FILE, "w", encoding="utf-8") as f:
                json.dump(self.config, f, indent=2, ensure_ascii=False)
            return True
        except Exception as e:
            messagebox.showerror("Lỗi lưu cấu hình", f"Không thể ghi file {CONFIG_FILE}:\n{e}")
            return False

    def _init_tk_vars(self):
        # Cấu hình Server
        self.var_bind_ip = tk.StringVar(value=str(self.config["bind_ip"]))
        self.var_server_port = tk.StringVar(value=str(self.config["server_port"]))
        self.var_serve_dir = tk.StringVar(value=str(self.config["serve_dir"]))
        self.var_keep_name = tk.BooleanVar(value=bool(self.config["keep_original_name"]))
        self.var_fallback_name = tk.StringVar(value=str(self.config["fallback_filename"]))
        self.var_selected_bin = tk.StringVar(value=str(self.config["selected_bin_path"]))

        # Cấu hình ESP8266
        self.var_esp_ip = tk.StringVar(value=str(self.config["esp_ip"]))
        self.var_esp_port = tk.StringVar(value=str(self.config["esp_port"]))
        self.var_auto_ip = tk.BooleanVar(value=bool(self.config["auto_detect_esp_ip"]))
        self.var_poll_ms = tk.StringVar(value=str(self.config["poll_interval_ms"]))
        self.var_http_timeout = tk.StringVar(value=str(self.config["http_timeout_sec"]))
        self.var_status_ep = tk.StringVar(value=str(self.config["status_endpoint"]))
        self.var_relay_ep = tk.StringVar(value=str(self.config["relay_endpoint"]))
        self.var_cmd_param = tk.StringVar(value=str(self.config["cmd_param_name"]))
        self.var_cmd_on = tk.StringVar(value=str(self.config["cmd_on_value"]))
        self.var_cmd_off = tk.StringVar(value=str(self.config["cmd_off_value"]))
        self.var_cmd_toggle = tk.StringVar(value=str(self.config["cmd_toggle_value"]))
        self.var_ota_ep = tk.StringVar(value=str(self.config["ota_endpoint"]))
        self.var_ota_url_param = tk.StringVar(value=str(self.config["ota_url_param"]))

        # Cấu hình Serial dự phòng
        self.var_serial_port = tk.StringVar(value=str(self.config["serial_port"]))
        self.var_serial_baud = tk.StringVar(value=str(self.config["serial_baud"]))
        self.var_ser_get = tk.StringVar(value=str(self.config["serial_cmd_get"]))
        self.var_ser_on = tk.StringVar(value=str(self.config["serial_cmd_on"]))
        self.var_ser_off = tk.StringVar(value=str(self.config["serial_cmd_off"]))
        self.var_ser_toggle = tk.StringVar(value=str(self.config["serial_cmd_toggle"]))
        self.var_ser_ota = tk.StringVar(value=str(self.config["serial_cmd_ota"]))
        self.var_ser_custom = tk.StringVar(value="")
        self.var_ser_ending = tk.StringVar(value=r"LF (\n)")
        self.var_com_status = tk.StringVar(value="COM: Chưa kết nối")
        self.var_com_autoscroll = tk.BooleanVar(value=True)
        self.var_com_timestamp = tk.BooleanVar(value=True)
        self.var_com_mirror_main = tk.BooleanVar(value=False)

        # Trạng thái hiển thị
        self.var_server_status = tk.StringVar(value="Đang khởi động...")
        self.var_url_preview = tk.StringVar(value="")
        self.var_bin_meta = tk.StringVar(value="Chưa chọn file .bin nào")
        self.var_esp_status = tk.StringVar(value="Chờ kết nối ESP8266...")
        self.var_relay_badge = tk.StringVar(value="TẢI 2kW: CHƯA RÕ")
        self.var_ota_status_text = tk.StringVar(value="Trạng thái FOTA: Sẵn sàng (Chờ lệnh Download thủ công)")
        self.var_progress_val = tk.IntVar(value=0)
        self.var_autoscroll = tk.BooleanVar(value=True)

        self.var_v = tk.StringVar(value="--.- V")
        self.var_i = tk.StringVar(value="-.--- A")
        self.var_p = tk.StringVar(value="--.- W")
        self.var_pf = tk.StringVar(value="-.--")

    def _build_ui(self):
        style = ttk.Style()
        try:
            style.theme_use("clam")
        except Exception:
            pass

        self.notebook = ttk.Notebook(self.root)
        self.notebook.pack(fill="both", expand=True, padx=8, pady=8)

        self.tab_main = ttk.Frame(self.notebook)
        self.tab_settings = ttk.Frame(self.notebook)
        self.tab_serial = ttk.Frame(self.notebook)

        self.notebook.add(self.tab_main, text="  1. Điều khiển & Nạp Firmware (Manual)  ")
        self.notebook.add(self.tab_settings, text="  2. Tùy chọn & Cấu hình Hệ thống  ")
        self.notebook.add(self.tab_serial, text="  3. UART / COM Trực tiếp (Dự phòng)  ")

        self._build_tab_main()
        self._build_tab_settings()
        self._build_tab_serial()

    # =========================================================================
    # TAB 1: ĐIỀU KHIỂN CHÍNH & MANUAL FOTA
    # =========================================================================
    def _build_tab_main(self):
        frm_ctrl = ttk.LabelFrame(self.tab_main, text=" Giám sát Điện năng (HLW8032) & Điều khiển Tải 2kW ", padding=10)
        frm_ctrl.pack(fill="x", padx=10, pady=(8, 6))

        top_bar = ttk.Frame(frm_ctrl)
        top_bar.pack(fill="x", pady=(0, 8))

        ttk.Label(top_bar, text="IP ESP8266:").pack(side="left")
        ttk.Entry(top_bar, textvariable=self.var_esp_ip, width=16).pack(side="left", padx=(6, 4))
        ttk.Label(top_bar, text="Port:").pack(side="left")
        ttk.Entry(top_bar, textvariable=self.var_esp_port, width=6).pack(side="left", padx=(4, 10))
        ttk.Checkbutton(
            top_bar, text="Tự nhận diện IP ESP", variable=self.var_auto_ip,
            command=self._sync_quick_flags
        ).pack(side="left", padx=(0, 10))

        self.lbl_esp_status = ttk.Label(top_bar, textvariable=self.var_esp_status, foreground="#005a9e", font=("Segoe UI", 9, "bold"))
        self.lbl_esp_status.pack(side="right")

        cards_frame = ttk.Frame(frm_ctrl)
        cards_frame.pack(fill="x", pady=4)
        specs = [
            ("ĐIỆN ÁP (RMS)", self.var_v, "#1b4f72"),
            ("DÒNG ĐIỆN (RMS)", self.var_i, "#2874a6"),
            ("CÔNG SUẤT THỰC", self.var_p, "#ba4a00"),
            ("HỆ SỐ CÔNG SUẤT", self.var_pf, "#1e8449"),
        ]
        for col, (label_txt, tk_var, fg_color) in enumerate(specs):
            box = tk.Frame(cards_frame, bg="#f4f6f8", bd=1, relief="solid", padx=8, pady=6)
            box.grid(row=0, column=col, sticky="nsew", padx=4)
            cards_frame.columnconfigure(col, weight=1)
            tk.Label(box, text=label_txt, bg="#f4f6f8", fg="#555555", font=("Segoe UI", 8, "bold")).pack()
            tk.Label(box, textvariable=tk_var, bg="#f4f6f8", fg=fg_color, font=("Segoe UI", 14, "bold")).pack(pady=(2, 0))

        action_bar = ttk.Frame(frm_ctrl)
        action_bar.pack(fill="x", pady=(10, 0))

        self.btn_on = tk.Button(
            action_bar, text="BẬT TẢI (ON)", bg="#28a745", fg="white",
            font=("Segoe UI", 9, "bold"), width=15, pady=4,
            command=lambda: self.send_relay_command("on")
        )
        self.btn_on.pack(side="left", padx=(0, 6))

        self.btn_off = tk.Button(
            action_bar, text="TẮT TẢI (OFF)", bg="#dc3545", fg="white",
            font=("Segoe UI", 9, "bold"), width=15, pady=4,
            command=lambda: self.send_relay_command("off")
        )
        self.btn_off.pack(side="left", padx=(0, 6))

        self.btn_toggle = tk.Button(
            action_bar, text="ĐẢO TRẠNG THÁI", bg="#5c636a", fg="white",
            font=("Segoe UI", 9, "bold"), width=16, pady=4,
            command=lambda: self.send_relay_command("toggle")
        )
        self.btn_toggle.pack(side="left", padx=(0, 6))

        self.lbl_relay_badge = tk.Label(
            action_bar, textvariable=self.var_relay_badge,
            bg="#e9ecef", fg="#212529", font=("Segoe UI", 9, "bold"), padx=12, pady=4
        )
        self.lbl_relay_badge.pack(side="right")

        frm_fota = ttk.LabelFrame(self.tab_main, text=" Chọn Firmware (.bin) & Nạp Thủ Công qua Wi-Fi ", padding=10)
        frm_fota.pack(fill="x", padx=10, pady=6)

        row_file = ttk.Frame(frm_fota)
        row_file.pack(fill="x", pady=(0, 6))
        ttk.Label(row_file, text="File .bin cần nạp:").pack(side="left")
        ttk.Entry(row_file, textvariable=self.var_selected_bin).pack(side="left", fill="x", expand=True, padx=6)
        self.btn_browse = ttk.Button(row_file, text="Chọn file .bin...", command=self._browse_bin_file)
        self.btn_browse.pack(side="left", padx=(0, 6))

        self.btn_download_flash = tk.Button(
            row_file, text="Download & Nạp Firmware", bg="#0d6efd", fg="white",
            font=("Segoe UI", 9, "bold"), padx=12, pady=3,
            command=self.start_manual_download_and_flash
        )
        self.btn_download_flash.pack(side="left")

        row_info = ttk.Frame(frm_fota)
        row_info.pack(fill="x", pady=(0, 6))
        ttk.Label(row_info, textvariable=self.var_bin_meta, foreground="#1e8449", font=("Segoe UI", 8, "bold")).pack(side="left")
        ttk.Label(row_info, textvariable=self.var_server_status, foreground="#005a9e", font=("Segoe UI", 8, "bold")).pack(side="right")

        row_prog = ttk.Frame(frm_fota)
        row_prog.pack(fill="x", pady=(2, 4))
        self.progress_bar = ttk.Progressbar(row_prog, orient="horizontal", mode="determinate", maximum=100, variable=self.var_progress_val)
        self.progress_bar.pack(side="left", fill="x", expand=True, padx=(0, 10))
        self.lbl_ota_state = ttk.Label(row_prog, textvariable=self.var_ota_status_text, font=("Segoe UI", 8, "bold"))
        self.lbl_ota_state.pack(side="right")

        row_srv = ttk.Frame(frm_fota)
        row_srv.pack(fill="x")
        ttk.Label(row_srv, text="Link tải HTTP:").pack(side="left")
        ttk.Entry(row_srv, textvariable=self.var_url_preview, state="readonly", width=48).pack(side="left", padx=6)
        ttk.Button(row_srv, text="Copy Link", command=self._copy_url).pack(side="left", padx=(0, 6))
        ttk.Button(row_srv, text="Restart HTTP Server", command=self.restart_http_server).pack(side="right")

        frm_log = ttk.LabelFrame(self.tab_main, text=" Nhật ký hoạt động (HTTP Server / FOTA / Điều khiển) ", padding=8)
        frm_log.pack(fill="both", expand=True, padx=10, pady=(4, 8))

        log_tools = ttk.Frame(frm_log)
        log_tools.pack(fill="x", pady=(0, 4))
        ttk.Checkbutton(log_tools, text="Tự động cuộn xuống cuối", variable=self.var_autoscroll).pack(side="left")
        ttk.Button(log_tools, text="Xóa Log", command=self._clear_log).pack(side="right")

        log_box = ttk.Frame(frm_log)
        log_box.pack(fill="both", expand=True)
        self.txt_log = tk.Text(log_box, height=10, bg="#1e1e1e", fg="#dcdcdc", font=("Consolas", 9), state="disabled", wrap="none")
        sb_y = ttk.Scrollbar(log_box, orient="vertical", command=self.txt_log.yview)
        sb_x = ttk.Scrollbar(log_box, orient="horizontal", command=self.txt_log.xview)
        self.txt_log.configure(yscrollcommand=sb_y.set, xscrollcommand=sb_x.set)

        self.txt_log.grid(row=0, column=0, sticky="nsew")
        sb_y.grid(row=0, column=1, sticky="ns")
        sb_x.grid(row=1, column=0, sticky="ew")
        log_box.rowconfigure(0, weight=1)
        log_box.columnconfigure(0, weight=1)

    # =========================================================================
    # TAB 2: TÙY CHỌN & CẤU HÌNH HỆ THỐNG (KHÔNG HARDCODE)
    # =========================================================================
    def _build_tab_settings(self):
        container = ttk.Frame(self.tab_settings, padding=12)
        container.pack(fill="both", expand=True)

        grp_srv = ttk.LabelFrame(container, text=" Cấu hình FOTA HTTP Server (PC) ", padding=10)
        grp_srv.pack(fill="x", pady=(0, 10))

        ttk.Label(grp_srv, text="IP Card mạng lắng nghe (Bind IP):").grid(row=0, column=0, sticky="w", pady=3)
        cb_ips = ttk.Combobox(grp_srv, textvariable=self.var_bind_ip, values=get_local_ipv4_list(), width=22)
        cb_ips.grid(row=0, column=1, sticky="w", padx=8, pady=3)

        ttk.Label(grp_srv, text="Cổng Server (Port):").grid(row=0, column=2, sticky="w", padx=(16, 0), pady=3)
        ttk.Entry(grp_srv, textvariable=self.var_server_port, width=12).grid(row=0, column=3, sticky="w", padx=8, pady=3)

        ttk.Checkbutton(
            grp_srv,
            text="Giữ nguyên tên file .bin khi phát hành (bỏ chọn sẽ đổi về tên cố định bên cạnh)",
            variable=self.var_keep_name
        ).grid(row=1, column=0, columnspan=2, sticky="w", pady=3)

        ttk.Label(grp_srv, text="Tên file cố định (nếu đổi):").grid(row=1, column=2, sticky="w", padx=(16, 0), pady=3)
        ttk.Entry(grp_srv, textvariable=self.var_fallback_name, width=18).grid(row=1, column=3, sticky="w", padx=8, pady=3)

        ttk.Label(grp_srv, text="Thư mục gốc HTTP Server:").grid(row=2, column=0, sticky="w", pady=3)
        ttk.Entry(grp_srv, textvariable=self.var_serve_dir, width=52).grid(row=2, column=1, columnspan=2, sticky="we", padx=8, pady=3)
        ttk.Button(grp_srv, text="Chọn thư mục...", command=self._browse_serve_dir).grid(row=2, column=3, sticky="w", padx=8, pady=3)
        grp_srv.columnconfigure(2, weight=1)

        grp_esp = ttk.LabelFrame(container, text=" Cấu hình API Giao tiếp ESP8266 (HTTP) ", padding=10)
        grp_esp.pack(fill="x", pady=(0, 10))

        fields_esp = [
            ("Chu kỳ hỏi trạng thái (ms):", self.var_poll_ms, "HTTP Timeout (giây):", self.var_http_timeout),
            ("Endpoint trạng thái:", self.var_status_ep, "Endpoint điều khiển tải:", self.var_relay_ep),
            ("Tham số lệnh Relay (Query):", self.var_cmd_param, "Endpoint kích Download OTA:", self.var_ota_ep),
            ("Giá trị lệnh BẬT (ON):", self.var_cmd_on, "Tham số URL file OTA (Query):", self.var_ota_url_param),
            ("Giá trị lệnh TẮT (OFF):", self.var_cmd_off, "Giá trị lệnh ĐẢO (TOGGLE):", self.var_cmd_toggle),
        ]
        for r, (lbl1, var1, lbl2, var2) in enumerate(fields_esp):
            ttk.Label(grp_esp, text=lbl1).grid(row=r, column=0, sticky="w", pady=3)
            ttk.Entry(grp_esp, textvariable=var1, width=24).grid(row=r, column=1, sticky="w", padx=8, pady=3)
            ttk.Label(grp_esp, text=lbl2).grid(row=r, column=2, sticky="w", padx=(16, 0), pady=3)
            ttk.Entry(grp_esp, textvariable=var2, width=24).grid(row=r, column=3, sticky="w", padx=8, pady=3)

        btn_cfg_row = ttk.Frame(container)
        btn_cfg_row.pack(fill="x", pady=8)

        tk.Button(
            btn_cfg_row, text="Lưu & Áp dụng Cấu hình", bg="#198754", fg="white",
            font=("Segoe UI", 10, "bold"), padx=14, pady=5,
            command=self.apply_and_save_settings
        ).pack(side="left", padx=(0, 8))

        ttk.Button(btn_cfg_row, text="Khôi phục Mặc định", command=self.reset_default_settings).pack(side="left", padx=(0, 8))
        ttk.Button(btn_cfg_row, text="Xuất Config (.json)...", command=self._export_config).pack(side="left", padx=(0, 8))
        ttk.Button(btn_cfg_row, text="Nhập Config (.json)...", command=self._import_config).pack(side="left")

        ttk.Label(
            container,
            text=f"File lưu cấu hình tự động: {CONFIG_FILE}",
            foreground="#666666", font=("Segoe UI", 8)
        ).pack(anchor="w", pady=(6, 0))

    # =========================================================================
    # TAB 3: UART / COM TRỰC TIẾP (DỰ PHÒNG + MÀN HÌNH SERIAL MONITOR)
    # =========================================================================
    def _build_tab_serial(self):
        container = ttk.Frame(self.tab_serial, padding=10)
        container.pack(fill="both", expand=True)

        if serial is None:
            ttk.Label(
                container,
                text="Lưu ý: Chưa cài thư viện 'pyserial' (chạy 'pip install pyserial' để mở cổng COM). Chế độ Wi-Fi ở Tab 1 vẫn chạy bình thường.",
                foreground="#b03a2e", wraplength=820
            ).pack(anchor="w", pady=(0, 6))

        # --- KHỐI 1: KẾT NỐI CỔNG COM ---
        grp_com = ttk.LabelFrame(container, text=" Kết nối Cổng COM / USB-TTL ", padding=8)
        grp_com.pack(fill="x", pady=(0, 6))

        ttk.Label(grp_com, text="Cổng COM:").grid(row=0, column=0, sticky="w", pady=2)
        self.cb_com_ports = ttk.Combobox(grp_com, textvariable=self.var_serial_port, width=15)
        self.cb_com_ports.grid(row=0, column=1, sticky="w", padx=6, pady=2)
        ttk.Button(grp_com, text="Quét COM", command=self._scan_com_ports).grid(row=0, column=2, padx=4, pady=2)

        ttk.Label(grp_com, text="Baudrate:").grid(row=0, column=3, sticky="w", padx=(12, 0), pady=2)
        cb_baud = ttk.Combobox(
            grp_com, textvariable=self.var_serial_baud,
            values=["4800", "9600", "57600", "74880", "115200", "230400"], width=10
        )
        cb_baud.grid(row=0, column=4, sticky="w", padx=6, pady=2)

        self.btn_com_toggle = tk.Button(
            grp_com, text="Mở cổng COM", bg="#0d6efd", fg="white",
            font=("Segoe UI", 9, "bold"), padx=12, command=self._toggle_serial
        )
        self.btn_com_toggle.grid(row=0, column=5, padx=(12, 0), pady=2)

        self.lbl_com_status = ttk.Label(grp_com, textvariable=self.var_com_status, foreground="#555555", font=("Segoe UI", 9, "bold"))
        self.lbl_com_status.grid(row=0, column=6, sticky="e", padx=(12, 0))
        grp_com.columnconfigure(6, weight=1)

        # --- KHỐI 2: CÁC NÚT LỆNH NHANH ---
        grp_scmd = ttk.LabelFrame(container, text=" Chuỗi lệnh gửi nhanh qua UART ", padding=8)
        grp_scmd.pack(fill="x", pady=(0, 6))

        items = [
            ("Đọc thông số:", self.var_ser_get, lambda: self._send_serial_line(self.var_ser_get.get())),
            ("BẬT tải:", self.var_ser_on, lambda: self._send_serial_line(self.var_ser_on.get())),
            ("TẮT tải:", self.var_ser_off, lambda: self._send_serial_line(self.var_ser_off.get())),
            ("ĐẢO tải:", self.var_ser_toggle, lambda: self._send_serial_line(self.var_ser_toggle.get())),
            ("Khóa Flash Mode:", self.var_ser_ota, lambda: self._send_serial_line(self.var_ser_ota.get())),
        ]
        for idx, (lbl, var, fn) in enumerate(items):
            r = idx // 2
            c = (idx % 2) * 3
            ttk.Label(grp_scmd, text=lbl).grid(row=r, column=c, sticky="w", pady=2, padx=(0 if c == 0 else 18, 0))
            ttk.Entry(grp_scmd, textvariable=var, width=20).grid(row=r, column=c + 1, sticky="w", padx=6, pady=2)
            ttk.Button(grp_scmd, text="Gửi", width=7, command=fn).grid(row=r, column=c + 2, padx=2, pady=2)

        # --- KHỐI 3: MÀN HÌNH LOG ĐỌC COM TRỰC TIẾP (SERIAL MONITOR) ---
        grp_mon = ttk.LabelFrame(container, text=" Màn hình Serial Monitor (Đọc & Gửi dữ liệu COM trực tiếp) ", padding=8)
        grp_mon.pack(fill="both", expand=True)

        mon_send_bar = ttk.Frame(grp_mon)
        mon_send_bar.pack(fill="x", pady=(0, 6))
        ttk.Label(mon_send_bar, text="Gửi chuỗi tùy ý:").pack(side="left")
        ent_custom = ttk.Entry(mon_send_bar, textvariable=self.var_ser_custom)
        ent_custom.pack(side="left", fill="x", expand=True, padx=6)
        ent_custom.bind("<Return>", lambda _e: self._send_custom_serial())

        ttk.Combobox(
            mon_send_bar, textvariable=self.var_ser_ending,
            values=[r"LF (\n)", r"CRLF (\r\n)", "Không xuống dòng"], width=15, state="readonly"
        ).pack(side="left", padx=(0, 6))
        ttk.Button(mon_send_bar, text="Gửi UART", command=self._send_custom_serial).pack(side="left")

        mon_tools = ttk.Frame(grp_mon)
        mon_tools.pack(fill="x", pady=(0, 4))
        ttk.Checkbutton(mon_tools, text="Tự động cuộn", variable=self.var_com_autoscroll).pack(side="left", padx=(0, 10))
        ttk.Checkbutton(mon_tools, text="Hiện Timestamp", variable=self.var_com_timestamp).pack(side="left", padx=(0, 10))
        ttk.Checkbutton(mon_tools, text="Đồng bộ sang Log Tab 1", variable=self.var_com_mirror_main).pack(side="left")

        ttk.Button(mon_tools, text="Xóa Log COM", command=self._clear_com_log).pack(side="right")
        ttk.Button(mon_tools, text="Lưu Log (.txt)...", command=self._save_com_log).pack(side="right", padx=(0, 6))

        mon_box = ttk.Frame(grp_mon)
        mon_box.pack(fill="both", expand=True)
        self.txt_com_log = tk.Text(
            mon_box, height=11, bg="#14191f", fg="#9be39b",
            insertbackground="white", font=("Consolas", 10), state="disabled", wrap="none"
        )
        com_sb_y = ttk.Scrollbar(mon_box, orient="vertical", command=self.txt_com_log.yview)
        com_sb_x = ttk.Scrollbar(mon_box, orient="horizontal", command=self.txt_com_log.xview)
        self.txt_com_log.configure(yscrollcommand=com_sb_y.set, xscrollcommand=com_sb_x.set)

        self.txt_com_log.grid(row=0, column=0, sticky="nsew")
        com_sb_y.grid(row=0, column=1, sticky="ns")
        com_sb_x.grid(row=1, column=0, sticky="ew")
        mon_box.rowconfigure(0, weight=1)
        mon_box.columnconfigure(0, weight=1)

        self._scan_com_ports()

    # =========================================================================
    # LOGIC XỬ LÝ LOG, FILE, HTTP SERVER & ĐIỀU KHIỂN
    # =========================================================================
    def log(self, msg):
        ts = time.strftime("%H:%M:%S")
        self.log_queue.put(f"[{ts}] {msg}")

    def com_log(self, text, prefix=""):
        ts = time.strftime("%H:%M:%S")
        self.com_log_queue.put((ts, prefix, text))
        if self.var_com_mirror_main.get():
            self.log_queue.put(f"[{ts}] [COM] {prefix}{text}")

    def _drain_log_queues(self):
        while not self.log_queue.empty():
            line = self.log_queue.get_nowait()
            self.txt_log.configure(state="normal")
            self.txt_log.insert("end", line + "\n")
            if self.var_autoscroll.get():
                self.txt_log.see("end")
            self.txt_log.configure(state="disabled")

        while not self.com_log_queue.empty():
            ts, prefix, text = self.com_log_queue.get_nowait()
            formatted = f"[{ts}] {prefix}{text}" if self.var_com_timestamp.get() else f"{prefix}{text}"
            self.txt_com_log.configure(state="normal")
            self.txt_com_log.insert("end", formatted + "\n")
            if self.var_com_autoscroll.get():
                self.txt_com_log.see("end")
            self.txt_com_log.configure(state="disabled")

        self.root.after(100, self._drain_log_queues)

    def _clear_log(self):
        self.txt_log.configure(state="normal")
        self.txt_log.delete("1.0", "end")
        self.txt_log.configure(state="disabled")

    def _clear_com_log(self):
        self.txt_com_log.configure(state="normal")
        self.txt_com_log.delete("1.0", "end")
        self.txt_com_log.configure(state="disabled")

    def _save_com_log(self):
        content = self.txt_com_log.get("1.0", "end-1c")
        if not content.strip():
            messagebox.showinfo("Trống", "Chưa có nội dung log COM để lưu.")
            return
        path = filedialog.asksaveasfilename(
            title="Lưu Log COM", defaultextension=".txt",
            initialfile=f"com_log_{time.strftime('%Y%m%d_%H%M%S')}.txt",
            filetypes=[("Text File (*.txt)", "*.txt"), ("Tất cả file", "*.*")]
        )
        if path:
            with open(path, "w", encoding="utf-8") as f:
                f.write(content + "\n")
            self.com_log(f"Đã lưu log ra file: {path}", "[SYS] ")

    def _get_effective_serve_filename(self):
        src = self.var_selected_bin.get().strip()
        if self.var_keep_name.get() and src:
            return os.path.basename(src)
        return self.var_fallback_name.get().strip() or "app_v2.bin"

    def _get_pc_lan_ip(self):
        bind_ip = self.var_bind_ip.get().strip()
        if bind_ip and bind_ip != "0.0.0.0":
            return bind_ip
        ips = get_local_ipv4_list()
        return ips[1] if len(ips) > 1 else "127.0.0.1"

    def _update_url_preview(self):
        ip = self._get_pc_lan_ip()
        port = self.var_server_port.get().strip() or "8000"
        fname = self._get_effective_serve_filename()
        self.var_url_preview.set(f"http://{ip}:{port}/{fname}")

    def _copy_url(self):
        url = self.var_url_preview.get()
        self.root.clipboard_clear()
        self.root.clipboard_append(url)
        self.log(f"[UI] Đã copy link tải: {url}")

    def _on_esp_ip_seen(self, ip):
        if ip and ip != "127.0.0.1" and self.var_auto_ip.get():
            self.root.after(0, lambda: self.var_esp_ip.set(ip))

    def start_http_server(self):
        self.stop_http_server()
        bind_ip = self.var_bind_ip.get().strip() or "0.0.0.0"
        try:
            port = int(self.var_server_port.get().strip())
        except ValueError:
            port = 8000
            self.var_server_port.set("8000")

        serve_dir = self.var_serve_dir.get().strip() or APP_DIR
        os.makedirs(serve_dir, exist_ok=True)

        handler = partial(
            FOTAHttpHandler,
            serve_directory=serve_dir,
            log_queue=self.log_queue,
            esp_ip_callback=self._on_esp_ip_seen
        )
        try:
            self.httpd = ReusableThreadingHTTPServer((bind_ip, port), handler)
            self.server_running = True
            self.server_thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
            self.server_thread.start()
            self.var_server_status.set(f"HTTP Server: Đang chạy ({bind_ip}:{port})")
            self._update_url_preview()
            self.log(f"[SERVER] HTTP Server sẵn sàng tại {bind_ip}:{port} | Thư mục: {serve_dir}")
        except Exception as e:
            self.server_running = False
            self.var_server_status.set("HTTP Server: Lỗi mở cổng!")
            self.log(f"[ERR] Không mở được cổng {port}: {e}")

    def stop_http_server(self):
        if self.httpd is not None:
            try:
                self.httpd.shutdown()
                self.httpd.server_close()
            except Exception:
                pass
            self.httpd = None
        self.server_running = False

    def restart_http_server(self):
        self.start_http_server()

    def _browse_bin_file(self):
        initial_dir = os.path.dirname(self.var_selected_bin.get()) if self.var_selected_bin.get() else APP_DIR
        if not os.path.isdir(initial_dir):
            initial_dir = APP_DIR
        path = filedialog.askopenfilename(
            title="Chọn file firmware STM32 (.bin) để chuẩn bị nạp",
            initialdir=initial_dir,
            filetypes=[("Firmware Binary (*.bin)", "*.bin"), ("Tất cả file", "*.*")]
        )
        if path:
            self.var_selected_bin.set(path)
            self.config["selected_bin_path"] = path
            self._save_config_to_disk()
            self._update_selected_file_info()
            self._update_url_preview()
            self.log(f"[FILE] Đã chọn file: {path} (Nhấn 'Download & Nạp Firmware' để bắt đầu)")

    def _browse_serve_dir(self):
        d = filedialog.askdirectory(title="Chọn thư mục gốc HTTP Server", initialdir=self.var_serve_dir.get() or APP_DIR)
        if d:
            self.var_serve_dir.set(d)

    def _update_selected_file_info(self):
        src = self.var_selected_bin.get().strip()
        if src and os.path.exists(src):
            size = os.path.getsize(src)
            mtime = time.strftime("%H:%M:%S %d/%m/%Y", time.localtime(os.path.getmtime(src)))
            with open(src, "rb") as f:
                md5 = hashlib.md5(f.read()).hexdigest()[:8].upper()
            self.var_bin_meta.set(f"File đã chọn: {os.path.basename(src)} | {size:,} bytes | MD5: {md5} | Sửa lúc: {mtime}")
        else:
            self.var_bin_meta.set("Chưa chọn file .bin hợp lệ")

    def _set_flash_lock_ui(self, locked):
        self.is_flashing_locked = locked
        state = "disabled" if locked else "normal"
        self.btn_on.configure(state=state)
        self.btn_off.configure(state=state)
        self.btn_toggle.configure(state=state)
        self.btn_browse.configure(state=state)
        self.btn_download_flash.configure(state=state)

    def start_manual_download_and_flash(self):
        if self.is_flashing_locked:
            messagebox.showwarning("Đang khóa Flash Mode", "Quá trình nạp firmware đang diễn ra, vui lòng chờ hoàn tất!")
            return

        src = self.var_selected_bin.get().strip()
        if not src or not os.path.exists(src):
            messagebox.showwarning("Chưa chọn file", "Vui lòng bấm 'Chọn file .bin...' trước khi nạp!")
            return

        base_url = self._build_esp_base_url()
        if not base_url:
            messagebox.showwarning("Thiếu IP ESP8266", "Vui lòng nhập địa chỉ IP của ESP8266!")
            return

        serve_dir = self.var_serve_dir.get().strip() or APP_DIR
        os.makedirs(serve_dir, exist_ok=True)
        serve_fname = self._get_effective_serve_filename()
        target_path = os.path.join(serve_dir, serve_fname)

        try:
            if os.path.abspath(src) != os.path.abspath(target_path):
                shutil.copy2(src, target_path)
            os.utime(target_path, None)
        except Exception as e:
            messagebox.showerror("Lỗi chuẩn bị file", f"Không thể sao chép file vào thư mục server:\n{e}")
            return

        download_url = f"http://{self._get_pc_lan_ip()}:{self.var_server_port.get().strip()}/{urllib.parse.quote(serve_fname)}"
        self._update_url_preview()

        ota_ep = self.var_ota_ep.get().strip() or "/api/ota"
        if not ota_ep.startswith("/"):
            ota_ep = "/" + ota_ep
        url_param = self.var_ota_url_param.get().strip() or "url"
        trigger_url = f"{base_url}{ota_ep}?{url_param}={urllib.parse.quote(download_url, safe='')}"
        timeout = float(self.var_http_timeout.get() or 1.5)

        self._set_flash_lock_ui(True)
        self.var_progress_val.set(0)
        self.var_ota_status_text.set("Trạng thái FOTA: Đang gửi lệnh Download sang ESP8266...")
        self.log(f"[FOTA] Bắt đầu nạp thủ công file '{serve_fname}' ({os.path.getsize(target_path):,} bytes)")
        self.log(f"[FOTA] Gọi ESP8266 tải từ: {download_url}")

        def worker():
            try:
                with urllib.request.urlopen(trigger_url, timeout=timeout) as resp:
                    body = resp.read().decode("utf-8", errors="ignore").strip()
                    self.log_queue.put(f"[ESP8266] Phản hồi lệnh OTA: {body}")
            except Exception as e:
                self.log_queue.put(f"[ERR] Không gửi được lệnh OTA tới ESP8266: {e}")
                self.root.after(0, lambda: self._set_flash_lock_ui(False))
                self.root.after(0, lambda: self.var_ota_status_text.set("Trạng thái FOTA: Lỗi kết nối ESP8266"))

        threading.Thread(target=worker, daemon=True).start()

    def _sync_quick_flags(self):
        self.config["auto_detect_esp_ip"] = self.var_auto_ip.get()
        self._save_config_to_disk()

    def _build_esp_base_url(self):
        ip = self.var_esp_ip.get().strip()
        port = self.var_esp_port.get().strip() or "80"
        if not ip:
            return None
        return f"http://{ip}" if port == "80" else f"http://{ip}:{port}"

    def send_relay_command(self, action):
        if self.is_flashing_locked:
            self.log("[LOCK] Đang trong chế độ Flash Mode, đã khóa lệnh điều khiển tải.")
            return
        base_url = self._build_esp_base_url()
        if not base_url:
            messagebox.showwarning("Thiếu IP", "Vui lòng nhập địa chỉ IP của ESP8266!")
            return

        ep = self.var_relay_ep.get().strip() or "/api/relay"
        if not ep.startswith("/"):
            ep = "/" + ep
        param = self.var_cmd_param.get().strip() or "cmd"
        val_map = {
            "on": self.var_cmd_on.get().strip() or "on",
            "off": self.var_cmd_off.get().strip() or "off",
            "toggle": self.var_cmd_toggle.get().strip() or "toggle",
        }
        cmd_val = val_map.get(action, action)
        url = f"{base_url}{ep}?{param}={cmd_val}"
        timeout = float(self.var_http_timeout.get() or 1.5)

        def worker():
            try:
                with urllib.request.urlopen(url, timeout=timeout) as resp:
                    body = resp.read().decode("utf-8", errors="ignore").strip()
                    self.log_queue.put(f"[CTRL] {url} -> {body}")
            except Exception as e:
                self.log_queue.put(f"[ERR] Lỗi gửi lệnh điều khiển: {e}")

        threading.Thread(target=worker, daemon=True).start()

    def _telemetry_poll_tick(self):
        base_url = self._build_esp_base_url()
        ep = self.var_status_ep.get().strip() or "/api/status"
        if not ep.startswith("/"):
            ep = "/" + ep
        try:
            timeout = float(self.var_http_timeout.get() or 1.5)
        except ValueError:
            timeout = 1.5

        def worker():
            if not base_url:
                return
            url = f"{base_url}{ep}"
            try:
                with urllib.request.urlopen(url, timeout=timeout) as resp:
                    raw = resp.read().decode("utf-8", errors="ignore")
                    data = json.loads(raw)
                    self.root.after(0, lambda: self._apply_telemetry(data))
            except Exception:
                self.root.after(0, lambda: self.var_esp_status.set("ESP8266 Offline"))

        threading.Thread(target=worker, daemon=True).start()

        try:
            poll_ms = max(250, int(self.var_poll_ms.get()))
        except ValueError:
            poll_ms = 1000
        self.root.after(poll_ms, self._telemetry_poll_tick)

    def _apply_telemetry(self, data):
        flashing = bool(data.get("flashing", False))
        ota_state = str(data.get("ota_state", "IDLE")).upper()
        progress = int(data.get("progress", 0))

        if flashing:
            self.var_esp_status.set(f"ESP8266 ĐANG NẠP FOTA ({progress}%)")
            if not self.is_flashing_locked:
                self._set_flash_lock_ui(True)
            self.var_progress_val.set(max(0, min(100, progress)))
            self.var_ota_status_text.set(f"Trạng thái FOTA: {ota_state} ({progress}%) - Đã khóa điều khiển")
            return

        if self.is_flashing_locked and not flashing:
            self._set_flash_lock_ui(False)
            if ota_state == "DONE":
                self.var_progress_val.set(100)
                self.var_ota_status_text.set("Trạng thái FOTA: HOÀN TẤT 100% (STM32 đã chạy bản mới)")
                self.log("[FOTA] Hoàn tất nạp firmware và mở khóa điều khiển!")
            elif ota_state == "ERROR":
                self.var_ota_status_text.set("Trạng thái FOTA: LỖI NẠP (Xem log COM ESP8266)")
                self.log("[ERR] Quá trình FOTA báo lỗi, đã mở khóa giao diện.")
            else:
                self.var_ota_status_text.set("Trạng thái FOTA: Sẵn sàng")

        stm_online = data.get("stm_online", True)
        self.var_esp_status.set("ESP8266 Online | STM32 OK" if stm_online else "ESP8266 Online | Chờ STM32...")
        self.var_v.set(f"{data.get('v', '--.-')} V")
        self.var_i.set(f"{data.get('i', '-.---')} A")
        self.var_p.set(f"{data.get('p', '--.-')} W")
        self.var_pf.set(f"{data.get('pf', '-.--')}")

        relay = str(data.get("relay", "UNKNOWN")).upper()
        self.var_relay_badge.set(f"TẢI 2kW: {relay}")
        if relay == "ON":
            self.lbl_relay_badge.configure(bg="#d1e7dd", fg="#0f5132")
        elif relay == "OFF":
            self.lbl_relay_badge.configure(bg="#f8d7da", fg="#842029")
        else:
            self.lbl_relay_badge.configure(bg="#e9ecef", fg="#212529")

    # =========================================================================
    # QUẢN LÝ LƯU / XUẤT / NHẬP CẤU HÌNH
    # =========================================================================
    def apply_and_save_settings(self):
        try:
            self.config["bind_ip"] = self.var_bind_ip.get().strip() or "0.0.0.0"
            self.config["server_port"] = int(self.var_server_port.get().strip())
            self.config["serve_dir"] = self.var_serve_dir.get().strip() or APP_DIR
            self.config["keep_original_name"] = self.var_keep_name.get()
            self.config["fallback_filename"] = self.var_fallback_name.get().strip() or "app_v2.bin"
            self.config["selected_bin_path"] = self.var_selected_bin.get().strip()

            self.config["esp_ip"] = self.var_esp_ip.get().strip()
            self.config["esp_port"] = int(self.var_esp_port.get().strip())
            self.config["auto_detect_esp_ip"] = self.var_auto_ip.get()
            self.config["poll_interval_ms"] = int(self.var_poll_ms.get().strip())
            self.config["http_timeout_sec"] = float(self.var_http_timeout.get().strip())
            self.config["status_endpoint"] = self.var_status_ep.get().strip()
            self.config["relay_endpoint"] = self.var_relay_ep.get().strip()
            self.config["cmd_param_name"] = self.var_cmd_param.get().strip()
            self.config["cmd_on_value"] = self.var_cmd_on.get().strip()
            self.config["cmd_off_value"] = self.var_cmd_off.get().strip()
            self.config["cmd_toggle_value"] = self.var_cmd_toggle.get().strip()
            self.config["ota_endpoint"] = self.var_ota_ep.get().strip()
            self.config["ota_url_param"] = self.var_ota_url_param.get().strip()

            self.config["serial_port"] = self.var_serial_port.get().strip()
            self.config["serial_baud"] = int(self.var_serial_baud.get().strip())
            self.config["serial_cmd_get"] = self.var_ser_get.get().strip()
            self.config["serial_cmd_on"] = self.var_ser_on.get().strip()
            self.config["serial_cmd_off"] = self.var_ser_off.get().strip()
            self.config["serial_cmd_toggle"] = self.var_ser_toggle.get().strip()
            self.config["serial_cmd_ota"] = self.var_ser_ota.get().strip()
        except ValueError as e:
            messagebox.showerror("Sai định dạng số", f"Kiểm tra lại Port / Chu kỳ / Timeout:\n{e}")
            return

        if self._save_config_to_disk():
            self._update_selected_file_info()
            self.restart_http_server()
            self.log("[CFG] Đã lưu và áp dụng cấu hình mới!")
            messagebox.showinfo("Thành công", "Đã lưu cấu hình vào smart_outlet_config.json và áp dụng ngay.")

    def reset_default_settings(self):
        if not messagebox.askyesno("Xác nhận", "Khôi phục toàn bộ cấu hình về mặc định?"):
            return
        self.config = dict(DEFAULT_CONFIG)
        self._save_config_to_disk()
        self.var_bind_ip.set(self.config["bind_ip"])
        self.var_server_port.set(str(self.config["server_port"]))
        self.var_serve_dir.set(self.config["serve_dir"])
        self.var_keep_name.set(self.config["keep_original_name"])
        self.var_fallback_name.set(self.config["fallback_filename"])
        self.var_esp_port.set(str(self.config["esp_port"]))
        self.var_poll_ms.set(str(self.config["poll_interval_ms"]))
        self.var_http_timeout.set(str(self.config["http_timeout_sec"]))
        self.var_status_ep.set(self.config["status_endpoint"])
        self.var_relay_ep.set(self.config["relay_endpoint"])
        self.var_cmd_param.set(self.config["cmd_param_name"])
        self.var_cmd_on.set(self.config["cmd_on_value"])
        self.var_cmd_off.set(self.config["cmd_off_value"])
        self.var_cmd_toggle.set(self.config["cmd_toggle_value"])
        self.var_ota_ep.set(self.config["ota_endpoint"])
        self.var_ota_url_param.set(self.config["ota_url_param"])
        self.restart_http_server()
        self.log("[CFG] Đã khôi phục cấu hình mặc định.")

    def _export_config(self):
        path = filedialog.asksaveasfilename(
            title="Xuất file cấu hình", defaultextension=".json",
            filetypes=[("JSON Config", "*.json")]
        )
        if path:
            with open(path, "w", encoding="utf-8") as f:
                json.dump(self.config, f, indent=2, ensure_ascii=False)
            self.log(f"[CFG] Đã xuất cấu hình ra {path}")

    def _import_config(self):
        path = filedialog.askopenfilename(title="Nhập file cấu hình", filetypes=[("JSON Config", "*.json")])
        if path:
            try:
                with open(path, "r", encoding="utf-8") as f:
                    data = json.load(f)
                self.config.update(data)
                self._save_config_to_disk()
                messagebox.showinfo("Đã nhập cấu hình", "Vui lòng bấm 'Lưu & Áp dụng Cấu hình' hoặc mở lại app để đồng bộ.")
            except Exception as e:
                messagebox.showerror("Lỗi nhập file", str(e))

    # =========================================================================
    # SERIAL TRỰC TIẾP & SERIAL MONITOR (TAB 3)
    # =========================================================================
    def _scan_com_ports(self):
        if serial is None:
            return
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.cb_com_ports["values"] = ports
        if ports and self.var_serial_port.get() not in ports:
            self.var_serial_port.set(ports[0])

    def _toggle_serial(self):
        if serial is None:
            messagebox.showwarning("Thiếu pyserial", "Chạy lệnh: pip install pyserial để sử dụng cổng COM trực tiếp.")
            return
        if self.serial_running:
            self.serial_running = False
            if self.serial_conn:
                try:
                    self.serial_conn.close()
                except Exception:
                    pass
                self.serial_conn = None
            self.btn_com_toggle.configure(text="Mở cổng COM", bg="#0d6efd")
            self.var_com_status.set("COM: Đã ngắt kết nối")
            self.lbl_com_status.configure(foreground="#555555")
            self.com_log("Đã đóng cổng Serial.", "[SYS] ")
            return

        port = self.var_serial_port.get().strip()
        if not port:
            messagebox.showwarning("Chưa chọn COM", "Vui lòng chọn hoặc Quét COM trước!")
            return
        baud = int(self.var_serial_baud.get().strip() or 115200)
        try:
            self.serial_conn = serial.Serial(port, baud, timeout=0.05)
            self.serial_running = True
            self.btn_com_toggle.configure(text="Đóng cổng COM", bg="#dc3545")
            self.var_com_status.set(f"COM: Đang mở {port} ({baud} bps)")
            self.lbl_com_status.configure(foreground="#198754")
            self.com_log(f"Kết nối thành công {port} @ {baud} bps", "[SYS] ")
            threading.Thread(target=self._serial_read_loop, daemon=True).start()
        except Exception as e:
            messagebox.showerror("Lỗi mở COM", str(e))

    def _serial_read_loop(self):
        buf = bytearray()
        while self.serial_running and self.serial_conn:
            try:
                n = self.serial_conn.in_waiting
                chunk = self.serial_conn.read(n if n > 0 else 1)
                if not chunk:
                    continue
                for b in chunk:
                    if b in (10, 13):  # '\n' hoặc '\r' (hỗ trợ cả thanh tiến độ \r của ESP8266)
                        if buf:
                            line = buf.decode("utf-8", errors="replace").strip()
                            buf.clear()
                            if line:
                                self.com_log(line, "[RX] ")
                    else:
                        buf.append(b)
                        if len(buf) >= 512:
                            line = buf.decode("utf-8", errors="replace").strip()
                            buf.clear()
                            if line:
                                self.com_log(line, "[RX] ")
            except Exception as e:
                if self.serial_running:
                    self.com_log(f"Mất kết nối cổng COM: {e}", "[ERR] ")
                    self.root.after(0, self._force_close_serial_ui)
                break

    def _force_close_serial_ui(self):
        self.serial_running = False
        if self.serial_conn:
            try:
                self.serial_conn.close()
            except Exception:
                pass
            self.serial_conn = None
        self.btn_com_toggle.configure(text="Mở cổng COM", bg="#0d6efd")
        self.var_com_status.set("COM: Mất kết nối")
        self.lbl_com_status.configure(foreground="#dc3545")

    def _get_line_ending_bytes(self):
        sel = self.var_ser_ending.get()
        if "CRLF" in sel:
            return b"\r\n"
        if "LF" in sel:
            return b"\n"
        return b""

    def _send_custom_serial(self):
        cmd = self.var_ser_custom.get()
        if not cmd:
            return
        self._send_serial_line(cmd)
        self.var_ser_custom.set("")

    def _send_serial_line(self, cmd_str):
        if not self.serial_running or not self.serial_conn:
            messagebox.showwarning("Chưa mở COM", "Vui lòng bấm 'Mở cổng COM' trước khi gửi lệnh UART!")
            return
        try:
            clean_cmd = cmd_str.strip()
            payload = clean_cmd.encode("utf-8") + self._get_line_ending_bytes()
            self.serial_conn.write(payload)
            self.com_log(clean_cmd, "[TX] ")
        except Exception as e:
            self.com_log(f"Lỗi gửi UART: {e}", "[ERR] ")

    def _on_close(self):
        self.serial_running = False
        if self.serial_conn:
            try:
                self.serial_conn.close()
            except Exception:
                pass
        self.stop_http_server()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = SmartOutletGUI(root)
    root.mainloop()