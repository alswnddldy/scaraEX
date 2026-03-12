#!/usr/bin/env python3
"""
SCARA Robot Controller GUI
- 시리얼 통신으로 로봇 제어
- Manual 모드: 관절 각도 직접 제어
- Position 모드: XYZ 좌표 제어 (역기구학)
"""

import tkinter as tk
from tkinter import ttk, messagebox
import serial
import serial.tools.list_ports
import struct
import math
import threading
import time

# ============================================================
# 로봇 파라미터 (Config.h와 동일하게 설정)
# ============================================================
ARM1_LENGTH = 200.0  # mm
ARM2_LENGTH = 150.0  # mm
A1_MIN = -120.0
A1_MAX = 120.0
A2_MIN = 0.0
A2_MAX = 135.0
Z_MIN = 0.0
Z_MAX = 200.0
SERVO_MIN = 0
SERVO_MAX = 1000


class ScaraController:
    def __init__(self, root):
        self.root = root
        self.root.title("SCARA Robot Controller")
        self.root.geometry("900x700")
        self.root.resizable(True, True)

        self.serial_port = None
        self.is_connected = False
        self.read_thread = None
        self.running = False
        self._updating_from_position = False

        # 현재 값 (로봇은 +Y축을 바라봄)
        self.current_a1 = 0.0
        self.current_a2 = 0.0
        self.current_z = 0.0
        self.current_x = 0.0
        self.current_y = ARM1_LENGTH + ARM2_LENGTH

        self.setup_ui()
        self.update_canvas()

    def setup_ui(self):
        # 메인 프레임
        main_frame = ttk.Frame(self.root, padding="10")
        main_frame.pack(fill=tk.BOTH, expand=True)

        # 좌측: 컨트롤 패널
        left_frame = ttk.Frame(main_frame)
        left_frame.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10))

        # 우측: 시각화
        right_frame = ttk.Frame(main_frame)
        right_frame.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        # ============ 연결 설정 ============
        conn_frame = ttk.LabelFrame(left_frame, text="연결", padding="10")
        conn_frame.pack(fill=tk.X, pady=(0, 10))

        # 포트 선택
        port_frame = ttk.Frame(conn_frame)
        port_frame.pack(fill=tk.X, pady=2)
        ttk.Label(port_frame, text="포트:").pack(side=tk.LEFT)
        self.port_combo = ttk.Combobox(port_frame, width=15, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=5)
        ttk.Button(port_frame, text="새로고침", command=self.refresh_ports, width=8).pack(side=tk.LEFT)

        # 연결 버튼
        btn_frame = ttk.Frame(conn_frame)
        btn_frame.pack(fill=tk.X, pady=5)
        self.connect_btn = ttk.Button(btn_frame, text="연결", command=self.toggle_connection)
        self.connect_btn.pack(side=tk.LEFT, padx=2)
        self.status_label = ttk.Label(btn_frame, text="연결 안됨", foreground="red")
        self.status_label.pack(side=tk.LEFT, padx=10)

        self.refresh_ports()

        # ============ 모드 선택 ============
        mode_frame = ttk.LabelFrame(left_frame, text="제어 모드", padding="10")
        mode_frame.pack(fill=tk.X, pady=(0, 10))

        self.mode_var = tk.StringVar(value="manual")
        ttk.Radiobutton(mode_frame, text="Manual (관절 각도)", variable=self.mode_var,
                       value="manual", command=self.on_mode_change).pack(anchor=tk.W)
        ttk.Radiobutton(mode_frame, text="Position (XYZ 좌표)", variable=self.mode_var,
                       value="position", command=self.on_mode_change).pack(anchor=tk.W)

        # ============ Manual 모드 컨트롤 ============
        self.manual_frame = ttk.LabelFrame(left_frame, text="Manual 모드 (관절 각도)", padding="10")
        self.manual_frame.pack(fill=tk.X, pady=(0, 10))

        # A1 슬라이더
        self.a1_var = tk.DoubleVar(value=0)
        self.create_slider(self.manual_frame, "A1 (°):", self.a1_var, A1_MIN, A1_MAX, self.on_manual_change)

        # A2 슬라이더
        self.a2_var = tk.DoubleVar(value=0)
        self.create_slider(self.manual_frame, "A2 (°):", self.a2_var, A2_MIN, A2_MAX, self.on_manual_change)

        # Z 슬라이더
        self.z_var = tk.DoubleVar(value=0)
        self.create_slider(self.manual_frame, "Z (mm):", self.z_var, Z_MIN, Z_MAX, self.on_manual_change)

        # ============ Position 모드 컨트롤 ============
        self.position_frame = ttk.LabelFrame(left_frame, text="Position 모드 (XYZ 좌표)", padding="10")
        self.position_frame.pack(fill=tk.X, pady=(0, 10))

        # X 입력
        x_frame = ttk.Frame(self.position_frame)
        x_frame.pack(fill=tk.X, pady=2)
        ttk.Label(x_frame, text="X (mm):", width=10).pack(side=tk.LEFT)
        self.x_entry = ttk.Entry(x_frame, width=10)
        self.x_entry.pack(side=tk.LEFT, padx=5)
        self.x_entry.insert(0, "0")

        # Y 입력
        y_frame = ttk.Frame(self.position_frame)
        y_frame.pack(fill=tk.X, pady=2)
        ttk.Label(y_frame, text="Y (mm):", width=10).pack(side=tk.LEFT)
        self.y_entry = ttk.Entry(y_frame, width=10)
        self.y_entry.pack(side=tk.LEFT, padx=5)
        self.y_entry.insert(0, "350")

        # Z 입력 (Position 모드)
        z_frame = ttk.Frame(self.position_frame)
        z_frame.pack(fill=tk.X, pady=2)
        ttk.Label(z_frame, text="Z (mm):", width=10).pack(side=tk.LEFT)
        self.z_pos_entry = ttk.Entry(z_frame, width=10)
        self.z_pos_entry.pack(side=tk.LEFT, padx=5)
        self.z_pos_entry.insert(0, "0")

        # 이동 버튼
        ttk.Button(self.position_frame, text="이동", command=self.send_position).pack(pady=10)

        # ============ 서보 컨트롤 ============
        self.servo_frame = ttk.LabelFrame(left_frame, text="서보 모터", padding="10")
        self.servo_frame.pack(fill=tk.X, pady=(0, 10))

        self.servo1_var = tk.IntVar(value=500)
        self.create_slider(self.servo_frame, "Servo1:", self.servo1_var, SERVO_MIN, SERVO_MAX, self.on_manual_change, is_int=True)

        self.servo2_var = tk.IntVar(value=500)
        self.create_slider(self.servo_frame, "Servo2:", self.servo2_var, SERVO_MIN, SERVO_MAX, self.on_manual_change, is_int=True)

        # ============ 빠른 동작 ============
        quick_frame = ttk.LabelFrame(left_frame, text="빠른 동작", padding="10")
        quick_frame.pack(fill=tk.X, pady=(0, 10))

        btn_row1 = ttk.Frame(quick_frame)
        btn_row1.pack(fill=tk.X, pady=2)
        ttk.Button(btn_row1, text="홈", command=self.go_home, width=8).pack(side=tk.LEFT, padx=2)
        ttk.Button(btn_row1, text="중앙", command=self.go_center, width=8).pack(side=tk.LEFT, padx=2)
        ttk.Button(btn_row1, text="영점", command=self.go_zero, width=8).pack(side=tk.LEFT, padx=2)

        btn_row2 = ttk.Frame(quick_frame)
        btn_row2.pack(fill=tk.X, pady=2)
        ttk.Button(btn_row2, text="호밍", command=self.send_homing, width=12).pack(side=tk.LEFT, padx=2)

        # 개별 호밍 버튼 추가
        ttk.Button(btn_row2, text="Z축 홈", command=lambda: self.send_homing(3), width=8).pack(side=tk.LEFT, padx=2)
        ttk.Button(btn_row2, text="2축 홈", command=lambda: self.send_homing(2), width=8).pack(side=tk.LEFT, padx=2)
        ttk.Button(btn_row2, text="1축 홈", command=lambda: self.send_homing(1), width=8).pack(side=tk.LEFT, padx=2)

        # ============ 상태 표시 ============
        status_frame = ttk.LabelFrame(left_frame, text="현재 상태", padding="10")
        status_frame.pack(fill=tk.X, pady=(0, 10))

        self.pos_label = ttk.Label(status_frame, text="A1: 0.0°  A2: 0.0°  Z: 0.0mm")
        self.pos_label.pack(anchor=tk.W)
        self.xy_label = ttk.Label(status_frame, text="X: 0.0mm  Y: 350.0mm")
        self.xy_label.pack(anchor=tk.W)

        # ============ 로그 ============
        log_frame = ttk.LabelFrame(left_frame, text="로그", padding="5")
        log_frame.pack(fill=tk.BOTH, expand=True)

        self.log_text = tk.Text(log_frame, height=8, width=40, font=("Consolas", 9))
        self.log_text.pack(fill=tk.BOTH, expand=True)
        scrollbar = ttk.Scrollbar(log_frame, orient=tk.VERTICAL, command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=scrollbar.set)

        # ============ 시각화 캔버스 ============
        canvas_frame = ttk.LabelFrame(right_frame, text="로봇 암 시각화 (위에서 본 모습)", padding="5")
        canvas_frame.pack(fill=tk.BOTH, expand=True)

        self.canvas = tk.Canvas(canvas_frame, bg="white", width=450, height=450)
        self.canvas.pack(fill=tk.BOTH, expand=True)

        # 초기 모드 설정
        self.on_mode_change()

    def create_slider(self, parent, label, var, min_val, max_val, command, is_int=False):
        frame = ttk.Frame(parent)
        frame.pack(fill=tk.X, pady=3)

        ttk.Label(frame, text=label, width=10).pack(side=tk.LEFT)

        if is_int:
            slider = ttk.Scale(frame, from_=min_val, to=max_val, variable=var,
                              orient=tk.HORIZONTAL, command=lambda v: command())
        else:
            slider = ttk.Scale(frame, from_=min_val, to=max_val, variable=var,
                              orient=tk.HORIZONTAL, command=lambda v: command())
        slider.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=5)

        if is_int:
            value_label = ttk.Label(frame, textvariable=var, width=6)
        else:
            value_label = ttk.Label(frame, text="0.0", width=8)
            var.trace_add("write", lambda *args: value_label.config(text=f"{var.get():.1f}"))
        value_label.pack(side=tk.RIGHT)

        return slider

    def refresh_ports(self):
        ports = [port.device for port in serial.tools.list_ports.comports()]
        self.port_combo['values'] = ports
        if ports:
            self.port_combo.current(0)

    def toggle_connection(self):
        if self.is_connected:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        port = self.port_combo.get()
        if not port:
            messagebox.showerror("오류", "포트를 선택하세요")
            return

        try:
            self.serial_port = serial.Serial(port, 115200, timeout=0.1)
            self.is_connected = True
            self.running = True
            self.connect_btn.config(text="연결 해제")
            self.status_label.config(text="연결됨", foreground="green")

            # 읽기 스레드 시작
            self.read_thread = threading.Thread(target=self.read_serial, daemon=True)
            self.read_thread.start()

            # Hello 메시지 전송
            self.send_hello()
            self.log("연결됨: " + port)

        except Exception as e:
            messagebox.showerror("오류", f"연결 실패: {e}")

    def disconnect(self):
        self.running = False
        if self.serial_port:
            self.serial_port.close()
            self.serial_port = None
        self.is_connected = False
        self.connect_btn.config(text="연결")
        self.status_label.config(text="연결 안됨", foreground="red")
        self.log("연결 해제됨")

    def read_serial(self):
        while self.running and self.serial_port:
            try:
                if self.serial_port.in_waiting > 0:
                    data = self.serial_port.readline().decode('utf-8', errors='ignore').strip()
                    if data:
                        if not data.startswith("[Pos]"):
                             self.root.after(0, lambda d=data: self.log(f"< {d}"))
            except Exception as e:
                if self.running:
                    self.root.after(0, lambda: self.log(f"읽기 오류: {e}"))
                break
            time.sleep(0.01)

    def log(self, message):
        self.log_text.insert(tk.END, message + "\n")
        self.log_text.see(tk.END)

    def send_hello(self):
        if self.serial_port:
            # 메시지를 MSGMAXLEN(20바이트)로 패딩
            msg = b'JJAH' + b'\x00' * 16
            self.serial_port.write(msg)
            self.log("> JJAH (Hello)")

    def on_mode_change(self):
        mode = self.mode_var.get()
        if mode == "manual":
            self.position_frame.pack_forget()
            self.manual_frame.pack(fill=tk.X, pady=(0, 10), before=self.servo_frame)
        else:
            self.manual_frame.pack_forget()
            self.position_frame.pack(fill=tk.X, pady=(0, 10), before=self.servo_frame)

    def on_manual_change(self):
        # Position 모드에서 슬라이더 업데이트 중이면 무시
        if self._updating_from_position:
            return

        a1 = self.a1_var.get()
        a2 = self.a2_var.get()
        z = self.z_var.get()
        servo1 = self.servo1_var.get()
        servo2 = self.servo2_var.get()

        # 순기구학으로 XY 계산
        x, y = self.forward_kinematics(a1, a2)

        # 상태 업데이트
        self.current_a1 = a1
        self.current_a2 = a2
        self.current_z = z
        self.current_x = x
        self.current_y = y

        self.pos_label.config(text=f"A1: {a1:.1f}°  A2: {a2:.1f}°  Z: {z:.1f}mm")
        self.xy_label.config(text=f"X: {x:.1f}mm  Y: {y:.1f}mm")

        # 캔버스 업데이트
        self.update_canvas()

        # 시리얼 전송
        self.send_manual(a1, a2, z, servo1, servo2)

    def forward_kinematics(self, a1, a2):
        """순기구학: 관절 각도 -> XY 좌표 (로봇은 +Y축을 바라봄)"""
        a1_rad = math.radians(a1)
        a2_rad = math.radians(a1 + a2)  # A2는 A1에 상대적

        # +Y축 방향이 기본 (90도 회전)
        x = -(ARM1_LENGTH * math.sin(a1_rad) + ARM2_LENGTH * math.sin(a2_rad))
        y = ARM1_LENGTH * math.cos(a1_rad) + ARM2_LENGTH * math.cos(a2_rad)

        return x, y

    def send_manual(self, a1, a2, z, servo1, servo2):
        """JJAM 메시지 전송"""
        if not self.serial_port or not self.is_connected:
            return

        # 0.01 단위로 변환
        a1_int = int(a1 * 100)
        a2_int = int(a2 * 100)
        z_int = int(z * 100)

        # Big Endian 패킹
        msg = b'JJAM'
        msg += struct.pack('>h', a1_int)   # A1
        msg += struct.pack('>h', a2_int)   # A2
        msg += struct.pack('>h', z_int)    # Z
        msg += struct.pack('>h', servo1)   # Servo1
        msg += struct.pack('>h', servo2)   # Servo2

        try:
            self.serial_port.write(msg)
        except Exception as e:
            self.log(f"전송 오류: {e}")

    def send_position(self):
        """XYZ 좌표 → 아두이노로 JJAP 명령 전송 (아두이노가 직접 역기구학 연산)"""
        try:
            x = float(self.x_entry.get())
            y = float(self.y_entry.get())
            z = float(self.z_pos_entry.get())
        except ValueError:
            messagebox.showerror("오류", "올바른 숫자를 입력하세요")
            return

        # 도달 가능 범위 확인 (소프트 리밋)
        dist = math.sqrt(x*x + y*y)
        max_reach = ARM1_LENGTH + ARM2_LENGTH
        min_reach = abs(ARM1_LENGTH - ARM2_LENGTH)

        if dist > max_reach or dist < min_reach:
            messagebox.showwarning("경고", f"도달 불가능한 위치입니다.\n범위: {min_reach:.1f} ~ {max_reach:.1f}mm")
            return

        # GUI 화면 갱신 및 시각화를 위해 파이썬 내부에서도 역기구학 계산 (전송용 아님)
        a1, a2 = self.inverse_kinematics(x, y)
        if a1 is not None:
            # 슬라이더 업데이트 (on_manual_change 무한루프 방지)
            self._updating_from_position = True
            self.a1_var.set(a1)
            self.a2_var.set(a2)
            self.z_var.set(z)
            self._updating_from_position = False

            # GUI 상태 변수 업데이트
            self.current_a1 = a1
            self.current_a2 = a2
            self.current_z = z
            self.current_x = x
            self.current_y = y

            self.pos_label.config(text=f"A1: {a1:.1f}°  A2: {a2:.1f}°  Z: {z:.1f}mm")
            self.xy_label.config(text=f"X: {x:.1f}mm  Y: {y:.1f}mm")
            self.update_canvas()

        # --------------------------------------------------
        # 핵심 수정: JJAP 메시지로 XYZ 좌표를 아두이노에 직접 전송
        # --------------------------------------------------
        if self.serial_port and self.is_connected:
            # 아두이노 프로토콜에 맞게 0.1mm 단위 정수로 변환 (곱하기 10)
            # (100배 시 y=350mm → 35000 > int16_t 최대값 32767 오버플로우)
            x_int = int(x * 10)
            y_int = int(y * 10)
            z_int = int(z * 10)
            servo1 = self.servo1_var.get()
            servo2 = self.servo2_var.get()

            # Big Endian 패킹
            msg = b'JJAP'
            msg += struct.pack('>h', x_int)   # X 좌표
            msg += struct.pack('>h', y_int)   # Y 좌표
            msg += struct.pack('>h', z_int)   # Z 좌표
            msg += struct.pack('>h', servo1)  # 서보1
            msg += struct.pack('>h', servo2)  # 서보2
            msg += b'\x00' * 6                # MSGMAXLEN(20) 맞춤 패딩

            try:
                self.serial_port.write(msg)
                self.log(f"> JJAP: X={x:.1f}mm, Y={y:.1f}mm, Z={z:.1f}mm")
            except Exception as e:
                self.log(f"전송 오류: {e}")
        else:
            self.log("(연결 안됨 - 시뮬레이션만)")

    def inverse_kinematics(self, x, y):
        """역기구학: XY 좌표 -> 관절 각도 (로봇은 +Y축을 바라봄)"""
        dist_sq = x*x + y*y
        dist = math.sqrt(dist_sq)

        # 도달 불가능 체크
        if dist > ARM1_LENGTH + ARM2_LENGTH or dist < abs(ARM1_LENGTH - ARM2_LENGTH):
            return None, None

        # 코사인 법칙으로 A2 계산
        cos_a2 = (dist_sq - ARM1_LENGTH**2 - ARM2_LENGTH**2) / (2 * ARM1_LENGTH * ARM2_LENGTH)
        cos_a2 = max(-1, min(1, cos_a2))  # 클램핑
        a2 = math.acos(cos_a2)  # elbow-up

        # A1 계산 (+Y축 기준이므로 atan2(-x, y) 사용)
        k1 = ARM1_LENGTH + ARM2_LENGTH * math.cos(a2)
        k2 = ARM2_LENGTH * math.sin(a2)
        a1 = math.atan2(-x, y) - math.atan2(k2, k1)

        return math.degrees(a1), math.degrees(a2)

    def update_canvas(self):
        """로봇 암 시각화 업데이트"""
        self.canvas.delete("all")

        # 캔버스 크기
        w = self.canvas.winfo_width() or 450
        h = self.canvas.winfo_height() or 450

        # 스케일 및 중심
        scale = min(w, h) / 800
        cx, cy = w // 2, h // 2

        # 실제 작업 영역 (A1: ±120°, A2: 0~135°)
        ws_points = []
        # 외곽: a2=0 (완전 신장), A1: -120 → +120
        for a1 in range(-120, 121, 2):
            x, y = self.forward_kinematics(a1, 0)
            ws_points.append((cx + x * scale, cy - y * scale))
        # 우측: A1=+120, a2: 0 → 135
        for a2 in range(0, 136, 2):
            x, y = self.forward_kinematics(120, a2)
            ws_points.append((cx + x * scale, cy - y * scale))
        # 내측: a2=135, A1: +120 → -120
        for a1 in range(120, -121, -2):
            x, y = self.forward_kinematics(a1, 135)
            ws_points.append((cx + x * scale, cy - y * scale))
        # 좌측: A1=-120, a2: 135 → 0
        for a2 in range(135, -1, -2):
            x, y = self.forward_kinematics(-120, a2)
            ws_points.append((cx + x * scale, cy - y * scale))
        if len(ws_points) >= 3:
            flat = [coord for pt in ws_points for coord in pt]
            self.canvas.create_polygon(flat, fill="#eaf4fb", outline="#2980b9", width=1)

        # 그리드
        for i in range(-400, 401, 100):
            x = cx + i * scale
            y = cy + i * scale
            self.canvas.create_line(x, 0, x, h, fill="#f0f0f0")
            self.canvas.create_line(0, y, w, y, fill="#f0f0f0")

        # 축
        self.canvas.create_line(cx, 0, cx, h, fill="#ccc")
        self.canvas.create_line(0, cy, w, cy, fill="#ccc")

        # 로봇 암 계산 (로봇은 +Y축을 바라봄)
        a1_rad = math.radians(self.current_a1)
        a2_rad = math.radians(self.current_a1 + self.current_a2)

        # 관절 위치 (+Y축이 위쪽, 캔버스에서는 -Y가 위)
        j1_x = cx
        j1_y = cy
        j2_x = cx - ARM1_LENGTH * scale * math.sin(a1_rad)  # X = -L*sin(a1)
        j2_y = cy - ARM1_LENGTH * scale * math.cos(a1_rad)  # Y = L*cos(a1), 캔버스 반전
        end_x = j2_x - ARM2_LENGTH * scale * math.sin(a2_rad)
        end_y = j2_y - ARM2_LENGTH * scale * math.cos(a2_rad)

        # Arm 1 (빨강)
        self.canvas.create_line(j1_x, j1_y, j2_x, j2_y, fill="#e74c3c", width=8, capstyle=tk.ROUND)

        # Arm 2 (파랑)
        self.canvas.create_line(j2_x, j2_y, end_x, end_y, fill="#3498db", width=6, capstyle=tk.ROUND)

        # 관절 (노랑)
        r = 8
        self.canvas.create_oval(j1_x - r, j1_y - r, j1_x + r, j1_y + r, fill="#f1c40f", outline="#d4a600")
        self.canvas.create_oval(j2_x - r, j2_y - r, j2_x + r, j2_y + r, fill="#f1c40f", outline="#d4a600")

        # 엔드 이펙터 (녹색)
        r = 6
        self.canvas.create_oval(end_x - r, end_y - r, end_x + r, end_y + r, fill="#2ecc71", outline="#27ae60")

        # 좌표 표시
        self.canvas.create_text(10, 10, anchor=tk.NW,
                               text=f"End: ({self.current_x:.1f}, {self.current_y:.1f})",
                               font=("Arial", 10))
        self.canvas.create_text(10, 30, anchor=tk.NW,
                               text=f"A1: {self.current_a1:.1f}°  A2: {self.current_a2:.1f}°",
                               font=("Arial", 10))

    def go_home(self):
        """홈 위치로 이동 (A1=0, A2=0)"""
        self.a1_var.set(0)
        self.a2_var.set(0)
        self.z_var.set(0)
        self.on_manual_change()
        self.log("홈 위치로 이동")

    def go_center(self):
        """중앙 위치로 이동"""
        self.a1_var.set(0)
        self.a2_var.set(90)
        self.z_var.set(50)
        self.on_manual_change()
        self.log("중앙 위치로 이동")

    def go_zero(self):
        """영점 (모든 값 0)"""
        self.a1_var.set(0)
        self.a2_var.set(0)
        self.z_var.set(0)
        self.servo1_var.set(500)
        self.servo2_var.set(500)
        self.on_manual_change()
        self.log("영점으로 초기화")

    def send_homing(self, axis=0):
        """호밍 명령 전송 (JJHO + Axis)"""
        if not self.serial_port or not self.is_connected:
            messagebox.showwarning("경고", "먼저 연결하세요")
            return

        # 안내 메시지 구분
        axis_name = "전체" if axis == 0 else f"축 {axis}"
        
        # 확인 대화상자
        if not messagebox.askyesno("호밍 확인",
            f"[{axis_name}] 호밍을 실행하시겠습니까?\n\n"
            "주의: 로봇이 이동합니다. 충돌 주의!"):
            return

        try:
            # JJHO + Axis번호(2바이트) + 나머지 0 패딩
            msg = b'JJHO'
            msg += struct.pack('>h', axis) # Axis 번호를 Big Endian 2바이트로 변환
            msg += b'\x00' * 14            # 남은 14바이트 패딩
            
            self.serial_port.write(msg)
            self.log(f"> JJHO: {axis_name} 호밍 시작")
        except Exception as e:
            self.log(f"전송 오류: {e}")

    def on_closing(self):
        self.running = False
        if self.serial_port:
            self.serial_port.close()
        self.root.destroy()


def main():
    root = tk.Tk()
    app = ScaraController(root)
    root.protocol("WM_DELETE_WINDOW", app.on_closing)
    root.mainloop()


if __name__ == "__main__":
    main()
