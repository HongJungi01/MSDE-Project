#!/usr/bin/env python3
"""
디버깅용 PID 속도/조향 제어 GUI
PID로 구동/조향 모터를 제어하고
엔코더/가변저항 피드백을 실시간 모니터링

Arduino 프로토콜:
  송신: V<speed>,A<angle>\n   (speed: -15~15, angle: -20~20)
  수신: E<delta>,P<pot>,C<cumulative>\n
"""

import threading
import time
import tkinter as tk
from tkinter import ttk

import serial
import serial.tools.list_ports


class DebugController:
    BAUD_RATE = 115200
    SEND_INTERVAL_MS = 20  # 20ms

    def __init__(self):
        self.ser = None
        self.connected = False
        self.running = True

        # 제어값
        self.speed = 0    # -15 ~ 15
        self.angle = 0    # -20 ~ 20

        # 피드백값
        self.enc_delta = 0
        self.pot_value = 0
        self.enc_cumulative = 0

        # 키보드
        self.keys_pressed = set()

        self._build_gui()
        self._bind_keys()

    # ================================================================
    # 시리얼 I/O
    # ================================================================
    def get_ports(self):
        return [p.device for p in serial.tools.list_ports.comports()]

    def connect(self):
        port = self.port_var.get()
        if not port:
            return
        try:
            self.ser = serial.Serial(port, self.BAUD_RATE, timeout=0.1)
            self.connected = True
            self.status_label.config(text="● 연결됨", foreground="green")
            self.connect_btn.config(text="Disconnect")
            threading.Thread(target=self._read_loop, daemon=True).start()
            self._send_loop()
        except serial.SerialException as ex:
            self.status_label.config(text=f"✗ {ex}", foreground="red")

    def disconnect(self):
        # 모터 정지 명령 전송
        if self.ser and self.ser.is_open:
            try:
                self.ser.write(b"V0,A0\n")
            except (serial.SerialException, OSError):
                pass
        self.connected = False
        if self.ser and self.ser.is_open:
            self.ser.close()
        self.ser = None
        self.status_label.config(text="○ 미연결", foreground="gray")
        self.connect_btn.config(text="Connect")

    def toggle_connect(self):
        if self.connected:
            self.disconnect()
        else:
            self.connect()

    def _read_loop(self):
        """백그라운드 스레드: 아두이노 피드백 수신"""
        buf = ""
        while self.connected and self.running:
            try:
                if self.ser and self.ser.is_open and self.ser.in_waiting:
                    raw = self.ser.read(self.ser.in_waiting)
                    buf += raw.decode('ascii', errors='ignore')
                    while '\n' in buf:
                        line, buf = buf.split('\n', 1)
                        line = line.strip()
                        self._parse_feedback(line)
                else:
                    time.sleep(0.005)
            except (serial.SerialException, OSError):
                break

    def _parse_feedback(self, line):
        """E<delta>,P<pot>,C<cumulative> 형식 파싱"""
        try:
            if not line.startswith('E'):
                # 일반 메시지는 로그에 표시
                self._append_log(line)
                return

            parts = line.split(',')
            for part in parts:
                if part.startswith('E'):
                    self.enc_delta = int(part[1:])
                elif part.startswith('P'):
                    self.pot_value = int(part[1:])
                elif part.startswith('C'):
                    self.enc_cumulative = int(part[1:])
        except (ValueError, IndexError):
            pass

    def _send_loop(self):
        """주기적 명령 전송 (50ms)"""
        if not self.connected:
            return
        try:
            if self.ser and self.ser.is_open:
                cmd = f"V{self.speed},A{self.angle}\n"
                self.ser.write(cmd.encode('ascii'))
        except (serial.SerialException, OSError):
            self.disconnect()
            return

        self._update_display()
        self.root.after(self.SEND_INTERVAL_MS, self._send_loop)

    # ================================================================
    # GUI
    # ================================================================
    def _build_gui(self):
        self.root = tk.Tk()
        self.root.title("디버깅 — PID 속도/조향 제어")
        self.root.resizable(False, False)
        self.root.configure(padx=8, pady=8)

        style = ttk.Style()
        style.configure('TLabelframe.Label', font=('Arial', 10, 'bold'))

        # ---- 시리얼 연결 ----
        conn = ttk.LabelFrame(self.root, text="시리얼 연결", padding=8)
        conn.pack(fill='x', pady=(0, 5))

        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(conn, textvariable=self.port_var,
                                       width=15, state='readonly')
        self.port_combo.pack(side='left', padx=(0, 5))

        ttk.Button(conn, text="Refresh", width=8,
                   command=self._refresh_ports).pack(side='left', padx=(0, 5))

        self.connect_btn = ttk.Button(conn, text="Connect", width=12,
                                      command=self.toggle_connect)
        self.connect_btn.pack(side='left', padx=(0, 10))

        self.status_label = ttk.Label(conn, text="○ 미연결", foreground="gray")
        self.status_label.pack(side='left')

        # ---- PID 속도/조향 ----
        ctrl = ttk.LabelFrame(self.root, text="PID 속도/조향 제어", padding=8)
        ctrl.pack(fill='x', pady=5)

        # Speed
        df = ttk.Frame(ctrl)
        df.pack(fill='x', pady=2)
        ttk.Label(df, text="Speed:", width=7).pack(side='left')
        self.speed_var = tk.IntVar(value=0)
        self.speed_scale = ttk.Scale(df, from_=-15, to=15, orient='horizontal',
                                     variable=self.speed_var,
                                     command=self._on_speed_slider)
        self.speed_scale.pack(side='left', fill='x', expand=True, padx=5)
        self.speed_lbl = ttk.Label(df, text="0", width=5, anchor='e')
        self.speed_lbl.pack(side='left')
        ttk.Button(df, text="Stop", width=5,
                   command=self._reset_speed).pack(side='left', padx=(5, 0))

        # Angle
        sf = ttk.Frame(ctrl)
        sf.pack(fill='x', pady=2)
        ttk.Label(sf, text="Angle:", width=7).pack(side='left')
        self.angle_var = tk.IntVar(value=0)
        self.angle_scale = ttk.Scale(sf, from_=-20, to=20, orient='horizontal',
                                     variable=self.angle_var,
                                     command=self._on_angle_slider)
        self.angle_scale.pack(side='left', fill='x', expand=True, padx=5)
        self.angle_lbl = ttk.Label(sf, text="0", width=5, anchor='e')
        self.angle_lbl.pack(side='left')
        ttk.Button(sf, text="Stop", width=5,
                   command=self._reset_angle).pack(side='left', padx=(5, 0))

        # ---- ESTOP ----
        self.estop_btn = tk.Button(
            self.root, text="ALL STOP", font=('Arial', 14, 'bold'),
            bg='#ee3333', fg='white', activebackground='#cc0000',
            activeforeground='white', relief='raised', bd=3, height=2,
            command=self._all_stop)
        self.estop_btn.pack(fill='x', pady=5)

        # ---- 피드백 ----
        fb = ttk.LabelFrame(self.root, text="피드백 (Arduino → PC)", padding=8)
        fb.pack(fill='x', pady=5)

        grid = ttk.Frame(fb)
        grid.pack(fill='x')
        grid.columnconfigure((0, 1, 2), weight=1)

        self.enc_delta_lbl = ttk.Label(grid, text="Enc Delta: ---", anchor='w',
                                       font=('Consolas', 11))
        self.enc_delta_lbl.grid(row=0, column=0, sticky='w', padx=5)

        self.pot_lbl = ttk.Label(grid, text="Pot (A0): ---", anchor='w',
                                 font=('Consolas', 11))
        self.pot_lbl.grid(row=0, column=1, sticky='w', padx=5)

        self.enc_cum_lbl = ttk.Label(grid, text="Enc Total: ---", anchor='w',
                                     font=('Consolas', 11))
        self.enc_cum_lbl.grid(row=0, column=2, sticky='w', padx=5)

        # ---- 송신 미리보기 ----
        pv = ttk.LabelFrame(self.root, text="송신 명령", padding=8)
        pv.pack(fill='x', pady=5)
        self.cmd_lbl = ttk.Label(pv, text="---", font=('Consolas', 10))
        self.cmd_lbl.pack(anchor='w')

        # ---- 로그 ----
        lf = ttk.LabelFrame(self.root, text="로그", padding=5)
        lf.pack(fill='x', pady=5)
        self.log_text = tk.Text(lf, height=4, width=50, font=('Consolas', 9),
                                state='disabled')
        self.log_text.pack(fill='x')

        # ---- 키보드 도움말 ----
        hf = ttk.LabelFrame(self.root, text="키보드", padding=5)
        hf.pack(fill='x', pady=(5, 0))
        ttk.Label(hf, foreground="gray",
                  text="W/S 속도↑↓ | A/D 각도↑↓ | Space 전체정지 | "
                       "R 속도리셋 | C 각도리셋").pack()

        self._refresh_ports()

    def _append_log(self, msg):
        self.log_text.config(state='normal')
        self.log_text.insert('end', msg + '\n')
        self.log_text.see('end')
        # 최대 100줄 유지
        lines = int(self.log_text.index('end-1c').split('.')[0])
        if lines > 100:
            self.log_text.delete('1.0', f'{lines - 100}.0')
        self.log_text.config(state='disabled')

    # ---- GUI 콜백 ----
    def _refresh_ports(self):
        ports = self.get_ports()
        self.port_combo['values'] = ports
        if ports:
            self.port_combo.current(0)

    def _on_speed_slider(self, v):
        self.speed = int(float(v))
        self.speed_lbl.config(text=str(self.speed))

    def _on_angle_slider(self, v):
        self.angle = int(float(v))
        self.angle_lbl.config(text=str(self.angle))

    def _reset_speed(self):
        self.speed = 0
        self.speed_var.set(0)
        self.speed_lbl.config(text="0")

    def _reset_angle(self):
        self.angle = 0
        self.angle_var.set(0)
        self.angle_lbl.config(text="0")

    def _all_stop(self):
        self._reset_speed()
        self._reset_angle()

    def _update_display(self):
        self.enc_delta_lbl.config(text=f"Enc Delta: {self.enc_delta}")
        self.pot_lbl.config(text=f"Pot (A0): {self.pot_value}")
        self.enc_cum_lbl.config(text=f"Enc Total: {self.enc_cumulative}")
        self.cmd_lbl.config(text=f"V{self.speed},A{self.angle}")

    # ================================================================
    # 키보드 제어
    # ================================================================
    def _bind_keys(self):
        self.root.bind('<KeyPress>', self._on_key_press)
        self.root.bind('<KeyRelease>', self._on_key_release)

    def _on_key_press(self, event):
        key = event.keysym.lower()
        if key in self.keys_pressed:
            return
        self.keys_pressed.add(key)

        if key == 'space':
            self._all_stop()
            return

        if key in ('w', 'up'):
            self.speed = min(15, self.speed + 1)
        elif key in ('s', 'down'):
            self.speed = max(-15, self.speed - 1)
        elif key in ('a', 'left'):
            self.angle = max(-20, self.angle - 2)
        elif key in ('d', 'right'):
            self.angle = min(20, self.angle + 2)
        elif key == 'r':
            self._reset_speed()
            return
        elif key == 'c':
            self._reset_angle()
            return

        self.speed_var.set(self.speed)
        self.speed_lbl.config(text=str(self.speed))
        self.angle_var.set(self.angle)
        self.angle_lbl.config(text=str(self.angle))

    def _on_key_release(self, event):
        key = event.keysym.lower()
        self.keys_pressed.discard(key)

    # ================================================================
    # 실행
    # ================================================================
    def run(self):
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.mainloop()

    def _on_close(self):
        self.running = False
        self.disconnect()
        self.root.destroy()


if __name__ == '__main__':
    app = DebugController()
    app.run()
