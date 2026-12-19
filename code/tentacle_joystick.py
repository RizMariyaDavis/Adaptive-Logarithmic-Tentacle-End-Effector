#!/usr/bin/env python3
"""
Mouse joystick for the 3-tendon soft tentacle (PCBCUPID Glyph RP2040).

Drag the knob with the mouse:
  - direction of the knob  -> bend direction (theta)
  - distance from centre   -> how much it curls (alpha, up to the max-bend slider)
The board turns (alpha, theta) into servo angles, so when one string is pulled
the other two are released by half as much automatically.

Install:  pip install pyserial
Run:      python tentacle_joystick.py

Safety: nothing is sent to the servos until you press ARM. ESC = STOP (relax).
"""
import math
import tkinter as tk
from tkinter import ttk, messagebox

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    raise SystemExit("pyserial is missing. Install it with:  pip install pyserial")

# ---- Must match the Arduino sketch (used only for the on-screen readout) ----
R_EFF_MM = 7.85                       # effective lever arm of the tapered holes
SPOOL_R_MM = 40.0                     # 80 mm spool diameter
PRETENSION_MM = 1.0
TENDON_ANGLES = (0.0, 120.0, 240.0)   # strings A, B, C (counter-clockwise)
NEUTRAL_DEG = 90.0

BAUD = 115200
SEND_MS = 50                          # 20 poses per second (board relaxes if it hears nothing for 1 s)
JOY_SIZE = 340
JOY_R = 140                           # joystick radius in pixels
KNOB_R = 16
DEAD_ZONE = 0.05                      # fraction of radius treated as "centre"
BAR_MAX_MM = 14.0


class App:
    def __init__(self, root):
        self.root = root
        root.title("Tentacle Mouse Joystick")
        root.configure(padx=12, pady=12)

        self.ser = None
        self.armed = False
        self.dragging = False
        self.jx = 0.0
        self.jy = 0.0
        self.last_theta = 0.0
        self.rx_buf = ""

        self.offset = tk.IntVar(value=0)
        self.mirror = tk.BooleanVar(value=False)
        self.latch = tk.BooleanVar(value=False)
        self.alpha_max = tk.DoubleVar(value=45.0)
        self.port_var = tk.StringVar()

        left = ttk.Frame(root)
        left.grid(row=0, column=0, sticky="n")
        right = ttk.Frame(root)
        right.grid(row=0, column=1, sticky="n", padx=(16, 0))

        # ---------------- joystick ----------------
        self.canvas = tk.Canvas(left, width=JOY_SIZE, height=JOY_SIZE,
                                bg="#10151c", highlightthickness=0)
        self.canvas.grid(row=0, column=0)
        self.canvas.bind("<ButtonPress-1>", self.on_press)
        self.canvas.bind("<B1-Motion>", self.on_drag)
        self.canvas.bind("<ButtonRelease-1>", self.on_release)
        self.knob = None
        self.draw_background()
        self.draw_knob()

        opts = ttk.Frame(left)
        opts.grid(row=1, column=0, pady=(8, 0), sticky="w")
        ttk.Label(opts, text="Direction offset (deg):").grid(row=0, column=0, sticky="w")
        ttk.Spinbox(opts, from_=0, to=359, increment=15, width=5,
                    textvariable=self.offset, command=self.draw_background).grid(row=0, column=1, padx=6)
        ttk.Checkbutton(opts, text="Mirror left/right", variable=self.mirror,
                        command=self.draw_background).grid(row=1, column=0, columnspan=2, sticky="w")
        ttk.Checkbutton(opts, text="Hold position when mouse released",
                        variable=self.latch).grid(row=2, column=0, columnspan=2, sticky="w")
        self.offset.trace_add("write", lambda *_: self.draw_background())

        # ---------------- connection ----------------
        conn = ttk.LabelFrame(right, text="Connection")
        conn.grid(row=0, column=0, sticky="ew")
        self.port_box = ttk.Combobox(conn, textvariable=self.port_var, width=28, state="readonly")
        self.port_box.grid(row=0, column=0, padx=6, pady=6)
        ttk.Button(conn, text="Refresh", command=self.refresh_ports).grid(row=0, column=1, padx=2)
        self.conn_btn = ttk.Button(conn, text="Connect", command=self.toggle_connection)
        self.conn_btn.grid(row=0, column=2, padx=6)
        self.refresh_ports()

        # ---------------- controls ----------------
        ctl = ttk.LabelFrame(right, text="Controls")
        ctl.grid(row=1, column=0, sticky="ew", pady=8)
        self.arm_btn = tk.Button(ctl, text="ARM (motion OFF)", width=20, bg="#b0b0b0",
                                 command=self.toggle_arm)
        self.arm_btn.grid(row=0, column=0, padx=6, pady=6)
        ttk.Button(ctl, text="HOME (straight)", command=self.home).grid(row=0, column=1, padx=6)
        tk.Button(ctl, text="STOP (relax)  [Esc]", bg="#d9534f", fg="white",
                  command=self.stop).grid(row=0, column=2, padx=6)

        ttk.Label(ctl, text="Max bend (deg):").grid(row=1, column=0, sticky="e")
        tk.Scale(ctl, from_=5, to=90, orient="horizontal", length=170,
                 variable=self.alpha_max, resolution=1).grid(row=1, column=1, columnspan=1)
        ttk.Button(ctl, text="Apply max bend to board",
                   command=self.apply_alpha_max).grid(row=1, column=2, padx=6)

        # ---------------- live readout ----------------
        live = ttk.LabelFrame(right, text="Live (string change from straight)")
        live.grid(row=2, column=0, sticky="ew")
        self.pose_lbl = ttk.Label(live, text="bend 0.0 deg   direction 0 deg")
        self.pose_lbl.grid(row=0, column=0, columnspan=2, sticky="w", padx=6, pady=(4, 2))
        self.bars = []
        self.bar_lbls = []
        for i, name in enumerate("ABC"):
            ttk.Label(live, text=f"String {name}").grid(row=1 + i, column=0, padx=6, sticky="w")
            c = tk.Canvas(live, width=220, height=22, bg="#10151c", highlightthickness=0)
            c.grid(row=1 + i, column=1, padx=4, pady=2)
            self.bars.append(c)
            lb = ttk.Label(live, text="-", width=26)
            lb.grid(row=1 + i, column=2, sticky="w")
            self.bar_lbls.append(lb)
        ttk.Label(live, text="Left of centre = pull in, right = let out.",
                  foreground="#666").grid(row=4, column=0, columnspan=3, sticky="w", padx=6, pady=(2, 4))

        # ---------------- log ----------------
        logf = ttk.LabelFrame(right, text="Board messages")
        logf.grid(row=3, column=0, sticky="ew", pady=8)
        self.log = tk.Text(logf, width=52, height=7, state="disabled", bg="#fafafa")
        self.log.grid(row=0, column=0, padx=4, pady=4)

        root.bind("<Escape>", lambda e: self.stop())
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.update_display(0.0, 0.0)
        self.tick()

    # ------------------------------------------------------------ drawing
    def screen_angle_for(self, model_theta):
        s = -1 if self.mirror.get() else 1
        return (s * (model_theta - self.offset_value())) % 360.0

    def offset_value(self):
        try:
            return int(self.offset.get())
        except (tk.TclError, ValueError):
            return 0

    def draw_background(self):
        c = self.canvas
        c.delete("bg")
        m = JOY_SIZE / 2
        c.create_oval(m - JOY_R, m - JOY_R, m + JOY_R, m + JOY_R,
                      outline="#4a90d9", width=2, tags="bg")
        c.create_oval(m - JOY_R / 2, m - JOY_R / 2, m + JOY_R / 2, m + JOY_R / 2,
                      outline="#27405c", tags="bg")
        c.create_line(m - JOY_R, m, m + JOY_R, m, fill="#27405c", tags="bg")
        c.create_line(m, m - JOY_R, m, m + JOY_R, fill="#27405c", tags="bg")
        for name, phi in zip("ABC", TENDON_ANGLES):
            a = math.radians(self.screen_angle_for(phi))
            x = m + (JOY_R + 14) * math.cos(a)
            y = m - (JOY_R + 14) * math.sin(a)
            c.create_text(x, y, text=name, fill="#ffd166", font=("Segoe UI", 14, "bold"), tags="bg")
        c.tag_lower("bg")

    def draw_knob(self):
        m = JOY_SIZE / 2
        x, y = m + self.jx, m + self.jy
        if self.knob is None:
            self.knob = self.canvas.create_oval(0, 0, 1, 1, fill="#ff6b6b", outline="white", width=2)
            self.line = self.canvas.create_line(m, m, m, m, fill="#ff6b6b", width=3)
        self.canvas.coords(self.knob, x - KNOB_R, y - KNOB_R, x + KNOB_R, y + KNOB_R)
        self.canvas.coords(self.line, m, m, x, y)
        self.canvas.tag_raise(self.line)
        self.canvas.tag_raise(self.knob)

    # ------------------------------------------------------------ mouse
    def move_knob(self, x, y):
        m = JOY_SIZE / 2
        dx, dy = x - m, y - m
        d = math.hypot(dx, dy)
        if d > JOY_R:
            dx, dy = dx * JOY_R / d, dy * JOY_R / d
        self.jx, self.jy = dx, dy
        self.draw_knob()

    def on_press(self, e):
        self.dragging = True
        self.move_knob(e.x, e.y)

    def on_drag(self, e):
        if self.dragging:
            self.move_knob(e.x, e.y)

    def on_release(self, _e):
        self.dragging = False
        if not self.latch.get():
            self.jx = self.jy = 0.0
            self.draw_knob()

    # ------------------------------------------------------------ maths
    def current_pose(self):
        frac = min(math.hypot(self.jx, self.jy) / JOY_R, 1.0)
        if frac < DEAD_ZONE:
            return 0.0, self.last_theta
        alpha = frac * float(self.alpha_max.get())
        screen = math.degrees(math.atan2(-self.jy, self.jx)) % 360.0
        s = -1 if self.mirror.get() else 1
        theta = (s * screen + self.offset_value()) % 360.0
        self.last_theta = theta
        return alpha, theta

    def update_display(self, alpha, theta):
        self.pose_lbl.config(text=f"bend {alpha:5.1f} deg    direction {theta:5.1f} deg")
        a = math.radians(alpha)
        for i, phi in enumerate(TENDON_ANGLES):
            dl = -a * R_EFF_MM * math.cos(math.radians(phi - theta))   # negative = pull in
            c = self.bars[i]
            c.delete("all")
            c.create_line(110, 0, 110, 22, fill="#888")
            w = max(-110, min(110, dl / BAR_MAX_MM * 110))
            colour = "#ef6c3d" if dl < 0 else "#4aa3df"
            c.create_rectangle(110, 4, 110 + w, 18, fill=colour, outline="")
            if abs(dl) < 0.05:
                txt = "-"
            elif dl < 0:
                txt = f"pull in {abs(dl):.1f} mm"
            else:
                txt = f"let out {dl:.1f} mm"
            ang = NEUTRAL_DEG + math.degrees((dl - PRETENSION_MM) / SPOOL_R_MM)
            self.bar_lbls[i].config(text=f"{txt}   (servo ~{ang:.0f} deg)")

    # ------------------------------------------------------------ serial
    def refresh_ports(self):
        ports = [f"{p.device} - {p.description}" for p in list_ports.comports()]
        self.port_box["values"] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])

    def send(self, line):
        if self.ser and self.ser.is_open:
            try:
                self.ser.write((line + "\n").encode())
                return True
            except serial.SerialException as exc:
                self.append_log(f"[serial error] {exc}\n")
                self.disconnect()
        return False

    def toggle_connection(self):
        if self.ser and self.ser.is_open:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        sel = self.port_var.get()
        if not sel:
            messagebox.showwarning("No port", "Choose the board's COM port first.")
            return
        port = sel.split(" - ")[0]
        try:
            self.ser = serial.Serial(port, BAUD, timeout=0)
        except serial.SerialException as exc:
            messagebox.showerror("Cannot open port",
                                 f"{exc}\n\nClose Arduino Serial Monitor first: only one program can use the port.")
            return
        self.conn_btn.config(text="Disconnect")
        self.append_log(f"Connected to {port}\n")
        self.send("STATUS")

    def disconnect(self):
        if self.ser and self.ser.is_open:
            self.send("HOME")
            self.ser.close()
        self.ser = None
        self.set_armed(False)
        self.conn_btn.config(text="Connect")

    # ------------------------------------------------------------ buttons
    def set_armed(self, state):
        self.armed = state
        if state:
            self.arm_btn.config(text="ARMED - motion ON", bg="#5cb85c", fg="white")
        else:
            self.arm_btn.config(text="ARM (motion OFF)", bg="#b0b0b0", fg="black")

    def toggle_arm(self):
        if not self.armed:
            if not (self.ser and self.ser.is_open):
                messagebox.showwarning("Not connected", "Connect to the board first.")
                return
            self.set_armed(True)
        else:
            self.set_armed(False)
            self.send("HOME")

    def home(self):
        self.set_armed(False)
        self.jx = self.jy = 0.0
        self.draw_knob()
        self.send("HOME")

    def stop(self):
        self.set_armed(False)
        self.jx = self.jy = 0.0
        self.draw_knob()
        self.send("STOP")

    def apply_alpha_max(self):
        self.send(f"CAL ALPHAMAX {float(self.alpha_max.get()):.0f}")

    def on_close(self):
        if self.ser and self.ser.is_open:
            self.send("HOME")
            self.ser.close()
        self.root.destroy()

    # ------------------------------------------------------------ loop
    def append_log(self, text):
        self.log.config(state="normal")
        self.log.insert("end", text)
        if int(self.log.index("end-1c").split(".")[0]) > 200:
            self.log.delete("1.0", "50.0")
        self.log.see("end")
        self.log.config(state="disabled")

    def read_serial(self):
        if self.ser and self.ser.is_open:
            try:
                n = self.ser.in_waiting
                if n:
                    self.append_log(self.ser.read(n).decode(errors="ignore"))
            except (serial.SerialException, OSError):
                self.append_log("[serial lost]\n")
                self.disconnect()

    def tick(self):
        alpha, theta = self.current_pose()
        self.update_display(alpha, theta)
        if self.armed:
            self.send(f"POSE {alpha:.1f} {theta:.1f}")
        self.read_serial()
        self.root.after(SEND_MS, self.tick)


if __name__ == "__main__":
    root = tk.Tk()
    App(root)
    root.mainloop()
