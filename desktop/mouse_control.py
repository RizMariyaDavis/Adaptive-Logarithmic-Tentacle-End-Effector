"""Mouse steering for TentacleController: never arms or changes calibration."""
import math
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox

import serial
from serial.tools import list_ports


class Link(threading.Thread):
    """Own the port; send only the latest target while GUI heartbeat is fresh."""

    def __init__(self, port, events):
        super().__init__(daemon=True)
        self.port_name = port
        self.events = events
        self.lock = threading.Lock()
        self.commands = queue.Queue(maxsize=8)
        self.target = None
        self.heartbeat = 0.0
        self.resume_pending = False
        self.streaming = False
        self.stopping = False
        self.hold_pending = False

    def emit(self, text):
        try:
            self.events.put_nowait(text)
        except queue.Full:
            pass

    def hold(self):
        with self.lock:
            self.target = None
            self.streaming = False
            self.resume_pending = False
            # Worker rechecks this before every POSE write.
            self.hold_pending = True

    def run(self):
        try:
            with serial.Serial(self.port_name, 115200, timeout=0.01,
                               write_timeout=0.1) as connection:
                self.emit('Connected; no automatic arming. Click Take control.')
                pending = bytearray()
                next_send = time.monotonic()
                while not self.stopping:
                    with self.lock:
                        if time.monotonic() - self.heartbeat > 0.25 and (self.streaming or self.resume_pending):
                            self.target = None
                            self.streaming = False
                            self.resume_pending = False
                            self.hold_pending = True
                        if self.hold_pending:
                            self.hold_pending = False
                            connection.write(b'HOLD\n')
                        try:
                            command = self.commands.get_nowait()
                        except queue.Empty:
                            command = None
                        if command == 'RESUME' and not self.resume_pending:
                            command = None
                        if command:
                            connection.write((command + '\n').encode('ascii'))
                        now = time.monotonic()
                        if self.streaming and self.target is not None and now >= next_send:
                            bend, direction = self.target
                            connection.write(f'POSE {bend:.3f} {direction:.3f}\n'.encode('ascii'))
                            next_send = now + 0.05
                    received = connection.read(256)
                    pending.extend(received)
                    if len(pending) > 4096:
                        raise RuntimeError('Oversized serial response')
                    while b'\n' in pending:
                        raw, _, pending = pending.partition(b'\n')
                        text = raw.decode('ascii', errors='replace').strip()
                        if text:
                            self.emit(text)
                        with self.lock:
                            if text.startswith('POSE resumed;') and self.resume_pending:
                                self.resume_pending = False
                                self.streaming = True
                            if text.startswith(('ERR', 'FAULT', 'INHIBIT', 'HOLD ', 'DISARMED')):
                                self.streaming = False
                                self.resume_pending = False
                                self.target = None
                connection.write(b'HOLD\n')
                self.emit('HOLD sent on close; delivery/physical position not confirmed.')
        except Exception as error:
            self.emit(f'LINK ERROR: {error}; stop status unknown; firmware POSE timeout is fallback.')
        finally:
            self.emit('LINK CLOSED')


class MousePad:
    """Tk owns all widgets; the worker owns serial access."""

    def __init__(self, root):
        self.root = root
        root.title('Tentacle mouse steering — commanded, not measured')
        self.events = queue.Queue(maxsize=100)
        self.link = None
        self.dragging = False
        self.ready = False
        self.limit = None
        self.direction = 0.0
        self.port = tk.StringVar()
        self.maximum = tk.StringVar(value='')
        self.simulate = tk.BooleanVar(value=True)
        row = ttk.Frame(root)
        row.pack(fill='x')
        self.ports = ttk.Combobox(row, textvariable=self.port, width=18)
        self.ports.pack(side='left')
        ttk.Button(row, text='Refresh ports', command=self.refresh).pack(side='left')
        ttk.Button(row, text='Connect', command=self.connect).pack(side='left')
        ttk.Button(row, text='Take control (HOLD)', command=self.take_control).pack(side='left')
        ttk.Button(row, text='DISARM', command=self.disarm).pack(side='left')
        ttk.Checkbutton(root, text='Offline simulation (no motion commands)', variable=self.simulate,
                        command=self.release).pack()
        row2 = ttk.Frame(root)
        row2.pack()
        ttk.Label(row2, text='Maximum bend, degrees (established limit only):').pack(side='left')
        ttk.Entry(row2, textvariable=self.maximum, width=10).pack(side='left')
        self.canvas = tk.Canvas(root, width=500, height=500, bg='white')
        self.canvas.pack(fill='both', expand=True)
        self.canvas.bind('<Configure>', self.draw)
        self.canvas.bind('<ButtonPress-1>', self.press)
        self.canvas.bind('<B1-Motion>', self.move)
        root.bind_all('<ButtonRelease-1>', self.release)
        root.bind('<FocusOut>', self.focus_lost)
        self.label = ttk.Label(root, text='Simulation: enter a display range, then drag. Hardware remains disarmed.')
        self.label.pack()
        self.log = tk.Text(root, height=7, width=85, state='disabled')
        self.log.pack(fill='x')
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.refresh()
        self.poll()

    def refresh(self):
        self.ports['values'] = [item.device for item in list_ports.comports()]

    def send(self, command):
        if self.link and self.link.is_alive():
            try:
                self.link.commands.put_nowait(command)
            except queue.Full:
                self.release()
                self.label.config(text='Command queue full; control cancelled')

    def connect(self):
        if self.link and self.link.is_alive():
            return
        self.ready = False
        self.limit = None
        if not self.port.get():
            messagebox.showerror('Port', 'Select the board COM port first.')
            return
        self.link = Link(self.port.get(), self.events)
        self.link.start()

    def take_control(self):
        self.release()
        self.ready = False
        self.limit = None
        self.send('HOLD')
        self.send('STATUS')

    def disarm(self):
        self.release()
        self.ready = False
        self.send('DISARM')

    def geometry(self):
        width, height = self.canvas.winfo_width(), self.canvas.winfo_height()
        return width / 2, height / 2, max(1, min(width, height) / 2 - 40)

    def draw(self, event=None):
        self.canvas.delete('all')
        x, y, radius = self.geometry()
        self.canvas.create_oval(x-radius, y-radius, x+radius, y+radius)
        self.canvas.create_line(x-radius, y, x+radius, y, fill='lightgray')
        self.canvas.create_line(x, y-radius, x, y+radius, fill='lightgray')
        for angle, name in ((0, 'A / 0°'), (120, 'B / 120°'), (240, 'C / 240°')):
            radians = math.radians(angle)
            self.canvas.create_text(x+(radius+20)*math.cos(radians),
                                    y+(radius+20)*math.sin(radians), text=name)
        self.canvas.create_text(x, 15, text='Clockwise viewed tip → base; hold left mouse to steer')

    def press(self, event):
        try:
            maximum = float(self.maximum.get())
            if not math.isfinite(maximum) or maximum <= 0:
                raise ValueError
        except ValueError:
            messagebox.showerror('Range', 'Enter a finite positive bend range. No safe range is assumed.')
            return
        if not self.simulate.get():
            if not self.ready or self.limit is None or maximum > self.limit:
                messagebox.showerror('Not ready', 'Arm in Serial Monitor first, close it, connect here, then Take control. Range must not exceed firmware limit.')
                return
            self.ready = False
            with self.link.lock:
                self.link.resume_pending = True
                self.link.heartbeat = time.monotonic()
            self.send('RESUME')
        self.dragging = True
        self.move(event)

    def move(self, event):
        if not self.dragging:
            return
        try:
            maximum = float(self.maximum.get())
            if not math.isfinite(maximum) or maximum <= 0 or (not self.simulate.get() and maximum > self.limit):
                raise ValueError
        except (ValueError, TypeError):
            self.release()
            return
        x, y, radius = self.geometry()
        dx, dy = event.x-x, event.y-y
        distance = min(math.hypot(dx, dy)/radius, 1.0)
        if distance > 0.03:
            self.direction = math.degrees(math.atan2(dy, dx)) % 360
        bend = max(0.0, (distance-0.03)/0.97)*maximum
        self.label.config(text=f'Modelled target: bend {bend:.2f}°, direction {self.direction:.1f}°')
        if not self.simulate.get() and self.link:
            with self.link.lock:
                self.link.target = (bend, self.direction)

    def release(self, event=None):
        was_dragging = self.dragging
        self.dragging = False
        if self.link:
            self.link.hold()
        if was_dragging and not self.simulate.get():
            self.ready = False
            self.send('STATUS')

    def focus_lost(self, event):
        self.release()

    def poll(self):
        if self.link:
            with self.link.lock:
                self.link.heartbeat = time.monotonic()
        for _ in range(30):
            try:
                text = self.events.get_nowait()
            except queue.Empty:
                break
            if text.startswith('mode='):
                fields = dict(item.split('=', 1) for item in text.split() if '=' in item)
                self.ready = fields.get('mode') == '1' and fields.get('coordinated_ready') == '1' and fields.get('pose_reference') == '1'
            if text.startswith('requested='):
                fields = dict(item.split('=', 1) for item in text.split() if '=' in item)
                try:
                    limit = float(fields['bend_limit'])
                    self.limit = limit if math.isfinite(limit) and limit > 0 else None
                except (KeyError, ValueError):
                    self.limit = None
            if text.startswith(('ERR', 'FAULT', 'INHIBIT', 'HOLD ', 'DISARMED', 'LINK ')):
                self.dragging = False
                self.ready = False
            self.log.config(state='normal')
            self.log.insert('end', text+'\n')
            if int(self.log.index('end-1c').split('.')[0]) > 100:
                self.log.delete('1.0', '20.0')
            self.log.see('end')
            self.log.config(state='disabled')
        self.root.after(25, self.poll)

    def close(self):
        self.release()
        if self.link:
            self.link.stopping = True
            self.link.join(timeout=0.5)
        self.root.destroy()


if __name__ == '__main__':
    window = tk.Tk()
    MousePad(window)
    window.mainloop()
