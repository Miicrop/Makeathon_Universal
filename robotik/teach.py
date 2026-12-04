"""Teach-GUI: Roboter verbinden, joggen, Posen speichern/anfahren/glätten.

Start: mit ▶ in VS Code (oder: ..\.venv\Scripts\python teach.py)
"""
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

import config
from ur import Robot, StopRequested, poses
from ur.robot import fmt

JOINT_NAMES = ["Basis", "Schulter", "Ellbogen", "Handg. 1", "Handg. 2", "Handg. 3"]
TCP_NAMES = ["X mm", "Y mm", "Z mm", "Roll °", "Pitch °", "Yaw °"]


class QueueWriter:
    """Leitet print()-Ausgaben ins Log-Fenster (und weiter ins Terminal)."""

    def __init__(self, q, original):
        self.q, self.original = q, original

    def write(self, text):
        self.q.put(text)
        if self.original:
            self.original.write(text)

    def flush(self):
        if self.original:
            self.original.flush()


class TeachApp:
    def __init__(self, root):
        self.root = root
        self.robot = None
        self.busy = False
        self.log_q = queue.Queue()
        self.ui_q = queue.Queue()  # Aufgaben, die im GUI-Thread laufen müssen
        sys.stdout = QueueWriter(self.log_q, sys.__stdout__)
        sys.stderr = QueueWriter(self.log_q, sys.__stderr__)

        root.title("UR Teach")
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        self._build()
        self.refresh_pose_list()
        self._tick()

    # ------------------------------------------------------------------ Layout
    def _build(self):
        pad = {"padx": 4, "pady": 2}

        # Verbindung
        top = ttk.Frame(self.root, padding=6)
        top.grid(row=0, column=0, columnspan=2, sticky="ew")
        ttk.Label(top, text="Ziel:").pack(side="left")
        self.target = tk.StringVar(value=config.TARGET)
        ttk.Combobox(top, textvariable=self.target, values=["sim", "real"], width=6,
                     state="readonly").pack(side="left", **pad)
        ttk.Button(top, text="Verbinden", command=self.connect).pack(side="left", **pad)
        ttk.Button(top, text="Trennen", command=self.disconnect).pack(side="left", **pad)
        self.status = tk.Label(top, text="nicht verbunden", bg="#ccc", width=24)
        self.status.pack(side="left", padx=10)
        tk.Button(top, text="STOP", bg="#d33", fg="white", font=("Segoe UI", 11, "bold"),
                  width=10, command=self.stop).pack(side="right")

        left = ttk.Frame(self.root, padding=6)
        left.grid(row=1, column=0, sticky="n")
        right = ttk.Frame(self.root, padding=6)
        right.grid(row=1, column=1, sticky="n")

        # Aktuelle Position
        live = ttk.LabelFrame(left, text="Aktuelle Position", padding=6)
        live.pack(fill="x")
        self.live_j, self.live_t = [], []
        for i in range(6):
            ttk.Label(live, text=JOINT_NAMES[i]).grid(row=i, column=0, sticky="w")
            self.live_j.append(ttk.Label(live, text="-", width=8, anchor="e"))
            self.live_j[i].grid(row=i, column=1)
            ttk.Label(live, text=TCP_NAMES[i]).grid(row=i, column=2, sticky="w", padx=(16, 0))
            self.live_t.append(ttk.Label(live, text="-", width=8, anchor="e"))
            self.live_t[i].grid(row=i, column=3)

        # Joggen
        jog = ttk.LabelFrame(left, text="Joggen", padding=6)
        jog.pack(fill="x", pady=6)
        ttk.Label(jog, text="Schritt (mm / °):").grid(row=0, column=0, columnspan=2, sticky="w")
        self.step = tk.StringVar(value="10")
        ttk.Combobox(jog, textvariable=self.step, values=["1", "5", "10", "50"], width=5,
                     state="readonly").grid(row=0, column=2)
        for i, axis in enumerate("XYZ"):
            ttk.Button(jog, text=f"{axis} −", width=5,
                       command=lambda a=axis: self.jog_lin(a, -1)).grid(row=1 + i, column=0, **pad)
            ttk.Button(jog, text=f"{axis} +", width=5,
                       command=lambda a=axis: self.jog_lin(a, +1)).grid(row=1 + i, column=1, **pad)
        for i in range(6):
            ttk.Label(jog, text=JOINT_NAMES[i]).grid(row=1 + i, column=2, sticky="e", padx=(12, 2))
            ttk.Button(jog, text="−", width=3,
                       command=lambda j=i: self.jog_joint(j, -1)).grid(row=1 + i, column=3)
            ttk.Button(jog, text="+", width=3,
                       command=lambda j=i: self.jog_joint(j, +1)).grid(row=1 + i, column=4)

        # Werkzeuge
        tools = ttk.LabelFrame(left, text="Roboter", padding=6)
        tools.pack(fill="x")
        self.free_on = False
        self.free_btn = ttk.Button(tools, text="Freedrive AN", command=self.toggle_freedrive)
        self.free_btn.grid(row=0, column=0, **pad)
        ttk.Button(tools, text="Greifer auf", command=lambda: self.run(lambda r: r.gripper.open())
                   ).grid(row=0, column=1, **pad)
        ttk.Button(tools, text="Greifer zu", command=lambda: self.run(lambda r: r.gripper.close())
                   ).grid(row=0, column=2, **pad)
        ttk.Label(tools, text="Geschwindigkeit %").grid(row=1, column=0, sticky="w")
        self.speed = tk.IntVar(value=round(config.SPEED_SIM * 100))
        tk.Scale(tools, from_=1, to=100, orient="horizontal", variable=self.speed, length=200,
                 command=self.set_speed).grid(row=1, column=1, columnspan=2)

        # Ein-/Ausgänge des Roboters
        iof = ttk.LabelFrame(left, text="I/O Roboter (Ausgänge anklicken = umschalten)", padding=6)
        iof.pack(fill="x", pady=6)
        self.do_btn, self.to_btn, self.di_lamp, self.ti_lamp = [], [], [], []
        ttk.Label(iof, text="Ausgang").grid(row=0, column=0, sticky="w")
        ttk.Label(iof, text="Eingang").grid(row=1, column=0, sticky="w")
        for i in range(8):
            b = tk.Button(iof, text=str(i), width=2, bg="#ddd", command=lambda p=i: self.toggle_output(p, False))
            b.grid(row=0, column=1 + i, padx=1)
            self.do_btn.append(b)
            lamp = tk.Label(iof, text=str(i), width=2, bg="#ddd", relief="sunken")
            lamp.grid(row=1, column=1 + i, padx=1, pady=2)
            self.di_lamp.append(lamp)
        ttk.Label(iof, text="Tool").grid(row=0, column=9, padx=(8, 2))
        for i in range(2):
            b = tk.Button(iof, text=f"T{i}", width=2, bg="#ddd", command=lambda p=i: self.toggle_output(p, True))
            b.grid(row=0, column=10 + i, padx=1)
            self.to_btn.append(b)
            lamp = tk.Label(iof, text=f"T{i}", width=2, bg="#ddd", relief="sunken")
            lamp.grid(row=1, column=10 + i, padx=1)
            self.ti_lamp.append(lamp)
        self.ai_label = ttk.Label(iof, text="Analog 0: -   Analog 1: -")
        self.ai_label.grid(row=2, column=0, columnspan=12, sticky="w", pady=(4, 0))

        # Posen
        pf = ttk.LabelFrame(right, text="Posen (poses.json)", padding=6)
        pf.pack(fill="x")
        self.pose_list = tk.Listbox(pf, height=10, width=28, exportselection=False)
        self.pose_list.grid(row=0, column=0, columnspan=3, sticky="ew")
        self.pose_list.bind("<<ListboxSelect>>", lambda e: self.show_selected())
        ttk.Button(pf, text="Move J", command=lambda: self.move_selected("j")).grid(row=1, column=0, **pad)
        ttk.Button(pf, text="Move L", command=lambda: self.move_selected("l")).grid(row=1, column=1, **pad)
        ttk.Button(pf, text="Löschen", command=self.delete_selected).grid(row=1, column=2, **pad)
        ttk.Button(pf, text="Datei neu laden", command=self.refresh_pose_list
                   ).grid(row=2, column=0, columnspan=3, sticky="ew", **pad)

        ttk.Separator(pf).grid(row=3, column=0, columnspan=3, sticky="ew", pady=6)
        ttk.Label(pf, text="Name:").grid(row=4, column=0, sticky="w")
        self.new_name = tk.StringVar()
        ttk.Entry(pf, textvariable=self.new_name, width=18).grid(row=4, column=1, columnspan=2, sticky="ew")
        ttk.Button(pf, text="Aktuelle Position speichern", command=self.save_current
                   ).grid(row=5, column=0, columnspan=3, sticky="ew", **pad)

        # Gelenke bearbeiten
        ef = ttk.LabelFrame(right, text="Gelenke der gewählten Pose bearbeiten (°)", padding=6)
        ef.pack(fill="x", pady=6)
        self.edit = []
        for i in range(6):
            ttk.Label(ef, text=JOINT_NAMES[i]).grid(row=i, column=0, sticky="w")
            v = tk.StringVar()
            ttk.Entry(ef, textvariable=v, width=10).grid(row=i, column=1, **pad)
            self.edit.append(v)
        ttk.Button(ef, text="Auf ganze ° runden", command=self.round_fields).grid(row=0, column=2, **pad)
        ttk.Button(ef, text="Aktuelle einsetzen", command=self.fill_current).grid(row=1, column=2, **pad)
        ttk.Button(ef, text="Speichern + anfahren", command=self.save_edit_and_move
                   ).grid(row=2, column=2, **pad)
        self.tcp_label = ttk.Label(ef, text="tcp: -", foreground="#555")
        self.tcp_label.grid(row=6, column=0, columnspan=3, sticky="w", pady=(4, 0))

        # Log
        self.log = tk.Text(self.root, height=10, width=100, bg="#111", fg="#ddd", font=("Consolas", 9))
        self.log.grid(row=2, column=0, columnspan=2, sticky="ew", padx=6, pady=6)

    # ---------------------------------------------------------- Hintergrund
    def run(self, job, then=None):
        """job(robot) im Hintergrund ausführen, damit die GUI nicht einfriert."""
        if self.robot is None:
            print("Nicht verbunden.")
            return
        if self.busy:
            print("Roboter ist beschäftigt – erst warten oder STOP.")
            return
        self.busy = True

        def worker():
            try:
                job(self.robot)
            except StopRequested:
                print("Gestoppt.")
            except Exception as e:
                print(f"FEHLER: {e}")
            finally:
                self.busy = False
                if then:
                    self.ui_q.put(then)

        threading.Thread(target=worker, daemon=True).start()

    def _tick(self):
        while not self.ui_q.empty():
            self.ui_q.get()()
        while not self.log_q.empty():
            self.log.insert("end", self.log_q.get())
            self.log.see("end")
        if self.robot is not None:
            try:
                for lbl, v in zip(self.live_j, self.robot.joints()):
                    lbl.config(text=f"{v:.1f}")
                for lbl, v in zip(self.live_t, self.robot.pose()):
                    lbl.config(text=f"{v:.1f}")
                self._update_io()
            except Exception:
                pass
        self.root.after(200, self._tick)

    def _update_io(self):
        r = self.robot
        outs, ins = r.rr.getActualDigitalOutputBits(), r.rr.getActualDigitalInputBits()
        on = lambda bits, n: bool(bits >> n & 1)  # noqa: E731
        for i, w in enumerate(self.do_btn):
            w.config(bg="#5c5" if on(outs, i) else "#ddd")
        for i, w in enumerate(self.di_lamp):
            w.config(bg="#fc3" if on(ins, i) else "#ddd")
        for i in range(2):
            self.to_btn[i].config(bg="#5c5" if on(outs, 16 + i) else "#ddd")
            self.ti_lamp[i].config(bg="#fc3" if on(ins, 16 + i) else "#ddd")
        self.ai_label.config(text=f"Analog 0: {r.get_analog_input(0):.2f}   Analog 1: {r.get_analog_input(1):.2f}")

    def toggle_output(self, pin, tool):
        if self.robot is None:
            print("Nicht verbunden.")
            return
        r = self.robot
        if tool:
            new = not r.get_tool_output(pin)
            r.set_tool_output(pin, new)
        else:
            new = not r.get_output(pin)
            r.set_output(pin, new)
        time.sleep(0.05)  # Roboter meldet den neuen Zustand mit kurzer Verzögerung
        print(f"{'Tool-' if tool else ''}Ausgang {pin} -> {'AN' if new else 'AUS'}")

    # ------------------------------------------------------------ Verbindung
    def connect(self):
        if self.robot is not None or self.busy:
            return
        target = self.target.get()
        if target == "real" and not messagebox.askyesno(
                "Echter Roboter", f"Mit dem ECHTEN Roboter ({config.IP_REAL}) verbinden?"):
            return
        self.busy = True
        self.status.config(text="verbinde ...", bg="#ccc")

        def worker():
            try:
                self.robot = Robot(target)
                self.ui_q.put(self._connected)
            except Exception as e:
                print(f"FEHLER beim Verbinden: {e}")
                self.ui_q.put(lambda: self.status.config(text="nicht verbunden", bg="#ccc"))
            finally:
                self.busy = False

        threading.Thread(target=worker, daemon=True).start()

    def _connected(self):
        sim = self.robot.is_sim
        self.status.config(text="SIM verbunden" if sim else "ECHTER ROBOTER verbunden",
                           bg="#7c7" if sim else "#f93")
        self.speed.set(round(self.robot.speed_factor * 100))

    def disconnect(self):
        if self.robot is None:
            return
        self.robot.stop()
        self.robot.disconnect()
        self.robot = None
        self.free_on = False
        self.free_btn.config(text="Freedrive AN")
        self.status.config(text="nicht verbunden", bg="#ccc")
        print("Getrennt.")

    def on_close(self):
        self.disconnect()
        sys.stdout, sys.stderr = sys.__stdout__, sys.__stderr__
        self.root.destroy()

    # ------------------------------------------------------------- Bewegen
    def stop(self):
        if self.robot is not None:
            self.robot.stop()

    def set_speed(self, _=None):
        if self.robot is not None:
            self.robot.speed(self.speed.get() / 100)

    def jog_lin(self, axis, sign):
        d = sign * float(self.step.get())
        self.run(lambda r: r.move_rel(**{f"d{axis.lower()}": d}))

    def jog_joint(self, index, sign):
        d = sign * float(self.step.get())
        self.run(lambda r: r.move_joint(index, d))

    def toggle_freedrive(self):
        if self.robot is None or self.busy:
            return
        self.free_on = not self.free_on
        self.robot.freedrive(self.free_on)
        self.free_btn.config(text="Freedrive AUS" if self.free_on else "Freedrive AN")
        print("Freedrive AN – Arm von Hand führen." if self.free_on else "Freedrive AUS.")

    # --------------------------------------------------------------- Posen
    def selected(self):
        sel = self.pose_list.curselection()
        return self.pose_list.get(sel[0]) if sel else None

    def refresh_pose_list(self, select=None):
        select = select or self.selected()
        self.pose_list.delete(0, "end")
        for name in poses.load():
            self.pose_list.insert("end", name)
            if name == select:
                self.pose_list.selection_set("end")
        self.show_selected()

    def show_selected(self):
        name = self.selected()
        entry = poses.load().get(name, {}) if name else {}
        for v, val in zip(self.edit, entry.get("joints", [""] * 6)):
            v.set(val)
        self.tcp_label.config(text=f"tcp: {fmt(entry['tcp'])}" if "tcp" in entry
                              else "tcp: – (wird beim nächsten Move J ergänzt)")
        if name:
            self.new_name.set(name)

    def move_selected(self, kind):
        name = self.selected()
        if not name:
            return

        def job(r):
            if kind == "l":
                r.move_l(name)
                return
            r.move_j(name)
            if "joints" in poses.get(name):
                r.sync_tcp(name)  # Gelenke sind maßgeblich -> tcp passend dazu speichern

        self.run(job, then=lambda: self.refresh_pose_list(name))

    def save_current(self):
        name = self.new_name.get().strip()
        if self.robot is None or not name:
            print("Verbinden und Namen eingeben.")
            return
        if name in poses.load() and not messagebox.askyesno("Überschreiben", f"'{name}' überschreiben?"):
            return
        e = poses.put(name, self.robot.joints(), self.robot.pose())
        print(f"Gespeichert: {name}  joints={fmt(e['joints'])}")
        self.refresh_pose_list(name)

    def delete_selected(self):
        name = self.selected()
        if name and messagebox.askyesno("Löschen", f"Pose '{name}' löschen?"):
            poses.delete(name)
            self.refresh_pose_list()

    def _fields(self):
        return [float(v.get().replace(",", ".")) for v in self.edit]

    def round_fields(self):
        try:
            for v, x in zip(self.edit, self._fields()):
                v.set(float(round(x)))
        except ValueError:
            print("Ungültige Zahl in den Gelenkfeldern.")

    def fill_current(self):
        if self.robot is not None:
            for v, x in zip(self.edit, poses.rounded(self.robot.joints())):
                v.set(x)

    def save_edit_and_move(self):
        name = self.selected() or self.new_name.get().strip()
        if not name:
            print("Erst eine Pose auswählen oder Namen eingeben.")
            return
        try:
            joints = self._fields()
        except ValueError:
            print("Ungültige Zahl in den Gelenkfeldern.")
            return
        poses.put(name, joints)  # tcp fällt weg, wird nach der Fahrt neu eingetragen
        print(f"Gespeichert: {name}  joints={fmt(poses.rounded(joints))}")
        self.refresh_pose_list(name)

        def job(r):
            r.move_j(name)
            r.sync_tcp(name)

        self.run(job, then=lambda: self.refresh_pose_list(name))


if __name__ == "__main__":
    root = tk.Tk()
    TeachApp(root)
    root.mainloop()
