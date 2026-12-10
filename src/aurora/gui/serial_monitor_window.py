# Majd, Christian
"""Live ESP32 USB output, shown independently of Activity."""

import re
import tkinter as tk
from tkinter import ttk

from aurora.gui.project_support import CONSOLE


CONNECTED = re.compile(r"^(?:Listening|Reconnected) on (.+) at 115200 baud\.$")


class SerialMonitorWindow:
    def __init__(self, parent, port, toggle, open_log):
        self.window = tk.Toplevel(parent)
        self.window.title("AURORA | ESP32 serial monitor")
        self.window.geometry("760x480")
        self.window.minsize(470, 240)
        self.window.protocol("WM_DELETE_WINDOW", self.window.withdraw)
        self.status = tk.StringVar(self.window, value="Monitor stopped")
        self.follow = tk.BooleanVar(self.window, value=True)
        self.port = tk.StringVar(self.window, value=port)
        self.log_path = None

        pane = ttk.Frame(self.window, padding=10)
        pane.pack(fill="both", expand=True)
        pane.columnconfigure(0, weight=1)
        pane.rowconfigure(2, weight=1)
        ttk.Label(pane, textvariable=self.status).grid(row=0, column=0, sticky="w", pady=(0, 6))
        buttons = ttk.Frame(pane)
        buttons.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(0, 6))
        self.port_box = ttk.Combobox(buttons, textvariable=self.port, width=12)
        self.port_box.pack(side="left", padx=(0, 6))
        self.monitor_button = ttk.Button(buttons, text="Start monitoring", command=toggle)
        self.monitor_button.pack(side="left")
        self.log_button = ttk.Button(
            buttons, text="Open saved log", command=lambda: open_log(self.log_path), state="disabled",
        )
        self.log_button.pack(side="left", padx=6)
        ttk.Button(buttons, text="Clear view", command=self.clear).pack(side="left")
        ttk.Checkbutton(buttons, text="Follow latest", variable=self.follow,
                        command=self._follow_latest).pack(side="left", padx=8)

        self.log = tk.Text(pane, wrap="word", state="disabled", bg=CONSOLE, fg="#d7e0ef",
                           font=("Cascadia Mono", 10), padx=8, pady=6)
        scrollbar = ttk.Scrollbar(pane, orient="vertical", command=self.log.yview)
        self.log.configure(yscrollcommand=scrollbar.set)
        self.log.grid(row=2, column=0, sticky="nsew")
        scrollbar.grid(row=2, column=1, sticky="ns")

    def show(self):
        self.window.deiconify()
        self.window.lift()

    def start(self, port):
        self.status.set(f"Opening {port} at 115200 baud…")
        self.log_path = None
        self.log_button.state(["disabled"])
        self.append(f"\n--- {port} at 115200 baud ---\n")

    def set_process(self, process):
        self.monitor_button.configure(
            text="Stop monitoring" if process else "Start monitoring",
            state="disabled" if process and process.stopping else "normal",
        )
        self.port_box.configure(state="disabled" if process else "normal")
        if process and process.stopping:
            self.status.set("Stopping monitor…")
        if process and process.log_path is not None:
            self.log_path = process.log_path
            self.log_button.state(["!disabled"])

    def finish(self):
        self.status.set("Monitor stopped")
        self.set_process(None)

    def append(self, line):
        at_end = self.log.yview()[1] >= 0.999
        self.log.configure(state="normal")
        self.log.insert("end", line)
        line_count = int(self.log.index("end-1c").split(".")[0])
        if line_count > 5000:
            self.log.delete("1.0", f"{line_count - 4500}.0")
        if at_end and self.follow.get():
            self.log.see("end")
        self.log.configure(state="disabled")

    def clear(self):
        self.log.configure(state="normal")
        self.log.delete("1.0", "end")
        self.log.configure(state="disabled")

    def _follow_latest(self):
        if self.follow.get():
            self.log.see("end")
