"""AURORA manual CAN panel. Starts in simulation; live mode requires verified firmware.
Python 3 + Tkinter; python-can only required for live SocketCAN on Jetson.
"""
import argparse
import math
import secrets
import struct
import time
import tkinter as tk
from tkinter import ttk, messagebox

# CAN actuation payload: absolute joint angle [deg], velocity [deg/s], <ff.
AXES = {
    'elbow': ('Bicep / Elbow', 0x240, 0x140, 0x4A0),
    'updown': ('Shoulder up/down', 0x220, 0x120, 0x4A2),
    'leftright': ('Shoulder left/right', 0x221, 0x121, 0x4A3),
    'upper': ('Upper arm rotation', 0x222, 0x122, 0x4A1),
    'wrist': ('Wrist', 0x260, 0x160, None),
    'thumb': ('Thumb', 0x261, 0x162, None),
    'index': ('Index', 0x262, 0x163, None),
    'middle': ('Middle', 0x263, 0x164, None),
    'ring': ('Ring', 0x264, 0x165, None),
    'pinky': ('Pinky', 0x265, 0x166, None),
}

# Logical angle/speed limits from robot_hand_motor_module/main/main.c.
# These servos publish neither position feedback nor STOP acknowledgements.
SERVO_LIMITS = {
    'wrist': (0.0, 140.0, 100.0),
    'thumb': (0.0, 30.0, 40.0),
    'index': (0.0, 85.0, 40.0),
    'middle': (0.0, 90.0, 40.0),
    'ring': (0.0, 50.0, 40.0),
    'pinky': (0.0, 90.0, 120.0),
}
FINGERS_STOP_ID = 0x161
MAX_ABS_TARGET_DEG = 10.0
MAX_STEP_DEG = 5.0
STOP_ACK_TIMEOUT_S = 1.0
STOP_ACK_IDS = {
    0x3A0: 'updown',
    0x3A1: 'leftright',
    0x3A2: 'upper',
    0x3A3: 'elbow',
}
CONFIRMED_STOP_AXES = frozenset(STOP_ACK_IDS.values())


def payload(target, speed):
    if not math.isfinite(target) or not math.isfinite(speed) or not 0 < speed <= 1:
        raise ValueError('Finite target and speed >0 to 1 deg/s required.')
    return struct.pack('<ff', target, speed)


def command_payload(key, target, speed, *, live=False, readings=None, now=None):
    if key in SERVO_LIMITS:
        minimum, maximum, max_speed = SERVO_LIMITS[key]
        if not math.isfinite(target) or not minimum <= target <= maximum:
            raise ValueError(f'{key}: target must be {minimum:g} to {maximum:g} degrees.')
        if not math.isfinite(speed) or not 0 < speed <= max_speed:
            raise ValueError(f'{key}: speed must be >0 to {max_speed:g} deg/s.')
        return struct.pack('<ff', target, speed)
    data = payload(target, speed)
    if abs(target) > MAX_ABS_TARGET_DEG:
        raise ValueError(f'{key}: target must stay within +/-{MAX_ABS_TARGET_DEG:g} degrees of boot zero.')
    if live:
        measured, stamp = (readings or {}).get(key, (math.nan, 0))
        now = time.monotonic() if now is None else now
        if not math.isfinite(measured) or now - stamp > 1.5:
            raise ValueError(f'{key}: missing fresh joint-angle feedback.')
        if abs(target - measured) > MAX_STEP_DEG:
            raise ValueError(f'{key}: target must be within {MAX_STEP_DEG:g} degrees of feedback.')
    return data


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--live', action='store_true')
    p.add_argument('--channel', default='can0')
    p.add_argument('--verified', nargs='+', choices=[*AXES, 'hand'], default=[],
                   help='Tested axes; hand enables all five fingers, wrist is separate.')
    a = p.parse_args()
    if 'hand' in a.verified:
        a.verified.extend(key for key in SERVO_LIMITS if key != 'wrist')
    if a.live and not a.verified:
        p.error('Live mode requires --verified with bench-validated axes.')
    root = tk.Tk()
    root.title('AURORA - Manual CAN Motor Test')
    root.resizable(False, False)
    bus = None
    can = None
    if a.live:
        if not messagebox.askyesno('Bench safety', 'Confirm isolated test bench, encoder-free TEST firmware, unloaded joints, independent power cutoff, and no person attached to the robot.\n\nProceed with live CAN?'):
            root.destroy(); return
        try:
            import can
            bus = can.Bus(interface='socketcan', channel=a.channel, bitrate=1_000_000)
        except Exception as exc:
            messagebox.showerror('CAN unavailable', str(exc)); root.destroy(); return
    ttk.Label(root, text='LIVE CAN - ENCODER-FREE TEST' if bus else 'DEMO - no CAN transmission', font=('TkDefaultFont', 13, 'bold')).grid(row=0, column=0, columnspan=5, pady=12)
    for col, title in enumerate(('Motor', 'Estimated (deg)', 'Target (deg)', 'Speed (deg/s)', 'Stop')):
        ttk.Label(root, text=title).grid(row=1, column=col, padx=8)
    fields, readings = {}, {}
    status = tk.StringVar(value='Arm: boot-relative degrees. Servos: calibrated logical degrees, no feedback. Auto STOP after 7 s.')
    log = tk.Text(root, width=86, height=9, state='disabled')
    active = set()
    pending_stops = {}
    latched_stops = set()
    stop_timer = None
    def write(s):
        log.configure(state='normal'); log.insert('end', s+'\n'); log.see('end'); log.configure(state='disabled')
    def send(ident, data):
        if bus is not None:
            bus.send(can.Message(arbitration_id=ident, data=data, is_extended_id=False), timeout=0.1)
        write(('TX submitted' if bus else 'PREVIEW') + f' 0x{ident:03X}  {data.hex(" ")}')
    def stop(keys):
        failed = []
        for key in keys:
            pending_stops.pop(key, None)
            token = b''
            if bus and key in CONFIRMED_STOP_AXES:
                token = struct.pack('<I', secrets.randbelow(0xFFFFFFFF) + 1)
            try:
                send(AXES[key][2], token)
                active.discard(key)
                if token:
                    pending_stops[key] = (token, time.monotonic() + STOP_ACK_TIMEOUT_S)
                if key == 'elbow' and bus:
                    latched_stops.add(key)
                    write('Elbow STOP latched: restore reference pose, reboot elbow board and restart panel before another elbow test.')
                elif key in SERVO_LIMITS:
                    write(f'{key}: STOP sent without firmware acknowledgement.' if bus else f'{key}: STOP previewed.')
            except Exception as exc:
                failed.append(key); write(f'STOP TX FAILED {key}: {exc}')
        if failed:
            status.set('STOP failed: use physical power cutoff!')
        elif bus:
            status.set('STOP sent. See log for motor confirmations.')
        else:
            status.set('Demo: STOP previewed.')

    def auto_stop():
        nonlocal stop_timer
        stop_timer = None
        if active:
            stop(list(active))
    def stop_all():
        stop(AXES)
        try:
            send(FINGERS_STOP_ID, b'')
        except Exception as exc:
            write(f'FINGER STOP TX FAILED: {exc}')
            status.set('STOP failed: use physical power cutoff!')

    for row, (key, (label, _, _, _)) in enumerate(AXES.items(), 2):
        selected = tk.BooleanVar(value=False)
        current = tk.StringVar(value=('No feedback' if key in SERVO_LIMITS else
                                      '--' if bus else '0.0 (demo)'))
        target = tk.StringVar(value='3.0')
        speed = tk.StringVar(value='25.0' if key in SERVO_LIMITS else '1.0')
        if key in SERVO_LIMITS:
            minimum, maximum, max_speed = SERVO_LIMITS[key]
            label += f' ({minimum:g}..{maximum:g} deg, max {max_speed:g}/s)'
        cb = ttk.Checkbutton(root, text=label, variable=selected)
        cb.grid(row=row, column=0, sticky='w', padx=8, pady=5)
        if bus and key not in a.verified:
            cb.state(['disabled'])
        ttk.Label(root, textvariable=current).grid(row=row, column=1)
        ttk.Entry(root, textvariable=target, width=12).grid(row=row, column=2, padx=8)
        ttk.Entry(root, textvariable=speed, width=12).grid(row=row, column=3, padx=8)
        ttk.Button(root, text='Stop', command=lambda k=key: stop([k])).grid(row=row, column=4, padx=8)
        fields[key] = selected, current, target, speed
    def start():
        nonlocal stop_timer
        if active:
            messagebox.showwarning('Active test', 'Stop the current test before starting another.'); return
        commands = []
        try:
            for key, (sel, _, tgt, vel) in fields.items():
                if not sel.get(): continue
                target, speed = float(tgt.get()), float(vel.get())
                if key in latched_stops:
                    raise ValueError('Elbow STOP is latched. Restore reference pose, reboot elbow board and restart panel.')
                if bus:
                    if key not in a.verified: raise ValueError(f'{key}: not verified.')
                data = command_payload(key, target, speed, live=bus is not None, readings=readings)
                commands.append((key, data))
            if not commands: raise ValueError('Select at least one motor.')
        except ValueError as exc:
            messagebox.showerror('Invalid test', str(exc)); return
        try:
            for key, data in commands:
                pending_stops.pop(key, None)
                active.add(key)
                send(AXES[key][1], data)
        except Exception as exc:
            write(f'TX failed: {exc}'); stop(list(active)); return
        status.set('Commands submitted (motion not confirmed).' if bus else 'Demo: commands previewed.')
        if stop_timer is not None: root.after_cancel(stop_timer)
        stop_timer = root.after(7000, auto_stop)
    def poll():
        if bus:
            try:
                for _ in range(100):
                    msg = bus.recv(timeout=0)
                    if msg is None: break
                    if msg.is_extended_id or msg.is_remote_frame or msg.is_error_frame or len(msg.data)!=4: continue
                    ack_axis = STOP_ACK_IDS.get(msg.arbitration_id)
                    if ack_axis is not None:
                        pending = pending_stops.get(ack_axis)
                        if pending and msg.data == pending[0]:
                            del pending_stops[ack_axis]
                            write(f'STOP confirmed: {AXES[ack_axis][0]} (0x{msg.arbitration_id:03X})')
                        continue
                    for key, (_, _, _, report) in AXES.items():
                        if msg.arbitration_id==report:
                            value, = struct.unpack('<f', msg.data)
                            if math.isfinite(value):
                                readings[key] = value, time.monotonic()
                                fields[key][1].set(f'{value:.2f}')
                for key, (_, current, _, _) in fields.items():
                    if key in readings and time.monotonic()-readings[key][1]>1.5:
                        current.set('STALE')
                now = time.monotonic()
                for key, (_, deadline) in list(pending_stops.items()):
                    if now >= deadline:
                        del pending_stops[key]
                        write(f'STOP confirmation timed out: {AXES[key][0]}')
            except Exception as exc:
                write(f'RX error: {exc}'); stop(list(active))
        root.after(100, poll)
    controls_row = len(AXES) + 2
    ttk.Button(root, text='START SELECTED', command=start).grid(row=controls_row, column=0, columnspan=2, sticky='ew', padx=8, pady=8)
    ttk.Button(root, text='STOP ALL', command=stop_all).grid(row=controls_row, column=2, columnspan=3, sticky='ew', padx=8, pady=8)
    ttk.Label(root, textvariable=status, wraplength=700).grid(row=controls_row + 1, column=0, columnspan=5, pady=6)
    log.grid(row=controls_row + 2, column=0, columnspan=5, padx=8, pady=8)
    def close():
        if bus:
            stop_all(); bus.shutdown()
        root.destroy()
    root.protocol('WM_DELETE_WINDOW', close)
    root.after(100, poll)
    root.mainloop()


if __name__ == '__main__':
    main()
