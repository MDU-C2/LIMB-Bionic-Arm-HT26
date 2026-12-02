"""Guarded one-button LIMB demo: raise shoulder, then make thumbs-up.

Starts in preview mode. Live SocketCAN requires both up/down and hand to have
been physically verified on the test bench.
"""

import argparse
import math
import secrets
import struct
import time
import tkinter as tk
from tkinter import messagebox, ttk

ARM_ACTUATION_ID = 0x220
ARM_STOP_ID = 0x120
ARM_STOP_ACK_ID = 0x3A0
ARM_FEEDBACK_ID = 0x4A2
FINGERS_STOP_ID = 0x161
WRIST_STOP_ID = 0x160
MAX_ABS_TARGET_DEG = 10.0
MAX_STEP_DEG = 5.0
MAX_ARM_SPEED_DPS = 1.0
FEEDBACK_MAX_AGE_S = 1.5
STOP_ACK_TIMEOUT_S = 1.0
OPEN_WAIT_S = 4.2
HAND_SPEED_DPS = 25.0

# name: (actuation CAN ID, min angle, max angle, max speed, thumbs-up angle)
HAND_AXES = {
    'thumb': (0x261, 0.0, 30.0, 40.0, 0.0),
    'index': (0x262, 0.0, 85.0, 40.0, 85.0),
    'middle': (0x263, 0.0, 90.0, 40.0, 90.0),
    'ring': (0x264, 0.0, 50.0, 40.0, 50.0),
    'pinky': (0x265, 0.0, 90.0, 120.0, 90.0),
}


def arm_payload(target, speed):
    """Return the shoulder `<ff` CAN payload after enforcing demo limits."""
    if not math.isfinite(target) or abs(target) > MAX_ABS_TARGET_DEG:
        raise ValueError(f'Arm target must be within +/-{MAX_ABS_TARGET_DEG:g} degrees.')
    if not math.isfinite(speed) or not 0.0 < speed <= MAX_ARM_SPEED_DPS:
        raise ValueError(f'Arm speed must be >0 and <={MAX_ARM_SPEED_DPS:g} deg/s.')
    return struct.pack('<ff', target, speed)


def hand_payload(name, angle, speed):
    """Return a finger `<ff` CAN payload after checking its calibration."""
    if name not in HAND_AXES:
        raise ValueError(f'Unknown hand axis: {name}')
    _, minimum, maximum, max_speed, _ = HAND_AXES[name]
    if not math.isfinite(angle) or not minimum <= angle <= maximum:
        raise ValueError(f'{name} angle must be between {minimum:g} and {maximum:g}.')
    if not math.isfinite(speed) or not 0.0 < speed <= max_speed:
        raise ValueError(f'{name} speed must be >0 and <={max_speed:g} deg/s.')
    return struct.pack('<ff', angle, speed)


def waypoint_targets(start, target, max_step=MAX_STEP_DEG):
    """Split an absolute move into targets no farther than max_step apart."""
    if not all(math.isfinite(value) for value in (start, target, max_step)):
        raise ValueError('Waypoint values must be finite.')
    if max_step <= 0.0:
        raise ValueError('max_step must be positive.')
    points = []
    current = start
    while not math.isclose(current, target, abs_tol=1e-6):
        distance = target - current
        current += math.copysign(min(abs(distance), max_step), distance)
        points.append(current)
    return points


class DemoApp:
    def __init__(self, root, args, bus=None, can_module=None):
        self.root = root
        self.args = args
        self.bus = bus
        self.can = can_module
        self.feedback = None
        self.feedback_time = 0.0
        self.running = False
        self.phase = 'idle'
        self.deadline = 0.0
        self.arrival_time = 0.0
        self.wait_target = None
        self.stable_since = None
        self.waypoints = []
        self.waypoint_index = 0
        self.stop_token = None
        self.preview_angle = 0.0

        root.title('LIMB - Tummen upp demo')
        root.resizable(False, False)
        mode = 'LIVE CAN' if bus else 'PREVIEW - ingen CAN skickas'
        ttk.Label(root, text=mode, font=('TkDefaultFont', 14, 'bold')).grid(
            row=0, column=0, columnspan=4, padx=12, pady=12)
        ttk.Label(
            root,
            text=f'Axelmal: {args.up_target:+g} grader, {args.speed:g} grader/s',
        ).grid(row=1, column=0, columnspan=4, pady=4)
        self.angle_text = tk.StringVar(value='--' if bus else '0.00 (preview)')
        ttk.Label(root, text='Up/down aterkoppling:').grid(row=2, column=0, sticky='e')
        ttk.Label(root, textvariable=self.angle_text).grid(row=2, column=1, sticky='w')
        self.status = tk.StringVar(value='Redo. Hall handen och armen fria.')
        ttk.Label(root, textvariable=self.status, wraplength=620).grid(
            row=3, column=0, columnspan=4, padx=12, pady=8)
        ttk.Button(root, text='STARTA TUMMEN UPP', command=self.start).grid(
            row=4, column=0, padx=8, pady=8, sticky='ew')
        ttk.Button(root, text='ÖPPNA HAND', command=self.open_hand).grid(
            row=4, column=1, padx=8, pady=8, sticky='ew')
        ttk.Button(root, text='TESTA TUMMEN UPP', command=self.test_hand).grid(
            row=4, column=2, padx=8, pady=8, sticky='ew')
        ttk.Button(root, text='STOPP ALLT', command=self.stop_all).grid(
            row=4, column=3, padx=8, pady=8, sticky='ew')
        self.log_box = tk.Text(root, width=88, height=13, state='disabled')
        self.log_box.grid(row=5, column=0, columnspan=4, padx=8, pady=8)
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.after(50, self.tick)

    def log(self, text):
        self.log_box.configure(state='normal')
        self.log_box.insert('end', text + '\n')
        self.log_box.see('end')
        self.log_box.configure(state='disabled')

    def send(self, can_id, data=b''):
        if self.bus is not None:
            message = self.can.Message(
                arbitration_id=can_id, data=data, is_extended_id=False)
            self.bus.send(message, timeout=0.1)
        prefix = 'TX skickad' if self.bus else 'PREVIEW'
        self.log(f'{prefix} 0x{can_id:03X}  {data.hex(" ")}')

    def send_pose(self, thumbs_up):
        pose_name = 'TUMMEN UPP' if thumbs_up else 'OPPEN HAND'
        self.log(f'Pose: {pose_name}')
        for name, (can_id, minimum, _, _, thumbs_up_angle) in HAND_AXES.items():
            angle = thumbs_up_angle if thumbs_up else minimum
            self.send(can_id, hand_payload(name, angle, HAND_SPEED_DPS))

    def fresh_feedback(self):
        return (self.feedback is not None and
                time.monotonic() - self.feedback_time <= FEEDBACK_MAX_AGE_S)

    def start(self):
        if self.running:
            messagebox.showwarning('Demon kor', 'Stoppa pagaende demo forst.')
            return
        if self.bus is not None and set(self.args.verified) != {'updown', 'hand'}:
            messagebox.showerror(
                'Inte verifierat',
                'Hela demon kraver att programmet startas med '
                '--verified updown hand.')
            return
        if self.bus is not None and not self.fresh_feedback():
            messagebox.showerror(
                'Ingen aterkoppling',
                'Ingen farsk 0x4A2-aterkoppling. Starta inte armen.')
            return
        if not messagebox.askyesno(
                'Starta rorelse',
                f'Bekrafta att riktningen ar provad och att {self.args.up_target:+g} '
                'grader lyfter armen. Hall nodstoppet redo.\n\nStarta demon?'):
            return
        try:
            self.running = True
            self.phase = 'opening'
            self.send_pose(False)
            self.deadline = time.monotonic() + OPEN_WAIT_S
            self.status.set('Oppnar handen fore armrorelsen...')
        except Exception as exc:
            self.abort(f'Kunde inte oppna handen: {exc}')

    def open_hand(self):
        if self.running:
            messagebox.showwarning('Demon kor', 'Tryck STOPP ALLT forst.')
            return
        if self.bus is not None and 'hand' not in self.args.verified:
            messagebox.showerror('Inte verifierat', 'Starta med --verified hand.')
            return
        try:
            self.send_pose(False)
            self.status.set('Kommando for oppen hand skickat.')
        except Exception as exc:
            self.status.set(f'Fel: {exc}')

    def test_hand(self):
        if self.running:
            messagebox.showwarning('Demon kor', 'Tryck STOPP ALLT forst.')
            return
        if self.bus is not None and 'hand' not in self.args.verified:
            messagebox.showerror('Inte verifierat', 'Starta med --verified hand.')
            return
        if not messagebox.askyesno(
                'Testa handen',
                'Bekrafta att alla fingrar ar fria och att nodstoppet ar redo.'):
            return
        try:
            self.send_pose(True)
            self.status.set('Handtest: tummen upp skickad, armen rors inte.')
        except Exception as exc:
            self.status.set(f'Fel: {exc}')

    def begin_arm_move(self):
        start = self.feedback if self.bus is not None else self.preview_angle
        if self.bus is not None and not self.fresh_feedback():
            self.abort('Aterkopplingen blev gammal fore armstart.')
            return
        self.waypoints = waypoint_targets(start, self.args.up_target)
        self.waypoint_index = 0
        self.log('Delmal: ' + ', '.join(f'{point:.2f}' for point in self.waypoints))
        self.send_next_waypoint()

    def send_next_waypoint(self):
        if self.waypoint_index >= len(self.waypoints):
            self.request_arm_stop()
            return
        target = self.waypoints[self.waypoint_index]
        current = self.feedback if self.bus is not None else self.preview_angle
        if self.bus is not None and not self.fresh_feedback():
            self.abort('Axelns aterkoppling saknas under rorelsen.')
            return
        if abs(target - current) > MAX_STEP_DEG + 0.05:
            self.abort(f'Delmalet {target:.2f} ar for langt fran {current:.2f}.')
            return
        try:
            self.send(ARM_ACTUATION_ID, arm_payload(target, self.args.speed))
        except Exception as exc:
            self.abort(f'Kunde inte skicka axelkommandot: {exc}')
            return
        travel_time = abs(target - current) / self.args.speed
        self.wait_target = target
        self.stable_since = None
        self.arrival_time = time.monotonic() + travel_time
        self.deadline = self.arrival_time + 2.5
        self.phase = 'arm_move'
        self.status.set(
            f'Lyfter armen: delmal {self.waypoint_index + 1}/{len(self.waypoints)} '
            f'= {target:.2f} grader')

    def request_arm_stop(self):
        self.stop_token = struct.pack('<I', secrets.randbelow(0xFFFFFFFF) + 1)
        try:
            self.send(ARM_STOP_ID, self.stop_token)
        except Exception as exc:
            self.abort(f'AXEL-STOPP MISSLYCKADES: {exc}. BRYT STROMMEN!')
            return
        if self.bus is None:
            self.begin_thumbs_up()
        else:
            self.phase = 'stop_ack'
            self.deadline = time.monotonic() + STOP_ACK_TIMEOUT_S
            self.status.set('Vantar pa bekraftat axelstopp...')

    def begin_thumbs_up(self):
        try:
            self.send_pose(True)
        except Exception as exc:
            self.abort(f'Kunde inte gora tummen upp: {exc}')
            return
        longest_move = max(axis[4] - axis[1] for axis in HAND_AXES.values())
        self.phase = 'gesture'
        self.deadline = time.monotonic() + longest_move / HAND_SPEED_DPS + 0.6
        self.status.set('Axeln ar stoppad. Gor tummen upp...')

    def stop_all(self):
        self.running = False
        self.phase = 'idle'
        errors = []
        token = struct.pack('<I', secrets.randbelow(0xFFFFFFFF) + 1)
        for can_id, data in ((ARM_STOP_ID, token), (FINGERS_STOP_ID, b''),
                             (WRIST_STOP_ID, b'')):
            try:
                self.send(can_id, data)
            except Exception as exc:
                errors.append(str(exc))
        if errors:
            self.status.set('STOPP-fel - anvand fysisk stromavstangning!')
            self.log('STOPP-FEL: ' + '; '.join(errors))
        else:
            self.status.set('Alla STOPP-kommandon skickade.')

    def abort(self, reason):
        self.log('AVBRUTEN: ' + reason)
        self.stop_all()
        self.status.set(reason)
        if self.bus is not None:
            messagebox.showerror('Demo avbruten', reason + '\nKontrollera armen.')

    def poll_can(self):
        if self.bus is None:
            return
        for _ in range(100):
            message = self.bus.recv(timeout=0)
            if message is None:
                break
            if message.is_extended_id or message.is_remote_frame or message.is_error_frame:
                continue
            if message.arbitration_id == ARM_FEEDBACK_ID and len(message.data) == 4:
                value, = struct.unpack('<f', message.data)
                if math.isfinite(value):
                    self.feedback = value
                    self.feedback_time = time.monotonic()
                    self.angle_text.set(f'{value:.2f}')
            elif (message.arbitration_id == ARM_STOP_ACK_ID and
                  self.phase == 'stop_ack' and message.data == self.stop_token):
                self.log('Axel-STOPP bekraftad pa 0x3A0.')
                self.begin_thumbs_up()

    def tick(self):
        try:
            self.poll_can()
            now = time.monotonic()
            if self.bus is not None and self.feedback is not None:
                if not self.fresh_feedback():
                    self.angle_text.set('GAMMAL')
            if self.running and self.phase == 'opening' and now >= self.deadline:
                self.begin_arm_move()
            elif self.running and self.phase == 'arm_move':
                if now >= self.deadline:
                    self.abort('Timeout innan axeln nadde delmalet.')
                elif self.bus is None and now >= self.arrival_time:
                    self.preview_angle = self.wait_target
                    self.angle_text.set(f'{self.preview_angle:.2f} (preview)')
                    self.waypoint_index += 1
                    self.send_next_waypoint()
                elif self.bus is not None:
                    if not self.fresh_feedback():
                        self.abort('Farsk axelaterkoppling forsvann.')
                    elif abs(self.feedback - self.wait_target) <= 0.15:
                        if self.stable_since is None:
                            self.stable_since = now
                        elif now - self.stable_since >= 0.25:
                            self.waypoint_index += 1
                            self.send_next_waypoint()
                    else:
                        self.stable_since = None
            elif self.running and self.phase == 'stop_ack' and now >= self.deadline:
                self.abort('Ingen STOPP-bekraftelse fran axeln. BRYT STROMMEN!')
            elif self.running and self.phase == 'gesture' and now >= self.deadline:
                self.running = False
                self.phase = 'idle'
                self.status.set('DEMO KLAR: armen ar uppe och visar tummen upp.')
                self.log('DEMO KLAR')
        except Exception as exc:
            self.abort(f'Ovantat fel: {exc}')
        finally:
            self.root.after(50, self.tick)

    def close(self):
        if self.bus is not None:
            self.stop_all()
            self.bus.shutdown()
        self.root.destroy()


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--live', action='store_true', help='Send on SocketCAN.')
    parser.add_argument('--channel', default='can0')
    parser.add_argument('--verified', nargs='+', choices=['updown', 'hand'], default=[])
    parser.add_argument('--up-target', type=float, default=10.0)
    parser.add_argument('--speed', type=float, default=1.0)
    args = parser.parse_args()
    try:
        arm_payload(args.up_target, args.speed)
    except ValueError as exc:
        parser.error(str(exc))
    if args.live and not args.verified:
        parser.error('Live mode requires --verified hand and/or updown.')
    return args


def main():
    args = parse_args()
    root = tk.Tk()
    bus = None
    can_module = None
    if args.live:
        if not messagebox.askyesno(
                'Banksakerhet',
                'Bekrafta: obelastad arm, ingen person fastsatt, provad riktning, '
                'fungerande CAN och ett oberoende fysiskt nodstopp.\n\nFortsatt live?'):
            root.destroy()
            return
        try:
            import can as can_module
            bus = can_module.Bus(
                interface='socketcan', channel=args.channel, bitrate=1_000_000)
        except Exception as exc:
            messagebox.showerror('CAN ar inte tillganglig', str(exc))
            root.destroy()
            return
    DemoApp(root, args, bus, can_module)
    root.mainloop()


if __name__ == '__main__':
    main()
