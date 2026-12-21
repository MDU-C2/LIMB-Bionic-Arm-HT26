"""Guarded demo: shoulder lift/rotation, elbow, wrist, then thumbs-up.

Shoulder left/right is excluded. The program starts in preview mode. Live
SocketCAN requires the demo axes and hand to have been verified separately.
"""

import argparse
import math
import secrets
import struct
import time
import tkinter as tk
from tkinter import messagebox, ttk

MAX_ABS_TARGET_DEG = 10.0
MAX_STEP_DEG = 5.0
MAX_ARM_SPEED_DPS = 1.0
FEEDBACK_MAX_AGE_S = 1.5
STOP_ACK_TIMEOUT_S = 1.0
OPEN_WAIT_S = 4.2
HAND_SPEED_DPS = 25.0
FINGERS_STOP_ID = 0x161
WRIST_STOP_ID = 0x160
WRIST_ACTUATION_ID = 0x260
DISABLED_ARM_STOP_IDS = (0x121,)

# name: label, actuation ID, STOP ID, feedback ID, STOP-ack ID
ARM_AXES = {
    'updown': ('Axel upp/ner', 0x220, 0x120, 0x4A2, 0x3A0),
    'upper': ('Överarmsrotation', 0x222, 0x122, 0x4A1, 0x3A2),
    'elbow': ('Elbow / bicep', 0x240, 0x140, 0x4A0, 0x3A3),
}

# name: actuation ID, min angle, max angle, max speed, thumbs-up angle
HAND_AXES = {
    'thumb': (0x261, 0.0, 30.0, 40.0, 0.0),
    'index': (0x262, 0.0, 85.0, 40.0, 85.0),
    'middle': (0x263, 0.0, 90.0, 40.0, 90.0),
    'ring': (0x264, 0.0, 50.0, 40.0, 50.0),
    'pinky': (0x265, 0.0, 90.0, 120.0, 90.0),
}

REQUIRED_VERIFICATIONS = frozenset((*ARM_AXES, 'wrist', 'hand'))


def arm_payload(target, speed):
    """Return an arm `<ff` CAN payload after enforcing demo limits."""
    if not math.isfinite(target) or abs(target) > MAX_ABS_TARGET_DEG:
        raise ValueError(
            f'Arm target must be within +/-{MAX_ABS_TARGET_DEG:g} degrees.')
    if not math.isfinite(speed) or not 0.0 < speed <= MAX_ARM_SPEED_DPS:
        raise ValueError(
            f'Arm speed must be >0 and <={MAX_ARM_SPEED_DPS:g} deg/s.')
    return struct.pack('<ff', target, speed)


def hand_payload(name, angle, speed):
    """Return a finger `<ff` CAN payload after checking its calibration."""
    if name not in HAND_AXES:
        raise ValueError(f'Unknown hand axis: {name}')
    _, minimum, maximum, max_speed, _ = HAND_AXES[name]
    if not math.isfinite(angle) or not minimum <= angle <= maximum:
        raise ValueError(
            f'{name} angle must be between {minimum:g} and {maximum:g}.')
    if not math.isfinite(speed) or not 0.0 < speed <= max_speed:
        raise ValueError(
            f'{name} speed must be >0 and <={max_speed:g} deg/s.')
    return struct.pack('<ff', angle, speed)


def wrist_payload(angle, speed):
    """Keep the demo wrist move within 0..10 degrees at arm demo speed."""
    if angle < 0.0:
        raise ValueError('Wrist demo target must be between 0 and 10 degrees.')
    return arm_payload(angle, speed)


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


def build_motion_plan(updown, upper, elbow):
    """Create the high-level one-motor-at-a-time show sequence."""
    targets = {
        'updown': updown,
        'upper': upper,
        'elbow': elbow,
    }
    for target in targets.values():
        arm_payload(target, MAX_ARM_SPEED_DPS)
    return [
        ('updown', [updown]),
        ('upper', [upper, 0.0]),
        ('elbow', [elbow]),
    ]


class DemoApp:
    def __init__(self, root, args, bus=None, can_module=None):
        self.root = root
        self.args = args
        self.bus = bus
        self.can = can_module
        self.feedback = {}
        self.preview_angles = {axis: 0.0 for axis in ARM_AXES}
        self.angle_text = {}
        self.running = False
        self.elbow_stop_latched = False
        # Wrist has no CAN feedback. Track only uninterrupted timed commands.
        self.wrist_position_known = True
        self.phase = 'idle'
        self.deadline = 0.0
        self.arrival_time = 0.0
        self.wait_target = None
        self.stable_since = None
        self.motion_plan = build_motion_plan(
            args.updown_target, args.upper_target, args.elbow_target)
        self.plan_index = 0
        self.current_axis = None
        self.axis_waypoints = []
        self.waypoint_index = 0
        self.stop_axis = None
        self.stop_token = None

        root.title('AURORA - Demo utan axel sida/sida')
        root.resizable(False, False)
        mode = 'LIVE CAN' if bus else 'PREVIEW - ingen CAN skickas'
        ttk.Label(root, text=mode, font=('TkDefaultFont', 14, 'bold')).grid(
            row=0, column=0, columnspan=4, padx=12, pady=12)
        ttk.Label(
            root,
            text='En motor i taget: lyft → rotation → elbow → wrist → tummen upp (utan sida/sida)',
        ).grid(row=1, column=0, columnspan=4, pady=4)

        for row, (axis, config) in enumerate(ARM_AXES.items(), start=2):
            value = tk.StringVar(value='--' if bus else '0.00 (preview)')
            ttk.Label(root, text=config[0] + ':').grid(
                row=row, column=0, sticky='e', padx=6)
            ttk.Label(root, textvariable=value).grid(
                row=row, column=1, sticky='w', padx=6)
            self.angle_text[axis] = value

        self.status = tk.StringVar(
            value='Redo. Wrist startar på logiskt 0° efter kortets omstart; ingen wrist-återkoppling.')
        ttk.Label(root, textvariable=self.status, wraplength=680).grid(
            row=6, column=0, columnspan=4, padx=12, pady=8)
        ttk.Button(root, text='STARTA HELA DEMON', command=self.start).grid(
            row=7, column=0, padx=8, pady=8, sticky='ew')
        ttk.Button(root, text='ÖPPNA HAND', command=self.open_hand).grid(
            row=7, column=1, padx=8, pady=8, sticky='ew')
        ttk.Button(root, text='TESTA TUMMEN UPP', command=self.test_hand).grid(
            row=7, column=2, padx=8, pady=8, sticky='ew')
        ttk.Button(root, text='STOPP ALLT', command=self.stop_all).grid(
            row=7, column=3, padx=8, pady=8, sticky='ew')
        self.log_box = tk.Text(root, width=94, height=14, state='disabled')
        self.log_box.grid(row=8, column=0, columnspan=4, padx=8, pady=8)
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
        pose_name = 'TUMMEN UPP' if thumbs_up else 'ÖPPEN HAND'
        self.log(f'Pose: {pose_name}')
        for name, (can_id, minimum, _, _, thumbs_up_angle) in HAND_AXES.items():
            angle = thumbs_up_angle if thumbs_up else minimum
            self.send(can_id, hand_payload(name, angle, HAND_SPEED_DPS))

    def fresh_feedback(self, axis):
        sample = self.feedback.get(axis)
        return sample is not None and time.monotonic() - sample[1] <= FEEDBACK_MAX_AGE_S

    def all_feedback_fresh(self):
        return all(self.fresh_feedback(axis) for axis in ARM_AXES)

    def start(self):
        if self.running:
            messagebox.showwarning('Demon kör', 'Stoppa pågående demo först.')
            return
        if self.bus is not None and (self.elbow_stop_latched or not self.wrist_position_known):
            messagebox.showerror(
                'Omstart krävs',
                'Återställ armens referensläge, starta om elbow- och handkortet '
                'och starta om programmet före nästa demo.')
            return
        if self.bus is not None and not REQUIRED_VERIFICATIONS.issubset(
                self.args.verified):
            missing = sorted(REQUIRED_VERIFICATIONS - set(self.args.verified))
            messagebox.showerror(
                'Inte verifierat',
                'Verifiera först: ' + ', '.join(missing))
            return
        if self.bus is not None and not self.all_feedback_fresh():
            missing = [axis for axis in ARM_AXES if not self.fresh_feedback(axis)]
            messagebox.showerror(
                'Återkoppling saknas',
                'Ingen färsk uppskattning från: ' + ', '.join(missing))
            return
        target_text = ', '.join(
            f'{axis}={goals[0]:+g}°' for axis, goals in self.motion_plan)
        target_text += f', wrist={self.args.wrist_target:g}° → 0° (utan återkoppling)'
        if not messagebox.askyesno(
                'Starta alla motorer',
                'Bekräfta att demots riktningar är provade, armen är obelastad '
                'och fysisk strömavstängning är redo.\n\n'
                + target_text + '\n\nStarta sekvensen?'):
            return
        try:
            self.running = True
            self.phase = 'opening'
            self.plan_index = 0
            self.send_pose(False)
            self.deadline = time.monotonic() + OPEN_WAIT_S
            self.status.set('Steg 1/6: öppnar handen...')
        except Exception as exc:
            self.abort(f'Kunde inte öppna handen: {exc}')

    def open_hand(self):
        if self.running:
            messagebox.showwarning('Demon kör', 'Tryck STOPP ALLT först.')
            return
        if self.bus is not None and 'hand' not in self.args.verified:
            messagebox.showerror('Inte verifierat', 'Starta med --verified hand.')
            return
        try:
            self.send_pose(False)
            self.status.set('Kommando för öppen hand skickat.')
        except Exception as exc:
            self.status.set(f'Fel: {exc}')

    def test_hand(self):
        if self.running:
            messagebox.showwarning('Demon kör', 'Tryck STOPP ALLT först.')
            return
        if self.bus is not None and 'hand' not in self.args.verified:
            messagebox.showerror('Inte verifierat', 'Starta med --verified hand.')
            return
        if not messagebox.askyesno(
                'Testa handen',
                'Bekräfta att alla fingrar är fria och nödstoppet är redo.'):
            return
        try:
            self.send_pose(True)
            self.status.set('Handtest: tummen upp skickad, armen rör sig inte.')
        except Exception as exc:
            self.status.set(f'Fel: {exc}')

    def begin_next_axis(self):
        if self.plan_index >= len(self.motion_plan):
            self.begin_wrist()
            return
        axis, high_level_targets = self.motion_plan[self.plan_index]
        if self.bus is not None and not self.fresh_feedback(axis):
            self.abort(f'Färsk återkoppling saknas från {axis}.')
            return
        start = (self.feedback[axis][0] if self.bus is not None
                 else self.preview_angles[axis])
        waypoints = []
        current = start
        for target in high_level_targets:
            waypoints.extend(waypoint_targets(current, target))
            current = target
        self.current_axis = axis
        self.axis_waypoints = waypoints
        self.waypoint_index = 0
        self.log(
            f'{ARM_AXES[axis][0]} delmål: ' +
            (', '.join(f'{point:.2f}' for point in waypoints) or 'ingen rörelse'))
        self.send_next_waypoint()

    def send_next_waypoint(self):
        axis = self.current_axis
        if self.waypoint_index >= len(self.axis_waypoints):
            self.request_axis_stop(axis)
            return
        target = self.axis_waypoints[self.waypoint_index]
        if self.bus is not None and not self.fresh_feedback(axis):
            self.abort(f'Återkopplingen från {axis} blev gammal.')
            return
        current = (self.feedback[axis][0] if self.bus is not None
                   else self.preview_angles[axis])
        if abs(target - current) > MAX_STEP_DEG + 0.05:
            self.abort(
                f'{axis}: delmålet {target:.2f} är för långt från {current:.2f}.')
            return
        try:
            self.send(ARM_AXES[axis][1], arm_payload(target, self.args.speed))
        except Exception as exc:
            self.abort(f'Kunde inte skicka {axis}: {exc}')
            return
        travel_time = abs(target - current) / self.args.speed
        self.wait_target = target
        self.stable_since = None
        self.arrival_time = time.monotonic() + travel_time
        self.deadline = self.arrival_time + 2.5
        self.phase = 'arm_move'
        self.status.set(
            f'Steg {self.plan_index + 2}/6: {ARM_AXES[axis][0]} → '
            f'{target:+.2f}°')

    def request_axis_stop(self, axis):
        self.stop_axis = axis
        self.stop_token = struct.pack('<I', secrets.randbelow(0xFFFFFFFF) + 1)
        try:
            self.send(ARM_AXES[axis][2], self.stop_token)
            if axis == 'elbow' and self.bus is not None:
                self.elbow_stop_latched = True
        except Exception as exc:
            self.abort(f'{axis} STOPP MISSLYCKADES: {exc}. BRYT STRÖMMEN!')
            return
        if self.bus is None:
            self.finish_axis_stop()
        else:
            self.phase = 'stop_ack'
            self.deadline = time.monotonic() + STOP_ACK_TIMEOUT_S
            self.status.set(f'Väntar på bekräftat STOPP från {axis}...')

    def finish_axis_stop(self):
        self.log(f'STOPP bekräftat: {self.stop_axis}')
        self.plan_index += 1
        self.current_axis = None
        self.stop_axis = None
        self.stop_token = None
        self.begin_next_axis()

    def begin_wrist(self):
        self.wrist_targets = [self.args.wrist_target, 0.0]
        self.wrist_angle = 0.0
        self.send_next_wrist_target()

    def send_next_wrist_target(self):
        if not self.wrist_targets:
            self.send(WRIST_STOP_ID)
            self.wrist_position_known = True
            self.begin_thumbs_up()
            return
        target = self.wrist_targets.pop(0)
        self.wrist_position_known = False
        self.send(WRIST_ACTUATION_ID, wrist_payload(target, self.args.speed))
        self.phase = 'wrist_move'
        self.deadline = time.monotonic() + abs(target - self.wrist_angle) / self.args.speed + 0.6
        self.wrist_angle = target
        self.status.set(f'Steg 5/6: wrist → {target:g}° (tidsstyrt, ingen återkoppling).')
        self.log('Wrist: väntar beräknad rörelsetid; fysisk position bekräftas inte.')

    def begin_thumbs_up(self):
        try:
            self.send_pose(True)
        except Exception as exc:
            self.abort(f'Kunde inte göra tummen upp: {exc}')
            return
        longest_move = max(axis[4] - axis[1] for axis in HAND_AXES.values())
        self.phase = 'gesture'
        self.deadline = time.monotonic() + longest_move / HAND_SPEED_DPS + 0.6
        self.status.set('Steg 6/6: alla armmotorer stoppade, gör tummen upp...')

    def stop_all(self):
        self.running = False
        self.phase = 'idle'
        errors = []
        for axis, config in ARM_AXES.items():
            token = struct.pack('<I', secrets.randbelow(0xFFFFFFFF) + 1)
            try:
                self.send(config[2], token)
                if axis == 'elbow' and self.bus is not None:
                    self.elbow_stop_latched = True
            except Exception as exc:
                errors.append(f'{axis}: {exc}')
        for can_id in (*DISABLED_ARM_STOP_IDS, FINGERS_STOP_ID, WRIST_STOP_ID):
            try:
                self.send(can_id)
            except Exception as exc:
                errors.append(str(exc))
        if errors:
            self.status.set('STOPP-fel - använd fysisk strömavstängning!')
            self.log('STOPP-FEL: ' + '; '.join(errors))
        else:
            self.status.set('STOPP skickat till alla motorer.')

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
            if (message.is_extended_id or message.is_remote_frame or
                    message.is_error_frame):
                continue
            for axis, config in ARM_AXES.items():
                if message.arbitration_id == config[3] and len(message.data) == 4:
                    value, = struct.unpack('<f', message.data)
                    if math.isfinite(value):
                        self.feedback[axis] = (value, time.monotonic())
                        self.angle_text[axis].set(f'{value:.2f}')
                    break
                if (message.arbitration_id == config[4] and
                        self.phase == 'stop_ack' and axis == self.stop_axis and
                        message.data == self.stop_token):
                    self.finish_axis_stop()
                    break

    def tick(self):
        try:
            self.poll_can()
            now = time.monotonic()
            if self.bus is not None:
                for axis in ARM_AXES:
                    if axis in self.feedback and not self.fresh_feedback(axis):
                        self.angle_text[axis].set('GAMMAL')
            if self.running and self.phase == 'opening' and now >= self.deadline:
                self.begin_next_axis()
            elif self.running and self.phase == 'arm_move':
                axis = self.current_axis
                if now >= self.deadline:
                    self.abort(f'{axis}: timeout innan delmålet nåddes.')
                elif self.bus is None and now >= self.arrival_time:
                    self.preview_angles[axis] = self.wait_target
                    self.angle_text[axis].set(
                        f'{self.preview_angles[axis]:.2f} (preview)')
                    self.waypoint_index += 1
                    self.send_next_waypoint()
                elif self.bus is not None:
                    if not self.fresh_feedback(axis):
                        self.abort(f'Färsk återkoppling försvann från {axis}.')
                    elif abs(self.feedback[axis][0] - self.wait_target) <= 0.15:
                        if self.stable_since is None:
                            self.stable_since = now
                        elif now - self.stable_since >= 0.25:
                            self.waypoint_index += 1
                            self.send_next_waypoint()
                    else:
                        self.stable_since = None
            elif self.running and self.phase == 'stop_ack' and now >= self.deadline:
                self.abort(
                    f'Inget STOPP-kvitto från {self.stop_axis}. BRYT STRÖMMEN!')
            elif self.running and self.phase == 'wrist_move' and now >= self.deadline:
                self.send_next_wrist_target()
            elif self.running and self.phase == 'gesture' and now >= self.deadline:
                self.running = False
                self.phase = 'idle'
                self.status.set('DEMO KLAR: lyft, rotation, elbow, wrist och tummen upp. Sida/sida utesluten.')
                self.log('DEMO KLAR')
        except Exception as exc:
            self.abort(f'Oväntat fel: {exc}')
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
    parser.add_argument(
        '--verified', nargs='+', choices=[*ARM_AXES, 'wrist', 'hand'], default=[])
    parser.add_argument('--updown-target', type=float, default=10.0)
    parser.add_argument('--wrist-target', type=float, default=3.0)
    parser.add_argument('--upper-target', type=float, default=3.0)
    parser.add_argument('--elbow-target', type=float, default=5.0)
    parser.add_argument('--speed', type=float, default=1.0)
    args = parser.parse_args()
    try:
        build_motion_plan(
            args.updown_target, args.upper_target, args.elbow_target)
        wrist_payload(args.wrist_target, args.speed)
        arm_payload(0.0, args.speed)
    except ValueError as exc:
        parser.error(str(exc))
    if args.live and not args.verified:
        parser.error('Live mode requires --verified with tested axes/hand.')
    return args


def main():
    args = parse_args()
    root = tk.Tk()
    bus = None
    can_module = None
    if args.live:
        if not messagebox.askyesno(
                'Banksäkerhet',
                'Bekräfta: encoderfri testfirmware, obelastad arm, ingen person '
                'fastsatt, demots riktningar provade och ett oberoende fysiskt '
                'nödstopp.\n\nFortsätt live?'):
            root.destroy()
            return
        try:
            import can as can_module
            bus = can_module.Bus(
                interface='socketcan', channel=args.channel, bitrate=1_000_000)
        except Exception as exc:
            messagebox.showerror('CAN är inte tillgänglig', str(exc))
            root.destroy()
            return
    DemoApp(root, args, bus, can_module)
    root.mainloop()


if __name__ == '__main__':
    main()
