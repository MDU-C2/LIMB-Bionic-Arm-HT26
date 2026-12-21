# Majd
"""Hand off a confirmed arm reference between two exclusive live bench sessions."""

import json
from dataclasses import dataclass

from aurora.json_utils import write_snapshot
from aurora.robot.can_protocol import AXES, joint_limits
from aurora.robot.joint_memory import memory_path


def home_path(host, channel):
    path = memory_path(host, channel)
    return path.parent / "mug-home" / path.name


def invalidate_home(host, channel):
    # An interrupted attempt must not let playback fall back to boot or an older home.
    write_snapshot(home_path(host, channel), {"confirmed": False})


@dataclass(frozen=True)
class MugHome:
    zeros: dict
    travel: dict
    caps: dict
    proof: dict

    def check_counts(self, memory, now):
        for axis, (count, scale) in self.proof["steps"].items():
            live = memory.samples.get(axis, {})
            if (not 0 <= now - memory.step_stamps.get(axis, -float("inf")) < .65
                    or (live.get("count"), live.get("scale")) != (count, scale)):
                raise ValueError(f"{AXES[axis][0]}: wait for matching STEP counts or repeat manual homing.")


def _parse(data, host, channel):
    try:
        if data["version"] != 1 or (data["host"], data["channel"]) != (host, channel):
            raise ValueError
        tokens, steps, limits = data["tokens"], data["steps"], data["limits"]
        if (not isinstance(tokens, list) or len(tokens) != 2
                or any(type(t) is not int or not 0 < t < 2**24 for t in tokens)
                or not isinstance(steps, dict) or steps.keys() != AXES.keys()):
            raise ValueError
        zeros, travel, caps = {}, {}, {}
        for k in AXES:
            count, scale = steps[k]
            if (type(count) is not int or not -(2**31) <= count < 2**31
                    or type(scale) not in (int, float) or not 0 < scale < float("inf")):
                raise ValueError
            travel[k], caps[k] = joint_limits(k, limits[k]["travel"], limits[k]["speed_limit"])
            zeros[k] = count / scale
            if abs(zeros[k]) > travel[k] or zeros[k] != data["offsets"][k]:
                raise ValueError
        return MugHome(zeros, travel, caps, dict(tokens=tokens, steps=steps))
    except (TypeError, KeyError, ValueError, OverflowError) as exc:
        raise ValueError("Invalid or unfinished mug reference. Repeat manual homing.") from exc


def save_home(host, channel, event, limits):
    data = dict(version=1, host=host, channel=channel, offsets=event["offsets"],
                steps=event.get("steps"), tokens=event.get("tokens"), limits=limits)
    _parse(data, host, channel)
    write_snapshot(home_path(host, channel), data)


def load_home(host, channel):
    try:
        data = json.loads(home_path(host, channel).read_text(encoding="utf-8"))
    except FileNotFoundError:
        return None  # Existing installations with a boot-relative plan.
    except ValueError as exc:
        raise ValueError("Unreadable mug reference. Repeat manual homing.") from exc
    return _parse(data, host, channel)
