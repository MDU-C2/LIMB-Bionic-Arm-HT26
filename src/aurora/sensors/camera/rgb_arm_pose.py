# Majd
"""Locate the orange arm housings and palm in RGB frames."""

from dataclasses import dataclass
from math import atan2, cos, degrees, radians, sin

import numpy as np


POSE_AGE = 0.5
MEASURED_AXES = ("shoulder_y", "elbow_x")


def signed_delta(angle, reference):
    return (angle - reference + 180) % 360 - 180


def rotate(vector, angle):
    angle = radians(angle)
    return np.array(((cos(angle), -sin(angle)), (sin(angle), cos(angle)))) @ vector


def direction(vector):
    return degrees(atan2(vector[1], vector[0]))


@dataclass(frozen=True)
class Link:
    center: np.ndarray
    angle: float
    length: float


def robot_geometry(cv2, image):
    """Find the hanging robot's orange housings, using the palm to locate the wrist."""
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    # Keep the original saturated mask for recordings. Front-lit OAK-D
    # images can wash out the orange, and the elbow bridge varies in width.
    height, width = hsv.shape[:2]
    for lower, scale in (((4, 165, 65), .034), ((1, 105, 55), .030),
                         ((1, 95, 55), .034),
                         ((1, 95, 55), .038), ((2, 115, 55), .027)):
        mask = cv2.inRange(hsv, lower, (22, 255, 255))
        diameter = max(5, round(min(height * scale, width * .048)) | 1)
        result = _housing_geometry(cv2, mask, diameter)
        if result is not None:
            return result
    return None


def _housing_geometry(cv2, mask, diameter):
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (diameter, diameter)))
    count, labels, stats, centers = cv2.connectedComponentsWithStats(mask)
    if count < 4:
        return None
    ranked = sorted(range(1, count), key=lambda index: stats[index, cv2.CC_STAT_AREA], reverse=True)
    # A chair or tabletop can be larger than the robot. Match the upper
    # housing to the elbow end of the forearm instead of assuming largest.
    def near_elbow(component, elbow, length):
        x, y, w, h, _ = stats[component]
        return np.linalg.norm(np.maximum(0, np.abs(elbow - (x + w/2, y + h/2)) - (w/2, h/2))) <= .32 * length

    candidates = []
    for index in ranked[:9]:
        _, _, width, height, area = stats[index]
        if area < 2 * diameter**2 or max(width, height) < 3 * diameter:
            continue
        yy, xx = np.where(labels == index)
        cloud = np.column_stack((xx, yy)) - centers[index]
        moment = cloud.T @ cloud
        heading = atan2(2 * moment[0, 1], moment[0, 0] - moment[1, 1]) / 2
        axis = np.array((cos(heading), sin(heading)))
        orthogonal = np.array((-axis[1], axis[0]))
        axial = cloud @ axis
        length = float(np.ptp(axial))
        if length < 1.35 * np.ptp(cloud @ orthogonal):
            continue
        for palm in ranked[:11]:
            palm_area = stats[palm, cv2.CC_STAT_AREA]
            if palm == index or not 0.09 * area <= palm_area <= 0.55 * area:
                continue
            delta = centers[palm] - centers[index]
            sign = 1 if delta @ axis >= 0 else -1
            distal = axis * sign
            distance = delta @ distal
            lateral = abs(delta @ orthogonal)
            if not 0.72 * length < distance < 1.92 * length or lateral > 0.40 * length:
                continue
            proximal = centers[index] + distal * float((axial * sign).min())
            elbow = proximal - 0.085 * length * distal
            chassis = next((k for k in ranked[:8] if k not in (index, palm)
                            and stats[k, cv2.CC_STAT_AREA] >= area and near_elbow(k, elbow, length)), None)
            if chassis is None:
                continue
            chassis_y, chassis_x = np.where(labels == chassis)
            nearby = np.column_stack((chassis_x, chassis_y)) - elbow
            if np.linalg.norm(nearby, axis=1).min() > .32 * length:
                continue
            # Work from the elbow along the outside edge of the merged shoulder/chassis.
            # Narrow cross sections ignore orange electronics and the broad base plate.
            tangent = np.array((-distal[1], distal[0]))
            lateral_body = (centers[chassis] - elbow) @ tangent
            outward = tangent if lateral_body < 0 else -tangent
            up = nearby @ -distal
            across = nearby @ outward
            slices = []
            for level in np.linspace(.20, 1.04, 7) * length:
                band = across[(abs(up - level) < .055 * length) & (abs(across) < .80 * length)]
                if len(band) >= 8:
                    edge = np.percentile(band, 94)
                    slices.append((level, max(float(band.min()), edge - .56 * length) / 2 + edge / 2))
            if len(slices) < 5:
                continue
            levels, widths = np.array(slices).T
            slope = float(np.dot(levels - levels.mean(), widths - widths.mean()) / np.sum((levels - levels.mean())**2))
            if abs(slope) > 1.25:
                continue
            upstream = -distal + slope * outward
            shoulder = elbow + 1.40 * length * upstream
            palm_cloud_y, palm_cloud_x = np.where(labels == palm)
            palm_cloud = np.column_stack((palm_cloud_x, palm_cloud_y)) - centers[palm]
            wrist = centers[palm] + distal * (np.percentile(palm_cloud @ distal, 8) - .035 * length)
            points = np.array((shoulder, elbow, wrist, centers[palm]))
            if not ((points >= 0) & (points < np.array(mask.shape[::-1]))).all():
                continue
            upper = Link((shoulder + elbow) / 2, direction(elbow - shoulder), np.linalg.norm(elbow - shoulder))
            lower = Link(centers[index], direction(distal), length)
            cost = lateral / length + abs(distance / length - 1.18) + abs(slope) * .15
            candidates.append((cost, [upper, lower], points))
    if not candidates:
        return None
    _, links, points = min(candidates, key=lambda item: item[0])
    return links, points


def closest_orientation(link, expected):
    return min((link.angle, link.angle + 180), key=lambda angle: abs(signed_delta(angle, expected)))


@dataclass(frozen=True)
class ReferenceLink:
    link: Link
    angle: float
    start_offset: np.ndarray
    end_offset: np.ndarray

    def endpoints(self, link, angle):
        turn = signed_delta(angle, self.angle)
        return link.center + rotate(self.start_offset, turn), link.center + rotate(self.end_offset, turn)


class RGBArmPose:
    def __init__(self):
        self.sign = 1
        self.reference = None
        self.reference_links = None
        self.orientation = None
        self.previous = None
        self.points = None
        self.pose = None
        self.stamp = None

    def calibrate(self, links, points, pose):
        if len(points) != 3 or len(links) < 2:
            raise ValueError("Keep both orange links and the palm visible.")
        points = np.asarray(points, dtype=float)
        selected = []
        available = list(links)
        for start, end in zip(points[:-1], points[1:], strict=True):
            vector = end - start
            span = float(np.linalg.norm(vector))
            if span < 30:
                raise ValueError("Move the camera closer or mark each joint centre more precisely.")
            midpoint = (start + end) / 2
            link = min(available, key=lambda item: np.linalg.norm(item.center - midpoint))
            angle = closest_orientation(link, direction(vector))
            if (np.linalg.norm(link.center - midpoint) > 0.35 * span
                    or not 0.35 * span <= link.length <= 1.35 * span
                    or abs(signed_delta(angle, direction(vector))) > 25):
                raise ValueError("Orange links must be visible side-on with a dark gap at the elbow.")
            available = [item for item in available if item is not link]
            selected.append(ReferenceLink(link, angle, start - link.center, end - link.center))
        self.sign = 1 if points[1, 0] >= points[0, 0] else -1
        self.reference = dict(pose)
        self.reference_links = tuple(selected)
        self.orientation = tuple(link.angle for link in selected)
        self.previous = tuple(link.link for link in selected)
        self.points = points
        self.pose = self.stamp = None

    def observe(self, links, stamp):
        if self.reference_links is None or (self.stamp is not None and stamp <= self.stamp):
            return None
        candidates = []
        for reference, previous, heading in zip(self.reference_links, self.previous, self.orientation, strict=True):
            matches = []
            for index, link in enumerate(links):
                ratio = link.length / reference.link.length
                angle = closest_orientation(link, heading)
                travel = np.linalg.norm(link.center - previous.center) / reference.link.length
                turn = abs(signed_delta(angle, heading))
                if 0.68 <= ratio <= 1.30 and travel <= 0.65 and turn <= 40:
                    matches.append((index, link, angle, travel + abs(1 - ratio) + turn / 90))
            candidates.append(matches)
        alternatives = []
        shoulder_limit = max(15, 0.20 * self.reference_links[0].link.length)
        for upper in candidates[0]:
            for lower in candidates[1]:
                if upper[0] == lower[0]:
                    continue
                shoulder, upper_end = self.reference_links[0].endpoints(upper[1], upper[2])
                lower_start, wrist = self.reference_links[1].endpoints(lower[1], lower[2])
                shoulder_error = np.linalg.norm(shoulder - self.points[0])
                gap = np.linalg.norm(upper_end - lower_start)
                if shoulder_error <= shoulder_limit and gap <= shoulder_limit * 1.3:
                    cost = upper[3] + lower[3] + (shoulder_error + gap) / (3 * shoulder_limit)
                    alternatives.append((cost, upper, lower, shoulder, (upper_end + lower_start) / 2, wrist))
        alternatives.sort(key=lambda result: result[0])
        if not alternatives or (len(alternatives) > 1 and alternatives[1][0] - alternatives[0][0] < 0.12):
            return None
        _, upper, lower, shoulder, elbow, wrist = alternatives[0]
        upper_change = signed_delta(upper[2], self.reference_links[0].angle)
        lower_change = signed_delta(lower[2], self.reference_links[1].angle)
        self.pose = {
            "shoulder_y": self.reference["shoulder_y"] + self.sign * upper_change,
            "elbow_x": self.reference["elbow_x"] - self.sign * (lower_change - upper_change),
        }
        self.orientation = upper[2], lower[2]
        self.previous = upper[1], lower[1]
        self.stamp = stamp
        return np.array((shoulder, elbow, wrist))

    def fresh(self, now):
        return self.stamp is not None and 0 <= now - self.stamp < POSE_AGE
