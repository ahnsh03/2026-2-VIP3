#!/usr/bin/env python3
"""Select a right-hand MORAI stall from the SVM BEV and preview or follow its route."""
import argparse
from collections import deque
from dataclasses import dataclass, replace
import math
from pathlib import Path
from queue import Empty, Queue
from threading import Lock, Thread
import time

import cv2
import numpy as np
import yaml

from erp42_parking.controller import StanleyController
from erp42_parking.core import Path as DrivePath, Pose, Vehicle, rotation, slot_footprint_valid, wrap
from erp42_parking.maneuver_search import advance
from erp42_parking.morai26r1 import PedalPI
from erp42_parking.parking_tuning import ParkingTuning, parking_goal_x
from erp42_parking.planner import ParkingPlanner, bezier
from erp42_parking.vision_detector import ParkingDetectorV2

from vip3_parking.state import convert_ego_message
from vip3_perception.coordinates import pixel_to_vehicle, vehicle_to_pixel

ROOT = Path(__file__).resolve().parents[3]
MARGIN = .10
TUNING = ParkingTuning(continuous_same_gear=False)
EFFECTIVE_WHEELBASE_M = 3.56  # From low-speed forward and reverse arcs at 40 degrees in MORAI.
WINDOW = 'VIP3 - MORAI reverse parking'
TRACKING_LIMIT_M = .22
TRACKING_LIMIT_DEG = 16.
TRACKING_GRACE_S = .35
TRACKING_CORRECTION_LIMIT_M = .30
TRACKING_CORRECTION_LIMIT_DEG = 8.
TRACKING_CORRECTION_GRACE_S = 3.
TRACKING_SLOW_SPEED_MPS = .12
TRACKING_HARD_LIMIT_M = .40
TRACKING_HARD_LIMIT_DEG = 28.
HANDOFF_ALONG_M = .07
HANDOFF_LATERAL_M = .10
HANDOFF_HEADING_DEG = 6.
AUTO_RECOVERY_LIMIT = 2
PARK_LONGITUDINAL_M = .18
PARK_LATERAL_M = .10
PARK_HEADING_DEG = 5.
PARK_ENTRANCE_CLEARANCE_M = .02
IONIQ5_BODY_WIDTH_M = 1.892
IONIQ5_BODY_X_M = (-.790, 3.845)
# The top-view artwork places the mirrors 2.04–2.20 m ahead of the rear axle.
# Cover the wider interval to account for artwork alignment and mirror depth.
IONIQ5_MIRROR_SPAN_M = (1.80, 2.40)


class Bev:
    def __init__(self, size, extent, center, depth):
        self.size, self.extent, self.center = size, extent, center
        scale = extent / size
        upper = (size - 1) * scale / 2
        self.H_image_to_vehicle = np.array([[0, -scale, center + upper],
                                            [-scale, 0, upper], [0, 0, 1.]])
        # The BEV can rotate with the car during a maneuver. Pair by relative
        # line angles, then check which side of the car the mouth is on.
        self.detector = ParkingDetectorV2(self, 'bev', known_depth=depth,
                                          exclusion_polygons=[], allow_entrance=True)

    def rectify(self, image):
        return image

    def ground(self, uv):
        return np.column_stack(pixel_to_vehicle(
            uv[:, 1], uv[:, 0], self.size, self.extent, self.center))

    def pixel(self, x, y):
        row, col = vehicle_to_pixel(x, y, self.size, self.extent, self.center)
        return np.column_stack((col, row)).round().astype(np.int32)

    def detect(self, image, stamp):
        slots, details = self.detector.detect(image, stamp)
        # Require paint across the mouth as corroboration for partly cropped stalls.
        # Test slightly around the ends because Hough fits the edges of each stripe.
        confirmed = []
        paint = details.get('mask')
        if paint is None:
            return confirmed
        for slot in slots:
            mouth = slot.pose
            if mouth.x * math.cos(mouth.yaw) + mouth.y * math.sin(mouth.yaw) < .20:
                continue
            along = np.linspace(-.43, .43, 25) * slot.width
            offsets = np.linspace(-.16, .20, 13)
            x = mouth.x + np.cos(mouth.yaw) * offsets[:, None] - np.sin(mouth.yaw) * along
            y = mouth.y + np.sin(mouth.yaw) * offsets[:, None] + np.cos(mouth.yaw) * along
            px = self.pixel(x.ravel(), y.ravel())
            support = cv2.remap(paint, px[:, 0:1].astype(np.float32),
                                px[:, 1:2].astype(np.float32), cv2.INTER_NEAREST)
            # The clean BEV masks the car. Require paint on the visible mouth
            # rather than counting the masked part as missing paint.
            rear, front = IONIQ5_BODY_X_M
            visible = ~((x >= rear) & (x <= front) & (abs(y) <= IONIQ5_BODY_WIDTH_M/2))
            hits = ((support.reshape(x.shape) > 0) & visible).sum(axis=1)
            confirmed_rows = (hits >= 3) & (hits >= .35*visible.sum(axis=1))
            if np.count_nonzero(confirmed_rows) >= 2:
                confirmed.append(slot)
        return confirmed


@dataclass
class Route:
    slot: object
    frame: Pose
    anchor: object
    paths: tuple


@dataclass
class InterruptedRoute:
    route: Route
    segment: int
    waypoint: int


def envelope_clearance(pose, vehicle, slot, aisle):
    """Signed distance to the nearest slot or aisle wall for the body and mirrors."""
    body = (-vehicle.rear_extent, vehicle.front_extent, min(vehicle.width, IONIQ5_BODY_WIDTH_M))
    mirrors = (*IONIQ5_MIRROR_SPAN_M, vehicle.width)
    frame_rotation = rotation(pose.yaw)
    clearance = math.inf
    for rear, front, width in (body, mirrors):
        half = width / 2
        poly = np.array([[rear, -half], [front, -half], [front, half], [rear, half]])
        poly = poly @ frame_rotation.T + pose.xy
        x, y = poly.T
        clearance = min(clearance, x.min()+aisle, slot.depth-x.max())
        active_y = list(y[x >= 0])
        for a, b in zip(poly, np.roll(poly, -1, axis=0)):
            if (a[0] < 0) != (b[0] < 0):
                active_y.append(a[1] - a[0]*(b[1]-a[1])/(b[0]-a[0]))
        if active_y:
            clearance = min(clearance, slot.width/2-max(map(abs, active_y)))
    return float(clearance)


def reverse_into_slot(current, slot, vehicle, aisle):
    """Finish a nearly aligned insertion when the full-length mirror box rejects the start."""
    if abs(wrap(current.yaw-math.pi)) > math.radians(15):
        raise ValueError('vehicle is not aligned for a short reverse entry')
    goal = np.array([parking_goal_x(vehicle, slot.depth, MARGIN, TUNING), 0.])
    span = goal[0]-current.x
    if span <= .15:
        raise ValueError('insufficient distance to align within the slot')
    reverse = -np.array([math.cos(current.yaw), math.sin(current.yaw)])
    for a, b in ((.18, .18), (.23, .23), (.13, .27), (.27, .13)):
        lead = reverse * (a*span)
        tail = np.array([b*span, 0.])
        points = bezier(np.array([current.xy, current.xy+lead, current.xy+2*lead,
                                  goal-2*tail, goal-tail, goal]))
        if points is None or np.any(np.diff(points[:, 0]) <= 0):
            continue
        steer = np.arctan(vehicle.wheelbase*points[:, 3])
        spacing = np.linalg.norm(np.diff(points[:, :2], axis=0), axis=1)
        if np.max(abs(steer)) > vehicle.max_steer or min(spacing) < 1e-5:
            continue
        speed = min(.12, .8*vehicle.max_steer_rate/max(np.max(abs(np.diff(steer))/spacing), 1e-6))
        if speed < .06:
            continue
        clearance = [envelope_clearance(Pose(*point[:3]), vehicle, slot, aisle) for point in points]
        start_margin = min(MARGIN, clearance[0])
        if min(clearance) >= .02 and all(value >= start_margin-1e-5 for value in clearance):
            return (DrivePath(points, -1, speed),)
    raise ValueError('no aligned reverse path with adequate body and mirror clearance')


def recover_entry(current, slot, vehicle, aisle):
    try:
        return reverse_into_slot(current, slot, vehicle, aisle)
    except ValueError:
        pass
    start = current.x, current.y, current.yaw
    # Pull forward within the checked aisle so the car can re-enter centered.
    for distance in np.arange(.35, 3.01, .15):
        steps = np.linspace(0., distance, int(math.ceil(distance/.03))+1)
        for steer in (0, 10, -10, 20, -20, 30, -30, 40, -40):
            angle = math.radians(steer)
            if abs(angle) > vehicle.max_steer:
                continue
            curvature = math.tan(angle)/vehicle.wheelbase
            poses = [Pose(*advance(start, step, curvature)) for step in steps]
            if any(envelope_clearance(p, vehicle, slot, aisle) < .02 for p in poses):
                continue
            try:
                reverse = reverse_into_slot(poses[-1], slot, vehicle, aisle)
            except ValueError:
                continue
            forward = np.array([[p.x, p.y, p.yaw, curvature] for p in poses])
            return (DrivePath(forward, 1, .12), *reverse)
    raise ValueError('no checked pull-forward and reverse path from the current pose')


def make_route(slot, anchor, vehicle, aisle):
    origin = anchor or Pose(0., 0., 0.)
    frame = origin.compose(slot.pose)
    planner = ParkingPlanner(vehicle, margin=MARGIN, aisle_width=aisle, tuning=TUNING)
    current = frame.inverse().compose(origin)
    if (not slot_footprint_valid(current, vehicle, slot.width, slot.depth, aisle=aisle, margin=MARGIN)
            and envelope_clearance(current, vehicle, slot, aisle) >= .02):
        paths = recover_entry(current, slot, vehicle, aisle)
    else:
        paths = tuple(planner.plan(current, slot.width, slot.depth))
    if paths[-1].direction != -1:
        raise ValueError('planner did not end in reverse')
    return Route(slot, frame, anchor, paths)


def rejoin_route(interruption, anchor, vehicle, aisle):
    """Join a validated remaining segment from the current rear-axle pose."""
    route = interruption.route
    current = route.frame.inverse().compose(anchor)
    slot = replace(route.slot, pose=anchor.inverse().compose(route.frame))
    for i in range(interruption.segment, min(len(route.paths), interruption.segment+2)):
        path = route.paths[i]
        points = path.points
        cursor = interruption.waypoint if i == interruption.segment else 0
        start = min(max(0, cursor-5), len(points)-1)
        near = start + int(np.argmin(np.linalg.norm(points[start:, :2]-current.xy, axis=1)))
        distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(points[near:, :2], axis=0), axis=1))]
        candidates = sorted({min(near+int(np.searchsorted(distance, lead)), len(points)-1)
                             for lead in (.7, 1.0, 1.4, 1.8, 2.3, 2.8)})
        d = path.direction
        t0 = d*np.array([math.cos(current.yaw), math.sin(current.yaw)])
        for j in candidates:
            x, y, yaw, curvature = points[j]
            target = np.array([x, y])
            t1 = d*np.array([math.cos(yaw), math.sin(yaw)])
            gap = target-current.xy
            length = np.linalg.norm(gap)
            if length < .28 or length > 3.2 or gap@t0 <= .10 or gap@t1 <= .10:
                continue
            normal = np.array([-t1[1], t1[0]])
            for scale in (.20, .24, .16):
                a = scale*length
                controls = np.array([current.xy, current.xy+a*t0, current.xy+2*a*t0,
                                     target-2*a*t1+1.25*a*a*d*curvature*normal, target-a*t1, target])
                connector = bezier(controls, n=max(24, int(math.ceil(length/.02))))
                if connector is None:
                    continue
                if d > 0:
                    connector[:, 2] = (connector[:, 2]+2*math.pi)%(2*math.pi)-math.pi
                    connector[:, 3] *= -1
                if np.any(np.diff(connector[:, :2], axis=0)@gap <= 0):
                    continue
                joined = np.vstack((connector, points[j+1:]))
                steering = np.arctan(vehicle.wheelbase*joined[:, 3])
                spacing = np.linalg.norm(np.diff(joined[:, :2], axis=0), axis=1)
                if np.max(abs(steering)) > vehicle.max_steer+1e-6 or min(spacing) < 1e-5:
                    continue
                speed = min(.12, path.speed,
                            .8*vehicle.max_steer_rate/max(np.max(abs(np.diff(steering))/spacing), 1e-6))
                if speed < .05:
                    continue
                if any(envelope_clearance(Pose(*row[:3]), vehicle, slot, aisle) < .02 for row in joined):
                    continue
                return Route(slot, route.frame, anchor, (DrivePath(joined, d, speed), *route.paths[i+1:]))
    raise ValueError('cannot safely rejoin previous path')


def draw(bev, image, slots, route=None, ego=None, message='', recovery_slot=None, saved=False):
    canvas = image.copy()
    for number, slot in enumerate(slots, 1):
        mouth = slot.pose
        d = np.array([math.cos(mouth.yaw), math.sin(mouth.yaw)])
        n = np.array([-d[1], d[0]]) * slot.width / 2
        a, b, label = mouth.xy - n, mouth.xy + n, mouth.xy + d * .28
        points = np.asarray([a, b, label])
        p, q, text = bev.pixel(points[:, 0], points[:, 1])
        cv2.line(canvas, tuple(p), tuple(q), (0, 225, 255), 3, cv2.LINE_AA)
        cv2.putText(canvas, str(number), tuple(text), cv2.FONT_HERSHEY_SIMPLEX, .75,
                    (0, 225, 255), 2, cv2.LINE_AA)
    if route or (ego and recovery_slot):
        slot = route.slot if route else recovery_slot
        mouth = (ego.inverse().compose(route.frame if route else slot.pose)
                 if ego and (not route or route.anchor) else slot.pose)
        half = slot.width/2
        corners = [mouth.compose(Pose(x, y, 0.)) for x, y in
                   ((0., -half), (slot.depth, -half), (slot.depth, half), (0., half))]
        pixels = bev.pixel(np.array([p.x for p in corners]), np.array([p.y for p in corners]))
        cv2.polylines(canvas, [pixels], False, (255, 170, 55), 1, cv2.LINE_AA)
    if route is not None:
        view = ego.inverse().compose(route.frame) if ego and route.anchor else route.slot.pose
        for path in route.paths:
            c, s = math.cos(view.yaw), math.sin(view.yaw)
            x, y = path.points[:, :2].T
            pixels = bev.pixel(view.x + c*x - s*y, view.y + s*x + c*y)
            color = (155, 155, 155) if saved else ((255, 190, 25) if path.direction > 0 else (60, 245, 100))
            cv2.polylines(canvas, [pixels], False, color, 2, cv2.LINE_AA)
    cv2.rectangle(canvas, (0, 0), (bev.size, 49), (24, 24, 24), -1)
    cv2.putText(canvas, 'Click slot / 1-9   S: start   R: replan   X: stop   Q: quit', (8, 18),
                cv2.FONT_HERSHEY_SIMPLEX, .44, (235, 235, 235), 1, cv2.LINE_AA)
    cv2.putText(canvas, message[:75], (8, 40), cv2.FONT_HERSHEY_SIMPLEX, .43,
                (235, 235, 235), 1, cv2.LINE_AA)
    return canvas


def route_clear(route, segment, index, objects, vehicle):
    """Conservative clearance to MORAI object bounding circles along the remaining path."""
    for obj in objects:
        if obj.type == -1:
            continue
        numbers = [obj.position.x, obj.position.y, obj.size.x, obj.size.y]
        if not np.isfinite(numbers).all():
            return False
        point = route.frame.inverse().compose(Pose(*numbers[:2], 0.))
        radius = max(.35, math.hypot(*numbers[2:]) / 2) + .30
        for i, path in enumerate(route.paths[segment:], segment):
            points = path.points[index if i == segment else 0:]
            dx, dy = point.x - points[:, 0], point.y - points[:, 1]
            c, s = np.cos(points[:, 2]), np.sin(points[:, 2])
            x, y = c*dx + s*dy, -s*dx + c*dy
            gap_x = x - np.clip(x, -vehicle.rear_extent, vehicle.front_extent)
            gap_y = y - np.clip(y, -vehicle.width/2, vehicle.width/2)
            if np.any(gap_x**2 + gap_y**2 <= radius**2):
                return False
    return True


class TrackingGuard:
    def __init__(self):
        self.outside_since = None

    def check(self, pose, controller, now):
        path = controller.path
        x, y, yaw, _ = path.points[controller.index]
        heading = wrap(pose.yaw-yaw)
        # Stanley controls the virtual front axle going forward and the rear
        # axle in reverse. With the same waypoint, their lateral difference is
        # the rear-axle cross-track error plus the front-axle heading offset.
        lateral = -math.sin(yaw)*(pose.x-x) + math.cos(yaw)*(pose.y-y)
        if path.direction > 0:
            lateral += controller.vehicle.wheelbase*math.sin(heading)
        lateral, heading_deg = abs(lateral), abs(math.degrees(heading))
        outside = lateral > TRACKING_LIMIT_M or heading_deg > TRACKING_LIMIT_DEG
        if not outside:
            self.outside_since = None
            return lateral, heading_deg, False, False
        if self.outside_since is None:
            self.outside_since = now
        small_lateral_error = lateral <= TRACKING_CORRECTION_LIMIT_M and heading_deg <= TRACKING_CORRECTION_LIMIT_DEG
        grace = TRACKING_CORRECTION_GRACE_S if small_lateral_error else TRACKING_GRACE_S
        stop = (lateral > TRACKING_HARD_LIMIT_M or heading_deg > TRACKING_HARD_LIMIT_DEG
                or now-self.outside_since >= grace)
        return lateral, heading_deg, True, stop


def endpoint_errors(pose, path):
    x, y, yaw, _ = path.points[-1]
    dx, dy = x-pose.x, y-pose.y
    along = path.direction*(math.cos(yaw)*dx + math.sin(yaw)*dy)
    lateral = abs(-math.sin(yaw)*dx + math.cos(yaw)*dy)
    return along, lateral, abs(math.degrees(wrap(pose.yaw-yaw)))


def parking_complete_pose(pose, path, vehicle, clearance):
    along, lateral, heading = endpoint_errors(pose, path)
    # For a front-out parking pose, the front bumper is the part nearest the entrance.
    nose_x = pose.x + vehicle.front_extent*math.cos(pose.yaw)
    front_corner_x = nose_x - IONIQ5_BODY_WIDTH_M/2*abs(math.sin(pose.yaw))
    return (clearance >= 0. and front_corner_x >= PARK_ENTRANCE_CLEARANCE_M
            and abs(along) <= PARK_LONGITUDINAL_M and lateral <= PARK_LATERAL_M
            and heading <= PARK_HEADING_DEG)


def pose_for_bev(history, stamp, received_at):
    """Use camera-time ego pose, with a stationary-only receipt-time fallback."""
    stamps = [sample[1] for sample in history]
    i = int(np.searchsorted(stamps, stamp))
    if i < len(history) and abs(stamps[i]-stamp) < 1e-6:
        return history[i][2]
    if 0 < i < len(history) and stamp-stamps[i-1] <= .12 and stamps[i]-stamp <= .12:
        a, b = history[i-1][2], history[i][2]
        t = (stamp-stamps[i-1])/(stamps[i]-stamps[i-1])
        return Pose(a.x+t*(b.x-a.x), a.y+t*(b.y-a.y), wrap(a.yaw+t*wrap(b.yaw-a.yaw)))
    window = [sample for sample in history if sample[0] >= received_at-.65]
    if not window or window[0][0] > received_at-.50 or window[-1][0] < received_at-.12:
        return None
    pose = window[-1][2]
    if all(sample[3] < .035 and np.linalg.norm(sample[2].xy-pose.xy) <= .025
           and abs(wrap(sample[2].yaw-pose.yaw)) <= math.radians(1.) for sample in window):
        return pose
    return None


class Live:
    def __init__(self, args, vehicle):
        import rospy
        import rosgraph
        from morai_msgs.msg import CollisionData, CtrlCmd, EgoVehicleStatus, ObjectStatusList
        from sensor_msgs.msg import CompressedImage
        from std_msgs.msg import Bool, Int32
        from vip3_msgs.srv import SetGear

        self.ros, self.args, self.vehicle, self.command_type = rospy, args, vehicle, CtrlCmd
        rospy.init_node('vip3_reverse_parking')
        self.master = rosgraph.Master(rospy.get_name())
        keys = ('bev_size', 'extent_m', 'center_x_m')
        self.bev = Bev(*(rospy.get_param('/perception/svm/' + k) for k in keys), args.slot_depth)
        self.image_msg = self.ego_msg = self.object_msg = self.gear_msg = None
        self.morai_ready = None
        self.ego_history = deque(maxlen=180)
        self.ego_lock = Lock()
        self.ego_epoch = self.handled_ego_epoch = 0
        self.collision = False
        self.route = None
        self.recovery_slot = None
        self.interrupted_route = None
        self.parked_slot = None
        self.slots = []
        self.last_stamp = None
        self.message = 'Waiting for SVM image'
        self.plan_result, self.gear_result = Queue(), Queue()
        self.planning = False
        self.phase = 'idle'
        self.controller, self.pedal = StanleyController(vehicle, tuning=TUNING), PedalPI()
        self.tracking_guard = TrackingGuard()
        self.pub = None
        self.start_preflight = -math.inf
        self.stop_until = 0.
        self.recovery_retries = 0
        self.auto_recovery = None
        rospy.Subscriber('/perception/svm/clean_bev/compressed', CompressedImage,
                         self.receive_image, queue_size=1, buff_size=2**22)
        rospy.Subscriber('/Ego_topic', EgoVehicleStatus, self.receive_ego, queue_size=1)
        if args.enable_motion:
            self.pub = rospy.Publisher('/ctrl_cmd', CtrlCmd, queue_size=1)
            self.shift = rospy.ServiceProxy('/vip3_gear/set_gear', SetGear)
            self.subscriptions = [
                rospy.Subscriber('/Object_topic', ObjectStatusList, self.receive_objects, queue_size=1),
                rospy.Subscriber('/CollisionData', CollisionData, self.receive_collision, queue_size=1),
                rospy.Subscriber('/vehicle/gear', Int32, self.receive_gear, queue_size=1),
                rospy.Subscriber('/vehicle/morai_ready', Bool, self.receive_morai_ready, queue_size=1),
            ]

    def receive_image(self, msg):
        self.image_msg = time.monotonic(), msg

    def receive_ego(self, msg):
        ego = convert_ego_message(msg, msg.header.stamp.to_sec())
        if ego.valid:
            offset = self.args.ego_rear_offset
            pose = Pose(ego.x-offset*math.cos(ego.yaw), ego.y-offset*math.sin(ego.yaw), ego.yaw)
            steer = math.radians(msg.front_steer_angle)
            with self.ego_lock:
                previous = self.ego_msg
                if previous is not None:
                    elapsed = ego.stamp - previous[1]
                    if elapsed < -.2 or (0. < elapsed <= .5 and np.linalg.norm(pose.xy-previous[2].xy) > 1.):
                        self.ego_epoch += 1
                        self.ego_history.clear()
                    elif elapsed <= 0.:
                        return
                self.ego_msg = time.monotonic(), ego.stamp, pose, ego.speed, steer
                self.ego_history.append((*self.ego_msg[:3], math.hypot(ego.vx_body, ego.vy_body)))

    def receive_objects(self, msg):
        self.object_msg = time.monotonic(), msg.npc_list + msg.pedestrian_list + msg.obstacle_list

    def receive_collision(self, msg):
        if msg.collision_object or msg.collision_objecta:
            self.collision = True

    def receive_gear(self, msg):
        self.gear_msg = msg.data

    def receive_morai_ready(self, msg):
        self.morai_ready = time.monotonic(), msg.data

    def morai_is_ready(self):
        sample = self.morai_ready
        return sample is not None and sample[1] and time.monotonic()-sample[0] <= 2.5

    def fresh_ego(self):
        sample = self.ego_msg
        return sample if sample and time.monotonic() - sample[0] <= .45 else None

    def choose(self, index):
        if self.phase != 'idle' or self.planning or self.recovery_slot is not None:
            return
        if not 0 <= index < len(self.slots) or time.monotonic() - self.last_display_receipt > .7:
            return
        slot = self.slots[index]
        with self.ego_lock:
            ego = self.fresh_ego()
            history = tuple(self.ego_history)
        anchor = None
        if ego and abs(ego[3]) < .035 and history[-1][3] < .035:
            image_pose = pose_for_bev(history, self.last_stamp, self.last_display_receipt)
            if image_pose is not None:
                anchor = ego[2]
                slot = replace(slot, pose=anchor.inverse().compose(image_pose.compose(slot.pose)))
        if anchor is None and self.args.enable_motion:
            self.route = None
            self.message = ('Stop vehicle and select slot again' if ego and history[-1][3] >= .035 else
                            'Waiting for camera-aligned vehicle pose | select slot again')
            return
        self.auto_recovery = None
        self.recovery_slot = None
        self.parked_slot = None
        self.plan(slot, anchor, f'Planning slot {index + 1}')

    def plan(self, slot, anchor, message, interrupted=None):
        self.route = None
        self.planning = True
        self.message = message
        results = self.plan_result

        def plan():
            try:
                if interrupted is not None:
                    try:
                        results.put((rejoin_route(interrupted, anchor, self.vehicle, self.args.aisle_width), ''))
                        return
                    except ValueError as exc:
                        self.ros.loginfo('Previous path connection unavailable: %s', exc)
                results.put((make_route(slot, anchor, self.vehicle, self.args.aisle_width), ''))
            except (RuntimeError, ValueError) as exc:
                results.put((None, str(exc)))
        Thread(target=plan, daemon=True).start()

    def replan(self):
        if self.phase != 'idle' or self.planning or self.recovery_slot is None:
            return
        ego = self.fresh_ego()
        if not ego or abs(ego[3]) >= .035:
            self.message = 'R: wait for fresh stationary vehicle pose'
            return
        anchor = ego[2]
        slot = replace(self.recovery_slot, pose=anchor.inverse().compose(self.recovery_slot.pose))
        self.plan(slot, anchor, 'Checking remaining path to the same slot', self.interrupted_route)

    def click(self, event, x, y, flags, param):
        if event != cv2.EVENT_LBUTTONDOWN or not self.slots:
            return
        point = self.bev.ground(np.array([[x, y]]))[0]
        for index, slot in enumerate(self.slots):
            relative = slot.pose.inverse().compose(Pose(*point, 0.))
            if -.35 <= relative.x <= slot.depth and abs(relative.y) <= slot.width/2:
                self.choose(index)
                break

    def steering_wire(self, steer):
        return float(np.clip(self.args.steer_sign*steer/self.vehicle.max_steer, -1., 1.))

    def brake(self, steer=0.):
        if self.pub:
            self.pub.publish(self.command_type(longlCmdType=1, brake=1.,
                                                front_steer=self.steering_wire(steer)))

    def stop(self, reason, recoverable=False):
        route = self.route
        if recoverable and route is not None and route.anchor is not None:
            waypoint = self.controller.index if self.phase == 'track' else 0
            self.interrupted_route = InterruptedRoute(route, self.segment, waypoint)
        elif not recoverable:
            self.interrupted_route = None
        self.parked_slot = None
        self.auto_recovery = None
        if self.phase != 'idle':
            self.brake()
            self.stop_until = time.monotonic() + 3.5
            self.ros.logwarn('%s', reason)
        if self.planning:
            self.plan_result = Queue()
            self.planning = False
        self.phase = 'idle'
        self.route = None
        saved = self.interrupted_route
        self.recovery_slot = replace(saved.route.slot, pose=saved.route.frame) if saved else None
        self.message = reason

    def confirm_parked(self):
        slot = replace(self.route.slot, pose=self.route.frame)
        self.phase = 'idle'
        self.route = None
        self.recovery_slot = None
        self.interrupted_route = None
        self.parked_slot = slot
        self.message = 'PARKING COMPLETE | Gear P'
        if self.low_final_clearance:
            self.message += ' | tight clearance'
        self.ros.loginfo('%s', self.message)

    def ready_reason(self):
        if not self.pub:
            return 'Preview only'
        if self.collision:
            return 'MORAI collision reported; reset the scenario and restart'
        if not self.route or self.route.anchor is None:
            return 'Select a slot with a fresh stationary ego pose'
        ego = self.fresh_ego()
        if (not ego or abs(ego[3]) >= .04 or np.linalg.norm(ego[2].xy-self.route.anchor.xy) > .12
                or abs(wrap(ego[2].yaw-self.route.anchor.yaw)) > math.radians(3)):
            return 'Vehicle moved or ego stale; select again'
        pubs, subs, services = self.master.getSystemState()
        other = set(dict(pubs).get('/ctrl_cmd', [])) - {self.ros.get_name()}
        if other or not dict(subs).get('/ctrl_cmd'):
            return 'MORAI control subscriber missing or another controller active'
        names = dict(services)
        if '/vip3_gear/set_gear' not in names or '/Service_MoraiEventCmd' not in names:
            return 'MORAI gear service missing'
        if not self.morai_is_ready():
            return 'Set MORAI to External and resume simulation'
        if not self.objects_clear(0, 0):
            return 'MORAI object feed stale or route obstructed'
        return ''

    def objects_clear(self, segment, index):
        sample = self.object_msg
        return sample and time.monotonic() - sample[0] <= .55 and route_clear(
            self.route, segment, index, sample[1], self.vehicle)

    def request_shift(self, gear, now):
        self.brake()
        self.phase, self.shift_gear, self.phase_start = 'shift', gear, now
        self.gear_result = Queue()
        result = self.gear_result
        def shift():
            try:
                response = self.shift(gear)
                result.put(response.success and response.gear == gear)
            except self.ros.ServiceException:
                result.put(False)
        Thread(target=shift, daemon=True).start()

    def start(self, resuming=False):
        if self.phase != 'idle' or self.planning or time.monotonic() < self.stop_until:
            return
        error = self.ready_reason()
        if error:
            self.message = error
            return
        self.segment = 0
        self.low_final_clearance = False
        now = time.monotonic()
        if not resuming:
            self.recovery_retries = 0
            self.start_preflight = now
        self.request_shift(4 if self.route.paths[0].direction > 0 else 2, now)

    def request_recovery(self, reason):
        if self.recovery_retries >= AUTO_RECOVERY_LIMIT:
            self.stop(f'{reason} | R: replan', recoverable=True)
            return
        self.recovery_retries += 1
        self.stop(f'{reason} | replanning same slot', recoverable=True)
        if self.recovery_slot is not None:
            self.auto_recovery = 'waiting'

    def resume_recovery(self, now):
        if self.auto_recovery is None or now < self.stop_until:
            return
        if self.collision or now-self.start_preflight > 100.:
            self.stop('Stopped: collision or maneuver duration exceeded')
            return
        if self.auto_recovery == 'waiting':
            ego = self.fresh_ego()
            if not ego or abs(ego[3]) >= .035:
                if now-self.stop_until > 2.:
                    self.stop('Stopped: stationary vehicle pose unavailable', recoverable=True)
                return
            self.auto_recovery = 'planning'
            self.replan()
        elif not self.planning:
            self.auto_recovery = None
            if self.route:
                self.start(resuming=True)

    def follow(self, now, dt):
        if self.ego_epoch != self.handled_ego_epoch:
            self.handled_ego_epoch = self.ego_epoch
            self.stop('Vehicle pose reset; select slot again')
            return
        if self.phase == 'idle':
            if now < self.stop_until:
                self.brake()
            self.resume_recovery(now)
            return
        ego = self.fresh_ego()
        if self.collision or not ego:
            self.stop('Stopped: collision or stale vehicle pose')
            return
        if not self.morai_is_ready():
            self.stop('Stopped: External mode or simulator feedback lost', recoverable=True)
            return
        index = self.controller.index if self.phase == 'track' else 0
        if not self.objects_clear(self.segment, index):
            self.stop('Stopped: object feed stale or route obstructed')
            return
        if abs(ego[3]) > self.vehicle.max_speed + .20 or now - self.start_preflight > 100:
            self.stop('Stopped: speed or maneuver duration exceeded')
            return
        if self.phase == 'shift':
            self.brake()
            if now-self.phase_start > 3:
                self.stop('Stopped: gear confirmation timed out')
                return
            try:
                confirmed = self.gear_result.get_nowait()
            except Empty:
                return
            if not confirmed:
                self.stop('Stopped: MORAI rejected gear change')
                return
            self.phase = 'confirm'
            return
        if self.phase == 'confirm':
            self.brake()
            if now-self.phase_start > 3:
                self.stop('Stopped: reported gear confirmation timed out')
                return
            if self.gear_msg != self.shift_gear:
                return
            if self.shift_gear == 1:
                self.confirm_parked()
                return
            path = self.route.paths[self.segment]
            self.controller.set_path(path)
            self.tracking_guard = TrackingGuard()
            self.entry_steer = math.atan(self.vehicle.wheelbase*path.points[0, 3])
            self.phase, self.phase_start = 'steer', now
            self.message = 'Aligning front wheels at standstill'
            return
        if self.phase == 'steer':
            self.brake(self.entry_steer)
            if now-self.phase_start > 3 or self.gear_msg != self.shift_gear:
                self.stop('Stopped: steering or gear not confirmed')
                return
            if abs(ego[3]) >= .035 or not math.isfinite(ego[4]) \
                    or abs(ego[4]-self.entry_steer) > math.radians(3):
                return
            self.controller.last_steer = self.entry_steer
            self.pedal.reset()
            self.phase = 'track'
            self.message = 'Reversing' if self.shift_gear == 2 else 'Forward setup'
            return
        if self.phase in ('settle', 'finish'):
            self.brake()
            if abs(ego[3]) > .035 or now-self.phase_start < .3:
                return
            if self.phase == 'finish':
                pose = self.route.frame.inverse().compose(ego[2])
                slot = self.route.slot
                clearance = envelope_clearance(pose, self.vehicle, slot, self.args.aisle_width)
                if not parking_complete_pose(pose, self.route.paths[-1], self.vehicle, clearance):
                    self.stop('Stopped: final vehicle pose outside parking tolerance')
                    return
                self.low_final_clearance = clearance < MARGIN
                self.request_shift(1, now)
            else:
                gear = 4 if self.route.paths[self.segment].direction > 0 else 2
                self.request_shift(gear, now)
            return
        if self.gear_msg != self.shift_gear:
            self.stop('Stopped: reported gear mismatch')
            return
        pose = self.route.frame.inverse().compose(ego[2])
        clearance = envelope_clearance(pose, self.vehicle, self.route.slot, self.args.aisle_width)
        final = self.segment == len(self.route.paths)-1
        path = self.route.paths[self.segment]
        if final and path.direction < 0 and parking_complete_pose(pose, path, self.vehicle, clearance):
            self.brake()
            self.phase, self.phase_start = 'finish', now
            self.message = 'Stopping in slot | shifting to P'
            return
        if clearance < .02:
            self.ros.logwarn('Corridor clearance %.3f m; slot pose %s; ego pose %s',
                             clearance, self.route.frame, ego[2])
            self.stop(f'Corridor clearance {clearance*100:.1f} cm | R: replan', recoverable=True)
            return
        command, done = self.controller.command(pose, ego[3], dt, intermediate=not final)
        along, lateral, heading = endpoint_errors(pose, path)
        if not final and abs(along) <= HANDOFF_ALONG_M and lateral < HANDOFF_LATERAL_M \
                and heading < HANDOFF_HEADING_DEG:
            done = True
        if done:
            self.brake()
            self.phase, self.phase_start = ('finish' if final else 'settle'), now
            if not final:
                self.segment += 1
            return
        target_speed = command.speed
        if command.reason == 'endpoint missed':
            if along > HANDOFF_ALONG_M and lateral < .16 and heading < 12.:
                # The virtual axle can reach the last waypoint before the rear axle.
                target_speed = min(.12, max(.035, .55*along))
            else:
                self.ros.logwarn('Endpoint missed: segment %d remaining %.2f m, lateral %.2f m, heading %.1f deg',
                                 self.segment + 1, along, lateral, heading)
                self.request_recovery('Endpoint missed')
                return
        elif command.speed <= 0:
            self.stop('Stopped: ' + command.reason + ' | R: replan', recoverable=True)
            return
        cross_track, heading_error, outside, stop = self.tracking_guard.check(pose, self.controller, now)
        if stop:
            self.ros.logwarn('Tracking stopped: segment %d waypoint %d pose %s',
                             self.segment + 1, self.controller.index, ego[2])
            reason = f'Tracking error: {cross_track*100:.1f} cm / {heading_error:.1f} deg'
            if cross_track > TRACKING_HARD_LIMIT_M or heading_error > TRACKING_HARD_LIMIT_DEG:
                self.stop(f'{reason} | R: replan', recoverable=True)
            else:
                self.request_recovery(reason)
            return
        if not final and 0. < along < .40:
            target_speed = min(target_speed, max(.035, .45*along))
        if outside:
            target_speed = min(target_speed, TRACKING_SLOW_SPEED_MPS)
        self.message = ('Correcting tracking at low speed' if outside else
                        'Reversing' if self.shift_gear == 2 else 'Forward setup')
        accel, brake = self.pedal.step(target_speed, ego[3], dt)
        # MORAI reports degrees in Ego feedback and accepts a normalized wheel input here.
        self.pub.publish(self.command_type(longlCmdType=1, accel=accel, brake=brake,
                                            front_steer=self.steering_wire(command.steer)))

    def run(self):
        blank = np.zeros((self.bev.size, self.bev.size, 3), np.uint8)
        canvas = blank
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WINDOW, 710, 710)
        cv2.setMouseCallback(WINDOW, self.click)
        last = time.monotonic()
        self.last_display_receipt = -math.inf
        try:
            while not self.ros.is_shutdown():
                now = time.monotonic()
                receipt, msg = self.image_msg or (-math.inf, None)
                stamp = msg.header.stamp.to_sec() if msg else None
                if stamp and stamp != self.last_stamp and msg.header.frame_id == 'base_link':
                    image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
                    if image is not None and image.shape[:2] == canvas.shape[:2]:
                        if self.last_stamp is not None and stamp < self.last_stamp:
                            self.bev.detector.last_stamp = -math.inf
                        canvas = image
                        if self.phase == 'idle' and self.recovery_slot is None:
                            self.slots = self.bev.detect(canvas, stamp)
                        self.last_stamp, self.last_display_receipt = stamp, receipt
                        if self.message == 'Waiting for SVM image':
                            self.message = 'Select a right-hand slot'
                try:
                    self.route, error = self.plan_result.get_nowait()
                    self.planning = False
                    if self.route:
                        self.message = 'Ready: blue forward, green reverse'
                    elif self.interrupted_route is not None:
                        self.ros.logwarn('Recovery failed: %s', error)
                        self.message = 'Stopped | previous path in gray | R: retry'
                    else:
                        self.message = 'No route: ' + error
                except Empty:
                    pass
                self.follow(now, min(.2, max(.01, now-last)))
                last = now
                ego = self.fresh_ego()
                image_fresh = now-self.last_display_receipt <= .7
                status = self.message if image_fresh else 'BEV unavailable | ' + self.message
                selecting = (image_fresh and self.phase == 'idle'
                             and self.recovery_slot is None and self.parked_slot is None)
                saved = self.interrupted_route if self.route is None else None
                display_route = saved.route if saved is not None else self.route
                cv2.imshow(WINDOW, draw(self.bev, canvas if image_fresh else blank,
                                        self.slots if selecting else [], display_route, ego[2] if ego else None,
                                        status, self.parked_slot or self.recovery_slot, saved=saved is not None))
                key = cv2.waitKey(30) & 255
                if key in (27, ord('q')) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_AUTOSIZE) < 0:
                    break
                if key == ord('s'):
                    self.start()
                elif key == ord('r'):
                    self.replan()
                elif key == ord('x'):
                    self.stop('Stopped by user')
                elif ord('1') <= key <= ord('9'):
                    self.choose(key-ord('1'))
        finally:
            if self.phase != 'idle' or time.monotonic() < self.stop_until:
                for _ in range(5):
                    self.brake()
                    time.sleep(.04)
            cv2.destroyAllWindows()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--image', type=Path, help='Offline clean BEV PNG')
    ap.add_argument('--slot', type=int, default=1, help='Slot number for offline planning')
    ap.add_argument('--output', type=Path, help='Offline route overlay PNG')
    ap.add_argument('--slot-depth', type=float, help='Measured slot depth in metres for motion')
    ap.add_argument('--aisle-width', type=float, help='Measured clear aisle from slot mouth in metres for motion')
    ap.add_argument('--ego-rear-offset', type=float, help='Ego reference distance forward of the rear axle in metres')
    ap.add_argument('--steer-sign', type=int, choices=(-1, 1), help='Verified MORAI steering polarity')
    ap.add_argument('--effective-wheelbase', type=float, default=EFFECTIVE_WHEELBASE_M,
                    help='Effective bicycle-model wheelbase measured in MORAI, in metres')
    ap.add_argument('--enable-motion', action='store_true', help='Allow START to control the empty MORAI trial')
    args = ap.parse_args()
    limits = (args.slot_depth, args.aisle_width, args.ego_rear_offset, args.steer_sign)
    if args.enable_motion and (args.image or any(value is None for value in limits)):
        ap.error('motion requires live MORAI, measured depth/aisle, ego-to-rear offset and verified steer sign')
    args.slot_depth = 5.1 if args.slot_depth is None else args.slot_depth
    args.aisle_width = 7.0 if args.aisle_width is None else args.aisle_width
    args.ego_rear_offset = 0.0 if args.ego_rear_offset is None else args.ego_rear_offset
    if not np.isfinite([args.slot_depth, args.aisle_width, args.ego_rear_offset]).all()             or min(args.slot_depth, args.aisle_width) <= 0:
        ap.error('depth and aisle must be finite and positive, and ego offset must be finite')
    config_dir = ROOT / 'src/vip3_perception/config'
    geometry = yaml.safe_load((config_dir/'vehicles/2023_hyundai_ioniq5.yaml').read_text())
    spec = geometry['documented_spec']
    vehicle = Vehicle(args.effective_wheelbase, geometry['asset_geometry']['bounding_box_width_m'],
                      spec['wheelbase_m']+spec['front_overhang_m'], spec['rear_overhang_m'],
                      math.radians(spec['maximum_wheel_angle_deg']), math.radians(30), .30)
    if not args.image:
        Live(args, vehicle).run()
        return
    from vip3_perception.svm.vehicle_geometry import load_svm_config
    config = load_svm_config(config_dir/'svm.yaml')
    bev = Bev(config['output_size'], config['extent_m'], config['center_x_m'], args.slot_depth)
    image = cv2.imread(str(args.image))
    if image is None or image.shape[:2] != (bev.size, bev.size):
        ap.error('expected a clean BEV image with the default SVM dimensions')
    slots = bev.detect(image, 1.)
    if not 1 <= args.slot <= len(slots):
        ap.error(f'slot {args.slot} unavailable ({len(slots)} detected)')
    route = make_route(slots[args.slot-1], None, vehicle, args.aisle_width)
    print(f'{len(slots)} slots, selected {args.slot}; {len(route.paths)} segments; '
          f'final direction {route.paths[-1].direction}')
    if args.output and not cv2.imwrite(str(args.output), draw(
            bev, image, slots, route, message=f'Slot {args.slot} | blue forward, green reverse')):
        ap.error('could not write route image')


if __name__ == '__main__':
    main()
