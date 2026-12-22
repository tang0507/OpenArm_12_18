"""Exclusive atomic 14-joint position segments, simulation-only DLS mode."""
import json
import time
import uuid
import numpy as np
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory
from isaac_ros_adapter import Adapter

SIDES = ('right', 'left')
MAX_AGE = 75_000_000
WATCH = 160_000_000
WALL_WATCH = .60
PAD = .035
SPEED = .20


def stamp(t):
    return Time.from_msg(t).nanoseconds


class PairGuard:
    """Sequence number is the input physics tick. One pair per source snapshot."""
    def __init__(self, released_ns):
        self.release = released_ns
        self.last = released_ns
        self.active = False
        self.wall = 0.
        self.last_now = released_ns
        self.last_v = np.zeros(14)

    def expired(self, now, wall):
        if now < self.last_now:
            return 'clock regressed'
        self.last_now = now
        if self.active and (now-self.last > WATCH or wall-self.wall > WALL_WATCH):
            return 'watchdog'
        return ''

    def validate(self, msg, now, wall, channels, collision):
        error = self.expired(now, wall)
        if error:
            raise ValueError(error)
        t = stamp(msg.header.stamp)
        if t <= self.last or now-t > MAX_AGE:
            return None  # Old/duplicate packet, never extend the watchdog.
        if (t > now or msg.header.frame_id != 'world' or
                msg.joint_names != [n for s in SIDES for n in channels[s].names] or
                len(msg.points) != 1):
            raise ValueError('future or incomplete pair')
        p = msg.points[0]
        if (len(p.positions) != 14 or p.velocities or p.accelerations or p.effort or
                p.time_from_start.sec != 0 or p.time_from_start.nanosec not in (100000000,120000000)):
            raise ValueError('expected one position point')
        h = p.time_from_start.nanosec/1e9
        current = {s: channels[s].measured.copy() for s in SIDES}
        goals = dict(zip(SIDES, np.split(np.array(p.positions),2)))
        v = np.concatenate([(goals[s]-current[s])/h for s in SIDES])
        # Small tolerance for a physical step between feedback and receipt.
        if not np.isfinite(v).all() or np.max(abs(v)) > SPEED+1e-8:
            raise ValueError('unsafe segment speed')
        if self.active:
            dt = min(.15, (t-self.last)/1e9)
            if dt < .05 or np.max(abs(v-self.last_v)) > 2.*dt+1e-6:
                raise ValueError('too fast or unsafe slew')
        for s, q in goals.items():
            lo, hi = channels[s].limits.T
            for x in (q,current[s]):
                if np.any(x < lo+PAD) or np.any(x > hi-PAD):
                    raise ValueError('position margin')
        plans = {s: (h, goals[s]) for s in SIDES}
        reason = collision.check(current, plans)
        if reason:
            raise ValueError(reason)
        self.last, self.wall, self.last_v = t, wall, v
        self.active = True
        return plans


def continuous(plans, channels, targets, collision):
    """Continue a ramp at the current drive reference, never at its future endpoint.

    Position commands are measured-state increments. For a continuing direction,
    preserve the small tracking lag already present at the drive. Recheck the
    adjusted paths both from the real state and from the commanded references.
    """
    current, origins, adjusted = {}, {}, {}
    for side, (h, goal) in plans.items():
        channel = channels[side]
        q = current[side] = channel.measured.copy()
        lag = targets[0, channel.indices]-q
        if not np.isfinite(lag).all() or np.max(abs(lag)) > .010:
            raise ValueError('drive tracking limit')
        step = goal-q
        correction = np.where((step*lag>0) & (abs(step)>1e-7),
                              np.sign(lag)*np.minimum(abs(lag),.45*abs(step)), 0.)
        origins[side] = q+correction
        end = goal+correction
        lo,hi = channel.limits.T
        if (np.any(end < lo+PAD) or np.any(end > hi-PAD)
                or np.max(abs(end-q)) > SPEED*h+1e-8):
            raise ValueError('adjusted goal outside bounds')
        adjusted[side] = (h,end)
    for start in (current, origins):
        error = collision.check(start, adjusted)
        if error:
            raise ValueError(error)
    return origins, adjusted


class DlsAdapter(Adapter):
    accept_manual = False

    def __init__(self, arm, cfg, collision):
        super().__init__(arm, cfg, collision)
        self.events = self.create_publisher(String, 'dls/ack', 20)
        self.input = None
        self.session()
        self.reason = 'ready'

    def session(self):
        if self.input is not None:
            self.destroy_subscription(self.input)
        self.epoch = 's' + uuid.uuid4().hex
        self.topic = 'dls/' + self.epoch + '/joint_trajectory'
        self.pair = PairGuard(self.ns())
        self.input = self.create_subscription(JointTrajectory, self.topic, self.receive, 5)

    def ns(self):
        return Time(seconds=self.now).nanoseconds

    def report(self, kind, t=0):
        self.events.publish(String(data=json.dumps(dict(
            event=kind, session=self.epoch, source=t, applied=self.ns(),
            seq=round(t*240/1e9), held=self.held, reason=self.reason,
            release=self.pair.release, last=self.pair.last))))

    def set_hold(self, request, response):
        old = self.held
        response = super().set_hold(request, response)
        if self.held:
            self.pair.active = False
            self.reason = 'HOLD'
        elif old:
            self.session()
            self.reason = 'released'
        self.report('state')
        return response

    def trip(self, reason):
        if not self.held:
            self.set_hold(SetBool.Request(data=True), SetBool.Response())
            self.reason = reason
            self.report('fault')
            self.get_logger().warning('DLS HOLD: '+reason)

    def receive(self, msg):
        if self.held or self.paused or not self.tick:
            return
        if not self.sole_writer():
            self.trip('writer conflict')
            return
        try:
            plans = self.pair.validate(msg, self.ns(), time.monotonic(), self.channels, self.collision)
            if plans is not None:
                origins, plans = continuous(plans, self.channels, self.targets, self.collision)
        except (ValueError, ArithmeticError) as ex:
            self.trip(str(ex))
            return
        if plans is None:
            self.report('stale',stamp(msg.header.stamp))
            return
        # One Kit thread, no physics step or callback between these assignments.
        for side, (h, q) in plans.items():
            c = self.channels[side]
            c.plan = (self.now, h, origins[side], q)
        self.report('accepted', self.pair.last)

    def sole_writer(self):
        pubs = self.get_publishers_info_by_topic(self.topic)
        return [(e.node_namespace, e.node_name) for e in pubs] == [('/openarm_demo','dls_controller')]

    def watch(self):
        if not self.held:
            reason = self.pair.expired(self.ns(),time.monotonic())
            if reason:
                self.trip(reason)

    def guard(self):
        self.watch()
        if self.pair.active and self.tick % 12 == 0 and not self.sole_writer():
            self.trip('lost or competing writer')
        super().guard()

    def pause(self):
        self.trip('simulation paused')
        super().pause()

    def after_physics(self, dt):
        self.watch()
        super().after_physics(dt)
        if self.tick % 24 == 0:
            self.report('state')
