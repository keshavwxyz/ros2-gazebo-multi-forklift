"""
Synchronisation points of two forklifts that carry one joint load (docs/two_robot_carry.md).

The robots do not talk to the coordinator for this: each robot says on the topic
/fleet/joint_sync that it stands at a point ("ARRIVED|BOX_M1|insert") and goes on when the
other parts of the load say the same. A part that fails says "ABORT|BOX_M1|reason", and the
others stop. A message is repeated (4 Hz) while a robot waits and for a short time after it has
passed, so that a late partner still hears it. The logic is in `SyncBoard` (no ROS, tested);
`JointSync` is the small ROS wrapper that a node owns.
"""

from std_msgs.msg import String

TOPIC = '/fleet/joint_sync'
FRESH = 1.2             # s: an arrival is valid for this long after it was heard last
LINGER = 1.6            # s: a robot repeats its arrival this long after it has passed the point
ABORT_KEEP = 30.0       # s: an abort stays valid (a robot may reach the next gate late)
PERIOD = 0.25           # s: repeat period
ORDER = ('staged', 'aligned', 'inserted', 'lifted', 'released')   # one pickup or placement
PROGRESS_FRESH = 0.8    # s: the distance a partner still has to drive is valid for this long
VERIFIED_KEEP = 30.0     # s: a robot that verified its placement says so for this long
PROGRESS_KEEP = 10.0    # s: a robot that finished a drive says so (0 m to go) for this long


class SyncBoard:
    """Keep what each part said, and decide if the partners are ready (the time is a parameter)."""

    def __init__(self):
        self.arrived = {}             # (box, point) -> time heard last
        self.aborts = {}              # box -> (time the part failed, reason)
        self.floor = -1e9             # aborts from before this time are old news (a new try)
        self.waiting = {}             # (box, point) -> expiry (None = until the point is passed)
        self.progress = {}            # (box, phase) -> (time heard, metres still to drive)
        self.finished = {}            # (box, phase) -> expiry: this robot has finished the drive

    # what the other robots say
    def hear(self, kind, box, text, now):
        if kind == 'ARRIVED':
            self.arrived[(box, text)] = now
        elif kind == 'ABORT':
            # "12.345 reason": the time when the part failed (the message is repeated, and the
            # repeats must not look new); an older format without the time counts from now
            stamp, _, reason = text.partition(' ')
            try:
                self.aborts[box] = (float(stamp), reason)
            except ValueError:
                self.aborts[box] = (now, text)
        elif kind == 'PROGRESS':
            phase, _, remaining = text.partition('|')
            try:
                self.progress[(box, phase)] = (now, float(remaining))
            except ValueError:
                pass

    def ready(self, partners, point, now):
        """
        Tell if all partners are at `point` or already further.

        A partner that waits at a later point has passed this one: it does not say it any more,
        and a robot that tries again late would wait for it for ever.
        """
        later = ORDER[ORDER.index(point) + 1:] if point in ORDER else ()
        return all(any(now - self.arrived.get((b, p), -1e9) <= FRESH for p in (point,) + later)
                   for b in partners)

    def aborted(self, partners, now):
        """Return 'BOX: reason' of a partner that failed, or ''."""
        for b in partners:
            t, why = self.aborts.get(b, (-1e9, ''))
            if now - t <= ABORT_KEEP and t >= self.floor:
                return f'{b}: {why}'
        return ''

    def restart(self, box, now):
        """Start a new try of this robot: the failures of before are not valid for it any more."""
        self.floor = now
        self.waiting.pop((box, 'verified'), None)       # (not for the new try)
        self.aborts.pop(box, None)             # and this robot stops saying that it failed

    def lead(self, partners, phase, mine, now):
        """
        Return how far this robot is ahead of the slowest partner in a drive (m), or None.

        `mine` is the distance this robot still has to drive; each partner reports the same. A
        negative number means that this robot is behind. None: a partner has not said anything
        for PROGRESS_FRESH seconds (it has not started the drive, or it is lost).
        """
        ahead = []
        for b in partners:
            t, remaining = self.progress.get((b, phase), (-1e9, 0.0))
            if now - t > PROGRESS_FRESH:
                return None
            ahead.append(remaining - mine)
        return max(ahead) if ahead else 0.0

    def begin(self, box, phase):
        """Start a drive: forget the old reports about it."""
        self.finished.pop((box, phase), None)
        for key in [k for k in self.progress if k[1] == phase]:
            del self.progress[key]

    def finish(self, box, phase, now):
        self.finished[(box, phase)] = now + PROGRESS_KEEP

    # what this robot says
    def arrive(self, box, point):
        self.waiting[(box, point)] = None

    def passed(self, box, point, now):
        self.waiting[(box, point)] = now + LINGER

    def abort(self, box, reason, now):
        self.aborts[box] = (now, reason)       # also kept here: the robot is the source

    def messages(self, now):
        """Return the messages to repeat now and forget the ones that expired."""
        out = []
        for key, expiry in list(self.waiting.items()):
            if expiry is not None and now > expiry:
                del self.waiting[key]
            else:
                out.append(f'ARRIVED|{key[0]}|{key[1]}')
        for key, expiry in list(self.finished.items()):
            if now > expiry:
                del self.finished[key]
            else:
                out.append(f'PROGRESS|{key[0]}|{key[1]}|0.0')
        return out


class JointSync:
    """The part of a ROS node (with `now()`, `tick()`) that takes part in the joint points."""

    def __init__(self, node, mission):
        self.node, self.mission = node, mission
        self.board = SyncBoard()
        self.mine = set()                       # boxes this robot has said something about
        self.pub = node.create_publisher(String, TOPIC, 10)
        node.create_subscription(String, TOPIC, self._on_message, 10)
        node.create_timer(PERIOD, self._repeat)

    def partners(self, box):
        """Return the other parts of the joint load of `box` ([] if it is a normal box)."""
        load = self.mission.joint_of(box)
        return [b for b in load.parts if b != box] if load is not None else []

    def _on_message(self, msg):
        kind, _, rest = msg.data.partition('|')
        box, _, text = rest.partition('|')
        self.board.hear(kind, box, text, self.node.now())

    def _repeat(self):
        now = self.node.now()
        texts = self.board.messages(now)
        texts += [f'ABORT|{b}|{t:.3f} {why}' for b, (t, why) in self.board.aborts.items()
                  if b in self.mine and now - t <= ABORT_KEEP]
        for text in texts:
            self.pub.publish(String(data=text))

    def abort(self, box, reason):
        """Tell the partners that this part failed (nothing happens for a normal box)."""
        if self.partners(box):
            self.mine.add(box)
            now = self.node.now()
            self.board.abort(box, reason, now)
            self.pub.publish(String(data=f'ABORT|{box}|{now:.3f} {reason}'))

    def restart(self, box):
        """Start a new try of `box` (nothing for a normal box): forget the failures before it."""
        if self.partners(box):
            self.board.restart(box, self.node.now())

    def drive_begin(self, box, phase):
        """Start a drive of `phase` that the partners do at the same time."""
        self.board.begin(box, phase)

    def drive_report(self, box, phase, remaining):
        """Say how many metres this robot still has to drive in `phase`."""
        self.pub.publish(String(data=f'PROGRESS|{box}|{phase}|{remaining:.3f}'))

    def drive_end(self, box, phase):
        """End a drive: keep saying "0 m to go" so that late partners do not wait for it."""
        self.board.finish(box, phase, self.node.now())

    def drive_lead(self, box, phase, remaining):
        """Return how far ahead of the partners this robot is (m); None if they are silent."""
        return self.board.lead(self.partners(box), phase, remaining, self.node.now())

    def announce(self, box, point):
        """Say that this part stands at `point`, until `withdraw` (the partners wait for it)."""
        if self.partners(box):
            self.mine.add(box)
            self.board.arrive(box, point)
            self.pub.publish(String(data=f'ARRIVED|{box}|{point}'))

    def withdraw(self, box, point):
        """Take back an announcement."""
        self.board.passed(box, point, self.node.now())

    def verified(self, box):
        """Say that the camera confirmed the placement of this part (the load is rigid)."""
        if self.partners(box):
            self.announce(box, 'verified')
            self.board.passed(box, 'verified', self.node.now() + VERIFIED_KEEP - LINGER)

    async def wait_verified(self, box, timeout, is_cancelled=lambda: False):
        """Return True if a partner confirmed the placement of its part within `timeout` s."""
        partners = self.partners(box)
        start = self.node.now()
        while partners and self.node.now() - start <= timeout and not is_cancelled():
            now = self.node.now()
            if self.board.aborted(partners, now):
                return False
            if self.board.ready(partners, 'verified', now):
                return True
            await self.node.tick()
        return False

    async def gate(self, box, point, timeout, is_cancelled=lambda: False):
        """
        Wait until all the other parts of the load of `box` stand at `point`.

        Return '' when they do (or `box` is a normal box), else the reason for a failure: a
        partner failed, `timeout` seconds passed, or the robot is cancelled.
        """
        partners = self.partners(box)
        if not partners:
            return ''
        self.mine.add(box)
        self.board.arrive(box, point)
        self.pub.publish(String(data=f'ARRIVED|{box}|{point}'))
        start = self.node.now()
        self.node.get_logger().info(f'{box}: waiting for {", ".join(partners)} at {point!r}')
        while True:
            now = self.node.now()
            why = self.board.aborted(partners, now)
            if why:
                self.board.passed(box, point, now - LINGER)
                return f'partner failed ({why})'
            if self.board.ready(partners, point, now):
                self.board.passed(box, point, now)
                self.node.get_logger().info(f'{box}: partners ready at {point!r} '
                                            f'({now - start:.1f} s)')
                return ''
            if is_cancelled():
                self.board.passed(box, point, now - LINGER)
                return 'cancelled'
            if now - start > timeout:
                self.board.passed(box, point, now - LINGER)
                return f'the partner did not reach {point!r} in {timeout:.0f} s'
            await self.node.tick()
