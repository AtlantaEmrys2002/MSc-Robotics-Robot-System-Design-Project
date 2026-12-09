"""Transport-independent mission state machine (one object carried at a time).

Mission flow (requirement IDs refer to the Team 8 DR spreadsheet):

    IDLE --start--> SURVEYING_BINS       (survey_bins=True) first look round on the spot at
                                         the start, where the bins are (A6, C4), so that their
                                         colours and positions are recorded before the search
                                         (RQ4.3.1, CONOPS "Locate Starting Area and Storage
                                         Bins"); ends when expected_bins bins are registered
                                         or after one full turn, whatever was found
    SURVEYING_BINS --> SEARCHING
    IDLE --start--> SEARCHING            (survey_bins=False) explore at once
    SEARCHING: explore until a target is reported (RQ4.1.1)
    SEARCHING --target--> NAVIGATING_TO_OBJECT --> PICKING
    PICKING --> NAVIGATING_TO_BIN        bin position already registered (RQ4.3, RQ4.3.1)
            \\-> NAVIGATING_TO_BIN_AREA --> WAITING_FOR_BIN   bin not seen yet: drive to the
                                                              start area, turn on the spot to
                                                              look around, wait for registration
    NAVIGATING_TO_BIN --> PLACING --> SEARCHING, or SHUTTING_DOWN after the last block
    SHUTTING_DOWN --> COMPLETED          all blocks delivered: stop navigating where it is,
                                         at the bins next to the start (RQ4.4, RQ4.4.2),
                                         and shut down (RQ5.2, RQ5.2.1)
    SEARCHING --close_input()--> RETURNING_HOME --> COMPLETED
                                         no unexplored reachable area left and fewer than
                                         three blocks found: stop searching and return to
                                         the start (RQ4.4.1; see on_exhausted)
    PICKING --failed grasp--> PICKING    up to max_pick_retries further attempts, then the
                                         block is given up and the search goes on (RQ2.4.1)
    PLACING --block dropped--> SEARCHING the block is searched for and picked again (RQ2.4)
    NAVIGATING_TO_BIN --> CHECKING_BIN --> PLACING
                                         on arrival the newest bin position from the camera
                                         is used for the drop (the bin opening is small and
                                         the lidar may not see the bin at all); if it differs
                                         from the position the parking pose was planned for
                                         by more than bin_recheck_move_m, the robot parks
                                         again first (max_bin_reapproaches times)
    any state --time_up()--> COMPLETED   mission time limit (C2, 20 min) reached: stop

Options: return_home=True also drives back to the start after the last block;
on_exhausted='stop' stops where it is when the search is exhausted;
on_exhausted='keep_searching' keeps searching until the time limit instead.

Any state can be latched into STOPPED (stop request) or ERROR (failure). There is no
automatic restart, no skipping of payload confirmation and no unbounded retry.

A block is delivered to the bin registered under the same (case-insensitive) colour name.
The team chose red, green and blue, and the perception bridge reports blocks and bins under
those names; any other name is accepted too (the bridge falls back to a per-block key when a
colour cannot be named). A colour list can still be given to restrict the names.

Exploration runs in the background while SEARCHING. The scheduler only asks for it to be
resumed ('explore') or paused ('pause_explore'); a separate explorer decides where to go and
reports "no reachable unexplored area left" through close_input().
"""
from dataclasses import dataclass, replace
from math import hypot, isfinite, pi

HALTED = ('STOPPED', 'ERROR', 'COMPLETED')


def normalize_color(name):
    """'Red ' and 'red' are the same colour; perception and config may differ in case."""
    return name.strip().lower()
ALL_DELIVERED = 'all_delivered'
SEARCH_EXHAUSTED = 'search_exhausted'
ON_EXHAUSTED = ('stop', 'return_home', 'keep_searching')
TIME_LIMIT = 'time_limit'


@dataclass(frozen=True)
class Pose:
    """Planar pose in the map frame: position (m) and heading yaw (rad).

    All three values must be finite; a ValueError is raised otherwise.
    """
    x: float
    y: float
    yaw: float

    def __post_init__(self):
        if not all(isfinite(v) for v in (self.x, self.y, self.yaw)):
            raise ValueError('Pose values must be finite')


@dataclass(frozen=True)
class Target:
    """A block reported by perception and queued for retrieval.

    @param object_id      Unique ID for this mission (assigned by the perception bridge).
    @param color          Colour label; the block is delivered to the bin with the same label.
    @param object_pose    Block position (map frame).
    @param approach_pose  Base parking pose from which the arm can reach the block (RQ1.2.1).
    """
    object_id: str
    color: str
    object_pose: Pose
    approach_pose: Pose


@dataclass(frozen=True)
class Bin:
    """A storage bin seen during the mission: its centre and a base parking pose next to it."""
    color: str
    bin_pose: Pose
    approach_pose: Pose


@dataclass(frozen=True)
class Command:
    """One action requested by the scheduler from the ROS adapter.

    @param token      Increasing number; a result is accepted only for the latest token.
    @param operation  navigate | pick | place | explore | pause_explore | shutdown.
    @param target     Block concerned (None for explore, pause_explore, home and shutdown).
    @param pose       Goal pose for navigate, or the reference pose for pick/place.
    """
    token: int
    operation: str          # navigate | pick | place | explore | pause_explore | shutdown
    target: Target = None   # None for explore / pause_explore / home / shutdown
    pose: Pose = None


class Scheduler:
    """FIFO scheduling; retries only failed navigation, never uncertain grasps.

    A stopped/error mission is latched. Reconcile the physical payload before
    starting a fresh process. An empty target queue is not proof that the search is
    finished: only close_input() (the explorer's "nothing left to explore") is.
    """

    def __init__(self, colors=None, bins=None, home=Pose(0.0, 0.0, 0.0), expected_targets=3,
                 max_nav_retries=1, explore=True, return_home=False,
                 on_exhausted='return_home', max_pick_retries=3, survey_bins=False,
                 expected_bins=3, bin_recheck_move_m=0.04, max_bin_reapproaches=1):
        """Create a scheduler in the IDLE state.

        @param colors            Optional list of accepted colour labels (None: accept any).
        @param bins              Optional preconfigured bins, keyed by colour.
        @param home              Start pose (map origin by default), used for returning home.
        @param expected_targets  Number of blocks to deliver before the mission is complete.
        @param max_nav_retries   Extra attempts for a failed navigation goal.
        @param explore           Whether to request exploration while SEARCHING.
        @param return_home       Drive back to the start after the last block.
        @param on_exhausted      'return_home' | 'stop' | 'keep_searching' when the search ends.
        @param max_pick_retries  Further grasp attempts after a failed pick (RQ2.4.1).
        @param survey_bins       Look round at the start for the bins before searching.
        @param expected_bins     Number of bins; the survey ends once this many are known.
        @param bin_recheck_move_m   Park again if the bin is found this far (m) from where
                                    the parking pose was planned for.
        @param max_bin_reapproaches Number of times to park again at a bin per delivery.
        """
        if colors:
            if not all(isinstance(c, str) and c.strip() for c in colors):
                raise ValueError('Colour names must be non-empty strings')
            colors = [normalize_color(c) for c in colors]
            if len(set(colors)) != len(colors):
                raise ValueError('Colour names must be unique')
        self.colors = list(colors) if colors else None  # None: accept any colour
        if not isinstance(home, Pose):
            raise ValueError('Home must be a Pose')
        if expected_targets < 1:
            raise ValueError('expected_targets must be at least 1')
        if on_exhausted not in ON_EXHAUSTED:
            raise ValueError('on_exhausted must be one of ' + ', '.join(ON_EXHAUSTED))
        if max_nav_retries < 0 or max_pick_retries < 0:
            raise ValueError('Retry counts must be nonnegative')
        if expected_bins < 1:
            raise ValueError('expected_bins must be at least 1')
        if bin_recheck_move_m <= 0 or max_bin_reapproaches < 0:
            raise ValueError('Invalid bin re-check settings')
        self.bins = {}
        for color, item in (bins or {}).items():
            if not isinstance(item, Bin) or item.color != color:
                raise ValueError('Preconfigured bins must be Bin objects keyed by colour')
            item = replace(item, color=self._check_color(color))
            self.bins[item.color] = item
        self.home = home
        self.expected_targets = expected_targets
        self.max_nav_retries = max_nav_retries
        self.explore_enabled = explore
        self.return_home = return_home
        self.on_exhausted = on_exhausted
        self.max_pick_retries = max_pick_retries
        self.survey_bins = survey_bins
        self.expected_bins = expected_bins
        self.bin_recheck_move = bin_recheck_move_m
        self.max_bin_reapproaches = max_bin_reapproaches
        self.state = 'IDLE'
        self.queue = []
        self.seen = set()
        self.completed = []
        self.dropped = []  # targets given up because their detection went stale
        self.given_up = []  # targets not picked after all grasp attempts (RQ2.4.1)
        self.active = None
        self.pending = None
        self.holding = False  # None means unknown; never assume empty after failure.
        self.closed = False   # search exhausted: no new targets will be reported
        self.exploring = False
        self.outcome = ''
        self.error = ''
        self._token = 0
        self._nav_retries = 0
        self._pick_retries = 0
        self._look_turns = 0  # 45 degree turns made while surveying / waiting for a bin
        self._bin_update = None      # newest position of the bin being driven to
        self._approached_bin = None  # bin position the current parking pose was planned for
        self._bin_reapproaches = 0

    # ----- inputs from other modules -------------------------------------------------

    def _check_color(self, color):
        if not isinstance(color, str) or not color.strip():
            raise ValueError('Colour must be a non-empty name')
        color = normalize_color(color)
        if self.colors is not None and color not in self.colors:
            raise ValueError('Unknown colour ' + repr(color))
        return color

    def submit(self, target):
        """Queue a block reported by perception (FIFO).

        @param target  Target with a non-empty object ID that has not been submitted before.
        @throws ValueError if the mission is closed/halted, the ID is reused or the colour is invalid.
        """
        if self.closed or self.state in HALTED:
            raise ValueError('Mission is closed or halted')
        if not target.object_id.strip() or target.object_id in self.seen:
            raise ValueError('Object ID must be nonempty and unique per mission')
        target = replace(target, color=self._check_color(target.color))
        self.queue.append(target)
        self.seen.add(target.object_id)

    def register_bin(self, item):
        """Store (or refresh) a bin position reported by perception (RQ4.3.1)."""
        if self.state in HALTED:
            raise ValueError('Mission is halted or completed')
        if not isinstance(item, Bin):
            raise ValueError('Expected a Bin')
        item = replace(item, color=self._check_color(item.color))
        if self.active is not None and self.active.color == item.color:
            if self.state == 'NAVIGATING_TO_BIN':
                # Driving to this bin: keep the goal, use the newer position on arrival
                # (CHECKING_BIN). The camera sees the bin better the closer the robot is.
                self._bin_update = item
                return item
            if self.state == 'PLACING':
                raise ValueError('Bin is in use; cannot move it now')
        self.bins[item.color] = item
        return item

    def start(self):
        """Start the mission: IDLE -> SURVEYING_BINS (or SEARCHING). Only allowed once."""
        if self.state != 'IDLE':
            raise ValueError('Mission can only start once')
        self._look_turns = 0
        self.state = 'SURVEYING_BINS' if self.survey_bins else 'SEARCHING'

    def close_input(self):
        """The explorer reports that no reachable unexplored area is left.

        Default ('return_home', RQ4.4.1): stop searching and drive back to the start.
        'stop': stop searching and stop where the robot is. In both cases a
        block already queued or being carried is still delivered first.
        'keep_searching': search again until the time limit; exploration is requested
        again on the next command.
        """
        if self.state in HALTED:
            raise ValueError('Mission is halted or completed')
        self.exploring = False  # the explorer has stopped by itself
        if self.on_exhausted != 'keep_searching' or self.return_home:
            self.closed = True

    def time_up(self):
        """Mission time limit reached (C2): stop everything where it is."""
        if self.state in HALTED:
            return False
        if self.pending and self.pending.operation in ('pick', 'place'):
            self.holding = None
        self.pending = None
        self.state = 'COMPLETED'
        self.outcome = TIME_LIMIT
        return True

    def _all_delivered(self):
        if self.return_home:
            self._begin_return(ALL_DELIVERED)
        else:
            self.outcome = ALL_DELIVERED
            self.state = 'SHUTTING_DOWN'  # stop where it is (next to the bins)

    # ----- command generation ----------------------------------------------------------

    def _issue(self, operation, target=None, pose=None):
        self._token += 1
        self.pending = Command(self._token, operation, target, pose)
        return self.pending

    def _begin_return(self, outcome):
        self.outcome = outcome
        self.state = 'RETURNING_HOME'

    def next_command(self):
        """Return the next Command to execute, or None if nothing should run now.

        Called repeatedly by the adapter. While a command is pending, or the mission is idle
        or halted, it returns None. It drives all state transitions that need no external
        result: starting exploration, pausing it before a goal is sent, choosing the next
        queued block, turning on the spot while waiting for an unseen bin, returning home
        and shutting down.
        """
        if self.pending or self.state in HALTED or self.state == 'IDLE':
            return None
        if self.state == 'SURVEYING_BINS':
            # The bins are next to the start (A6, C4) but may be beside or behind the
            # forward camera: turn on the spot in 45 degree steps, one full turn at most.
            if len(self.bins) < self.expected_bins and self._look_turns < 7:
                self._look_turns += 1
                yaw = self.home.yaw + self._look_turns * pi / 4
                return self._issue('navigate', pose=Pose(self.home.x, self.home.y, yaw))
            self.state = 'SEARCHING'   # missing bins are looked for again when needed
        if self.state == 'WAITING_FOR_BIN':
            if self.active.color not in self.bins:
                # The bins are next to the start but may be behind a forward-looking
                # camera: turn on the spot in 45 degree steps (narrower than a typical
                # camera field of view, so there are no blind gaps).
                if self._look_turns >= 7:
                    return None  # looked all round; the adapter's timeout decides
                self._look_turns += 1
                yaw = self.home.yaw + self._look_turns * pi / 4
                return self._issue('navigate', self.active, Pose(self.home.x, self.home.y, yaw))
            self.state = 'NAVIGATING_TO_BIN'
        if self.state == 'CHECKING_BIN':
            # Arrived at the bin: take the newest position seen on the way. Park again if
            # the bin is not where the parking pose was planned for.
            if self._bin_update is not None:
                self.bins[self._bin_update.color] = self._bin_update
                self._bin_update = None
            now, old = self.bins[self.active.color].bin_pose, self._approached_bin
            moved = old is not None and hypot(now.x - old.x, now.y - old.y)
            if moved and moved > self.bin_recheck_move \
                    and self._bin_reapproaches < self.max_bin_reapproaches:
                self._bin_reapproaches += 1
                self.state = 'NAVIGATING_TO_BIN'
            else:
                self.state = 'PLACING'
        if self.state == 'SEARCHING':
            if len(self.completed) >= self.expected_targets:
                self._all_delivered()
            elif self.queue:
                if self.exploring:
                    return self._issue('pause_explore')
                self.active = self.queue.pop(0)
                self.state = 'NAVIGATING_TO_OBJECT'
            elif self.closed:
                if self.on_exhausted == 'return_home' or self.return_home:
                    self._begin_return(SEARCH_EXHAUSTED)
                else:
                    self.outcome = SEARCH_EXHAUSTED
                    self.state = 'COMPLETED'    # stop where it is
                    return None
            elif self.explore_enabled and not self.exploring:
                return self._issue('explore')
            else:
                return None
        if self.exploring:  # never drive to a goal while the explorer also sends goals
            return self._issue('pause_explore')
        if self.state == 'RETURNING_HOME':
            return self._issue('navigate', pose=self.home)
        if self.state == 'SHUTTING_DOWN':
            return self._issue('shutdown')
        bin_item = self.bins.get(self.active.color)
        operations = {
            'NAVIGATING_TO_OBJECT': ('navigate', self.active.approach_pose),
            'PICKING': ('pick', self.active.object_pose),
            'NAVIGATING_TO_BIN_AREA': ('navigate', self.home),
            'NAVIGATING_TO_BIN': ('navigate', bin_item and bin_item.approach_pose),
            'PLACING': ('place', bin_item and bin_item.approach_pose),
        }
        operation, pose = operations[self.state]
        if self.state == 'NAVIGATING_TO_BIN' and bin_item is not None:
            self._approached_bin = bin_item.bin_pose
        return self._issue(operation, self.active, pose)

    # ----- results ---------------------------------------------------------------------

    def finish(self, token, success, holding=None, message=''):
        """Report the result of the pending command.

        Late or duplicate results (wrong token) are ignored. Failed navigation is retried up to
        max_nav_retries times; a failed grasp with an empty gripper is retried up to
        max_pick_retries times, then the block is given up (RQ2.4.1); a block lost while
        placing sends the mission back to SEARCHING (RQ2.4); any uncertain payload state is an
        ERROR.

        @param token    Token of the command being reported.
        @param success  Whether the action succeeded.
        @param holding  For pick/place: whether the gripper holds a block (None if unknown).
        @param message  Optional reason, used as the error text on failure.
        @return True if the result was accepted, False if it was ignored.
        """
        if self.pending is None or token != self.pending.token:
            return False  # Ignore duplicate/late callbacks, including after stop.
        command = self.pending
        self.pending = None
        if command.operation in ('explore', 'pause_explore', 'shutdown'):
            if not success:
                self.fail(message or command.operation + ' failed')
            elif command.operation == 'shutdown':
                self.state = 'COMPLETED'
            else:
                self.exploring = command.operation == 'explore'
            return True
        if command.operation != 'navigate':
            self.holding = holding
            expected = command.operation == 'pick'
            if success and holding is expected:
                self._pick_retries = 0
            elif command.operation == 'pick' and not success and holding is False:
                # Grasp failed and the gripper is confirmed empty (RQ2.4.1): try again,
                # then give the block up and keep searching ("moving on").
                if self._pick_retries < self.max_pick_retries:
                    self._pick_retries += 1
                    return True  # same PICKING command is issued again
                self._give_up_active(message or 'grasp failed')
                return True
            elif command.operation == 'place' and holding is False and not success:
                # Block lost before reaching the bin (RQ2.4): search for it and pick it
                # up again. Perception reports it again under the same ID.
                self._forget_active()
                return True
            elif command.operation == 'place' and not success and holding is True and \
                    self._pick_retries < self.max_pick_retries:
                self._pick_retries += 1   # still holding: try the drop again
                return True
            else:
                self.fail(message or 'Manipulation failed or payload state inconsistent')
                return True
        elif not success and self.state == 'SURVEYING_BINS':
            self.state = 'SEARCHING'   # a failed survey turn is not a mission failure
            return True
        elif not success:
            if self._nav_retries < self.max_nav_retries:
                self._nav_retries += 1
                return True
            self.fail(message or 'Navigation failed after bounded retries')
            return True
        self._nav_retries = 0
        self._advance()
        return True

    def _advance(self):
        if self.state == 'SURVEYING_BINS':
            return   # next survey turn (or the end of the survey) in next_command()
        if self.state == 'NAVIGATING_TO_OBJECT':
            self.state = 'PICKING'
        elif self.state == 'PICKING':
            known = self.active.color in self.bins
            self.state = 'NAVIGATING_TO_BIN' if known else 'NAVIGATING_TO_BIN_AREA'
        elif self.state == 'NAVIGATING_TO_BIN_AREA':
            self.state = 'WAITING_FOR_BIN'
            self._look_turns = 0
        elif self.state == 'NAVIGATING_TO_BIN':
            self.state = 'CHECKING_BIN'
        elif self.state == 'PLACING':
            self._bin_reapproaches = 0
            self.completed.append(self.active.object_id)
            self.active = None
            self.state = 'SEARCHING'
            if len(self.completed) >= self.expected_targets:
                self._all_delivered()
        elif self.state == 'RETURNING_HOME':
            self.state = 'SHUTTING_DOWN' if self.outcome == ALL_DELIVERED else 'COMPLETED'

    def drop_active_target(self, reason):
        """Give up a queued target whose detection went stale before the robot set off.

        The block is forgotten (not failed): perception may report it again with the same
        ID and it will be queued afresh. Only valid before any motion towards it.
        """
        if self.state != 'NAVIGATING_TO_OBJECT' or self.pending is None \
                or self.pending.operation != 'navigate':
            raise ValueError('Only a target that has not been driven to can be dropped')
        object_id = self.active.object_id
        self.seen.discard(object_id)
        self.dropped.append(object_id)
        self.pending = None
        self.active = None
        self._nav_retries = 0
        self.state = 'SEARCHING'
        return object_id

    def _forget_active(self):
        """Back to searching; the block may be reported (and queued) again."""
        self.seen.discard(self.active.object_id)
        self.active = None
        self._pick_retries = 0
        self._nav_retries = 0
        self.state = 'SEARCHING'

    def _give_up_active(self, reason):
        self.given_up.append(self.active.object_id)
        self.active = None   # stays in `seen`: not attempted again this mission
        self._pick_retries = 0
        self._nav_retries = 0
        self.state = 'SEARCHING'

    def bin_wait_timed_out(self):
        """Called by the adapter when WAITING_FOR_BIN lasted too long."""
        if self.state == 'WAITING_FOR_BIN':
            self.fail('No bin registered for colour ' + repr(self.active.color))

    def fail(self, message):
        """Latch the mission in ERROR with the given message.

        If a pick or place was in progress the payload state becomes unknown (holding = None).
        """
        if self.pending and self.pending.operation in ('pick', 'place'):
            self.holding = None
        self.pending = None
        self.state = 'ERROR'
        self.error = message

    def stop(self):
        """Latch the mission in STOPPED (stop request from the operator).

        The payload state becomes unknown if a pick or place was in progress.
        """
        if self.pending and self.pending.operation in ('pick', 'place'):
            self.holding = None
        self.pending = None
        self.state = 'STOPPED'
        self.error = 'Stop requested; confirm all actions stopped and reconcile payload'

    def snapshot(self):
        """Return a JSON-serialisable summary of the mission state.

        Published on ~/status by the ROS adapter; includes the state, queued/completed/
        given-up blocks, known bins (map frame, RQ4.3.1), payload and exploration flags,
        outcome and error text.
        """
        return {
            'state': self.state,
            'active_object': self.active.object_id if self.active else None,
            'queued': [t.object_id for t in self.queue],
            'completed': list(self.completed),
            'dropped': list(self.dropped),
            'given_up': list(self.given_up),
            'expected_targets': self.expected_targets,
            'bins_known': sorted(self.bins),
            # Recorded bin centres in the map frame (RQ4.3.1 verification).
            'bins': {c: [round(b.bin_pose.x, 3), round(b.bin_pose.y, 3)]
                     for c, b in sorted(self.bins.items())},
            'holding_object': self.holding,
            'exploring': self.exploring,
            'search_exhausted': self.closed,
            'outcome': self.outcome,
            'error': self.error,
        }
