"""
Waypoint mission state machine, independent of ROS so it can be unit-tested.

States
  IDLE        mission not started
  SENDING     a NavigateToPose goal has been sent; waiting for acceptance
  ACTIVE      goal accepted; Nav2 is planning and driving
  RETRYING    the goal failed (aborted, rejected or timed out) and will be re-sent once
              after the costmaps are cleared (mission-level recovery)
  DONE        every waypoint has a final outcome
  SAFE_STOP   the mission was stopped early (consecutive failures); zero velocity is commanded

Per-goal outcomes: SUCCEEDED, FAILED (Nav2 aborted/rejected after the retry), TIMEOUT.

Nav2's own recoveries (spin, back up, wait, costmap clearing inside the behavior tree)
happen while a goal is ACTIVE; their count comes from the NavigateToPose feedback field
number_of_recoveries and is added to the mission-level retries.
"""

from dataclasses import dataclass, field

IDLE, SENDING, ACTIVE, RETRYING, DONE, SAFE_STOP = (
    'IDLE', 'SENDING', 'ACTIVE', 'RETRYING', 'DONE', 'SAFE_STOP')


@dataclass
class GoalRecord:
    index: int
    x: float
    y: float
    yaw: float
    attempts: int = 0
    outcome: str = ''
    nav2_recoveries: int = 0
    t_start: float = float('nan')
    t_end: float = float('nan')


@dataclass
class Mission:
    waypoints: list
    max_attempts: int = 2          # first try + one retry
    max_consecutive_failures: int = 2
    state: str = IDLE
    current: int = -1
    goals: list = field(default_factory=list)
    events: list = field(default_factory=list)  # (t, state, goal index, event, detail)
    consecutive_failures: int = 0

    def __post_init__(self):
        self.goals = [GoalRecord(i, *wp) for i, wp in enumerate(self.waypoints)]

    # -- helpers --------------------------------------------------------------
    def _event(self, t, event, detail=''):
        self.events.append((t, self.state, self.current, event, detail))

    @property
    def goal(self):
        return self.goals[self.current] if 0 <= self.current < len(self.goals) else None

    @property
    def finished(self):
        return self.state in (DONE, SAFE_STOP)

    @property
    def mission_retries(self):
        return sum(max(g.attempts - 1, 0) for g in self.goals)

    @property
    def nav2_recoveries(self):
        return sum(g.nav2_recoveries for g in self.goals)

    @property
    def goals_reached(self):
        return sum(g.outcome == 'SUCCEEDED' for g in self.goals)

    # -- transitions ----------------------------------------------------------
    def start(self, t):
        assert self.state == IDLE
        self._advance(t)

    def _advance(self, t):
        self.current += 1
        if self.current >= len(self.goals):
            self.state = DONE
            self._event(t, 'mission_done', f'{self.goals_reached}/{len(self.goals)} reached')
            return
        self._send(t)

    def _send(self, t):
        g = self.goal
        g.attempts += 1
        if g.attempts == 1:
            g.t_start = t
        self.state = SENDING
        self._event(t, 'goal_sent', f'({g.x:.2f}, {g.y:.2f}) attempt {g.attempts}')

    def on_accepted(self, t):
        assert self.state == SENDING
        self.state = ACTIVE
        self._event(t, 'goal_accepted')

    def on_feedback(self, recoveries):
        if self.goal is not None:
            # Feedback reports the running count for the current attempt; keep the max seen.
            self.goal.nav2_recoveries = max(self.goal.nav2_recoveries, recoveries)

    def on_result(self, t, outcome, detail=''):
        """outcome: SUCCEEDED, ABORTED, CANCELED, REJECTED or TIMEOUT."""
        assert self.state in (SENDING, ACTIVE)
        g = self.goal
        if outcome == 'SUCCEEDED':
            g.outcome, g.t_end = 'SUCCEEDED', t
            self.consecutive_failures = 0
            self._event(t, 'goal_succeeded', detail)
            self._advance(t)
            return
        self._event(t, 'goal_' + outcome.lower(), detail)
        if g.attempts < self.max_attempts:
            self.state = RETRYING
            self._event(t, 'recovery', 'clear costmaps and re-send goal')
            return
        g.outcome = 'TIMEOUT' if outcome == 'TIMEOUT' else 'FAILED'
        g.t_end = t
        self.consecutive_failures += 1
        if self.consecutive_failures >= self.max_consecutive_failures:
            self.state = SAFE_STOP
            self._event(t, 'safe_stop', f'{self.consecutive_failures} consecutive failed goals')
            return
        self._event(t, 'skip_goal', 'continuing with next waypoint')
        self._advance(t)

    def retry(self, t):
        assert self.state == RETRYING
        self._send(t)

    def abort(self, t, reason):
        """External stop (mission time limit, collision, shutdown)."""
        if self.finished:
            return
        if self.goal is not None and not self.goal.outcome:
            self.goal.outcome, self.goal.t_end = 'TIMEOUT', t
        self.state = SAFE_STOP
        self._event(t, 'safe_stop', reason)
