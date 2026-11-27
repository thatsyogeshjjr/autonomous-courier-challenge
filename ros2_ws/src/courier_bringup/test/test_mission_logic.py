from courier_bringup.mission_logic import ACTIVE, DONE, Mission, RETRYING, SAFE_STOP, SENDING

WPS = [(1, 0, 0), (2, 0, 0), (3, 0, 0), (4, 0, 0), (5, 0, 0)]


def run_goal(m, t, outcome):
    m.on_accepted(t)
    m.on_result(t + 1, outcome)


def test_all_goals_succeed_in_order():
    m = Mission(WPS)
    m.start(0.0)
    visited = []
    while not m.finished:
        assert m.state == SENDING
        visited.append(m.current)
        run_goal(m, 0.0, 'SUCCEEDED')
    assert m.state == DONE
    assert visited == [0, 1, 2, 3, 4]
    assert m.goals_reached == 5 and m.mission_retries == 0


def test_failure_is_retried_once_then_skipped():
    m = Mission(WPS)
    m.start(0.0)
    m.on_accepted(0.0)
    m.on_result(1.0, 'ABORTED')
    assert m.state == RETRYING and m.current == 0
    m.retry(2.0)
    assert m.state == SENDING and m.goal.attempts == 2
    m.on_accepted(2.0)
    m.on_result(3.0, 'ABORTED')
    assert m.goals[0].outcome == 'FAILED'
    assert m.current == 1 and m.state == SENDING
    assert m.mission_retries == 1


def test_retry_success_counts_retry():
    m = Mission(WPS)
    m.start(0.0)
    run_goal(m, 0.0, 'TIMEOUT')
    m.retry(1.0)
    run_goal(m, 1.0, 'SUCCEEDED')
    assert m.goals[0].outcome == 'SUCCEEDED' and m.goals[0].attempts == 2
    assert m.current == 1


def test_consecutive_failures_trigger_safe_stop():
    m = Mission(WPS, max_consecutive_failures=2)
    m.start(0.0)
    for _ in range(2):  # two goals, each fails twice
        run_goal(m, 0.0, 'ABORTED')
        m.retry(0.0)
        run_goal(m, 0.0, 'ABORTED')
    assert m.state == SAFE_STOP
    assert m.goals_reached == 0
    assert [g.outcome for g in m.goals[:2]] == ['FAILED', 'FAILED']


def test_rejected_goal_goes_to_retry():
    m = Mission(WPS)
    m.start(0.0)
    m.on_result(0.5, 'REJECTED')
    assert m.state == RETRYING


def test_feedback_tracks_max_recoveries_and_abort():
    m = Mission(WPS)
    m.start(0.0)
    m.on_accepted(0.0)
    assert m.state == ACTIVE
    for n in (0, 1, 3, 2):
        m.on_feedback(n)
    assert m.nav2_recoveries == 3
    m.abort(10.0, 'time limit')
    assert m.state == SAFE_STOP and m.goals[0].outcome == 'TIMEOUT'
    assert m.events[-1][3] == 'safe_stop'
