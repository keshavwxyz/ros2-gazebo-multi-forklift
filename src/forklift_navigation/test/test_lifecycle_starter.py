"""Logic of the lifecycle starter that does not need ROS: the watchdog of lost responses."""

from forklift_navigation.lifecycle_starter import ReplyWatchdog


def test_new_clients_are_requested_after_three_lost_responses_in_a_row():
    w = ReplyWatchdog(limit=3)
    assert [w.lost(), w.lost(), w.lost()] == [False, False, True]
    assert [w.lost(), w.lost(), w.lost()] == [False, False, True]     # counts again


def test_an_answer_resets_the_count():
    w = ReplyWatchdog(limit=3)
    w.lost()
    w.lost()
    w.answered()
    assert [w.lost(), w.lost(), w.lost()] == [False, False, True]


def test_bt_navigator_waits_long_enough_for_the_action_servers():
    import pathlib
    import yaml
    params = yaml.safe_load((pathlib.Path(__file__).resolve().parents[1] / 'config' /
                             'nav2_params.yaml').read_text())
    assert params['bt_navigator']['ros__parameters']['wait_for_service_timeout'] >= 5000


class _Log:
    def __init__(self):
        self.lines = []

    def info(self, m):
        self.lines.append(m)

    warn = error = info


class _Node:
    def __init__(self):
        self.log = _Log()

    def get_logger(self):
        return self.log


class _Client:
    def wait_for_service(self, timeout_sec=0.0):
        return True


def _state(state_id, label=''):
    from types import SimpleNamespace
    return SimpleNamespace(current_state=SimpleNamespace(id=state_id, label=label))


def test_a_single_active_read_is_not_trusted(monkeypatch):
    """A wrong first ACTIVE (never configured) is corrected by the second read."""
    import time
    from lifecycle_msgs.msg import State
    from forklift_navigation import lifecycle_starter as ls

    reads = iter([_state(State.PRIMARY_STATE_ACTIVE),            # wrong answer
                  _state(State.PRIMARY_STATE_UNCONFIGURED, 'unconfigured'),
                  _state(State.PRIMARY_STATE_INACTIVE, 'inactive'),
                  _state(State.PRIMARY_STATE_ACTIVE), _state(State.PRIMARY_STATE_ACTIVE)])
    changes = []

    def fake_call(node, client, request, timeout):
        if hasattr(request, 'transition'):
            changes.append(request.transition.id)
            from types import SimpleNamespace
            return SimpleNamespace(success=True)
        return next(reads)

    monkeypatch.setattr(ls, 'call', fake_call)
    clients = {'controller_server': (_Client(), _Client())}
    assert ls.bring_up(_Node(), 'controller_server', clients, 1.0,
                       time.monotonic() + 5.0, confirm_delay=0.0)
    from lifecycle_msgs.msg import Transition
    assert changes == [Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE]


def test_two_active_reads_in_a_row_are_accepted(monkeypatch):
    import time
    from lifecycle_msgs.msg import State
    from forklift_navigation import lifecycle_starter as ls

    monkeypatch.setattr(ls, 'call', lambda *a: _state(State.PRIMARY_STATE_ACTIVE))
    clients = {'amcl': (_Client(), _Client())}
    assert ls.bring_up(_Node(), 'amcl', clients, 1.0, time.monotonic() + 5.0,
                       confirm_delay=0.0)


def test_recheck_brings_up_each_node_before_a_stalled_node(monkeypatch):
    from forklift_navigation import lifecycle_starter as ls

    seen = []
    monkeypatch.setattr(ls, 'bring_up', lambda node, name, *a, **k: seen.append(name) or True)
    assert ls.recheck(_Node(), ['controller_server', 'planner_server'], {}, 1.0, 0.0)
    assert seen == ['controller_server', 'planner_server']
