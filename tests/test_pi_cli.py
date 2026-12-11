import io
import json
from embed_tracker.actuators.mock import MockActuator
from embed_tracker.cli.pi_cli import main, run_session_stream
from embed_tracker.core.config import DEFAULT_CONFIG


def test_json_session_handles_valid_commands_rejects_nan_and_cleans_up_on_eof():
    act = MockActuator(DEFAULT_CONFIG["servo"])
    act.initialize()
    stdin = io.StringIO(
        '{"cmd":"set","pan":95.0,"tilt":85.0}\n'
        '{"cmd":"set","pan":NaN,"tilt":90.0}\n'
        '{"cmd":"laser","armed":true,"on":true}\n'
        '{"cmd":"status"}\n'
    )
    stdout = io.StringIO()

    run_session_stream(stdin, stdout, act, DEFAULT_CONFIG["servo"])

    lines = [json.loads(x) for x in stdout.getvalue().splitlines()]
    assert lines[0]["ok"] is True and lines[0]["pan"] == 95.0
    assert lines[1]["ok"] is False
    assert lines[2]["ok"] is True and lines[2]["laser_on"] is True
    assert lines[3]["ok"] is True
    # EOF cleanup guarantees emergency_stop
    assert act.released is True
    assert act.current_pose.laser_on is False


def test_pi_cli_servo_set_mock_succeeds(capsys):
    rc = main(["--mock", "servo", "set", "95", "85", "--hold-s", "0"])
    assert rc == 0
    out = json.loads(capsys.readouterr().out)
    assert out == {"pan": 95.0, "tilt": 85.0}
