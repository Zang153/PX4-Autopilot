import json

from mocap_link.session_log import SessionLog


def test_session_log_writes_jsonl_with_monotonic_and_wall_time(tmp_path):
    log = SessionLog(tmp_path, wall_time_ns=1_700_000_000_000_000_000, monotonic_ns=123)
    path = log.path
    log.write("config", rigid_body="sunray_zyx", wall_time_ns=1_700_000_000_000_000_001, monotonic_ns=124)
    log.write("tx", sequence=7, wall_time_ns=1_700_000_000_000_000_002, monotonic_ns=125)
    log.close()
    lines = [json.loads(line) for line in path.read_text().splitlines()]
    assert lines[0]["event"] == "session_start"
    assert lines[1]["event"] == "config"
    assert lines[1]["rigid_body"] == "sunray_zyx"
    assert lines[2]["sequence"] == 7
    assert lines[2]["monotonic_ns"] == 125
