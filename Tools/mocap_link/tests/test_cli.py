from pathlib import Path

from mocap_link.cli import main


EXAMPLE = Path(__file__).resolve().parents[1] / "config.example.yaml"


def test_check_config_does_not_open_network(capsys):
    result = main(["--config", str(EXAMPLE), "--check-config"])
    output = capsys.readouterr().out
    assert result == 0
    assert "192.168.20.46:3883" in output
    assert "192.168.2.1:14550" in output
    assert "VISION" in output


def test_cli_override_is_applied(capsys):
    result = main([
        "--config", str(EXAMPLE),
        "--vrpn-server", "127.0.0.1",
        "--rate-hz", "30",
        "--check-config",
    ])
    output = capsys.readouterr().out
    assert result == 0
    assert "127.0.0.1:3883" in output
    assert "30.0 Hz" in output


def test_invalid_config_returns_nonzero(tmp_path, capsys):
    bad = tmp_path / "bad.yaml"
    bad.write_text("not: [valid")
    assert main(["--config", str(bad), "--check-config"]) == 2
