"""``VideoStreamAgent.start`` needs only the host, and still takes the earlier arguments."""

import pytest

from feagi.agent import video


@pytest.fixture
def agent(monkeypatch, tmp_path):
    seen = {}
    monkeypatch.setattr(video.Camera, "register", staticmethod(lambda **kwargs: object()))
    monkeypatch.setattr(video.brain_input, "configure", lambda **kwargs: seen.update(kwargs))
    monkeypatch.setattr(video.brain_input, "connect", lambda: None)
    monkeypatch.setattr(video.brain_input, "disconnect", lambda: None)
    path = tmp_path / "video.mp4"
    path.write_bytes(b"")
    stream = video.VideoStreamAgent(str(path), auto_detect=False, agent_id="video_streamer")
    stream.seen = seen
    return stream


def test_the_host_is_enough(agent):
    assert agent.start(feagi_host="127.0.0.1") is None
    assert agent.seen["feagi_port"] is None
    assert agent.seen["motor_port"] is None and agent.seen["transport"] is None


def test_earlier_arguments_are_still_passed_on(agent):
    old = dict(
        feagi_port=1234,
        motor_port=1,
        api_port=2,
        transport="x",
        feagi_http_timeout_s=3.0,
        heartbeat_interval_s=4.0,
        heartbeat_join_timeout_s=5.0,
    )
    agent.start(feagi_host="127.0.0.1", **old)
    assert {name: agent.seen[name] for name in old} == old


def test_start_raises_when_feagi_does_not_answer(agent, monkeypatch):
    def refuse():
        raise RuntimeError("no answer")

    monkeypatch.setattr(video.brain_input, "connect", refuse)
    with pytest.raises(RuntimeError, match="no answer"):
        agent.start(feagi_host="127.0.0.1")
    assert not agent._started
