import numpy as np
import pytest


@pytest.fixture
def recording(verge, pro, tmp_path):
    """A recording of two seconds, and the samples in it."""
    path = tmp_path / "run.tickwave"
    with verge.open() as probe:
        probe.power_on()
        return path, probe.record(2, path=path)


@pytest.mark.parametrize("given", [str, lambda path: path, lambda path: path.read_bytes()])
def test_a_recording_is_summed_up(verge, recording, given):
    path, samples = recording
    summary = verge.summary(given(path))
    # The file runs on for a moment after the samples.
    assert summary.seconds == pytest.approx(2, abs=0.01)
    assert summary.samples == pytest.approx(len(samples), rel=0.01)
    assert summary.unmeasured == pytest.approx(0, abs=1e-3)
    assert summary.current == pytest.approx(samples.current.mean(), rel=0.01)
    assert summary.peak_current == pytest.approx(samples.current.max(), rel=1e-3)
    assert summary.voltage == pytest.approx(samples.voltage.mean(), rel=1e-3)
    watts = (samples.current * samples.voltage).mean()
    assert summary.power == pytest.approx(watts, rel=0.01)
    assert summary.energy == pytest.approx(summary.power * summary.seconds, rel=1e-3)
    assert summary.charge == pytest.approx(summary.current * summary.seconds, rel=1e-3)
    # The simulated board wakes to 5 mA for 10 ms of each 100.
    wake_ups = summary.wake_ups
    assert wake_ups.count in (19, 20)
    assert wake_ups.every == pytest.approx(0.1, rel=0.01)
    assert wake_ups.seconds == pytest.approx(0.01, rel=0.01)
    assert wake_ups.asleep_current == pytest.approx(np.median(samples.current), rel=0.01)
    assert wake_ups.awake_current == pytest.approx(5e-3, rel=0.01)
    assert wake_ups.charge == pytest.approx(50e-6, rel=0.01)


def test_a_recording_without_wake_ups_has_none(verge, pro, tmp_path):
    with verge.open() as probe:
        probe.power_on()
        probe.record(0.05, path=tmp_path / "run.tickwave")
    assert verge.summary(tmp_path / "run.tickwave").wake_ups is None


def test_what_cannot_be_summed_up(verge, recording, tmp_path):
    path, _ = recording
    with pytest.raises(FileNotFoundError, match="missing.tickwave"):
        verge.summary(tmp_path / "missing.tickwave")
    (tmp_path / "run.csv").write_text("time_ns,millivolts\n")
    with pytest.raises(ValueError, match="run.csv: .*This takes a .tickwave recording"):
        verge.summary(tmp_path / "run.csv")
    with pytest.raises(ValueError, match="the recording: .*This takes a .tickwave recording"):
        verge.summary(b"")
    cut = path.read_bytes()[: path.stat().st_size // 2]
    (tmp_path / "cut.tickwave").write_bytes(cut)
    for given in (cut, tmp_path / "cut.tickwave"):
        with pytest.raises(ValueError, match="Open it in verge-gui, which repairs it"):
            verge.summary(given)
    with pytest.raises(TypeError):
        verge.summary(3)


def test_a_recording_of_a_board_without_power(verge, tmp_path):
    verge.SimulatedBench("ours-pro")
    with verge.open() as probe, pytest.raises(verge.NotPowered):
        probe.record(1, path=tmp_path / "run.tickwave")
    with pytest.raises(verge.NotPowered, match="run.tickwave: it read 0 V from start to end"):
        verge.summary(tmp_path / "run.tickwave")
