import re
import runpy
import signal
import threading
import time
from pathlib import Path

import pytest

EXAMPLES = Path(__file__).parents[1] / "examples"


def test_nightly(verge, monkeypatch, tmp_path, capsys):
    bench = verge.SimulatedBench()
    bench.add_pro("EV3E7A91C2")
    monkeypatch.setattr(time, "sleep", bench.stall)
    monkeypatch.chdir(tmp_path)
    # The simulated board draws 518 uA on average.
    with pytest.raises(SystemExit, match="FAIL: the limit is 250 uA"):
        runpy.run_path(str(EXAMPLES / "nightly.py"))
    assert capsys.readouterr().out == "average 517.8 uA, asleep 20.0 uA, 299 wake-ups\n"
    [file] = tmp_path.glob("night-*.tickwave")
    assert verge.summary(file).samples >= 750_000


def test_live(verge, capsys):
    verge.SimulatedBench("ours-pro", pace=1.0)
    with verge.open() as probe:
        probe.power_on()
    threading.Timer(1.3, signal.raise_signal, [signal.SIGINT]).start()
    with pytest.raises(KeyboardInterrupt):
        runpy.run_path(str(EXAMPLES / "live.py"))
    lines = capsys.readouterr().out.splitlines()
    assert len(lines) == 2
    # A chunk holds all that has come by then, so its average varies.
    assert all(re.fullmatch(r" +[56]\d\d\.\d uA, at most 4997\.4", line) for line in lines), lines
