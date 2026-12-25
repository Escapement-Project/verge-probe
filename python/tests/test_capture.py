import csv
import signal
import subprocess
import sys
import textwrap
import threading
import time

import numpy as np
import pytest

STOP = "AUX 900b"


@pytest.fixture
def pro(verge, pro):
    """The same, with its supply on."""
    with verge.open() as probe:
        probe.power_on()
    return pro


@pytest.fixture
def slow_pro(verge):
    """An MCU-Link Pro in real time, its supply on."""
    bench = verge.SimulatedBench("ours-pro", pace=1.0)
    with verge.open() as probe:
        probe.power_on()
    return bench


def test_a_recording_is_as_long_as_asked(verge, pro):
    with verge.open() as probe:
        samples = probe.record(1.5, rate=10_000)
    assert (len(samples), samples.rate, samples.lost) == (15_000, 10_000.0, 0)
    assert np.allclose(np.diff(samples.time), 1e-4)
    assert samples.time[0] == 0
    # The simulated board sleeps at 20 uA and wakes to 5 mA a tenth of the time.
    assert np.median(samples.current) == pytest.approx(20e-6, rel=0.01)
    assert samples.current.max() == pytest.approx(5e-3, rel=0.01)
    assert samples.voltage.mean() == pytest.approx(3.3, rel=0.01)
    assert samples.high_range.mean() == pytest.approx(0.1)


@pytest.mark.parametrize("ranges", ["auto", "high"])
def test_the_arrays_hold_what_the_librarys_csv_does(verge, pro, tmp_path, ranges):
    with verge.open() as probe:
        samples = probe.record(0.5, range=ranges, path=tmp_path / "run.csv")
    with open(tmp_path / "run.csv") as file:
        rows = list(csv.DictReader(file))[: len(samples)]
    assert len(rows) == 12_500

    def column(name):
        return np.array([int(row[name]) for row in rows])

    assert np.array_equal(np.round(samples.time * 1e9), column("time_ns"))
    assert np.array_equal(np.round(samples.voltage * 1e3), column("millivolts"))
    assert np.array_equal(np.round(samples.current * 1e9), column("nanoamps"))
    written = np.array([row["range"] for row in rows])
    assert np.array_equal(samples.high_range, written != "low")
    assert np.array_equal(samples.under_range, written == "under")
    assert samples.under_range.any() == (ranges == "high")


def test_a_minute_at_the_top_rate(verge, pro):
    with verge.open() as probe:
        samples = probe.record(60, rate=100_000)
    assert (len(samples), samples.lost) == (6_000_000, 0)


def test_lost_samples_are_counted_where_they_were(verge, slow_pro):
    with verge.open() as probe:
        threading.Timer(0.2, slow_pro.stall, [0.3]).start()
        samples = probe.record(1, rate=100_000)
    assert samples.lost > 20_000
    assert len(samples) + samples.lost == 100_000
    jumps = np.flatnonzero(np.diff(samples.time) > 1.5e-5)
    before, after = samples.time[jumps] + 1e-5, samples.time[jumps + 1]
    assert np.allclose(samples.gaps, np.column_stack([before, after]))
    assert sum(end - start for start, end in samples.gaps) * 100_000 == pytest.approx(samples.lost)


def test_only_samples_asked_for_count_as_lost(verge, slow_pro):
    with verge.open() as probe:
        threading.Timer(0.7, slow_pro.stall, [0.6]).start()
        samples = probe.record(1, rate=100_000)
    assert samples.time[-1] < 0.9
    assert len(samples) + samples.lost == 100_000
    [(start, end)] = samples.gaps
    assert start == pytest.approx(samples.time[-1] + 1e-5)
    assert end == pytest.approx(1)


def test_a_capture_without_gaps_says_so(verge, pro):
    with verge.open() as probe:
        assert probe.record(0.1).gaps == []


def test_a_capture_runs_beside_other_work_until_it_is_stopped(verge, slow_pro):
    with verge.open() as probe:
        with probe.capture(rate=10_000) as capture:
            assert capture.running
            time.sleep(0.3)
            probe.power_off()
            time.sleep(0.3)
        assert not capture.running
        samples = capture.read()
        assert 0.5 < samples.time[-1] < 1.0
        off = samples.time[samples.voltage < 1]
        assert 0.2 < off[0] < 0.5
        assert len(capture.read()) == 0
        # The probe takes the next one.
        probe.power_on()
        assert len(probe.record(0.1)) == 2500


def test_a_program_busy_with_its_pins_loses_nothing(verge, slow_pro):
    with verge.open() as probe:
        with probe.capture(rate=100_000) as capture:
            for _ in range(5000):
                probe.set_pins(high=3)
                probe.set_pins(low=3)
        samples = capture.read()
    assert samples.lost == 0
    assert len(samples) > 100_000


def test_a_command_does_not_wait_for_a_slow_captures_next_sample(verge, slow_pro):
    with verge.open() as probe, probe.capture(rate=1):
        started = time.monotonic()
        for _ in range(20):
            probe.read_pins()
        assert time.monotonic() - started < 0.5


def test_a_capture_is_followed_in_chunks(verge, slow_pro):
    chunks = []
    with verge.open() as probe, probe.capture(rate=10_000) as capture:
        for samples in capture.chunks(0.1):
            chunks.append(samples)
            if len(chunks) == 2:
                time.sleep(0.35)  # longer than a chunk
            if len(chunks) == 5:
                break
    chunks.append(capture.read())
    assert all(len(samples) >= 1000 for samples in chunks[:-1])
    assert len(chunks[2]) >= 3000
    together = np.concatenate([samples.time for samples in chunks])
    assert np.array_equal(np.round(together * 10_000), np.arange(len(together)))


def test_chunks_end_with_the_capture(verge, slow_pro):
    with verge.open() as probe, probe.capture(rate=10_000) as capture:
        threading.Timer(0.35, capture.stop).start()
        chunks = [len(samples) for samples in capture.chunks(0.1)]
    assert len(chunks) == 4
    assert 0 < chunks[-1] < 1000


def test_chunks_come_as_they_are_ready(verge, slow_pro):
    with verge.open() as probe, probe.capture(rate=10_000) as capture:
        started = time.monotonic()
        next(iter(capture.chunks(0.2)))
        assert 0.1 < time.monotonic() - started < 0.5
        for _ in capture.chunks(0.1):
            break
        assert capture.running
    assert any(STOP in line for line in slow_pro.log)


def test_a_probe_is_unplugged_while_it_records(verge, pro):
    with verge.open() as probe:
        pro.unplug(after=2)
        with pytest.raises(verge.ProbeDisconnected, match="CJ3E7A91C2.*left the bus"):
            probe.record(10)


def test_what_came_before_a_failure_can_be_read(verge, pro):
    with verge.open() as probe:
        pro.unplug(after=2)
        with pytest.raises(verge.ProbeDisconnected), probe.capture() as capture:
            while capture.running:
                time.sleep(0.01)
        samples = capture.read()
        assert 1.9 < samples.time[-1] < 2.0
        with pytest.raises(verge.ProbeDisconnected):
            capture.read()
        with pytest.raises(verge.ProbeDisconnected):
            next(iter(capture.chunks()))


def test_the_blocks_own_exception_comes_first(verge, pro):
    with verge.open() as probe, pytest.raises(LookupError), probe.capture():
        pro.unplug()
        time.sleep(0.2)
        raise LookupError


@pytest.mark.parametrize(
    ("happens", "message"),
    [
        ("fail_capture", "CJ3E7A91C2: the probe's measurement failed after 0"),
        ("stop_capture", "CJ3E7A91C2: another program stopped the capture after 0"),
    ],
)
def test_a_capture_that_ends_early_is_no_short_recording(verge, slow_pro, happens, message):
    with verge.open() as probe:
        threading.Timer(0.2, getattr(slow_pro, happens)).start()
        with pytest.raises(verge.CaptureFailed, match=message):
            probe.record(5)


def test_ctrl_c_ends_a_recording(verge, slow_pro, tmp_path):
    path = tmp_path / "run.csv"
    with verge.open() as probe:
        threading.Timer(0.3, signal.raise_signal, [signal.SIGINT]).start()
        started = time.monotonic()
        with pytest.raises(KeyboardInterrupt):
            probe.record(30, path=path)
        assert time.monotonic() - started < 1
        assert any(STOP in line for line in slow_pro.log)
        assert len(path.read_text().splitlines()) > 5000
        assert len(probe.record(0.1)) == 2500


@pytest.mark.skipif(sys.platform == "win32", reason="sends a Unix signal")
def test_ctrl_c_ends_a_script(module_path):
    script = f"""
        import sys
        sys.path.insert(0, {str(module_path)!r})
        import escapement_verge_probe as verge
        bench = verge.SimulatedBench("ours-pro", pace=1.0)
        verge.open().power_on()
        try:
            with verge.open() as probe, probe.capture() as capture:
                print("ready", flush=True)
                for samples in capture.chunks(60):
                    pass
        finally:
            print(bench.log[-1], flush=True)
    """
    process = subprocess.Popen(
        [sys.executable, "-c", textwrap.dedent(script)],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    assert process.stdout.readline() == "ready\n"
    time.sleep(0.2)
    process.send_signal(signal.SIGINT)
    out, err = process.communicate(timeout=2)
    assert STOP in out
    assert err.rstrip().endswith("KeyboardInterrupt")


def test_other_threads_run_while_one_waits(verge, slow_pro):
    ticks = 0

    def tick():
        nonlocal ticks
        while not done.is_set():
            ticks += 1
            time.sleep(0.01)

    done = threading.Event()
    thread = threading.Thread(target=tick)
    with verge.open() as probe:
        thread.start()
        probe.record(0.5)
        done.set()
    thread.join()
    # One or two if they did not. macOS makes each of its sleeps several times longer.
    assert ticks > 5


def test_a_dropped_probe_stops_its_capture(verge, slow_pro):
    capture = verge.open().capture()
    assert capture.running
    del capture
    time.sleep(0.2)
    assert any(STOP in line for line in slow_pro.log)
    verge.open().close()


def test_a_script_that_forgets_to_stop_still_finishes_its_file(module_path, tmp_path):
    path = tmp_path / "run.csv"
    script = f"""
        import sys, time
        sys.path.insert(0, {str(module_path)!r})
        import escapement_verge_probe as verge
        # Faster than the file can be written, so some of it is still to come at the end.
        bench = verge.SimulatedBench("ours-pro")
        probe = verge.open()
        capture = probe.capture(rate=100_000, path={str(path)!r})
        time.sleep(0.1)
        print(len(capture.read()))
    """
    done = subprocess.run(
        [sys.executable, "-c", textwrap.dedent(script)],
        stdout=subprocess.PIPE,
        text=True,
        timeout=30,
        check=True,
    )
    with path.open() as file:
        written = sum(1 for _ in file) - 1
    assert written >= int(done.stdout) > 100_000


def test_one_capture_at_a_time(verge, slow_pro):
    with verge.open() as probe, probe.capture() as capture:
        for how in ({}, {"join": True}, {"replace": True}):
            with pytest.raises(
                verge.CaptureFailed, match="CJ3E7A91C2: a capture is running already$"
            ):
                probe.record(1, **how)
        assert capture.running


def test_a_capture_left_running_is_not_ended_unasked(verge):
    bench = verge.SimulatedBench("ours-pro-energy")
    with verge.open() as probe:
        with pytest.raises(
            verge.CaptureFailed, match="join=True follows it, and replace=True ends"
        ):
            probe.record(1)
        assert probe.record(1, join=True).rate == 1000
        assert not any(STOP in line for line in bench.log)
        with pytest.raises(ValueError, match="pass one"):
            probe.record(1, join=True, replace=True)


def test_a_capture_left_running_is_replaced_when_told(verge):
    bench = verge.SimulatedBench("ours-pro-energy")
    with verge.open() as probe:
        probe.power_on()
        assert probe.record(1, replace=True).rate == 25_000
        assert STOP in bench.log[-1]
        # With none running, there is nothing to replace.
        assert probe.record(1, replace=True).rate == 25_000


def test_a_board_without_power_is_no_low_current(verge, tmp_path):
    verge.SimulatedBench("ours-pro")
    supply_off = "CJ3E7A91C2: it read 0 V from start to end. The Pro's own supply is off"
    with verge.open() as probe:
        with pytest.raises(verge.NotPowered, match=supply_off):
            probe.record(1, path=tmp_path / "run.csv")
        assert (tmp_path / "run.csv").exists()
        with pytest.raises(verge.NotPowered), probe.capture() as capture:
            pass
        samples = capture.read()
        assert len(samples) > 0
        assert samples.voltage.max() < 0.1
        # A board that had power for a part of it was measured.
        with probe.capture() as capture:
            while not len(capture.read()):
                pass
            probe.power_on()
            next(iter(capture.chunks(0.5)))


def test_a_capture_left_running_is_joined(verge):
    bench = verge.SimulatedBench("ours-pro-energy")
    with verge.open() as probe:
        samples = probe.record(1, join=True)
        assert (len(samples), samples.rate) == (1000, 1000.0)
        assert 0 <= samples.time[0] < 2e-3
        assert not any(STOP in line for line in bench.log)
        assert probe.record(1, join=True).rate == 1000


@pytest.mark.parametrize("name", ["run.tickwave", "run.csv", "run.sr"])
def test_a_file_is_written_beside_the_samples(verge, pro, tmp_path, name):
    with verge.open() as probe:
        assert len(probe.record(1, path=str(tmp_path / name))) == 25_000
        size = (tmp_path / name).stat().st_size
        assert size > 1000
        with pytest.raises(FileExistsError, match=name):
            probe.record(1, path=tmp_path / name)
        assert (tmp_path / name).stat().st_size == size


@pytest.mark.parametrize("name", ["run.tickwave", "run.csv"])
def test_a_file_that_cannot_be_made_leaves_no_capture(verge, pro, tmp_path, name):
    with verge.open() as probe:
        with pytest.raises(FileNotFoundError, match=name):
            probe.record(1, path=tmp_path / "missing" / name)
        assert STOP in pro.log[-1]
        assert len(probe.record(1)) == 25_000


@pytest.mark.parametrize(
    ("arguments", "message"),
    [
        ({"seconds": 0}, "seconds must be more than 0"),
        ({"seconds": float("nan")}, "seconds must be more than 0"),
        ({"seconds": 1, "rate": 0}, "rate must be 1 to 100000"),
        ({"seconds": 1, "rate": 100_001}, "rate must be 1 to 100000"),
        ({"seconds": 1, "rate": -1}, "rate must be 1 to 100000"),
        ({"seconds": 1, "range": "low"}, 'range must be "auto" or "high", not "low"'),
        ({"seconds": 1, "path": "run.txt"}, "run.txt: name the file .tickwave, .csv or .sr"),
    ],
)
def test_arguments_that_cannot_be(verge, pro, arguments, message):
    with verge.open() as probe:
        before = len(pro.log)
        with pytest.raises(ValueError, match=message):
            probe.record(**arguments)
        assert len(pro.log) == before


def test_without_numpy_everything_but_energy_works(module_path):
    script = f"""
        import sys
        sys.path.insert(0, {str(module_path)!r})
        sys.modules["numpy"] = None
        import escapement_verge_probe as verge
        bench = verge.SimulatedBench("ours-pro")
        with verge.open() as probe:
            probe.power_on()
            probe.read_pins()
            try:
                probe.record(1)
            except ImportError as error:
                print(error)
        assert not any("AUX 9009" in line for line in bench.log)
    """
    done = subprocess.run(
        [sys.executable, "-c", textwrap.dedent(script)],
        capture_output=True,
        text=True,
        timeout=30,
        check=False,
    )
    assert "numpy" in done.stdout, done.stderr
    assert done.returncode == 0, done.stderr
