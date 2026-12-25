import pytest


def test_probes_says_what_each_one_is_and_runs(verge):
    verge.SimulatedBench("bench")
    ours, stock = verge.probes()
    assert (ours.serial, ours.board, ours.build) == ("CJ3E7A91C2", "standalone MCU-Link", "14d05d4")
    assert (stock.firmware, stock.build) == ("NXP's firmware V3.172", None)
    assert ours.serial_ports == ["/dev/ttyACM0"]
    assert str(ours) == "CJ3E7A91C2: standalone MCU-Link, Verge, build 14d05d4"


def test_probes_says_why_one_could_not_be_asked(verge):
    verge.SimulatedBench("denied")
    [probe] = verge.probes()
    assert probe.problem == "this user may not open it"


def test_a_serial_number_picks_the_probe(verge):
    bench = verge.SimulatedBench()
    bench.add_pro("EV00000001")
    bench.add_pro("EV00000002")
    with verge.open("EV00000002") as probe:
        assert probe.info.serial == "EV00000002"
        probe.power_on()
    assert not any(line.startswith("1-1: AUX") for line in bench.log)


def test_two_pros_need_a_serial_number(verge):
    bench = verge.SimulatedBench()
    bench.add_pro("EV00000001")
    bench.add_pro("EV00000002")
    with pytest.raises(verge.MultipleProbes, match="EV00000001.*EV00000002"):
        verge.open()
    assert not any("AUX" in line for line in bench.log)


def test_a_missing_serial_number_is_named_with_what_is_attached(verge, pro):
    with pytest.raises(verge.ProbeNotFound, match="serial EV99999999. Attached: CJ3E7A91C2"):
        verge.open("EV99999999")


def test_an_empty_bench(verge):
    verge.SimulatedBench()
    assert verge.probes() == []
    with pytest.raises(verge.ProbeNotFound, match="no MCU-Link is attached"):
        verge.open()


@pytest.mark.parametrize(
    ("scenario", "exception", "message"),
    [
        ("ours-pro-aux-taken", "ProbeBusy", "CJ3E7A91C2.*in use by another program"),
        ("busy", "ProbeBusy", "CJ3E7A91C2.*another program has it open"),
        ("denied", "VergeError", "CJ3E7A91C2.*this user may not open it"),
        ("pro", "NotSupported", "QK7RM2VTX8D41 runs NXP's firmware V3.172, not Verge"),
        ("pro-swd-jumper", "NotSupported", "SWD jumper"),
        ("isp", "NotSupported", "in ISP mode"),
    ],
)
def test_opening_says_why_it_cannot(verge, scenario, exception, message):
    verge.SimulatedBench(scenario)
    with pytest.raises(getattr(verge, exception), match=message) as raised:
        verge.open()
    assert type(raised.value) is getattr(verge, exception)


def test_every_exception_is_a_verge_error(verge):
    for name in ["ProbeNotFound", "MultipleProbes", "ProbeBusy", "ProbeDisconnected"]:
        assert issubclass(getattr(verge, name), verge.VergeError)
    for name in ["NotSupported", "CaptureFailed"]:
        assert issubclass(getattr(verge, name), verge.VergeError)


def test_a_debugger_can_hold_the_probe(verge):
    verge.SimulatedBench("ours-pro-debugger")
    with verge.open() as probe:
        assert len(probe.record(0.1)) == 2500
