import pytest


def test_the_supply_switches_and_stays_when_the_probe_closes(verge, pro):
    with verge.open() as probe:
        assert not probe.power_is_on()
        probe.power_on()
        assert probe.power_is_on()
    with verge.open() as probe:
        assert probe.power_is_on()
        probe.power_off()
        assert not probe.power_is_on()


def test_only_a_pro_has_a_supply(verge):
    verge.SimulatedBench("ours-plain")
    with verge.open() as probe:
        with pytest.raises(verge.NotSupported, match="CJ3E7A91C2 is not an MCU-Link Pro"):
            probe.power_on()
        with pytest.raises(verge.NotSupported, match="no energy measurement"):
            probe.record(1)
        assert probe.set_pins(high=0).outputs == (True, False, False, False)


def test_pins_are_driven_and_let_go(verge, pro):
    with verge.open() as probe:
        assert probe.read_pins().levels == (False,) * 4
        driven = probe.set_pins(high=(0, 2), low=[1])
        assert driven.levels == (True, False, True, False)
        assert driven.outputs == (True, True, True, False)
        assert probe.set_pins(high=3).levels[3]
        let_go = probe.set_pins(input=range(4))
        assert (let_go.levels, let_go.outputs) == ((False,) * 4, (False,) * 4)


def test_an_input_reads_what_holds_it(verge):
    verge.SimulatedBench("ours-pro-held")
    with verge.open() as probe:
        assert probe.read_pins().levels == (False, False, False, True)


def test_pins_that_change_direction_together(verge, pro):
    with verge.open() as probe:
        with pytest.raises(ValueError, match="CJ3E7A91C2: DIO0, DIO1, DIO2 change direction"):
            probe.set_pins(high=0)
        assert probe.read_pins().outputs == (False,) * 4


@pytest.mark.parametrize("pins", [{"high": 4}, {"low": [-1]}, {"high": 3, "low": 3}])
def test_pins_that_cannot_be(verge, pro, pins):
    with verge.open() as probe, pytest.raises(ValueError, match="DIO"):
        probe.set_pins(**pins)


def test_a_jumper_that_turns_the_pins_off(verge):
    verge.SimulatedBench("ours-pro-j15")
    with verge.open() as probe:
        with pytest.raises(verge.NotSupported, match="J15"):
            probe.read_pins()
        probe.power_on()


def test_an_unplugged_probe(verge, pro):
    with verge.open() as probe:
        pro.unplug()
        with pytest.raises(verge.ProbeDisconnected, match="CJ3E7A91C2.*left the bus"):
            probe.power_on()
        with pytest.raises(verge.ProbeDisconnected):
            probe.read_pins()
        with pytest.raises(verge.ProbeDisconnected):
            probe.record(1)


def test_a_closed_probe(verge, pro):
    with verge.open() as probe:
        pass
    probe.close()
    with pytest.raises(verge.VergeError, match="CJ3E7A91C2 is closed"):
        probe.power_on()
