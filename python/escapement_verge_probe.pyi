"""Use an MCU-Link probe that runs Verge from Python: find it, switch a Pro's supply, use its DIO
pins, and record what a board draws.

    import escapement_verge_probe as verge

    with verge.open("EV3E7A91C2") as probe:
        probe.power_on()
        samples = probe.record(10)
    print(f"{samples.current.mean() * 1e6:.1f} uA")"""

import os
from collections.abc import Iterator, Sequence
from types import TracebackType
from typing import Literal, Self, final

import numpy as np
from numpy.typing import NDArray

def probes() -> list[ProbeInfo]:
    """Find the attached MCU-Links and what each one runs.

    This opens each probe to ask, and changes nothing."""

def open(serial: str | None = None) -> Probe:
    """Open a probe that runs Verge.

    `serial` is its serial number, as `probes` or `verge list` gives it. Without one, this opens
    the only attached probe that runs Verge, and raises MultipleProbes if there are several.

    Until you close it, no other program can record through the probe. A debugger can use it
    meanwhile."""

def summary(recording: str | os.PathLike[str] | bytes) -> Summary:
    """Sum up a recording: what the board drew on average, its energy, and its wake-ups.

    `recording` is the path of a .tickwave file, or the bytes of one. A recording whose voltage is
    0 V from start to end raises `NotPowered`."""

@final
class ProbeInfo:
    """What an attached probe is and runs, as it was when it was looked for."""

    @property
    def serial(self) -> str | None:
        """The serial number to open it by. None if it doesn't report one, as in ISP mode."""

    @property
    def board(self) -> str:
        """The board, such as "MCU-Link Pro"."""

    @property
    def firmware(self) -> str:
        """The firmware in words, such as "Verge, build v0.3.0" or "NXP's firmware V3.172"."""

    @property
    def build(self) -> str | None:
        """The Verge build it runs, such as "v0.3.0". None if it doesn't run Verge."""

    @property
    def serial_ports(self) -> list[str]:
        """Its serial ports, such as ["/dev/ttyACM0"] or ["COM5"]. They can change when you plug
        things in again."""

    @property
    def problem(self) -> str | None:
        """Why it couldn't be asked what it runs, for example because another program has it open.
        None if it answered."""

@final
class Probe:
    """An open probe, from `open`.

    Use it in a `with` block, or close it yourself. The supply and the pins stay as you left them
    when it closes. A capture stops."""

    @property
    def info(self) -> ProbeInfo:
        """What the probe is and runs, as it was when it was opened."""

    def power_on(self) -> None:
        """Turn on the supply that powers your board through the Pro.

        It gives 3.3 V, or 1.8 V with J5 fitted, and reaches your board through J6. It stays on when
        your program ends. Give the board a moment to start before you measure it."""

    def power_off(self) -> None:
        """Turn off the supply that powers your board through the Pro."""

    def power_is_on(self) -> bool:
        """Whether the Pro's supply is switched on. This is the switch, not a measurement: a board with
        its own supply can be running while it is off."""

    def read_pins(self) -> Pins:
        """Read the four DIO pins."""

    def set_pins(
        self,
        *,
        high: int | Sequence[int] = (),
        low: int | Sequence[int] = (),
        input: int | Sequence[int] = (),
    ) -> Pins:
        """Drive DIO pins high or low, or make them inputs again. The rest stay as they are.

        Each argument is a pin from 0 to 3, or several, as in `high=3` or `low=(0, 1, 2)`. All the
        changes happen together. On a Pro, DIO0 to DIO2 change direction together, so one call has
        to name all three. The pins stay as you set them when your program ends. Returns the pins
        after the change."""

    def record(
        self,
        seconds: float,
        *,
        rate: int = 25000,
        range: Literal["auto", "high"] = "auto",
        path: str | os.PathLike[str] | None = None,
        join: bool = False,
        replace: bool = False,
    ) -> Samples:
        """Record what the board draws for `seconds`, and return the samples.

        This waits until the recording is done. If it fails or you press Ctrl-C, there are no
        samples, only the file at `path`. Use `capture` to keep them, or to do something else
        meanwhile. See `capture` for the other arguments. The file can run a few milliseconds past
        `seconds`, until the probe has stopped."""

    def capture(
        self,
        *,
        rate: int = 25000,
        range: Literal["auto", "high"] = "auto",
        path: str | os.PathLike[str] | None = None,
        join: bool = False,
        replace: bool = False,
    ) -> Capture:
        """Start measuring what the board draws, and return the capture while it runs.

        Use it in a `with` block, which stops the capture at its end:

            with probe.capture() as capture:
                run_the_test()
            samples = capture.read()

        `rate` is how many samples to take each second, from 1 to 100,000. Samples you haven't taken
        yet need 26 bytes of memory each.

        `range` is "auto", which switches between the two current ranges, or "high", which stays on
        the high one. See "The two current ranges" in verge's guide for what each costs.

        `path` also writes the capture to a new file. Its ending picks the format: .tickwave, .csv, or
        .sr for PulseView.

        If the probe runs a capture already, this raises `CaptureFailed`. `join=True` follows that
        capture, at the rate and range it has, and leaves it running. `replace=True` ends it and starts
        a new one, which loses the old one's energy total.

        A capture that read 0 V from start to end raises `NotPowered` as it stops: nothing powered the
        board, so its current says nothing. `read` still gives the samples.

        If the current jumper, J18, has moved since the last capture, the probe calibrates first. That
        cuts your board's power for about 0.2 seconds."""

    def close(self) -> None:
        """Stop a capture under way and let the probe go."""

    def __enter__(self) -> Self: ...
    def __exit__(
        self,
        exception_type: type[BaseException] | None,
        exception: BaseException | None,
        traceback: TracebackType | None,
    ) -> None: ...

@final
class Pins:
    """The DIO pins, DIO0 first."""

    @property
    def levels(self) -> tuple[bool, bool, bool, bool]:
        """Whether each pin is high."""

    @property
    def outputs(self) -> tuple[bool, bool, bool, bool]:
        """Whether the probe drives each pin. The others are inputs."""

@final
class Capture:
    """A capture under way, or one that has ended.

    The probe is read in the background, so nothing is lost while your code does other work. The
    samples wait in memory until you take them with `read` or `chunks`, which hand each one over
    once.

    A `with` block stops the capture at its end. If the capture failed meanwhile, for example
    because the probe was unplugged, the block raises the reason. `read` still gives the samples
    from before that."""

    @property
    def rate(self) -> float:
        """Samples a second. The probe's timer runs close to the rate you asked for, not always at it."""

    @property
    def running(self) -> bool:
        """Whether the capture is still under way."""

    def read(self) -> Samples:
        """Take the samples that have come since the last call, without waiting for more.

        Once the capture has failed and every sample from before that is taken, this raises the
        reason."""

    def chunks(self, seconds: float = 0.1) -> Iterator[Samples]:
        """Follow the capture: an iterator over its samples as they come, until it ends.

        Each chunk covers at least `seconds`, and more if your code took longer than that over the
        last one. If the capture fails, the iterator gives the samples from before that, then
        raises the reason."""

    def stop(self) -> None:
        """Stop the capture and finish its file. A capture that was joined keeps running in the probe.

        Does nothing if the capture has ended already. Raises the reason if it failed."""

    def __enter__(self) -> Self: ...
    def __exit__(
        self,
        exception_type: type[BaseException] | None,
        exception: BaseException | None,
        traceback: TracebackType | None,
    ) -> None: ...

@final
class Samples:
    """Samples in the order the probe took them, one numpy array for each quantity.

    The arrays are all as long as `len()` of this, and index `i` in each is the same sample."""

    @property
    def time(self) -> NDArray[np.float64]:
        """When each sample was taken, in seconds since the recording started. In a .tickwave file of
        it, that is the time since the file's first tick."""

    @property
    def voltage(self) -> NDArray[np.float64]:
        """The board's supply voltage, in volts."""

    @property
    def current(self) -> NDArray[np.float64]:
        """The current into the board, in amps."""

    @property
    def high_range(self) -> NDArray[np.bool_]:
        """Where the probe measured on its high current range rather than the low one."""

    @property
    def under_range(self) -> NDArray[np.bool_]:
        """Where the current was too small for the high range, so it isn't accurate."""

    @property
    def rate(self) -> float:
        """Samples a second."""

    @property
    def lost(self) -> int:
        """How many samples are missing because the computer didn't read them in time. `time` jumps
        where they were."""

    @property
    def gaps(self) -> list[tuple[float, float]]:
        """Where the missing samples were: the start and end of each stretch without them, in seconds."""

    def __len__(self) -> int: ...

@final
class Summary:
    """What a board drew over a whole recording."""

    @property
    def seconds(self) -> float:
        """How long the recording is."""

    @property
    def samples(self) -> int:
        """How many samples it holds."""

    @property
    def unmeasured(self) -> float:
        """How many of its seconds no sample covers. The other figures leave them out."""

    @property
    def voltage(self) -> float:
        """The average supply voltage, in volts."""

    @property
    def current(self) -> float:
        """The average current, in amps."""

    @property
    def peak_current(self) -> float:
        """The highest current, in amps."""

    @property
    def power(self) -> float:
        """The average power, in watts."""

    @property
    def energy(self) -> float:
        """The energy the board used, in joules."""

    @property
    def charge(self) -> float:
        """The charge the board used, in coulombs."""

    @property
    def wake_ups(self) -> WakeUps | None:
        """The board's wake-ups. None for a board that never slept, or never woke."""

@final
class WakeUps:
    """How a board that sleeps and wakes spent its time.

    A wake-up starts when the current rises above the recording's average. It ends when the current
    has fallen halfway from that average to what the board draws asleep."""

    @property
    def count(self) -> int:
        """How many wake-ups there were."""

    @property
    def every(self) -> float | None:
        """The average time from one wake-up's start to the next one's, in seconds. None if there was
        only one."""

    @property
    def seconds(self) -> float:
        """How long a wake-up took on average, in seconds."""

    @property
    def awake_current(self) -> float:
        """The average current during a wake-up, in amps."""

    @property
    def asleep_current(self) -> float:
        """The average current between wake-ups, in amps."""

    @property
    def charge(self) -> float:
        """The charge a wake-up used on average, in coulombs."""

class VergeError(Exception):
    """A probe could not do what was asked. The message names the probe and the reason."""

class ProbeNotFound(VergeError):
    """No probe is attached, or none with the serial number asked for."""

class MultipleProbes(VergeError):
    """Several probes could be meant. Name one by its serial number."""

class ProbeBusy(VergeError):
    """Another program is using the probe."""

class ProbeDisconnected(VergeError):
    """The probe left USB while it was in use."""

class NotSupported(VergeError):
    """The probe's board or firmware doesn't have what was asked for, or a jumper turns it off."""

class CaptureFailed(VergeError):
    """A capture could not start, or it ended before it was told to."""

class NotPowered(VergeError):
    """The voltage was 0 V from start to end, so the current says nothing about the board."""
