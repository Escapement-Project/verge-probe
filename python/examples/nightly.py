"""Fail a nightly job if the board draws more than its budget."""

import sys
import time

import escapement_verge_probe as verge

path = time.strftime("night-%Y%m%dT%H%M%S.tickwave")
with verge.open("EV3E7A91C2") as probe:
    probe.power_off()
    time.sleep(2)
    probe.power_on()
    time.sleep(3)
    samples = probe.record(30, path=path)

night = verge.summary(path)
if night.wake_ups is None or night.wake_ups.count < 10:
    sys.exit("NOT VALID: the board's program isn't running")
average, asleep = night.current * 1e6, night.wake_ups.asleep_current * 1e6
print(f"average {average:.1f} uA, asleep {asleep:.1f} uA, {night.wake_ups.count} wake-ups")

if samples.lost > 0.005 * len(samples) or samples.under_range.mean() > 0.01:
    sys.exit("NOT VALID: samples are missing or were read on the wrong range")
if samples.voltage.min() < 3.0 or samples.voltage.max() > 3.6:
    sys.exit("NOT VALID: the supply isn't 3.3 V")
if average > 250:
    sys.exit("FAIL: the limit is 250 uA")
