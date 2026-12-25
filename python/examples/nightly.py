"""Fail a nightly job if the board draws more than its budget."""

import sys
import time

import numpy as np

import escapement_verge_probe as verge

with verge.open("EV3E7A91C2") as probe:
    probe.power_off()
    time.sleep(2)
    probe.power_on()
    time.sleep(3)
    night = probe.record(30, path=time.strftime("night-%Y%m%dT%H%M%S.csv"))

average = night.current.mean() * 1e6
asleep = np.median(night.current) * 1e6
awake = night.time[night.current > 1e-3]
wakes = np.count_nonzero(np.diff(awake, prepend=-1) > 5e-3)
print(f"average {average:.1f} uA, asleep {asleep:.1f} uA, {wakes} wake-ups, {night.lost} lost")

if night.lost > 0.005 * len(night) or night.under_range.mean() > 0.01:
    sys.exit("NOT VALID: samples are missing or were read on the wrong range")
if night.voltage.min() < 3.0 or night.voltage.max() > 3.6 or asleep < 5 or wakes < 10:
    sys.exit("NOT VALID: the board isn't connected, or its program isn't running")
if average > 250:
    sys.exit("FAIL: the limit is 250 uA")
