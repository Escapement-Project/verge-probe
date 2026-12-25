"""Print the board's current twice a second, until Ctrl-C."""

import escapement_verge_probe as verge

with verge.open() as probe, probe.capture(rate=1_000) as capture:
    for samples in capture.chunks(0.5):
        print(f"{samples.current.mean() * 1e6:8.1f} uA, at most {samples.current.max() * 1e6:.1f}")
