//! The Python module `escapement_verge_probe`. `escapement_verge_probe.pyi` beside `Cargo.toml` is
//! its other half: its types, and these docstrings again for editors, held in step by
//! `tests/test_stub.py`.

mod capture;
mod connection;
mod errors;
mod probe;
mod samples;
#[cfg(feature = "simulate")]
mod simulate;
mod summary;

/// Use an MCU-Link probe that runs Verge from Python: find it, switch a Pro's supply, use its DIO
/// pins, and record what a board draws.
///
///     import escapement_verge_probe as verge
///
///     with verge.open("EV3E7A91C2") as probe:
///         probe.power_on()
///         samples = probe.record(10)
///     print(f"{samples.current.mean() * 1e6:.1f} uA")
#[pyo3::pymodule(gil_used = false)]
mod escapement_verge_probe {
    #[pymodule_export]
    use crate::capture::{Capture, Chunks};
    #[pymodule_export]
    use crate::errors::{
        CaptureFailed, MultipleProbes, NotPowered, NotSupported, ProbeBusy, ProbeDisconnected,
        ProbeNotFound, VergeError,
    };
    #[pymodule_export]
    use crate::probe::{Pins, Probe, ProbeInfo, open, probes};
    #[pymodule_export]
    use crate::samples::Samples;
    #[cfg(feature = "simulate")]
    #[pymodule_export]
    use crate::simulate::SimulatedBench;
    #[pymodule_export]
    use crate::summary::{Summary, WakeUps, summary};
}
