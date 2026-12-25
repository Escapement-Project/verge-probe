//! What a recording says in a few figures: `summary`.

use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, RecvTimeoutError};
use std::thread;

use escapement_verge_probe::tickwave::{self, Cycle, Error, UNPOWERED_VOLTS};
use pyo3::prelude::*;
use pyo3::pybacked::PyBackedBytes;
use tickwave::view::{Cache, Recording};

use crate::connection::wait;
use crate::errors::{Failure, Kind};

/// How much of a recording held in memory is kept decoded, in bytes.
const CACHE: usize = 64 << 20;

/// A recording as Python names one: its bytes, or where they are.
#[derive(FromPyObject)]
pub enum Source {
    Bytes(PyBackedBytes),
    Path(PathBuf),
}

impl Source {
    fn name(&self) -> String {
        match self {
            Source::Bytes(_) => "the recording".to_owned(),
            Source::Path(path) => path.display().to_string(),
        }
    }

    fn read(self, cancel: &AtomicBool) -> Result<tickwave::Summary, Error> {
        match self {
            Source::Bytes(bytes) => {
                let bytes = Arc::new(bytes.to_vec());
                let recording = Recording::open(bytes, Cache::new(CACHE))?;
                tickwave::Summary::of(&recording, cancel)
            }
            Source::Path(path) => tickwave::Summary::read(&path, cancel),
        }
    }
}

/// What a board drew over a whole recording.
#[pyclass(frozen, get_all, module = "escapement_verge_probe")]
pub struct Summary {
    /// How long the recording is.
    seconds: f64,
    /// How many samples it holds.
    samples: u64,
    /// How many of its seconds no sample covers. The other figures leave them out.
    unmeasured: f64,
    /// The average supply voltage, in volts.
    voltage: f64,
    /// The average current, in amps.
    current: f64,
    /// The highest current, in amps.
    peak_current: f64,
    /// The average power, in watts.
    power: f64,
    /// The energy the board used, in joules.
    energy: f64,
    /// The charge the board used, in coulombs.
    charge: f64,
    /// The board's wake-ups. None for a board that never slept, or never woke.
    wake_ups: Option<Py<WakeUps>>,
}

/// How a board that sleeps and wakes spent its time.
///
/// A wake-up starts when the current rises above the recording's average. It ends when the current
/// has fallen halfway from that average to what the board draws asleep.
#[pyclass(frozen, get_all, module = "escapement_verge_probe")]
pub struct WakeUps {
    /// How many wake-ups there were.
    count: usize,
    /// The average time from one wake-up's start to the next one's, in seconds. None if there was
    /// only one.
    every: Option<f64>,
    /// How long a wake-up took on average, in seconds.
    seconds: f64,
    /// The average current during a wake-up, in amps.
    awake_current: f64,
    /// The average current between wake-ups, in amps.
    asleep_current: f64,
    /// The charge a wake-up used on average, in coulombs.
    charge: f64,
}

impl From<Cycle> for WakeUps {
    fn from(cycle: Cycle) -> WakeUps {
        WakeUps {
            count: cycle.wake_ups,
            every: cycle.every,
            seconds: cycle.awake,
            awake_current: cycle.awake_amps(),
            asleep_current: cycle.asleep_amps,
            charge: cycle.coulombs,
        }
    }
}

/// Sum up a recording: what the board drew on average, its energy, and its wake-ups.
///
/// `recording` is the path of a .tickwave file, or the bytes of one. A recording whose voltage is
/// 0 V from start to end raises `NotPowered`.
#[pyfunction]
pub fn summary(py: Python<'_>, recording: Source) -> PyResult<Summary> {
    let name = recording.name();
    let cancel = Arc::new(AtomicBool::new(false));
    let (reply, answer) = mpsc::sync_channel(1);
    let cancelled = Arc::clone(&cancel);
    thread::spawn(move || {
        // Nobody waits any more after a Ctrl-C.
        let _ = reply.send(recording.read(&cancelled));
    });
    let read = wait(py, move |timeout| match answer.recv_timeout(timeout) {
        Ok(read) => Some(
            read.map_err(|error| failure(&name, &error))
                .and_then(|summary| match summary.energy {
                    Some(energy) if energy.peak_volts < UNPOWERED_VOLTS => Err(Failure::new(
                        Kind::NotPowered,
                        format!(
                            "{name}: it read 0 V from start to end, so nothing powered the board"
                        ),
                    )),
                    Some(energy) => Ok((summary.seconds, energy)),
                    None => Err(Failure::new(
                        Kind::Argument,
                        format!("{name}: it recorded no current"),
                    )),
                }),
        ),
        Err(RecvTimeoutError::Timeout) => None,
        Err(RecvTimeoutError::Disconnected) => Some(Err(Failure::new(
            Kind::Other,
            format!("{name}: reading it panicked, which is a bug in this package"),
        ))),
    });
    if read.is_err() {
        cancel.store(true, Ordering::Relaxed);
    }
    let (seconds, energy) = read??;
    Ok(Summary {
        seconds,
        samples: energy.samples,
        unmeasured: energy.unmeasured,
        voltage: energy.volts,
        current: energy.amps,
        peak_current: energy.peak_amps,
        power: energy.watts,
        energy: energy.joules,
        charge: energy.coulombs,
        wake_ups: energy
            .cycle
            .map(|cycle| Py::new(py, WakeUps::from(cycle)))
            .transpose()?,
    })
}

fn failure(name: &str, error: &Error) -> Failure {
    let (kind, hint) = match error {
        Error::Io(source) => (Kind::File(source.kind()), ""),
        Error::BeingWritten(_) => (Kind::Argument, ". Read it once that recording has ended"),
        Error::CutOff(_) | Error::View(tickwave::view::Error::Unfinished) => {
            (Kind::Argument, ". Open it in verge-gui, which repairs it")
        }
        Error::View(_) | Error::NotVerge => (Kind::Argument, ". This takes a .tickwave recording"),
        _ => (Kind::Other, ""),
    };
    Failure::from_error(name, kind, error).advise(hint)
}

#[pymethods]
impl Summary {
    fn __repr__(&self) -> String {
        format!(
            "<Summary: {:.1} uA on average over {:.3} s>",
            self.current * 1e6,
            self.seconds
        )
    }
}

#[pymethods]
impl WakeUps {
    fn __repr__(&self) -> String {
        format!(
            "<WakeUps: {} of {:.3} ms, {:.1} uA between them>",
            self.count,
            self.seconds * 1e3,
            self.asleep_current * 1e6
        )
    }
}
