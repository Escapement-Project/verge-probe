//! What went wrong, held in a form that crosses threads, and the Python exceptions it becomes.

use std::error::Error;
use std::path::Path;
use std::{io, iter};

use escapement_verge_probe::bus::BusError;
use escapement_verge_probe::dap::LinkError;
use escapement_verge_probe::dio::DioError;
use escapement_verge_probe::pro::ProError;
use escapement_verge_probe::record::RecordError;
use escapement_verge_probe::{CommandError, detect, tickwave};
use pyo3::create_exception;
use pyo3::exceptions::{PyException, PyValueError};
use pyo3::prelude::*;

create_exception!(
    escapement_verge_probe,
    VergeError,
    PyException,
    "A probe could not do what was asked. The message names the probe and the reason."
);
create_exception!(
    escapement_verge_probe,
    ProbeNotFound,
    VergeError,
    "No probe is attached, or none with the serial number asked for."
);
create_exception!(
    escapement_verge_probe,
    MultipleProbes,
    VergeError,
    "Several probes could be meant. Name one by its serial number."
);
create_exception!(
    escapement_verge_probe,
    ProbeBusy,
    VergeError,
    "Another program is using the probe."
);
create_exception!(
    escapement_verge_probe,
    ProbeDisconnected,
    VergeError,
    "The probe left USB while it was in use."
);
create_exception!(
    escapement_verge_probe,
    NotSupported,
    VergeError,
    "The probe's board or firmware doesn't have what was asked for, or a jumper turns it off."
);
create_exception!(
    escapement_verge_probe,
    CaptureFailed,
    VergeError,
    "A capture could not start, or it ended before it was told to."
);
create_exception!(
    escapement_verge_probe,
    NotPowered,
    VergeError,
    "The voltage was 0 V from start to end, so the current says nothing about the board."
);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    NotFound,
    Multiple,
    Busy,
    Disconnected,
    NotSupported,
    Capture,
    NotPowered,
    /// An argument the caller can correct.
    Argument,
    File(io::ErrorKind),
    Other,
}

/// An error on its way to Python. A capture raises its own more than once, so it is kept as text.
#[derive(Clone, Debug)]
pub struct Failure {
    kind: Kind,
    message: String,
}

impl Failure {
    pub fn new(kind: Kind, message: impl Into<String>) -> Failure {
        Failure {
            kind,
            message: message.into(),
        }
    }

    /// `error` and its causes in one line that names the probe, as `kind` unless they say the
    /// probe is gone.
    pub fn from_error(name: &str, kind: Kind, error: &(dyn Error + 'static)) -> Failure {
        // The library passes a link's error on as text in places, so its text is what tells.
        let gone = LinkError::Disconnected.to_string();
        let causes: Vec<String> = iter::successors(Some(error), |&error| error.source())
            .map(ToString::to_string)
            .collect();
        let kind = if causes.contains(&gone) {
            Kind::Disconnected
        } else {
            kind
        };
        let mut message = causes.join(": ");
        if !message.contains(name) {
            message = format!("{name}: {message}");
        }
        Failure { kind, message }
    }

    /// The same, with what to do about it after its message.
    pub fn advise(mut self, advice: &str) -> Failure {
        self.message.push_str(advice);
        self
    }

    pub fn command<E: Error + 'static>(name: &str, error: &CommandError<E>) -> Failure {
        let kind = match error {
            CommandError::Unsupported(_) => Kind::NotSupported,
            _ => Kind::Other,
        };
        Failure::from_error(name, kind, error)
    }

    pub fn dio(name: &str, error: &DioError) -> Failure {
        match error {
            DioError::Command(error) => Failure::command(name, error),
            DioError::Off => Failure::from_error(name, Kind::NotSupported, error),
            _ => Failure::from_error(name, Kind::Argument, error),
        }
    }

    pub fn file(path: &Path, error: &RecordError) -> Failure {
        let kind = match error {
            RecordError::Create { source, .. } | RecordError::Io(source) => source.kind(),
            RecordError::Tickwave(error) => match &**error {
                tickwave::Error::Io(source) => source.kind(),
                tickwave::Error::Exists(_) => io::ErrorKind::AlreadyExists,
                _ => io::ErrorKind::Other,
            },
            _ => io::ErrorKind::Other,
        };
        Failure::from_error(&path.display().to_string(), Kind::File(kind), error)
    }
}

impl From<BusError> for Failure {
    fn from(error: BusError) -> Failure {
        let kind = match error {
            BusError::Busy { .. } => Kind::Busy,
            BusError::Gone { .. } => Kind::Disconnected,
            _ => Kind::Other,
        };
        Failure::new(kind, error.to_string())
    }
}

impl From<ProError> for Failure {
    fn from(error: ProError) -> Failure {
        let kind = match &error {
            ProError::Unreadable { reason, .. } if reason == detect::HELD => Kind::Busy,
            ProError::Unreadable { .. }
            | ProError::Gone { .. }
            | ProError::Info { .. }
            | ProError::Aux { .. } => Kind::Other,
            ProError::Open { source, .. } => Failure::from(source.clone()).kind,
            _ => Kind::NotSupported,
        };
        // Its messages name the probe already.
        Failure::from_error("", kind, &error)
    }
}

impl From<Failure> for PyErr {
    fn from(failure: Failure) -> PyErr {
        let Failure { kind, message } = failure;
        match kind {
            Kind::NotFound => ProbeNotFound::new_err(message),
            Kind::Multiple => MultipleProbes::new_err(message),
            Kind::Busy => ProbeBusy::new_err(message),
            Kind::Disconnected => ProbeDisconnected::new_err(message),
            Kind::NotSupported => NotSupported::new_err(message),
            Kind::Capture => CaptureFailed::new_err(message),
            Kind::NotPowered => NotPowered::new_err(message),
            Kind::Argument => PyValueError::new_err(message),
            Kind::File(kind) => io::Error::new(kind, message).into(),
            Kind::Other => VergeError::new_err(message),
        }
    }
}
