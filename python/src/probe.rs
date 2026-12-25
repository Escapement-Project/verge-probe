//! Finding probes, and an open one: its supply, its DIO pins and its captures.

use std::path::PathBuf;
use std::sync::Arc;

use escapement_verge_probe::detect::{self, PickError, State};
use escapement_verge_probe::dio::DioChange;
use escapement_verge_probe::pro::{self, Feature, ProError};
use escapement_verge_probe::{DioState, Unit};
use pyo3::prelude::*;

use crate::capture::{Capture, Request, positive};
use crate::connection::{Connection, system};
use crate::errors::{Failure, Kind};
use crate::samples::Samples;

const PINS: u32 = 4;

/// What an attached probe is and runs, as it was when it was looked for.
#[pyclass(frozen, get_all, module = "escapement_verge_probe")]
#[derive(Clone)]
pub struct ProbeInfo {
    /// The serial number to open it by. None if it doesn't report one, as in ISP mode.
    serial: Option<String>,
    /// The board, such as "MCU-Link Pro".
    board: String,
    /// The firmware in words, such as "Verge, build v0.3.0" or "NXP's firmware V3.172".
    firmware: String,
    /// The Verge build it runs, such as "v0.3.0". None if it doesn't run Verge.
    build: Option<String>,
    /// Its serial ports, such as ["/dev/ttyACM0"] or ["COM5"]. They can change when you plug
    /// things in again.
    serial_ports: Vec<String>,
    /// Why it couldn't be asked what it runs, for example because another program has it open.
    /// None if it answered.
    problem: Option<String>,
}

impl ProbeInfo {
    fn new(unit: &Unit) -> ProbeInfo {
        ProbeInfo {
            serial: unit.serial().map(str::to_owned),
            board: unit.hardware().name(),
            firmware: unit.state.to_string(),
            build: unit.verge().map(|verge| verge.firmware.clone()),
            serial_ports: unit
                .serial_ports
                .iter()
                .map(|port| port.path.clone())
                .collect(),
            problem: match &unit.state {
                State::Unreadable { reason, .. } => Some(reason.clone()),
                _ => None,
            },
        }
    }
}

#[pymethods]
impl ProbeInfo {
    fn __str__(&self) -> String {
        let serial = self.serial.as_deref().unwrap_or("no serial number");
        let problem = self
            .problem
            .as_ref()
            .map_or(String::new(), |problem| format!(": {problem}"));
        format!("{serial}: {}, {}{problem}", self.board, self.firmware)
    }

    fn __repr__(&self) -> String {
        format!("<ProbeInfo {}>", self.__str__())
    }
}

/// Find the attached MCU-Links and what each one runs.
///
/// This opens each probe to ask, and changes nothing.
#[pyfunction]
pub fn probes(py: Python<'_>) -> PyResult<Vec<ProbeInfo>> {
    let units = py.detach(|| detect::detect(&system()?).map_err(Failure::from))?;
    Ok(units.iter().map(ProbeInfo::new).collect())
}

/// Open a probe that runs Verge.
///
/// `serial` is its serial number, as `probes` or `verge list` gives it. Without one, this opens
/// the only attached probe that runs Verge, and raises MultipleProbes if there are several.
///
/// Until you close it, no other program can record through the probe. A debugger can use it
/// meanwhile.
#[pyfunction]
#[pyo3(signature = (serial = None))]
pub fn open(py: Python<'_>, serial: Option<String>) -> PyResult<Probe> {
    Ok(py.detach(|| {
        let units = detect::detect_named(&system()?, serial.as_deref())?;
        let unit = choose(&units, serial.as_deref())?;
        Ok::<_, Failure>(Probe {
            info: ProbeInfo::new(unit),
            connection: Arc::new(Connection::open(unit)?),
        })
    })?)
}

fn choose<'a>(units: &'a [Unit], serial: Option<&str>) -> Result<&'a Unit, Failure> {
    let list = |units: &[Unit]| {
        units
            .iter()
            .map(|unit| ProbeInfo::new(unit).__str__())
            .collect::<Vec<_>>()
            .join("; ")
    };
    let unit = match detect::pick(units, serial, |unit| refusal(unit).is_none()) {
        Ok(unit) => unit,
        Err(PickError::NoneFits(_)) if units.len() == 1 => &units[0],
        Err(PickError::NoneFits(units)) => {
            return Err(Failure::new(
                Kind::NotFound,
                format!(
                    "none of the attached probes can be opened: {}",
                    list(&units)
                ),
            ));
        }
        Err(PickError::Several(units)) => {
            return Err(Failure::new(
                Kind::Multiple,
                format!(
                    "{} probes are attached, so name one by its serial number: {}",
                    units.len(),
                    list(&units)
                ),
            ));
        }
        Err(error) if units.is_empty() => {
            return Err(Failure::new(Kind::NotFound, error.to_string()));
        }
        Err(error) => {
            return Err(Failure::new(
                Kind::NotFound,
                format!("{error}. Attached: {}", list(units)),
            ));
        }
    };
    refusal(unit).map_or(Ok(unit), Err)
}

/// Why `unit` cannot be opened, if it cannot. The DIO pins stand for the rest: every board Verge
/// Aux is on has them.
fn refusal(unit: &Unit) -> Option<Failure> {
    match pro::validate(unit, Feature::Dio) {
        Ok(()) => None,
        Err(ProError::NotVerge { name, state, .. }) => Some(Failure::new(
            Kind::NotSupported,
            format!("{name} runs {state}, not Verge"),
        )),
        Err(error) => Some(error.into()),
    }
}

/// An open probe, from `open`.
///
/// Use it in a `with` block, or close it yourself. The supply and the pins stay as you left them
/// when it closes. A capture stops.
#[pyclass(frozen, module = "escapement_verge_probe")]
pub struct Probe {
    info: ProbeInfo,
    connection: Arc<Connection>,
}

impl Probe {
    fn change_pins(&self, py: Python<'_>, change: DioChange) -> PyResult<Pins> {
        self.connection.call(py, move |worker| {
            let state = worker.control(Feature::Dio)?.change_dio(&change);
            state
                .map(|state| Pins::new(&state))
                .map_err(|error| Failure::dio(&worker.name, &error))
        })
    }

    fn switch_power(&self, py: Python<'_>, on: bool) -> PyResult<()> {
        self.connection.call(py, move |worker| {
            let switched = worker.control(Feature::Supply)?.set_target_power(on);
            switched
                .map(drop)
                .map_err(|error| Failure::command(&worker.name, &error))
        })
    }
}

#[pymethods]
impl Probe {
    /// What the probe is and runs, as it was when it was opened.
    #[getter]
    fn info(&self) -> ProbeInfo {
        self.info.clone()
    }

    /// Turn on the supply that powers your board through the Pro.
    ///
    /// It gives 3.3 V, or 1.8 V with J5 fitted, and reaches your board through J6. It stays on when
    /// your program ends. Give the board a moment to start before you measure it.
    fn power_on(&self, py: Python<'_>) -> PyResult<()> {
        self.switch_power(py, true)
    }

    /// Turn off the supply that powers your board through the Pro.
    fn power_off(&self, py: Python<'_>) -> PyResult<()> {
        self.switch_power(py, false)
    }

    /// Whether the Pro's supply is switched on. This is the switch, not a measurement: a board with
    /// its own supply can be running while it is off.
    fn power_is_on(&self, py: Python<'_>) -> PyResult<bool> {
        self.connection.call(py, |worker| {
            let on = worker.control(Feature::Supply)?.read_target_power();
            on.map_err(|error| Failure::command(&worker.name, &error))
        })
    }

    /// Read the four DIO pins.
    fn read_pins(&self, py: Python<'_>) -> PyResult<Pins> {
        self.change_pins(py, DioChange::default())
    }

    /// Drive DIO pins high or low, or make them inputs again. The rest stay as they are.
    ///
    /// Each argument is a pin from 0 to 3, or several, as in `high=3` or `low=(0, 1, 2)`. All the
    /// changes happen together. On a Pro, DIO0 to DIO2 change direction together, so one call has
    /// to name all three. The pins stay as you set them when your program ends. Returns the pins
    /// after the change.
    #[pyo3(
        signature = (*, high = PinList::default(), low = PinList::default(), input = PinList::default()),
        text_signature = "($self, *, high=(), low=(), input=())"
    )]
    fn set_pins(
        &self,
        py: Python<'_>,
        high: PinList,
        low: PinList,
        input: PinList,
    ) -> PyResult<Pins> {
        let change = DioChange::default()
            .high(high.mask()?)
            .low(low.mask()?)
            .input(input.mask()?);
        self.change_pins(py, change)
    }

    /// Record what the board draws for `seconds`, and return the samples.
    ///
    /// This waits until the recording is done. If it fails or you press Ctrl-C, there are no
    /// samples, only the file at `path`. Use `capture` to keep them, or to do something else
    /// meanwhile. See `capture` for the other arguments. The file can run a few milliseconds past
    /// `seconds`, until the probe has stopped.
    #[pyo3(signature = (seconds, *, rate = 25_000, range = "auto", path = None, join = false, replace = false))]
    #[expect(clippy::too_many_arguments, reason = "Python names each one it passes")]
    fn record(
        &self,
        py: Python<'_>,
        seconds: f64,
        rate: i64,
        range: &str,
        path: Option<PathBuf>,
        join: bool,
        replace: bool,
    ) -> PyResult<Samples> {
        let seconds = positive("seconds", seconds)?;
        let request = Request::new(Some(seconds), rate, range, path, join, replace)?;
        Capture::start(py, &self.connection, request)?.finish(py)
    }

    /// Start measuring what the board draws, and return the capture while it runs.
    ///
    /// Use it in a `with` block, which stops the capture at its end:
    ///
    ///     with probe.capture() as capture:
    ///         run_the_test()
    ///     samples = capture.read()
    ///
    /// `rate` is how many samples to take each second, from 1 to 100,000. Samples you haven't taken
    /// yet need 26 bytes of memory each.
    ///
    /// `range` is "auto", which switches between the two current ranges, or "high", which stays on
    /// the high one. See "The two current ranges" in verge's guide for what each costs.
    ///
    /// `path` also writes the capture to a new file. Its ending picks the format: .tickwave, .csv, or
    /// .sr for PulseView.
    ///
    /// If the probe runs a capture already, this raises `CaptureFailed`. `join=True` follows that
    /// capture, at the rate and range it has, and leaves it running. `replace=True` ends it and starts
    /// a new one, which loses the old one's energy total.
    ///
    /// A capture that read 0 V from start to end raises `NotPowered` as it stops: nothing powered the
    /// board, so its current says nothing. `read` still gives the samples.
    ///
    /// If the current jumper, J18, has moved since the last capture, the probe calibrates first. That
    /// cuts your board's power for about 0.2 seconds.
    #[pyo3(signature = (*, rate = 25_000, range = "auto", path = None, join = false, replace = false))]
    fn capture(
        &self,
        py: Python<'_>,
        rate: i64,
        range: &str,
        path: Option<PathBuf>,
        join: bool,
        replace: bool,
    ) -> PyResult<Capture> {
        let request = Request::new(None, rate, range, path, join, replace)?;
        Capture::start(py, &self.connection, request)
    }

    /// Stop a capture under way and let the probe go.
    fn close(&self, py: Python<'_>) {
        py.detach(|| self.connection.close());
    }

    fn __enter__(slf: Py<Self>) -> Py<Self> {
        slf
    }

    #[pyo3(signature = (*_exception))]
    fn __exit__(&self, py: Python<'_>, _exception: &Bound<'_, PyAny>) {
        self.close(py);
    }

    fn __repr__(&self) -> String {
        format!("<Probe {}>", self.info.__str__())
    }
}

/// The DIO pins, DIO0 first.
#[pyclass(frozen, get_all, module = "escapement_verge_probe")]
pub struct Pins {
    /// Whether each pin is high.
    levels: (bool, bool, bool, bool),
    /// Whether the probe drives each pin. The others are inputs.
    outputs: (bool, bool, bool, bool),
}

impl Pins {
    fn new(state: &DioState) -> Pins {
        let pins = |mask: u8| (mask & 1 != 0, mask & 2 != 0, mask & 4 != 0, mask & 8 != 0);
        Pins {
            levels: pins(state.read),
            outputs: pins(state.outputs),
        }
    }
}

#[pymethods]
impl Pins {
    fn __repr__(&self) -> String {
        let (l, o) = (self.levels, self.outputs);
        let pins = [(l.0, o.0), (l.1, o.1), (l.2, o.2), (l.3, o.3)]
            .iter()
            .enumerate()
            .map(|(pin, (high, output))| {
                let level = if *high { "high" } else { "low" };
                let driven = if *output { ", driven" } else { "" };
                format!("DIO{pin} {level}{driven}")
            })
            .collect::<Vec<_>>();
        format!("<Pins: {}>", pins.join("; "))
    }
}

/// One DIO pin or several, as Python names them.
#[derive(FromPyObject)]
enum PinList {
    One(i64),
    Several(Vec<i64>),
}

impl Default for PinList {
    fn default() -> PinList {
        PinList::Several(Vec::new())
    }
}

impl PinList {
    /// The pins as the library's mask, bit `k` for DIO`k`.
    fn mask(self) -> Result<u8, Failure> {
        let pins = match self {
            PinList::One(pin) => vec![pin],
            PinList::Several(pins) => pins,
        };
        pins.into_iter().try_fold(0, |mask, pin| {
            match u32::try_from(pin).ok().filter(|&pin| pin < PINS) {
                Some(pin) => Ok(mask | 1 << pin),
                None => Err(Failure::new(
                    Kind::Argument,
                    format!("{pin} is not a DIO pin: they are 0 to 3"),
                )),
            }
        })
    }
}
