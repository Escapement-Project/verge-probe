//! A capture: what the probe's thread does with its messages, and the Python object that hands the
//! samples over.

use std::ops::ControlFlow;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError};
use std::time::Duration;

use escapement_verge_probe::EnergyRanges;
use escapement_verge_probe::pro::Feature;
use escapement_verge_probe::record::{Format, Writer};
use escapement_verge_probe::stream::{
    Converter, CurrentRange, End, EndReason, EnergyStream, Header, Message, Pairs, Reader,
    ReaderError, skipped,
};
use escapement_verge_probe::tickwave::UNPOWERED_VOLTS;
use escapement_verge_probe::verge_aux::AuxLink;
use pyo3::prelude::*;

use crate::connection::{Connection, wait};
use crate::errors::{Failure, Kind};
use crate::samples::{Columns, Queue, Samples};

/// The most samples a second the probe takes.
const MAX_RATE: u32 = 100_000;

/// What a capture was asked for.
pub struct Request {
    stream: EnergyStream,
    /// Whether to end a capture that runs already.
    replace: bool,
    /// How long it is to run, or until it is stopped.
    seconds: Option<f64>,
    file: Option<(PathBuf, Format)>,
}

impl Request {
    pub fn new(
        seconds: Option<f64>,
        rate: i64,
        range: &str,
        path: Option<PathBuf>,
        join: bool,
        replace: bool,
    ) -> Result<Request, Failure> {
        let wrong = |message| Err(Failure::new(Kind::Argument, message));
        if join && replace {
            return wrong(
                "join follows a running capture and replace ends it: pass one".to_owned(),
            );
        }
        let rate = match u32::try_from(rate) {
            Ok(rate @ 1..=MAX_RATE) => rate,
            _ => {
                return wrong(format!(
                    "rate must be 1 to {MAX_RATE} samples a second, not {rate}"
                ));
            }
        };
        let ranges = match range {
            "auto" => EnergyRanges::Auto,
            "high" => EnergyRanges::High,
            _ => {
                return wrong(format!("range must be \"auto\" or \"high\", not {range:?}"));
            }
        };
        let file = match path {
            Some(path) => {
                let format = format_of(&path)?;
                Some((path, format))
            }
            None => None,
        };
        Ok(Request {
            stream: EnergyStream::new(rate).ranges(ranges).join(join),
            replace,
            seconds,
            file,
        })
    }
}

/// What the probe's thread and Python share of a capture.
#[derive(Default)]
struct Shared {
    state: Mutex<State>,
    changed: Condvar,
    stop: AtomicBool,
}

#[derive(Default)]
struct State {
    /// Samples a second, once the stream's header has come.
    rate: Option<f64>,
    /// What Python has not taken yet.
    samples: Queue,
    /// How the capture ended, once it has and its file is finished.
    outcome: Option<Result<(), Failure>>,
}

impl Shared {
    fn state(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn update(&self, change: impl FnOnce(&mut State)) {
        change(&mut self.state());
        self.changed.notify_all();
    }

    /// Waits without the GIL until `ready`, and gives what `then` takes from the state.
    fn wait<T: Send>(
        &self,
        py: Python<'_>,
        ready: impl Fn(&State) -> bool + Sync,
        then: impl Fn(&mut State) -> T + Sync,
    ) -> PyResult<T> {
        wait(py, |timeout| {
            let (mut state, _) = self
                .changed
                .wait_timeout_while(self.state(), timeout, |state| !ready(state))
                .unwrap_or_else(PoisonError::into_inner);
            ready(&state).then(|| then(&mut state))
        })
    }
}

/// A capture under way, on the probe's thread.
pub struct Running {
    shared: Arc<Shared>,
    writer: Option<(Writer, PathBuf)>,
    seconds: Option<f64>,
    /// The end has been asked for.
    asked: bool,
    stream: Option<Stream>,
}

/// Where the stream is, once its header has come. Samples count from its first, the lost ones
/// included.
struct Stream {
    converter: Converter,
    header: Header,
    /// When the next sample is due, in ns as the probe counts them.
    due_ns: u64,
    /// The highest voltage so far, once there is a sample.
    peak_millivolts: Option<u32>,
    next_sequence: u32,
    next: u64,
    /// How many samples were asked for.
    wanted: Option<u64>,
}

impl Stream {
    fn begin(header: &Header, seconds: Option<f64>) -> Stream {
        Stream {
            converter: Converter::new(header),
            header: header.clone(),
            due_ns: header.start_ns(),
            peak_millivolts: None,
            next_sequence: header.first_sequence,
            next: 0,
            wanted: seconds.map(|seconds| ((seconds * header.rate()).round() as u64).max(1)),
        }
    }

    fn complete(&self) -> bool {
        self.wanted.is_some_and(|wanted| self.next >= wanted)
    }

    /// Moves on to `sequence`, and returns how many of the samples asked for were lost before it.
    fn skip_to(&mut self, sequence: u32) -> u64 {
        let from = self.next;
        self.next += skipped(self.next_sequence, sequence);
        self.next_sequence = sequence;
        let end = self.wanted.unwrap_or(u64::MAX);
        self.next.min(end) - from.min(end)
    }

    /// Seconds into the capture, from the probe's time.
    fn seconds(&self, time_ns: u64) -> f64 {
        time_ns.saturating_sub(self.header.start_ns()) as f64 / 1e9
    }

    /// The stretch the last `lost` samples were due in. It ends at `resumes_ns`, or where the last
    /// of them would have.
    fn gap(&self, lost: u64, resumes_ns: Option<u64>) -> Option<(f64, f64)> {
        let end_ns = resumes_ns.unwrap_or_else(|| self.due_ns + self.header.pair_offset_ns(lost));
        (lost > 0).then(|| (self.seconds(self.due_ns), self.seconds(end_ns)))
    }

    fn pairs(&mut self, pairs: &Pairs) -> Columns {
        let before = self.next;
        let lost = self.skip_to(pairs.first_sequence);
        let within = self.wanted.is_none_or(|wanted| self.next < wanted);
        let gap = self.gap(lost, within.then_some(pairs.time_ns));
        self.due_ns = pairs.time_of(pairs.pairs.len(), &self.header);
        if self.next > before
            && let Some(pair) = pairs.pairs.first()
        {
            self.converter.discontinuity(pair.low);
        }
        self.converter.add_message(pairs);
        let count = pairs.pairs.len() as u32;
        self.next += u64::from(count);
        self.next_sequence = self.next_sequence.wrapping_add(count);
        self.converted(lost, gap)
    }

    fn end(&mut self, end: &End) -> Columns {
        let lost = self.skip_to(end.last_sequence.wrapping_add(1));
        let gap = self.gap(lost, None);
        self.converter.end();
        self.converted(lost, gap)
    }

    /// The samples the converter has finished with, less any past those asked for.
    fn converted(&mut self, lost: u64, gap: Option<(f64, f64)>) -> Columns {
        let start_ns = self.header.start_ns();
        let mut columns = Columns {
            lost,
            gaps: gap.into_iter().collect(),
            ..Columns::default()
        };
        for sample in self.converter.drain_samples() {
            let index = self.next - u64::from(self.next_sequence.wrapping_sub(sample.sequence));
            if self.wanted.is_some_and(|wanted| index >= wanted) {
                continue;
            }
            self.peak_millivolts = self.peak_millivolts.max(Some(sample.millivolts));
            columns
                .time
                .push(sample.time_ns.saturating_sub(start_ns) as f64 / 1e9);
            columns.voltage.push(f64::from(sample.millivolts) / 1e3);
            columns.current.push(f64::from(sample.nanoamps) / 1e9);
            columns.high_range.push(sample.range == CurrentRange::High);
            columns.under_range.push(sample.under_range);
        }
        columns
    }
}

impl Running {
    pub fn stop(&self) {
        self.shared.stop.store(true, Ordering::Relaxed);
    }

    /// Takes the stream's next message, waiting up to `timeout`. Breaks once the capture has ended,
    /// and says until then whether a message came.
    pub fn step<L: AuxLink>(
        &mut self,
        reader: &mut Reader<L>,
        name: &str,
        timeout: Duration,
    ) -> ControlFlow<(), bool> {
        let outcome = match self.advance(reader, name, timeout) {
            Ok(None) => return ControlFlow::Continue(false),
            Ok(Some(Message::End(end))) => self
                .judge(end, name)
                .and_then(|()| self.powered(reader, name)),
            Ok(Some(_)) => return ControlFlow::Continue(true),
            Err(failure) => {
                // The failure is the news. An abandoned stream that cannot be ended either is not.
                let _ = reader.abandon();
                Err(failure)
            }
        };
        let written = self.writer.take().map_or(Ok(()), |(writer, path)| {
            writer
                .finish()
                .map_err(|error| Failure::file(&path, &error))
        });
        self.shared
            .update(|state| state.outcome = Some(outcome.and(written)));
        ControlFlow::Break(())
    }

    /// Asks for the end when it is time, and gives the next message once its samples are Python's.
    fn advance<L: AuxLink>(
        &mut self,
        reader: &mut Reader<L>,
        name: &str,
        timeout: Duration,
    ) -> Result<Option<Message>, Failure> {
        let failed = |error: ReaderError| Failure::from_error(name, Kind::Capture, &error);
        let complete = self.stream.as_ref().is_some_and(Stream::complete);
        if !self.asked && (complete || self.shared.stop.load(Ordering::Relaxed)) {
            reader.end().map_err(failed)?;
            self.asked = true;
        }
        let Some(message) = reader.read(timeout).map_err(failed)? else {
            return Ok(None);
        };
        match (&message, &mut self.stream) {
            (Message::Header(header), _) => {
                self.stream = Some(Stream::begin(header, self.seconds));
                self.shared.update(|state| state.rate = Some(header.rate()));
            }
            (Message::Pairs(pairs), Some(stream)) => {
                let columns = stream.pairs(pairs);
                self.shared.update(|state| state.samples.push(columns));
            }
            (Message::End(end), Some(stream)) => {
                let columns = stream.end(end);
                self.shared.update(|state| state.samples.push(columns));
            }
            _ => {}
        }
        let stopped = self
            .writer
            .as_mut()
            .is_some_and(|(writer, _)| writer.send(message.clone()).is_err());
        // The writer gives its reason when it is finished.
        if stopped
            && let Some((writer, path)) = self.writer.take()
            && let Err(error) = writer.finish()
        {
            return Err(Failure::file(&path, &error));
        }
        Ok(Some(message))
    }

    /// Whether the end that came is the one asked for.
    fn judge(&self, end: End, name: &str) -> Result<(), Failure> {
        let wanted = self.asked || self.stream.as_ref().is_some_and(Stream::complete);
        let reason = match end.reason {
            EndReason::Failed => "the probe's measurement failed",
            _ if wanted => return Ok(()),
            EndReason::Restarted => "another program started a capture of its own",
            _ => "another program stopped the capture",
        };
        let after = self.stream.as_ref().map_or(0.0, |stream| {
            stream.next as f64 / self.shared.state().rate.unwrap_or(1.0)
        });
        Err(Failure::new(
            Kind::Capture,
            format!("{name}: {reason} after {after:.3} s"),
        ))
    }

    /// Refuses a capture of a board nothing powered: its 0 A would pass for a very low current.
    fn powered<L: AuxLink>(&self, reader: &mut Reader<L>, name: &str) -> Result<(), Failure> {
        let peak = self
            .stream
            .as_ref()
            .and_then(|stream| stream.peak_millivolts);
        if peak.is_none_or(|peak| f64::from(peak) / 1e3 >= UNPOWERED_VOLTS) {
            return Ok(());
        }
        let reason = match reader.control().read_target_power() {
            Ok(false) => "The Pro's own supply is off: power_on() turns it on",
            _ => "Nothing powers the board through J9",
        };
        Err(Failure::new(
            Kind::NotPowered,
            format!("{name}: it read 0 V from start to end. {reason}"),
        ))
    }
}

impl Drop for Running {
    /// The thread is going without having ended the capture, so a panic took it.
    fn drop(&mut self) {
        self.shared.update(|state| {
            state.outcome.get_or_insert_with(|| {
                Err(Failure::new(
                    Kind::Other,
                    "the capture's thread panicked, which is a bug in this package",
                ))
            });
        });
    }
}

/// A capture under way, or one that has ended.
///
/// The probe is read in the background, so nothing is lost while your code does other work. The
/// samples wait in memory until you take them with `read` or `chunks`, which hand each one over
/// once.
///
/// A `with` block stops the capture at its end. If the capture failed meanwhile, for example
/// because the probe was unplugged, the block raises the reason. `read` still gives the samples
/// from before that.
#[pyclass(frozen, module = "escapement_verge_probe")]
pub struct Capture {
    shared: Arc<Shared>,
    /// Keeps the probe open for as long as somebody can read the capture.
    connection: Arc<Connection>,
}

impl Capture {
    pub fn start(
        py: Python<'_>,
        connection: &Arc<Connection>,
        request: Request,
    ) -> PyResult<Capture> {
        // The samples come as numpy arrays, so find out it is missing before starting.
        py.import("numpy")?;
        let capture = Capture {
            shared: Arc::default(),
            connection: Arc::clone(connection),
        };
        let shared = Arc::clone(&capture.shared);
        connection.call(py, move |worker| {
            let mut control = worker.control(Feature::Energy)?;
            let status = control
                .energy_capture_status()
                .map_err(|error| Failure::command(&worker.name, &error))?;
            let ours = worker.capture.is_some();
            if status.running && !(ours || request.stream.join || request.replace) {
                return Err(Failure::new(
                    Kind::Capture,
                    format!(
                        "{}: a capture is running already. join=True follows it, and replace=True ends it and loses its energy total",
                        worker.name
                    ),
                ));
            }
            worker
                .reader
                .start_energy(&request.stream)
                .map_err(|error| match error {
                    ReaderError::Busy => Failure::new(
                        Kind::Capture,
                        format!("{}: a capture is running already", worker.name),
                    ),
                    error => Failure::from_error(&worker.name, Kind::Capture, &error),
                })?;
            let writer = match request.file {
                Some((path, format)) => {
                    let context = worker.reader.context();
                    match Writer::create(&path, format, context) {
                        Ok(writer) => Some((writer, path)),
                        Err(error) => {
                            let _ = worker.reader.abandon();
                            return Err(Failure::file(&path, &error));
                        }
                    }
                }
                None => None,
            };
            worker.capture = Some(Running {
                shared,
                writer,
                seconds: request.seconds,
                asked: false,
                stream: None,
            });
            Ok(())
        })?;
        capture.shared.wait(
            py,
            |state| state.rate.is_some() || state.outcome.is_some(),
            |state| match (state.rate, &state.outcome) {
                (None, Some(Err(failure))) => Err(failure.clone()),
                _ => Ok(()),
            },
        )??;
        Ok(capture)
    }

    /// Waits for the capture to end by itself, and gives all its samples.
    pub fn finish(&self, py: Python<'_>) -> PyResult<Samples> {
        let ended = self
            .shared
            .wait(py, |state| state.outcome.is_some(), State::result);
        if ended.is_err() {
            // Ctrl-C: end the capture and its file before saying so.
            self.stop(py).ok();
        }
        ended??;
        Ok(self.take(py))
    }

    fn take(&self, py: Python<'_>) -> Samples {
        let mut state = self.shared.state();
        let samples = std::mem::take(&mut state.samples);
        let rate = state.rate.unwrap_or_default();
        drop(state);
        Samples::new(py, samples, rate)
    }
}

impl State {
    fn result(&mut self) -> Result<(), Failure> {
        self.outcome.clone().unwrap_or(Ok(()))
    }
}

/// The format `path` names, refusing one that names none and a file that is there already.
fn format_of(path: &Path) -> Result<Format, Failure> {
    let shown = path.display();
    if path.exists() {
        return Err(Failure::new(
            Kind::File(std::io::ErrorKind::AlreadyExists),
            format!("{shown} already exists"),
        ));
    }
    Format::named_by(path).ok_or_else(|| {
        Failure::new(
            Kind::Argument,
            format!("{shown}: name the file .tickwave, .csv or .sr"),
        )
    })
}

#[pymethods]
impl Capture {
    /// Samples a second. The probe's timer runs close to the rate you asked for, not always at it.
    #[getter]
    fn rate(&self) -> f64 {
        self.shared.state().rate.unwrap_or_default()
    }

    /// Whether the capture is still under way.
    #[getter]
    fn running(&self) -> bool {
        self.shared.state().outcome.is_none()
    }

    /// Take the samples that have come since the last call, without waiting for more.
    ///
    /// Once the capture has failed and every sample from before that is taken, this raises the
    /// reason.
    fn read(&self, py: Python<'_>) -> PyResult<Samples> {
        let failed = {
            let mut state = self.shared.state();
            (state.samples.len() == 0).then(|| state.result())
        };
        failed.unwrap_or(Ok(()))?;
        Ok(self.take(py))
    }

    /// Follow the capture: an iterator over its samples as they come, until it ends.
    ///
    /// Each chunk covers at least `seconds`, and more if your code took longer than that over the
    /// last one. If the capture fails, the iterator gives the samples from before that, then
    /// raises the reason.
    #[pyo3(signature = (seconds = 0.1))]
    fn chunks(slf: Py<Self>, seconds: f64) -> PyResult<Chunks> {
        let seconds = positive("seconds", seconds)?;
        let wanted = (seconds * slf.get().rate()).ceil() as usize;
        Ok(Chunks {
            capture: slf,
            wanted: wanted.max(1),
        })
    }

    /// Stop the capture and finish its file. A capture that was joined keeps running in the probe.
    ///
    /// Does nothing if the capture has ended already. Raises the reason if it failed.
    fn stop(&self, py: Python<'_>) -> PyResult<()> {
        self.shared.stop.store(true, Ordering::Relaxed);
        self.shared
            .wait(py, |state| state.outcome.is_some(), State::result)??;
        Ok(())
    }

    fn __enter__(slf: Py<Self>) -> Py<Self> {
        slf
    }

    #[pyo3(signature = (exception_type, _exception, _traceback))]
    fn __exit__(
        &self,
        py: Python<'_>,
        exception_type: Option<&Bound<'_, PyAny>>,
        _exception: Option<&Bound<'_, PyAny>>,
        _traceback: Option<&Bound<'_, PyAny>>,
    ) -> PyResult<()> {
        let stopped = self.stop(py);
        // The block's own exception is the one to see.
        if exception_type.is_some() {
            return Ok(());
        }
        stopped
    }

    fn __repr__(&self) -> String {
        let state = if self.running() { "running" } else { "ended" };
        format!(
            "<Capture on {}: {:.0} samples a second, {state}>",
            self.connection.name,
            self.rate()
        )
    }
}

impl Drop for Capture {
    /// Nobody can read it any more.
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::Relaxed);
    }
}

/// `Capture.chunks`.
#[pyclass(frozen, module = "escapement_verge_probe")]
pub struct Chunks {
    capture: Py<Capture>,
    /// How many samples make a chunk.
    wanted: usize,
}

#[pymethods]
impl Chunks {
    fn __iter__(slf: Py<Self>) -> Py<Self> {
        slf
    }

    fn __next__(&self, py: Python<'_>) -> PyResult<Option<Samples>> {
        let capture = self.capture.get();
        let ended = capture.shared.wait(
            py,
            |state| state.samples.len() >= self.wanted || state.outcome.is_some(),
            |state| (state.samples.len() == 0).then(|| state.result()),
        )?;
        match ended {
            Some(result) => {
                result?;
                Ok(None)
            }
            None => Ok(Some(capture.take(py))),
        }
    }
}

/// `value`, refused unless it is a finite time above 0.
pub fn positive(name: &str, value: f64) -> Result<f64, Failure> {
    if value > 0.0 && value.is_finite() {
        return Ok(value);
    }
    Err(Failure::new(
        Kind::Argument,
        format!("{name} must be more than 0, not {value}"),
    ))
}
