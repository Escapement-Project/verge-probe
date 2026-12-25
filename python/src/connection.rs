//! An open probe: a thread that holds its Verge Aux, runs commands on it and reads the capture
//! under way. The probe keeps only about 14 ms of samples at the top rate, so nothing that waits
//! on Python may stand between two reads.

use std::ops::ControlFlow;
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender, TryRecvError};
use std::sync::{Mutex, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use escapement_verge_probe::pro::{self, Feature};
use escapement_verge_probe::stream::Reader;
use escapement_verge_probe::verge_aux::Aux;
use escapement_verge_probe::{BoardKind, Bus, Unit, VergeControl};
use pyo3::prelude::*;

use crate::capture::Running;
use crate::errors::{Failure, Kind};

#[cfg(not(feature = "simulate"))]
pub type System = escapement_verge_probe::usb::UsbBus;
#[cfg(feature = "simulate")]
pub type System = escapement_verge_probe::sim::SimBus;

type Link = <System as Bus>::Aux;

#[cfg(not(feature = "simulate"))]
pub fn system() -> Result<System, Failure> {
    Ok(System::default())
}
#[cfg(feature = "simulate")]
pub use crate::simulate::system;

/// How long Python waits before it looks for a signal, Ctrl-C above all.
const SIGNALS: Duration = Duration::from_millis(50);

/// Calls `step` without the GIL until it gives a value, letting Python handle signals between
/// calls. `step` waits up to the time it is given.
pub fn wait<T: Send>(
    py: Python<'_>,
    mut step: impl FnMut(Duration) -> Option<T> + Send,
) -> PyResult<T> {
    loop {
        if let Some(value) = py.detach(|| step(SIGNALS)) {
            return Ok(value);
        }
        py.check_signals()?;
    }
}

/// How long the thread waits for a capture's message before it looks for a command or a stop. A
/// command can take this much longer during a slow capture.
const SLICE: Duration = Duration::from_millis(5);

/// What the thread holds.
pub struct Worker {
    pub reader: Reader<Link>,
    pub capture: Option<Running>,
    unit: Unit,
    pub name: String,
}

type Job = Box<dyn FnOnce(&mut Worker) + Send>;

impl Worker {
    /// The probe's commands, once it is known to offer `feature`.
    pub fn control(&mut self, feature: Feature) -> Result<VergeControl<'_, Aux<Link>>, Failure> {
        pro::validate(&self.unit, feature)?;
        let mut control = self.reader.control();
        pro::check_offered(&self.name, &mut control, feature)?;
        Ok(control)
    }

    fn run(mut self, jobs: &Receiver<Job>) {
        loop {
            // All that has come is taken before each command, so that a program busy with its pins
            // loses no samples.
            while self.read_capture(Duration::ZERO) {}
            let job = if self.capture.is_some() {
                jobs.try_recv()
            } else {
                jobs.recv().map_err(|_| TryRecvError::Disconnected)
            };
            match job {
                Ok(job) => job(&mut self),
                Err(TryRecvError::Empty) => {
                    self.read_capture(SLICE);
                }
                Err(TryRecvError::Disconnected) => break,
            }
        }
        while let Some(capture) = &self.capture {
            capture.stop();
            self.read_capture(SLICE);
        }
    }

    /// Takes the next message of a capture under way, waiting up to `timeout`, and forgets the
    /// capture once it has ended. Returns whether there may be another.
    fn read_capture(&mut self, timeout: Duration) -> bool {
        let Some(capture) = &mut self.capture else {
            return false;
        };
        match capture.step(&mut self.reader, &self.name, timeout) {
            ControlFlow::Continue(came) => came,
            ControlFlow::Break(()) => {
                self.capture = None;
                false
            }
        }
    }
}

struct Thread {
    jobs: Sender<Job>,
    handle: JoinHandle<()>,
}

/// The thread's other end. Closing or dropping it ends a capture under way and lets the probe go.
pub struct Connection {
    thread: Mutex<Option<Thread>>,
    pub name: String,
}

impl Connection {
    pub fn open(unit: &Unit) -> Result<Connection, Failure> {
        // The feature every such board has, as opening checks the probe for one.
        let feature = match unit.verge().and_then(|verge| verge.board) {
            Some(BoardKind::Pro) => Feature::Supply,
            _ => Feature::Dio,
        };
        let aux = pro::open_aux(&system()?, unit, feature)?;
        let name = unit.serial().unwrap_or("the probe").to_owned();
        let worker = Worker {
            reader: Reader::new(aux),
            capture: None,
            unit: unit.clone(),
            name: name.clone(),
        };
        let (jobs, received) = mpsc::channel();
        let handle = thread::Builder::new()
            .name(format!("verge {name}"))
            .spawn(move || worker.run(&received))
            .map_err(|error| Failure::from_error(&name, Kind::Other, &error))?;
        Ok(Connection {
            thread: Mutex::new(Some(Thread { jobs, handle })),
            name,
        })
    }

    /// Runs `command` on the thread and waits for its answer.
    pub fn call<T: Send + 'static>(
        &self,
        py: Python<'_>,
        command: impl FnOnce(&mut Worker) -> Result<T, Failure> + Send + 'static,
    ) -> PyResult<T> {
        let closed = || Failure::new(Kind::Other, format!("{} is closed", self.name));
        let (reply, answer) = mpsc::sync_channel(1);
        let job: Job = Box::new(move |worker| {
            // Nobody waits any more after a Ctrl-C.
            let _ = reply.send(command(worker));
        });
        self.thread
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .as_ref()
            .and_then(|thread| thread.jobs.send(job).ok())
            .ok_or_else(closed)?;
        let answered = wait(py, move |timeout| match answer.recv_timeout(timeout) {
            Ok(answer) => Some(answer),
            Err(RecvTimeoutError::Timeout) => None,
            Err(RecvTimeoutError::Disconnected) => Some(Err(closed())),
        })?;
        Ok(answered?)
    }

    /// Ends a capture under way, finishes its file and lets the probe go.
    pub fn close(&self) {
        let thread = self
            .thread
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .take();
        if let Some(Thread { jobs, handle }) = thread {
            drop(jobs);
            // A panic has been printed already, and its capture has failed.
            let _ = handle.join();
        }
    }
}

impl Drop for Connection {
    fn drop(&mut self) {
        self.close();
    }
}
