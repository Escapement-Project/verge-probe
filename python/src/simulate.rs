//! The library's simulated bench, for this package's tests. A build with it has no way to USB.

use std::sync::{Mutex, PoisonError};
use std::time::Duration;

use escapement_verge_probe::Bus;
use escapement_verge_probe::dap::{DapLink, Ours};
use escapement_verge_probe::sim::SimBus;
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;

use crate::errors::{Failure, Kind};

/// The bench every call reaches.
static BENCH: Mutex<Option<SimBus>> = Mutex::new(None);

pub fn system() -> Result<SimBus, Failure> {
    BENCH
        .lock()
        .unwrap_or_else(PoisonError::into_inner)
        .clone()
        .ok_or_else(|| Failure::new(Kind::Other, "this is a test build, and no bench is set up"))
}

/// A simulated bench. Making one puts it in place of the last.
///
/// `pace` is how many real seconds a simulated one takes. Without it, a capture runs as fast as the
/// computer can.
#[pyclass(frozen, module = "escapement_verge_probe")]
pub struct SimulatedBench {
    bus: SimBus,
}

#[pymethods]
impl SimulatedBench {
    #[new]
    #[pyo3(signature = (scenario = None, *, pace = None))]
    fn new(scenario: Option<&str>, pace: Option<f64>) -> PyResult<SimulatedBench> {
        let mut bus = match scenario {
            None => SimBus::default(),
            Some(name) => SimBus::scenario(name)
                .ok_or_else(|| PyValueError::new_err(format!("no scenario is named {name}")))?,
        };
        if let Some(pace) = pace {
            bus = bus.paced(pace);
        }
        *BENCH.lock().unwrap_or_else(PoisonError::into_inner) = Some(bus.clone());
        Ok(SimulatedBench { bus })
    }

    /// Plugs in a Pro and returns its number.
    fn add_pro(&self, serial: &str) -> usize {
        let unit = self.bus.add_ours("26ea505");
        self.bus.set_board(unit, Ours::BOARD_MCU_LINK_PRO);
        self.bus.set_serials(unit, serial, serial);
        unit
    }

    #[pyo3(signature = (unit = 0, *, after = 0.0))]
    fn unplug(&self, unit: usize, after: f64) {
        self.bus.unplug_later(Duration::from_secs_f64(after), unit);
    }

    #[pyo3(signature = (unit = 0))]
    fn fail_capture(&self, unit: usize) {
        self.bus.fail_energy(unit);
    }

    /// Another program stops the capture, over CMSIS-DAP.
    #[pyo3(signature = (unit = 0))]
    fn stop_capture(&self, unit: usize) -> PyResult<()> {
        let device = self.bus.devices().map_err(Failure::from)?.remove(unit);
        let mut dap = self.bus.open_dap(&device).map_err(Failure::from)?;
        dap.exchange(&[0x90, 2])
            .map(drop)
            .map_err(|error| Failure::new(Kind::Other, error.to_string()).into())
    }

    /// Lets simulated time pass with nobody reading the probes.
    fn stall(&self, seconds: f64) {
        self.bus.sleep(Duration::from_secs_f64(seconds));
    }

    /// Everything the bench did, in order.
    #[getter]
    fn log(&self) -> Vec<String> {
        self.bus.log()
    }
}
