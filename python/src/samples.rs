//! Samples on their way to Python, a column each.

use numpy::{PyArray1, PyUntypedArrayMethods};
use pyo3::prelude::*;

/// Samples no Python object holds yet.
#[derive(Default)]
pub struct Columns {
    pub time: Vec<f64>,
    pub voltage: Vec<f64>,
    pub current: Vec<f64>,
    pub high_range: Vec<bool>,
    pub under_range: Vec<bool>,
    pub lost: u64,
    /// Where the lost ones were, in seconds.
    pub gaps: Vec<(f64, f64)>,
}

/// Samples waiting for Python, in blocks. One growing `Vec` would now and then copy a long
/// recording to grow, and that takes longer than the 14 ms the probe can wait to be read.
#[derive(Default)]
pub struct Queue {
    blocks: Vec<Columns>,
    length: usize,
    lost: u64,
    gaps: Vec<(f64, f64)>,
}

impl Queue {
    const BLOCK: usize = 1 << 16;

    pub fn len(&self) -> usize {
        self.length
    }

    pub fn push(&mut self, mut more: Columns) {
        self.length += more.time.len();
        self.lost += more.lost;
        self.gaps.append(&mut more.gaps);
        match self.blocks.last_mut() {
            Some(last) if last.time.len() < Self::BLOCK => {
                last.time.append(&mut more.time);
                last.voltage.append(&mut more.voltage);
                last.current.append(&mut more.current);
                last.high_range.append(&mut more.high_range);
                last.under_range.append(&mut more.under_range);
            }
            _ => self.blocks.push(more),
        }
    }

    /// Each quantity in one piece.
    pub fn join(mut self) -> Columns {
        Columns {
            time: self.column(|block| &mut block.time),
            voltage: self.column(|block| &mut block.voltage),
            current: self.column(|block| &mut block.current),
            high_range: self.column(|block| &mut block.high_range),
            under_range: self.column(|block| &mut block.under_range),
            lost: self.lost,
            gaps: self.gaps,
        }
    }

    fn column<T>(&mut self, of: impl Fn(&mut Columns) -> &mut Vec<T>) -> Vec<T> {
        if let [only] = self.blocks.as_mut_slice() {
            return std::mem::take(of(only));
        }
        let mut whole = Vec::with_capacity(self.length);
        for block in &mut self.blocks {
            // Freed as it goes, so the samples are never in memory twice.
            whole.append(&mut std::mem::take(of(block)));
        }
        whole
    }
}

/// Samples in the order the probe took them, one numpy array for each quantity.
///
/// The arrays are all as long as `len()` of this, and index `i` in each is the same sample.
#[pyclass(frozen, get_all, module = "escapement_verge_probe")]
pub struct Samples {
    /// When each sample was taken, in seconds since the recording started. In a .tickwave file of
    /// it, that is the time since the file's first tick.
    time: Py<PyArray1<f64>>,
    /// The board's supply voltage, in volts.
    voltage: Py<PyArray1<f64>>,
    /// The current into the board, in amps.
    current: Py<PyArray1<f64>>,
    /// Where the probe measured on its high current range rather than the low one.
    high_range: Py<PyArray1<bool>>,
    /// Where the current was too small for the high range, so it isn't accurate.
    under_range: Py<PyArray1<bool>>,
    /// Samples a second.
    rate: f64,
    /// How many samples are missing because the computer didn't read them in time. `time` jumps
    /// where they were.
    lost: u64,
    /// Where the missing samples were: the start and end of each stretch without them, in seconds.
    gaps: Vec<(f64, f64)>,
}

impl Samples {
    pub fn new(py: Python<'_>, queue: Queue, rate: f64) -> Samples {
        let columns = py.detach(|| queue.join());
        Samples {
            time: PyArray1::from_vec(py, columns.time).unbind(),
            voltage: PyArray1::from_vec(py, columns.voltage).unbind(),
            current: PyArray1::from_vec(py, columns.current).unbind(),
            high_range: PyArray1::from_vec(py, columns.high_range).unbind(),
            under_range: PyArray1::from_vec(py, columns.under_range).unbind(),
            rate,
            lost: columns.lost,
            gaps: columns.gaps,
        }
    }
}

#[pymethods]
impl Samples {
    fn __len__(&self, py: Python<'_>) -> usize {
        self.time.bind(py).len()
    }

    fn __repr__(&self, py: Python<'_>) -> String {
        format!(
            "<Samples: {} at {:.0} a second, {} lost>",
            self.__len__(py),
            self.rate,
            self.lost
        )
    }
}
