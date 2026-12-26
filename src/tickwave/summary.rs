//! What a recording says in a few figures: the current on average, the wake-ups, each pin's rate.

use std::ops::Range;
use std::path::Path;
use std::sync::Arc;
use std::sync::atomic::AtomicBool;

use escapement_tickwave_format::model::Ratio;
use escapement_tickwave_view::spans::ChannelPlace;
use escapement_tickwave_view::{Cache, Recording, Statistics};

use super::wakeups::WakeUps;
use super::{AIN, Error, Result, being_written, end_reason_from, finished_header};
use crate::stream::{AnalogInput, EndReason};

/// A whole recording in figures. Times are in seconds.
#[derive(Clone, Debug, Default, PartialEq)]
#[non_exhaustive]
pub struct Summary {
    pub seconds: f64,
    /// Nothing in a recording of pins alone.
    pub energy: Option<Energy>,
    pub pins: Vec<Pin>,
    /// Nothing in a recording without the analog input, or without a sample.
    pub analog: Option<AnalogInput>,
    /// Why the stream ended. Nothing where it broke off, as when the probe is unplugged.
    pub end: Option<EndReason>,
}

/// What a target drew over a recording.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub struct Energy {
    pub samples: u64,
    /// The time no sample covers.
    pub unmeasured: f64,
    /// On average, as [`Energy::amps`] is.
    pub volts: f64,
    /// The part of the time read on the high range too near its floor to trust, from 0 to 1.
    pub under_range: f64,
    /// Under [`UNPOWERED_VOLTS`], nothing fed the target.
    pub peak_volts: f64,
    /// The current on average. Where the board sleeps and wakes, it covers a whole number of its
    /// periods ([`WakeUps::whole_periods`]): what a battery's life follows from.
    pub amps: f64,
    pub peak_amps: f64,
    /// On average, as [`Energy::amps`] is.
    pub watts: f64,
    pub joules: f64,
    pub coulombs: f64,
    /// Nothing for a board that never slept, or never woke.
    pub cycle: Option<Cycle>,
}

/// The highest voltage that a target nothing feeds still reads.
pub const UNPOWERED_VOLTS: f64 = 0.1;

/// How a board that sleeps and wakes spent its time, on average.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct Cycle {
    /// The current between wake-ups.
    pub asleep_amps: f64,
    pub wake_ups: usize,
    /// From one wake-up's start to the next one's.
    pub every: Option<f64>,
    pub awake: f64,
    /// A wake-up's charge, all of its current counted.
    pub coulombs: f64,
    /// When the longest wake-up started, how long it took and its charge.
    pub longest_at: f64,
    pub longest: f64,
    pub longest_coulombs: f64,
}

impl Cycle {
    /// Of the wake-ups that start and end inside `interval`, in ticks of `timebase`.
    #[must_use]
    pub fn over(found: &WakeUps, interval: &Range<i64>, timebase: Ratio) -> Option<Cycle> {
        let w = found.over(interval)?;
        let seconds = |ticks: f64| ticks * timebase.den() as f64 / timebase.num() as f64;
        Some(Cycle {
            asleep_amps: w.asleep,
            wake_ups: w.count,
            every: w.every.map(seconds),
            awake: seconds(w.awake),
            coulombs: seconds(w.charge),
            longest_at: seconds(w.longest.start as f64),
            longest: seconds(w.longest.awake as f64),
            longest_coulombs: seconds(w.longest.charge),
        })
    }

    /// The current on average from one wake-up to the next. Nothing without a period.
    #[must_use]
    pub fn mean_amps(&self) -> Option<f64> {
        let every = self.every?;
        Some(self.asleep_amps + (self.coulombs - self.asleep_amps * self.awake) / every)
    }

    /// The current while awake.
    #[must_use]
    pub fn awake_amps(&self) -> f64 {
        self.coulombs / self.awake
    }
}

/// What a DIO pin did, over the time its level is known.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct Pin {
    /// `k` for DIO`k`.
    pub pin: u8,
    pub edges: u64,
    /// The time its level is not known: edges were lost there.
    pub unknown: f64,
    /// The part of the known time it was high, from 0 to 1.
    pub high: f64,
    /// Nothing without two rising edges in a row.
    pub period: Option<Period>,
}

/// The time from one rising edge to the next.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct Period {
    pub mean: f64,
    pub shortest: f64,
    pub longest: f64,
}

impl Summary {
    /// Reads the finished recording at `path`.
    pub fn read(path: &Path, cancel: &AtomicBool) -> Result<Summary> {
        if finished_header(path)?.is_none() && being_written(path)? {
            return Err(Error::BeingWritten(path.to_owned()));
        }
        let file = std::fs::File::open(path)?;
        let recording = match Recording::open(Arc::new(file), Cache::new(64 << 20)) {
            Err(escapement_tickwave_view::Error::Unfinished) => {
                return Err(Error::CutOff(path.to_owned()));
            }
            opened => opened?,
        };
        Self::of(&recording, cancel)
    }

    pub fn of(recording: &Recording, cancel: &AtomicBool) -> Result<Summary> {
        let timebase = recording.timebase();
        let seconds = |ticks: f64| ticks * timebase.den() as f64 / timebase.num() as f64;
        let mut summary = Summary {
            seconds: seconds(recording.length() as f64),
            end: recording
                .sources()
                .first()
                .and_then(|source| end_reason_from(source.extra.get("end_reason")?)),
            ..Summary::default()
        };
        if let Some(i) = recording.channel("I") {
            (summary.energy, summary.analog) = sampled(recording, i, &seconds, cancel)?;
        }
        for pin in 0..4u8 {
            if let Some(channel) = recording.channel(&format!("DIO{pin}")) {
                summary
                    .pins
                    .push(self::pin(recording, channel, pin, &seconds, cancel)?);
            }
        }
        Ok(summary)
    }
}

/// The energy and the analog input, from one read of the samples.
fn sampled(
    recording: &Recording,
    i: usize,
    seconds: &impl Fn(f64) -> f64,
    cancel: &AtomicBool,
) -> Result<(Option<Energy>, Option<AnalogInput>)> {
    let whole = 0..recording.length();
    let statistics = recording.statistics(whole.clone(), cancel)?;
    let of = |statistics: &Statistics, name: &str| {
        let channel = recording.channel(name).ok_or(Error::NotVerge)?;
        statistics.channels[channel].clone().ok_or(Error::NotVerge)
    };
    let (current, voltage, power) = (
        of(&statistics, "I")?,
        of(&statistics, "V")?,
        of(&statistics, "P")?,
    );
    let found = WakeUps::find(|f| f(recording), i, cancel)?;
    let periods = found
        .as_ref()
        .map_or(whole.clone(), |found| found.whole_periods(&whole));
    let averaged = recording.statistics(periods, cancel)?;
    let mean = |name: &str| of(&averaged, name).map(|statistics| statistics.mean());
    let (Some(amps), Some(volts), Some(watts)) = (mean("I")?, mean("V")?, mean("P")?) else {
        return Ok((None, None));
    };
    let analog = match recording.channel(AIN) {
        Some(_) => {
            let input = of(&statistics, AIN)?;
            input.min.zip(input.max).zip(mean(AIN)?)
        }
        None => None,
    };
    let analog = analog.map(|((lowest, highest), mean)| AnalogInput {
        lowest,
        highest,
        mean,
    });
    let under_range = recording.channel("under_range").ok_or(Error::NotVerge)?;
    let timebase = recording.timebase();
    let cycle = found.and_then(|found| Cycle::over(&found, &whole, timebase));
    let energy = Energy {
        samples: current.samples,
        unmeasured: seconds(current.unmeasured(&whole, &whole).as_f64()).max(0.0),
        // A digital channel, as a pin's is.
        under_range: pin(recording, under_range, 0, seconds, cancel)?.high,
        volts,
        peak_volts: voltage.max.unwrap_or(0.0),
        amps,
        peak_amps: current.max.unwrap_or(0.0),
        watts,
        joules: power.integral(timebase),
        coulombs: current.integral(timebase),
        cycle,
    };
    Ok((Some(energy), analog))
}

fn pin(
    recording: &Recording,
    channel: usize,
    pin: u8,
    seconds: &impl Fn(f64) -> f64,
    cancel: &AtomicBool,
) -> Result<Pin> {
    let ChannelPlace::Digital {
        start, end, gaps, ..
    } = recording.known(channel)?
    else {
        return Err(Error::NotVerge);
    };
    // Some seconds' worth of edges at a time, however long the recording is.
    let timebase = recording.timebase();
    let step = (PIECE * timebase.num() / timebase.den()).max(1) as i64;
    let (mut edges, mut high, mut known) = (0, 0i64, 0i64);
    let (mut periods, mut sum) = (0u64, 0i64);
    let (mut shortest, mut longest) = (i64::MAX, 0);
    // A period across a gap may have missed edges, so each stretch between gaps stands alone.
    let mut from = start;
    let stretches = gaps
        .iter()
        .map(|gap| (gap.from, gap.to))
        .chain(std::iter::once((end, end)));
    for (to, resumes) in stretches {
        let mut rose = None;
        while from < to {
            let next = to.min(from.saturating_add(step));
            let (mut level, ticks) = recording.edges(channel, from, next, cancel)?;
            edges += ticks.len() as u64;
            known += next - from;
            let mut since = from;
            for tick in ticks {
                if level {
                    high += tick - since;
                } else if let Some(before) = rose.replace(tick) {
                    let period = tick - before;
                    periods += 1;
                    sum += period;
                    shortest = shortest.min(period);
                    longest = longest.max(period);
                }
                (level, since) = (!level, tick);
            }
            if level {
                high += next - since;
            }
            from = next;
        }
        from = resumes;
    }
    Ok(Pin {
        pin,
        edges,
        unknown: seconds((recording.length() - known).max(0) as f64),
        high: if known > 0 {
            high as f64 / known as f64
        } else {
            0.0
        },
        period: (periods > 0).then(|| Period {
            mean: seconds(sum as f64 / periods as f64),
            shortest: seconds(shortest as f64),
            longest: seconds(longest as f64),
        }),
    })
}

/// Seconds of a pin's edges read at a time.
const PIECE: u64 = 10;
