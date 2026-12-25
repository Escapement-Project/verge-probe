//! Wake-ups in a recorded current: where a board that sleeps wakes, works and goes back to sleep.

use std::ops::Range;
use std::sync::atomic::AtomicBool;

use escapement_tickwave_view::{Error, Recording};

/// One wake-up, from its start to where the board is asleep again.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WakeUp {
    pub start: i64,
    /// Ticks awake.
    pub awake: i64,
    /// Amps times ticks, while awake.
    pub charge: f64,
    /// Nothing was lost since the wake-up before it started.
    follows: bool,
    /// The samples asleep before it, and their sum.
    slept: (u64, f64),
}

/// The whole wake-ups of a recording, in time order.
#[derive(Clone, Debug, PartialEq)]
pub struct WakeUps {
    found: Vec<WakeUp>,
    asleep: f64,
}

/// Some wake-ups on average.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Averages {
    pub count: usize,
    /// Ticks from one's start to the next one's, where two starts follow each other.
    pub every: Option<f64>,
    /// Ticks awake.
    pub awake: f64,
    /// Amps times ticks, while awake.
    pub charge: f64,
    /// The one awake the longest, the first of several.
    pub longest: WakeUp,
    /// The current between them, in amps. Of a single one, the whole recording's.
    pub asleep: f64,
}

impl WakeUps {
    /// Finds them in `channel`, a current. `None` without a whole one, or where awake and asleep
    /// are too alike to tell.
    ///
    /// It reads every sample twice. `read` calls what it is given with the recording, and is asked
    /// for a piece at a time, so a recording that others wait for is never held for long.
    pub fn find(
        read: impl Fn(&mut dyn FnMut(&Recording) -> Result<(), Error>) -> Result<(), Error>,
        channel: usize,
        cancel: &AtomicBool,
    ) -> Result<Option<WakeUps>, Error> {
        let mut mean = None;
        let mut samples = 0..0;
        let mut period = 0.0;
        read(&mut |r| {
            let whole = 0..r.length();
            mean = r.statistics(whole.clone(), cancel)?.channels[channel]
                .as_ref()
                .and_then(|statistics| statistics.mean());
            samples = r.index_at(channel, whole.start)?..r.index_at(channel, whole.end)?;
            let grid = r.runs(channel)?.grid;
            period = grid.step() as f64 / grid.d() as f64;
            Ok(())
        })?;
        let Some(mean) = mean else { return Ok(None) };
        let (mut under, mut sum) = (0u64, 0.0);
        for piece in pieces(&samples) {
            read(&mut |r| {
                r.each_sample(channel, piece.start, piece.end, cancel, |_, amps, _| {
                    if amps < mean {
                        under += 1;
                        sum += amps;
                    }
                    Ok(())
                })
            })?;
        }
        if under == 0 {
            return Ok(None);
        }
        let mut finder = Finder::new(mean, sum / under as f64, period);
        let mut last: Option<i64> = None;
        for piece in pieces(&samples) {
            read(&mut |r| {
                let runs = r.runs(channel)?;
                let first = runs.tick(piece.start);
                let evenly = |i: u64| first + ((i - piece.start) as f64 * period).round() as i64;
                let whole = runs.tick(piece.end - 1) == evenly(piece.end - 1);
                r.each_sample(channel, piece.start, piece.end, cancel, |i, amps, _| {
                    let tick = if whole { evenly(i) } else { runs.tick(i) };
                    if last.is_some_and(|last| (tick - last) as f64 > 1.5 * period) {
                        finder.gap();
                    }
                    last = Some(tick);
                    finder.sample(tick, amps);
                    Ok(())
                })
            })?;
        }
        Ok(finder.finish())
    }

    #[must_use]
    pub fn all(&self) -> &[WakeUp] {
        &self.found
    }

    /// Those that start and end inside `interval`, on average. `None` if there are none.
    #[must_use]
    pub fn over(&self, interval: &Range<i64>) -> Option<Averages> {
        let from = self.found.partition_point(|w| w.start < interval.start);
        let to = self
            .found
            .partition_point(|w| w.start + w.awake <= interval.end);
        let within = self.found.get(from..to)?;
        let (first, last) = (within.first()?, within.last()?);
        let (mut cycles, mut between) = (0u64, 0);
        for pair in within.windows(2) {
            if pair[1].follows {
                cycles += 1;
                between += pair[1].start - pair[0].start;
            }
        }
        let n = within.len() as f64;
        let slept = last.slept.0 - first.slept.0;
        let asleep = if within.len() == self.found.len() || slept == 0 {
            self.asleep
        } else {
            (last.slept.1 - first.slept.1) / slept as f64
        };
        Some(Averages {
            asleep,
            count: within.len(),
            every: (cycles > 0).then_some(between as f64 / cycles as f64),
            awake: within.iter().map(|w| w.awake).sum::<i64>() as f64 / n,
            charge: within.iter().map(|w| w.charge).sum::<f64>() / n,
            longest: within.iter().fold(
                *first,
                |most, w| if w.awake > most.awake { *w } else { most },
            ),
        })
    }

    /// `interval` without the part of a period at its end, or all of it where no two wake-ups follow
    /// each other. An average over all of it counts a wake-up in that part for a whole period.
    #[must_use]
    pub fn whole_periods(&self, interval: &Range<i64>) -> Range<i64> {
        let length = (interval.end - interval.start) as f64;
        let Some(every) = self.over(interval).and_then(|averages| averages.every) else {
            return interval.clone();
        };
        let periods = (length / every + NEARLY).floor();
        let end = interval.start + (periods * every).round() as i64;
        interval.start..end.min(interval.end)
    }
}

/// How much of a period may be missing from a whole one: a recording stopped after a round number
/// of them is some samples short.
const NEARLY: f64 = 0.02;

/// How far a board's current awake stands over its current asleep, at least, in standard
/// deviations of the latter. Noise, or a ripple, that crosses both levels stays under it.
const CLEAR: f64 = 5.0;

/// Samples read at a time.
const PIECE: u64 = 1 << 18;

fn pieces(samples: &Range<u64>) -> impl Iterator<Item = Range<u64>> + use<> {
    let Range { start, end } = *samples;
    (start..end)
        .step_by(PIECE as usize)
        .map(move |at| at..end.min(at + PIECE))
}

enum State {
    /// Before the first sample asleep, so a wake-up under way isn't taken for a whole one.
    Unknown,
    Asleep,
    Awake {
        since: i64,
        charge: f64,
        follows: bool,
        slept: (u64, f64),
    },
}

/// Takes a current's samples in time order. A wake-up starts where the current passes `mean`, the
/// recording's average, and ends where it falls under `low`, halfway from there to what the board
/// draws in between.
struct Finder {
    mean: f64,
    low: f64,
    period: f64,
    state: State,
    /// A wake-up started, with nothing lost since.
    started: bool,
    found: Vec<WakeUp>,
    /// The samples asleep, their sum and the sum of their squares.
    asleep: (u64, f64, f64),
}

impl Finder {
    /// `floor` is the average of the samples under `mean`, which a few stray ones don't move.
    fn new(mean: f64, floor: f64, period: f64) -> Self {
        Self {
            mean,
            low: f64::midpoint(floor, mean),
            period,
            state: State::Unknown,
            started: false,
            found: Vec::new(),
            asleep: (0, 0.0, 0.0),
        }
    }

    fn sample(&mut self, tick: i64, amps: f64) {
        match &mut self.state {
            State::Unknown if amps >= self.low => return,
            State::Unknown => {}
            State::Asleep if amps > self.mean => {
                self.state = State::Awake {
                    since: tick,
                    charge: amps * self.period,
                    follows: std::mem::replace(&mut self.started, true),
                    slept: (self.asleep.0, self.asleep.1),
                };
                return;
            }
            State::Asleep => {}
            State::Awake { charge, .. } if amps >= self.low => {
                *charge += amps * self.period;
                return;
            }
            State::Awake {
                since,
                charge,
                follows,
                slept,
            } => self.found.push(WakeUp {
                start: *since,
                awake: tick - *since,
                charge: *charge,
                follows: *follows,
                slept: *slept,
            }),
        }
        self.state = State::Asleep;
        self.asleep.0 += 1;
        self.asleep.1 += amps;
        self.asleep.2 += amps * amps;
    }

    /// Samples are missing here, and whatever happened meanwhile with them.
    fn gap(&mut self) {
        self.state = State::Unknown;
        self.started = false;
    }

    fn finish(self) -> Option<WakeUps> {
        if self.found.is_empty() {
            return None;
        }
        let ticks: i64 = self.found.iter().map(|w| w.awake).sum();
        let awake = self.found.iter().map(|w| w.charge).sum::<f64>() / ticks as f64;
        let n = self.asleep.0.max(1) as f64;
        let asleep = self.asleep.1 / n;
        let wobble = (self.asleep.2 / n - asleep * asleep).max(0.0).sqrt();
        (awake - asleep > CLEAR * wobble).then_some(WakeUps {
            found: self.found,
            asleep,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What a finder makes of `amps`, one a tick, with samples missing before each of `gaps`.
    fn found(amps: &[f64], gaps: &[usize]) -> Option<WakeUps> {
        let mean = amps.iter().sum::<f64>() / amps.len() as f64;
        let under: Vec<f64> = amps.iter().copied().filter(|&a| a < mean).collect();
        if under.is_empty() {
            return None;
        }
        let floor = under.iter().sum::<f64>() / under.len() as f64;
        let mut finder = Finder::new(mean, floor, 1.0);
        for (i, &a) in amps.iter().enumerate() {
            if gaps.contains(&i) {
                finder.gap();
            }
            finder.sample(i as i64, a);
        }
        finder.finish()
    }

    /// Those of all of `amps`, on average.
    fn averages(amps: &[f64], gaps: &[usize]) -> Averages {
        found(amps, gaps).unwrap().over(&(0..i64::MAX)).unwrap()
    }

    /// Asleep at 20 µA, and awake for 10 ticks in every 100, from tick 50 on.
    fn node(ticks: usize, awake: impl Fn(usize) -> f64) -> Vec<f64> {
        (0..ticks)
            .map(|i| match (i + 50) % 100 {
                k @ 0..10 => awake(k),
                _ => 20e-6,
            })
            .collect()
    }

    #[test]
    fn a_board_that_wakes_every_hundred_ticks() {
        let amps = node(1000, |_| 5e-3);
        let w = averages(&amps, &[]);
        assert_eq!((w.count, w.every, w.awake), (10, Some(100.0), 10.0));
        assert!((w.charge - 50e-3).abs() < 1e-9, "{w:?}");
        assert!((w.asleep - 20e-6).abs() < 1e-12);
    }

    /// The radio's bursts on top of the processor's current are one wake-up, not several.
    #[test]
    fn bursts_while_awake_are_one_wake_up() {
        // The second one drops under the average, 230 µA, between bursts, but not halfway to 20.
        for (burst, between) in [(16e-3, 4e-3), (5e-3, 200e-6)] {
            let w = averages(
                &node(1000, |k| if k % 3 == 0 { burst } else { between }),
                &[],
            );
            assert_eq!((w.count, w.every, w.awake), (10, Some(100.0), 10.0));
        }
    }

    /// The first and last are cut short by the recording's ends: they give no length or charge.
    #[test]
    fn a_wake_up_the_recording_cuts_is_not_counted() {
        // From inside one to inside another.
        let w = averages(&node(1000, |_| 5e-3)[55..955], &[]);
        assert_eq!((w.count, w.every, w.awake), (8, Some(100.0), 10.0));
    }

    /// Two wake-ups were lost: the time across them is no period, and the one under way when the
    /// samples stopped has no length.
    #[test]
    fn lost_samples_end_a_period() {
        let mut amps = node(1000, |_| 5e-3);
        amps.drain(355..620);
        let w = averages(&amps, &[355]);
        assert_eq!((w.every, w.awake), (Some(100.0), 10.0));
        assert_eq!(w.count, 7);
    }

    /// A board that idles instead of sleeping, at over half its average current, with a stray
    /// reading of 0 now and then.
    #[test]
    fn a_high_current_in_between_still_shows_the_wake_ups() {
        let mut amps = node(1000, |_| 16e-3);
        for (i, a) in amps.iter_mut().enumerate() {
            if *a < 1e-3 {
                *a = if i % 90 == 0 { 0.0 } else { 1.86e-3 };
            }
        }
        let w = averages(&amps, &[]);
        assert_eq!((w.count, w.every, w.awake), (10, Some(100.0), 10.0));
        // Awake at under twice what it draws in between.
        for a in &mut amps {
            *a = if *a > 10e-3 { 3e-3 } else { a.max(1.86e-3) };
        }
        assert_eq!(averages(&amps, &[]).count, 10);
    }

    #[test]
    fn a_board_that_never_sleeps_has_no_wake_ups() {
        // Noise from nothing to twice the average.
        let noisy: Vec<f64> = (0..1000).map(|i| (i * 7919 % 101) as f64 * 1e-5).collect();
        assert_eq!(found(&noisy, &[]), None);
        let ripple: Vec<f64> = (0..1000)
            .map(|i| 5e-3 + 1e-3 * (f64::from(i) * 0.1).sin())
            .collect();
        assert_eq!(found(&ripple, &[]), None);
        assert_eq!(found(&[5e-3; 1000], &[]), None);
    }

    /// Wherever a recording stops, its average over whole periods is the board's own.
    #[test]
    fn whole_periods_leave_out_no_more_than_the_last_part() {
        let amps = node(1000, |_| 5e-3);
        let own = amps[..100].iter().sum::<f64>() / 100.0;
        for end in 420..=560 {
            let w = found(&amps[..end], &[]).unwrap();
            let part = w.whole_periods(&(0..end as i64));
            assert_eq!(part.start, 0);
            let left = end as i64 - part.end;
            assert!((0..98).contains(&left), "{left} left of {end}");
            let part = &amps[..part.end as usize];
            let mean = part.iter().sum::<f64>() / part.len() as f64;
            assert!((mean / own - 1.0).abs() < 0.025, "{mean} for {own}, {end}");
        }
        // One period short of a sample is still one.
        let w = found(&amps[..499], &[]).unwrap();
        assert_eq!(w.whole_periods(&(0..499)), 0..499);
        // One wake-up has no period.
        let w = found(&amps[..130], &[]).unwrap();
        assert_eq!(w.whole_periods(&(0..130)), 0..130);
    }

    /// A board that goes on drawing current after its last wake-up isn't sleeping, and the average
    /// says so.
    #[test]
    fn a_board_stuck_awake_stays_in_the_average() {
        let mut amps = node(1000, |_| 5e-3);
        amps[650..].fill(5e-3);
        let w = found(&amps, &[]).unwrap();
        assert_eq!(w.whole_periods(&(0..1000)), 0..1000);
        assert_eq!(w.whole_periods(&(0..960)), 0..900);
    }

    #[test]
    fn one_wake_up_has_a_length_and_a_charge_but_no_period() {
        let w = averages(&node(100, |_| 5e-3), &[]);
        assert_eq!((w.count, w.every, w.awake), (1, None, 10.0));
        assert!((w.charge - 50e-3).abs() < 1e-9, "{w:?}");
    }

    /// The part looked at decides which wake-ups count, never where one starts or ends: this one
    /// reads its sensor at 4 mA, then sends at 24 mA, and a threshold of the part's own average
    /// would drop the reading.
    #[test]
    fn a_part_keeps_the_recordings_wake_ups() {
        let long = |i: usize| (540..580).contains(&i);
        let amps: Vec<f64> = (0..1000)
            .map(|i| match (i + 50) % 100 {
                0..4 => 4e-3,
                4..10 => 24e-3,
                _ if long(i) => 24e-3,
                _ => 20e-6,
            })
            .collect();
        let all = found(&amps, &[]).unwrap();
        // Wake-ups start at 50, 150 and so on; the one at 550 is cut into by the long stretch.
        let near = all.over(&(545..700)).unwrap();
        assert_eq!((near.count, near.every, near.awake), (1, None, 10.0));
        assert_eq!(all.over(&(60..149)), None);
        assert_eq!(all.over(&(149..255)).unwrap().count, 1);
        let longest = all.over(&(0..1000)).unwrap().longest;
        assert_eq!((longest.start, longest.awake), (540, 40));
    }

    /// The board sleeps deeper in its second half.
    #[test]
    fn a_parts_sleep_is_its_own() {
        let amps: Vec<f64> = (0..1000)
            .map(|i| match (i + 50) % 100 {
                0..10 => 5e-3,
                _ if i < 500 => 40e-6,
                _ => 10e-6,
            })
            .collect();
        let all = found(&amps, &[]).unwrap();
        for (part, amps) in [(40..470, 40e-6), (540..970, 10e-6)] {
            let asleep = all.over(&part).unwrap().asleep;
            assert!((asleep / amps - 1.0).abs() < 1e-9, "{asleep}");
        }
        let whole = all.over(&(0..1000)).unwrap().asleep;
        assert!((whole / 25e-6 - 1.0).abs() < 1e-9, "{whole}");
    }
}
