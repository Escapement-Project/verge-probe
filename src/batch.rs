//! A batch: one image and one filter, armed once, applied to every newly attached unit the filter
//! takes, one unit through the bootloader at a time.
//!
//! Every LPC55S69 bootloader enumerates alike, so the batch starts a unit only while no bootloader
//! is on the bus: anything in ISP mode that is not the unit being flashed pauses it, and so does a
//! mini. Units are tracked by port, as a single update finds its unit again, and each is taken at
//! most once until it leaves the bus. A unit that reports no port cannot be followed, so it
//! pauses the batch too.
//!
//! A unit that needs its ISP jumper is unplugged twice: to fit it, and to take it off once it is
//! flashed. The batch follows it through both, so that it is counted once and gets a last line when
//! it runs the image.

use std::cell::RefCell;
use std::collections::{HashMap, HashSet, VecDeque};
use std::fmt;
use std::num::NonZeroUsize;
use std::sync::mpsc::{self, Receiver, RecvTimeoutError};
use std::time::{Duration, SystemTime};

use serde::Serialize;

use crate::board;
pub use crate::board::Board;
use crate::bus::{Bus, BusError, SerialPort, UsbDevice};
use crate::dap::{self, LinkError};
use crate::detect::{self, Firmware, Hardware, Jumpered, State, Unit};
use crate::ids::Role;
use crate::image::{Image, ImageError};
use crate::paths::{self, Path};
use crate::progress::{Cancel, Progress, Step};
use crate::release::Repo;
use crate::source::{self, ImageVersion, Loaded, Payload, Source};
use crate::update::{self, Outcome, Timing, UpdateError};
use crate::version::{Build, Relation, StockVersion};

/// Polls past [`Timing::settle`] that a new probe may fail to open before the batch skips it.
const OPEN_GRACE_POLLS: u32 = 4;

/// Which units running NXP's firmware a batch takes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StockFilter {
    None,
    Any,
    /// Stock older than this version.
    Below(StockVersion),
}

/// Which units running Verge a batch takes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OursFilter {
    None,
    Any,
    /// Ours older than the image, or a build that carries no version to compare.
    Older,
}

/// Which units a batch takes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Filter {
    /// The boards the batch takes. Arming leaves out those the image is not built for
    /// ([`Armed::fit`]).
    pub boards: Vec<Board>,
    pub stock: StockFilter,
    pub ours: OursFilter,
    /// Units that arrive in ISP mode, as after fitting the jumper.
    pub bootloaders: bool,
    /// Units attached already when the batch is armed.
    pub attached: bool,
}

impl Filter {
    /// What to say before a batch of an image of ours replaces NXP's firmware: how to go back, for
    /// which `back` names the way, and what changes with it. `None` if it takes no probe with NXP's.
    #[must_use]
    pub fn replaces_nxps(&self, back: &str) -> Option<String> {
        (self.stock != StockFilter::None).then(|| {
            format!(
                "This replaces NXP's firmware on each probe that runs it, and the probe's serial number changes. To go back, {back}, one probe at a time. You need NXP's LinkServer installed for that."
            )
        })
    }

    /// The filter in words, for the question that arms it.
    #[must_use]
    pub fn describe(&self) -> String {
        let mut firmware = Vec::new();
        match self.stock {
            StockFilter::None => {}
            StockFilter::Any => firmware.push("NXP's firmware".to_owned()),
            StockFilter::Below(version) => {
                firmware.push(format!("NXP's firmware older than V{version}"));
            }
        }
        match self.ours {
            OursFilter::None => {}
            OursFilter::Any => firmware.push("Verge".to_owned()),
            OursFilter::Older => firmware.push("Verge older than the image".to_owned()),
        }
        let mut kinds = Vec::new();
        if !firmware.is_empty() {
            kinds.push(format!("running {}", firmware.join(" or ")));
        }
        if self.bootloaders {
            kinds.push("in ISP mode".to_owned());
        }
        if kinds.is_empty() || self.boards.is_empty() {
            return "no probe".to_owned();
        }
        let boards: Vec<&str> = self.boards.iter().map(|board| board.name()).collect();
        let when = if self.attached {
            "attached now or later"
        } else {
            "attached from now on"
        };
        format!(
            "every {} {}, {when}",
            boards.join(" and "),
            kinds.join(" or ")
        )
    }

    /// Whether a batch with this filter can arm with an image of this kind. Taking ours older than
    /// the image needs an image of ours, which carries a version to compare.
    pub fn check_version(&self, version: &ImageVersion) -> Result<(), ArmError> {
        self.check_dated(matches!(version, ImageVersion::Ours(_)))
    }

    /// [`Filter::check_version`] before the image is loaded, from where it comes: only a release
    /// of ours carries a version of ours.
    pub fn check_source(&self, source: &Source) -> Result<(), ArmError> {
        self.check_dated(matches!(source, Source::Release(_)))
    }

    fn check_dated(&self, dated: bool) -> Result<(), ArmError> {
        if self.ours == OursFilter::Older && !dated {
            Err(ArmError::OursUndated)
        } else {
            Ok(())
        }
    }
}

/// Why a batch does not arm, rather than skip units without saying so.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum ArmError {
    #[error(
        "the image carries no Verge version, so the batch cannot tell which probes running Verge are older than it"
    )]
    OursUndated,
    /// `image` follows "the image": what [`board::image_is_for`] says.
    #[error("the batch takes {}, and the image {image}", board::the(.boards))]
    NotForBoard { boards: Vec<Board>, image: String },
    /// See [`ImageVersion::Foreign`]: a batch installs none, whoever insists.
    #[error("the image is neither Verge nor NXP's firmware")]
    Foreign,
    #[error(transparent)]
    Image(#[from] ImageError),
}

/// The image a batch installs, loaded and checked once when it is armed.
#[derive(Clone, Debug)]
pub struct Armed {
    pub image: Image,
    pub name: String,
    pub version: ImageVersion,
    /// Where it came from, so that advice can name it.
    pub source: Source,
    /// The repository a release came from, which advice names where it is not the default.
    pub repo: Repo,
}

impl Armed {
    /// The image `source` loaded, from `repo` where it is a release.
    #[must_use]
    pub fn new(loaded: Loaded, source: Source, repo: Repo) -> Armed {
        Armed {
            image: loaded.image,
            name: loaded.name,
            version: loaded.version,
            source,
            repo,
        }
    }

    #[must_use]
    pub fn payload(&self) -> Payload<'_> {
        Payload::new(&self.image, &self.version)
    }

    /// The filter a batch arms with for this image, or why it can't: [`Filter::check_version`], and
    /// an image of ours leaves only the boards it declares. Stock's own image goes on any.
    pub fn fit(&self, filter: Filter) -> Result<Filter, ArmError> {
        fit(filter, &self.image, &self.version)
    }
}

/// [`Armed::fit`], for an image not armed yet.
pub fn fit(mut filter: Filter, image: &Image, version: &ImageVersion) -> Result<Filter, ArmError> {
    filter.check_version(version)?;
    match version {
        ImageVersion::Stock(_) => return Ok(filter),
        ImageVersion::Foreign => return Err(ArmError::Foreign),
        ImageVersion::Ours(_) | ImageVersion::Unknown => {}
    }
    let declared = image.boards()?;
    if !filter.boards.iter().any(|board| declared.contains(board)) {
        return Err(ArmError::NotForBoard {
            boards: filter.boards,
            image: board::image_is_for(image)?,
        });
    }
    filter.boards.retain(|board| declared.contains(board));
    Ok(filter)
}

/// Why a batch leaves a probe in ISP mode alone, where [`Filter::bootloaders`] is off and it told
/// nobody to fit a jumper.
pub const NOT_ASKED_INTO_ISP: &str =
    "in ISP mode, where every board looks the same, and the batch takes one only with `--take isp`";

/// What the batch makes of a unit.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Verdict {
    Take,
    /// It runs the image already.
    Current,
    /// It is one the batch takes, once its ISP jumper is fitted, as this says.
    Jumper(String),
    Skip(String),
}

/// Whether the batch takes `unit`.
#[must_use]
pub fn judge(unit: &Unit, filter: &Filter, version: &ImageVersion) -> Verdict {
    match &unit.state {
        State::MiniBootloader => {
            return Verdict::Skip("an MCU-Link mini, which verge does not work with".into());
        }
        State::JLink => {
            return Verdict::Skip(format!(
                "runs J-Link firmware, which needs the {}",
                unit.hardware().isp_jumper()
            ));
        }
        State::Unreadable { reason, .. } => {
            return Verdict::Skip(format!("it could not be asked what it runs: {reason}"));
        }
        State::Held { .. } => {
            return Verdict::Skip(
                "another program holds its CMSIS-DAP interface, which an update goes through"
                    .into(),
            );
        }
        State::SwdJumper {
            firmware: Jumpered::Ours,
        } => {
            return Verdict::Skip(
                "its SWD jumper is fitted, so it cannot say which build it runs".into(),
            );
        }
        State::SwdJumper {
            firmware: Jumpered::Stock(_),
        } => {
            return Verdict::Skip(
                "its SWD jumper is fitted, which takes away the interface NXP's update request goes through".into(),
            );
        }
        // It names no board, so no batch's board filter could take it.
        State::Probe {
            firmware: Firmware::DaplinkRs { .. },
            ..
        } => {
            return Verdict::Skip(
                "runs daplink-rs, which names no board, so a batch does not take it".into(),
            );
        }
        State::Bootloader | State::Probe { .. } => {}
    }
    if !filter.boards.iter().any(|board| board.takes(unit)) {
        return Verdict::Skip(match unit.hardware() {
            Hardware::Unknown => format!(
                "its firmware does not say which board it is, so it is not known to be {}",
                board::one_of(&filter.boards)
            ),
            other => format!("{other}, not {}", board::one_of(&filter.boards)),
        });
    }
    let taken = match &unit.state {
        State::Bootloader if filter.bootloaders => return Verdict::Take,
        State::Bootloader => {
            return Verdict::Skip(NOT_ASKED_INTO_ISP.into());
        }
        State::MiniBootloader
        | State::JLink
        | State::Held { .. }
        | State::Unreadable { .. }
        | State::SwdJumper { .. }
        | State::Probe {
            firmware: Firmware::DaplinkRs { .. },
            ..
        } => {
            unreachable!("judged above")
        }
        State::Probe {
            firmware: Firmware::Ours(ours),
            ..
        } => {
            let build = Build::parse(&ours.firmware);
            if let ImageVersion::Ours(tag) = version
                && build.compare(tag) == Relation::UpToDate
            {
                return Verdict::Current;
            }
            match (filter.ours, version) {
                (OursFilter::None, _) => {
                    Verdict::Skip("runs Verge, which this batch does not take".into())
                }
                (OursFilter::Any, _) => Verdict::Take,
                (OursFilter::Older, ImageVersion::Ours(tag)) => match build.compare(tag) {
                    Relation::Behind | Relation::Unknown => Verdict::Take,
                    Relation::Ahead => Verdict::Skip(format!("runs {build}, newer than {tag}")),
                    Relation::OtherVariant => {
                        Verdict::Skip(format!("runs {tag}, built as {build}"))
                    }
                    Relation::UpToDate => Verdict::Current,
                },
                (OursFilter::Older, _) => {
                    Verdict::Skip("the image carries no Verge version to compare with".into())
                }
            }
        }
        State::Probe {
            firmware: Firmware::Stock { version: running },
            ..
        } => {
            if let ImageVersion::Stock(image) = version
                && *running == Some(*image)
            {
                return Verdict::Current;
            }
            match (filter.stock, running) {
                (StockFilter::None, _) => {
                    Verdict::Skip("runs NXP's firmware, which this batch does not take".into())
                }
                (StockFilter::Any, _) => Verdict::Take,
                (StockFilter::Below(limit), Some(running)) if *running < limit => Verdict::Take,
                (StockFilter::Below(limit), Some(running)) => Verdict::Skip(format!(
                    "runs NXP's firmware V{running}, not older than V{limit}"
                )),
                (StockFilter::Below(_), None) => {
                    Verdict::Skip("NXP's firmware did not report its version".into())
                }
            }
        }
    };
    if taken != Verdict::Take {
        return taken;
    }
    // Whether it can enter its bootloader at all, judged alone: other units on the bus are the
    // batch's to wait for, not a reason to skip this one.
    let offer = paths::offer(unit, std::slice::from_ref(unit));
    match offer.best() {
        Some(Path::OursJumperFree | Path::StockJumperFree) => Verdict::Take,
        Some(Path::Jumper) => Verdict::Jumper(format!(
            "needs the {}. Fit it and plug the probe in again, and the batch flashes it. {}",
            unit.hardware().isp_jumper(),
            offer.notes.join(" ")
        )),
        _ => Verdict::Skip(offer.notes.join(" ")),
    }
}

/// Where a unit stands in the batch.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Status {
    /// Attached when the batch was armed, and left alone.
    LeftAlone,
    Waiting,
    Updated,
    /// Flashed, and back in ISP mode because its jumper is fitted. It is updated once it comes
    /// back without it.
    JumperFitted,
    /// Flashed, and still in ISP mode because its bootloader did not restart, as
    /// [`Outcome::NotRestarted`] says.
    NotRestarted {
        maybe_jumper: bool,
    },
    Current,
    Skipped(String),
    Failed(String),
}

/// One unit the batch has seen.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Entry {
    pub port: String,
    pub device: UsbDevice,
    pub status: Status,
    /// For a probe in ISP mode, what it said before its jumper was fitted, where the batch is sure
    /// which probe it is.
    pub serial_before: Option<String>,
    pub firmware_before: String,
    /// Its board, as it said when it arrived.
    pub hardware: Hardware,
    /// When the bus first showed it, in the bus's time.
    pub seen: Duration,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RetryState {
    NotNeeded,
    Pending,
    Attempted,
}

/// Where a probe stands with its ISP jumper.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Jumper {
    None,
    /// The batch said to fit it.
    Asked,
    /// Last seen in ISP mode, and not flashed.
    InIsp,
    /// Flashed with it fitted. The probe is updated once it comes back running the image.
    ToComeOff,
}

/// What an arrival is to a probe the batch has met, by where that one stands with its jumper.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Tie {
    /// It was told to fit the jumper, and here it is in ISP mode.
    Fitted,
    /// It was flashed with the jumper fitted, and is back in ISP mode.
    StillFitted,
    /// It was flashed with the jumper fitted, and is back running the image.
    Off,
}

/// The serial and the firmware a probe reported.
type Said = (Option<String>, String);

/// A unit the batch has met, however often it left the bus and came back.
#[derive(Clone, Debug)]
struct Met {
    /// The port it was last seen on.
    port: String,
    jumper: Jumper,
    /// What it reported before the batch flashed it. In ISP mode a probe says nothing, so where
    /// several could be the one that arrived, each of them holds what all of them reported.
    before: Vec<Said>,
    /// Every serial it reported. A unit's serial changes with its firmware.
    serials: Vec<String>,
    /// How it ended, as far as it has: see [`ended`].
    ended: Option<Settled>,
    /// A unit that did not return gets one further attempt.
    retry: RetryState,
}

/// How a unit that ended as `old` stands after `new`. An update's result always stands; a unit
/// found running the image is current, unless it was updated in this batch; a skip or a wait
/// only stands for a unit with no result yet.
fn ended(old: Option<Settled>, new: Settled) -> Settled {
    match (old, new) {
        (None, new)
        | (
            _,
            new @ (Settled::Updated
            | Settled::JumperFitted
            | Settled::NotRestarted
            | Settled::Failed),
        ) => new,
        (Some(Settled::Updated), Settled::Current) => Settled::Updated,
        (Some(_), Settled::Current) => Settled::Current,
        (Some(old), Settled::Skipped | Settled::Waiting) => old,
    }
}

/// What became of a unit, as its record line says.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "kebab-case")]
pub enum Settled {
    Updated,
    /// Flashed, and back in ISP mode because its jumper is fitted. Another line says when it is
    /// updated.
    JumperFitted,
    /// Flashed and verified, and still in ISP mode because its bootloader did not restart. It
    /// starts the image once it is unplugged and plugged back in.
    NotRestarted,
    /// It runs the image already.
    Current,
    Skipped,
    Failed,
    /// Its turn had not come when the batch stopped.
    Waiting,
}

impl Settled {
    /// Whether the probe runs the image, and the batch has no more to do on it.
    #[must_use]
    pub fn is_done(self) -> bool {
        matches!(self, Settled::Updated | Settled::Current)
    }

    /// The name the record file gives it.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Settled::Updated => "updated",
            Settled::JumperFitted => "jumper-fitted",
            Settled::NotRestarted => "not-restarted",
            Settled::Current => "current",
            Settled::Skipped => "skipped",
            Settled::Failed => "failed",
            Settled::Waiting => "waiting",
        }
    }
}

impl fmt::Display for Settled {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

/// One line of the batch's record.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Record {
    /// RFC 3339, UTC.
    pub time: String,
    pub port: String,
    pub serial_before: Option<String>,
    pub firmware_before: String,
    pub serial_after: Option<String>,
    pub firmware_after: Option<String>,
    /// The image's name, where it was written, whole or in part.
    pub image: Option<String>,
    pub result: Settled,
    pub reason: Option<String>,
    pub seconds: Option<f64>,
}

/// Writes a batch's record, one line at a time, each flushed before the next unit starts.
pub struct RecordWriter<W: std::io::Write> {
    writer: W,
    list: Option<List>,
}

/// A CSV list of the finished probes: a header, then a line for each.
#[derive(Default)]
struct List {
    /// The file has its header already.
    begun: bool,
    /// The firmware each serial was last listed with. A finished probe plugged in again is not
    /// listed twice, and one that got another version since is.
    listed: HashMap<String, Option<String>>,
}

impl RecordWriter<std::io::BufWriter<std::fs::File>> {
    /// Opens the record file at `path` to add lines to it, creating it if needed. Lines already
    /// there stay. A name ending in `.csv` gets a list, as [`RecordWriter::list`] writes, and any
    /// other JSON lines.
    pub fn open(path: &std::path::Path) -> std::io::Result<Self> {
        let file = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(path)?;
        let begun = file.metadata()?.len() > 0;
        let writer = std::io::BufWriter::new(file);
        let csv = path
            .extension()
            .is_some_and(|ending| ending.eq_ignore_ascii_case("csv"));
        let list = csv.then(|| List {
            begun,
            ..List::default()
        });
        Ok(Self { writer, list })
    }
}

impl<W: std::io::Write> RecordWriter<W> {
    /// Writes every record as a line of JSON.
    pub fn new(writer: W) -> Self {
        Self { writer, list: None }
    }

    /// Writes CSV: a header, then one line for each probe that is updated or was up to date, and
    /// another where it gets a different version later.
    pub fn list(writer: W) -> Self {
        Self {
            writer,
            list: Some(List::default()),
        }
    }

    /// Whether it writes a list, which leaves out a probe that isn't done.
    pub fn is_list(&self) -> bool {
        self.list.is_some()
    }

    pub fn write(&mut self, record: &Record) -> std::io::Result<()> {
        match &mut self.list {
            None => {
                serde_json::to_writer(&mut self.writer, record)?;
                self.writer.write_all(b"\n")?;
            }
            Some(list) => {
                if !record.result.is_done() {
                    return Ok(());
                }
                let mut record = record.clone();
                // Every line has its probe's serial in the same column.
                if record.result == Settled::Current {
                    record.serial_after = record.serial_before.clone();
                    record.firmware_after = Some(record.firmware_before.clone());
                }
                record.seconds = record.seconds.map(|s| (s * 1000.0).round() / 1000.0);
                if let Some(serial) = &record.serial_after {
                    let runs = record.firmware_after.clone();
                    if list.listed.insert(serial.clone(), runs.clone()) == Some(runs) {
                        return Ok(());
                    }
                }
                let mut line = csv::WriterBuilder::new()
                    .has_headers(!list.begun)
                    .from_writer(&mut self.writer);
                line.serialize(&record)?;
                line.flush()?;
                list.begun = true;
            }
        }
        self.writer.flush()
    }
}

/// How many units the batch has met ended each way, each counted once, and how many wait: for
/// their turn, or to come back without the jumper they were flashed with. A unit that did not
/// restart counts as failed: it needs a person.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize)]
pub struct Tally {
    pub updated: usize,
    pub current: usize,
    pub skipped: usize,
    pub failed: usize,
    pub waiting: usize,
}

impl fmt::Display for Tally {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{} updated, {} current, {} skipped, {} failed, {} waiting",
            self.updated, self.current, self.skipped, self.failed, self.waiting
        )
    }
}

/// What a batch tells its front end, besides each update's progress.
pub trait Observer: Progress {
    /// A unit's update starts.
    fn starting(&mut self, _entry: &Entry) {}
    /// A unit is settled, as its record says.
    fn record(&mut self, _record: &Record) {}
    /// A settled unit can be unplugged. `blinking` says whether its LEDs blink to show which
    /// unit it is, which they do only while the batch runs.
    fn unplug(&mut self, _port: &str, _blinking: bool) {}
    /// The batch pauses, saying why, or resumes with `None`.
    fn paused(&mut self, _reason: Option<&str>) {}
    /// The batch has no unit to start, and waits a poll before it looks again.
    fn idle(&mut self, _tally: &Tally) {}
}

/// Ignores everything.
pub struct Unobserved;

impl Progress for Unobserved {}
impl Observer for Unobserved {}

fn port(device: &UsbDevice) -> String {
    device
        .location
        .clone()
        .unwrap_or_else(|| format!("device {}", device.instance))
}

fn ours(unit: &Unit) -> Option<&dap::Ours> {
    match &unit.state {
        State::Probe {
            firmware: Firmware::Ours(ours),
            ..
        } => Some(ours),
        _ => None,
    }
}

/// The units [`Batch::blink`] lights.
fn blinks(entry: &Entry) -> bool {
    matches!(entry.status, Status::Updated | Status::Current) && entry.device.dap_v2
}

/// Sets the LEDs of `units`, each by its port and device, opening each for the moment it takes.
fn light<B: Bus>(bus: &B, units: &[(String, UsbDevice)], on: bool) {
    for (port, device) in units {
        match bus.open_dap(device) {
            Ok(mut link) => {
                if let Err(error) = dap::set_leds(&mut link, on) {
                    tracing::debug!("{port}: no blink: {error}");
                }
            }
            Err(error) => tracing::debug!("{port}: no blink: {error}"),
        }
    }
}

/// Toggles the LEDs of `units` every `period`, starting from `lit`, until `done` closes, and
/// says whether it left them lit. It runs on a thread of its own while another unit is updated.
///
/// The period is real time, not the bus's: a person watches the LEDs, and a simulated bench's
/// clock belongs to the update under way.
fn keep_blinking<B: Bus>(
    bus: &B,
    units: &[(String, UsbDevice)],
    mut lit: bool,
    period: Duration,
    done: &Receiver<()>,
) -> bool {
    loop {
        lit = !lit;
        light(bus, units, lit);
        match done.recv_timeout(period) {
            Err(RecvTimeoutError::Timeout) => {}
            Ok(()) | Err(RecvTimeoutError::Disconnected) => return lit,
        }
    }
}

/// The bus, noting when each port first shows each device. An update polls the bus while it
/// waits, so units that arrive during one keep their order.
struct Watch<'b, B> {
    bus: &'b B,
    /// By port: the instance there, and when the bus first showed it.
    seen: RefCell<HashMap<String, (String, Duration)>>,
}

impl<B: Bus> Bus for Watch<'_, B> {
    type Dap = B::Dap;
    type Isp = B::Isp;
    type Aux = B::Aux;

    fn devices(&self) -> Result<Vec<UsbDevice>, BusError> {
        let devices = self.bus.devices()?;
        let now = self.bus.now();
        let mut seen = self.seen.borrow_mut();
        for device in &devices {
            let first = seen
                .entry(port(device))
                .or_insert_with(|| (device.instance.clone(), now));
            if first.0 != device.instance {
                *first = (device.instance.clone(), now);
            }
        }
        Ok(devices)
    }

    fn every_device(&self) -> Result<Vec<UsbDevice>, BusError> {
        self.bus.every_device()
    }

    fn serial_ports(&self, device: &UsbDevice) -> Vec<SerialPort> {
        self.bus.serial_ports(device)
    }

    fn open_dap(&self, device: &UsbDevice) -> Result<B::Dap, BusError> {
        self.bus.open_dap(device)
    }

    fn open_aux(&self, device: &UsbDevice) -> Result<B::Aux, BusError> {
        self.bus.open_aux(device)
    }

    fn device_control_out(
        &self,
        device: &UsbDevice,
        request_type: u8,
        request: u8,
        value: u16,
        index: u16,
    ) -> Result<Result<(), LinkError>, BusError> {
        self.bus
            .device_control_out(device, request_type, request, value, index)
    }

    fn open_isp(&self, device: &UsbDevice) -> Result<B::Isp, BusError> {
        self.bus.open_isp(device)
    }

    fn reset_port(&self, device: &UsbDevice) -> Result<(), BusError> {
        self.bus.reset_port(device)
    }

    fn now(&self) -> Duration {
        self.bus.now()
    }

    fn sleep(&self, duration: Duration) {
        self.bus.sleep(duration);
    }

    fn keeps_instances(&self) -> bool {
        self.bus.keeps_instances()
    }
}

/// Passes an update's progress on, noting whether it came to write the image.
struct Writes<'o> {
    observer: &'o mut dyn Observer,
    begun: bool,
}

impl Progress for Writes<'_> {
    fn plan(&mut self, steps: &[Step]) {
        self.observer.plan(steps);
    }
    fn start(&mut self, step: Step, total: u64) {
        self.begun |= step == Step::Erase;
        self.observer.start(step, total);
    }
    fn advance(&mut self, done: u64) {
        self.observer.advance(done);
    }
    fn note(&mut self, text: &str) {
        self.observer.note(text);
    }
}

fn now_rfc3339() -> String {
    humantime::format_rfc3339_seconds(SystemTime::now()).to_string()
}

/// An armed batch. Drive it with [`Batch::step`] until [`Batch::finished`], then
/// [`Batch::close`] it.
pub struct Batch<'b, B: Bus> {
    bus: Watch<'b, B>,
    armed: Armed,
    filter: Filter,
    timing: Timing,
    entries: Vec<Entry>,
    queue: VecDeque<String>,
    paused: Option<String>,
    /// The port of the unit the batch waits on because it failed and is in ISP mode.
    failed_in_isp: Option<String>,
    records: Vec<Record>,
    stop: Cancel,
    cancel: Cancel,
    limit: Option<NonZeroUsize>,
    updated: usize,
    /// Every unit the batch has met. An entry is forgotten when its unit leaves the bus; the unit
    /// stays here, so that it is counted once and known again if it comes back.
    met: Vec<Met>,
    /// By port, the unit last met there, as an index into `met`.
    met_at: HashMap<String, usize>,
    /// The instances on the bus at the first look, each kept while it stays on the bus.
    attached: Option<Vec<String>>,
    lit: bool,
    closed: bool,
}

impl<'b, B: Bus + Sync> Batch<'b, B> {
    /// Arms a batch, with `filter` as [`Armed::fit`] leaves it. `stop` stops it taking units; `cancel` stops
    /// the update under way, as a single update's cancel does. `limit` stops it after that many
    /// units are updated.
    pub fn arm(
        bus: &'b B,
        armed: Armed,
        filter: Filter,
        timing: Timing,
        stop: Cancel,
        cancel: Cancel,
        limit: Option<NonZeroUsize>,
    ) -> Result<Batch<'b, B>, ArmError> {
        let filter = armed.fit(filter)?;
        Ok(Batch {
            bus: Watch {
                bus,
                seen: RefCell::new(HashMap::new()),
            },
            armed,
            filter,
            timing,
            entries: Vec::new(),
            queue: VecDeque::new(),
            paused: None,
            failed_in_isp: None,
            records: Vec::new(),
            stop,
            cancel,
            limit,
            updated: 0,
            met: Vec::new(),
            met_at: HashMap::new(),
            attached: None,
            lit: false,
            closed: false,
        })
    }

    #[must_use]
    pub fn armed(&self) -> &Armed {
        &self.armed
    }

    #[must_use]
    pub fn filter(&self) -> &Filter {
        &self.filter
    }

    /// Every unit the batch has met, in the order it met them.
    #[must_use]
    pub fn entries(&self) -> &[Entry] {
        &self.entries
    }

    /// The record of every unit settled so far, as the observer was given them.
    #[must_use]
    pub fn records(&self) -> &[Record] {
        &self.records
    }

    /// Why the batch is waiting, when it is.
    #[must_use]
    pub fn paused(&self) -> Option<&str> {
        self.paused.as_deref()
    }

    /// The unit the batch waits on because it failed and is in ISP mode, for a frontend that
    /// words that wait its own way.
    #[must_use]
    pub fn failed_in_isp(&self) -> Option<&Entry> {
        let at = self.failed_in_isp.as_deref()?;
        self.entries.iter().find(|e| e.port == at)
    }

    /// Every unit the batch has met, each once, by how it ended, including those unplugged since;
    /// and the units waiting their turn. A unit that left before it was settled is not counted.
    #[must_use]
    pub fn tally(&self) -> Tally {
        let waiting: HashSet<usize> = self
            .entries
            .iter()
            .filter(|e| e.status == Status::Waiting && !self.closed)
            .filter_map(|e| self.met_at.get(&e.port).copied())
            .collect();
        let mut tally = Tally::default();
        for (index, met) in self.met.iter().enumerate() {
            if waiting.contains(&index) {
                tally.waiting += 1;
                continue;
            }
            match met.ended {
                None => {}
                Some(Settled::Updated) => tally.updated += 1,
                Some(Settled::Current) => tally.current += 1,
                Some(Settled::Skipped) => tally.skipped += 1,
                Some(Settled::Failed | Settled::NotRestarted) => tally.failed += 1,
                Some(Settled::Waiting | Settled::JumperFitted) => tally.waiting += 1,
            }
        }
        tally
    }

    /// The probes that still need a person, each by its serial and port and how it stands: those
    /// skipped or failed, and those flashed whose jumper has not come off.
    #[must_use]
    pub fn undone(&self) -> Vec<String> {
        self.met
            .iter()
            .filter_map(|met| {
                let stands = match met.ended? {
                    Settled::Updated | Settled::Current | Settled::Waiting => return None,
                    Settled::Skipped => "skipped",
                    Settled::Failed => "failed",
                    Settled::NotRestarted => "flashed, and not restarted",
                    Settled::JumperFitted => "flashed, and its jumper still to come off",
                };
                let serials: Vec<&str> = met
                    .before
                    .iter()
                    .filter_map(|(s, _)| s.as_deref())
                    .collect();
                let name = if serials.is_empty() {
                    "a probe".to_owned()
                } else {
                    serials.join(" or ")
                };
                Some(format!("{name} at {} ({stands})", met.port))
            })
            .collect()
    }

    /// The unit met before that `unit`, arriving at `at`, is: the one that reported its serial, or,
    /// where a serial cannot tell, the one last on that port if it left after a failed update and
    /// this one is in ISP mode or runs the image. A file does not say which version it is, so a
    /// build that may be it stands for it, but only where the image went on the unit that left: it
    /// did not restart, or did not come back.
    fn known(&self, at: &str, unit: &Unit, verdict: &Verdict) -> Option<usize> {
        if let Some(index) = self.with_serial(unit) {
            return Some(index);
        }
        let index = *self.met_at.get(at)?;
        let met = &self.met[index];
        let left_failed = matches!(met.ended, Some(Settled::Failed | Settled::NotRestarted));
        let nameless = unit.serial().is_none() || met.serials.is_empty();
        let image_went_on =
            met.ended == Some(Settled::NotRestarted) || met.retry != RetryState::NotNeeded;
        let runs_image =
            *verdict == Verdict::Current || (self.may_run_the_file(unit) && image_went_on);
        (left_failed && !self.another_chip(unit, index) && (nameless || runs_image))
            .then_some(index)
    }

    fn with_serial(&self, unit: &Unit) -> Option<usize> {
        let serial = unit.serial()?;
        self.met
            .iter()
            .position(|met| met.serials.iter().any(|s| detect::same_chip(s, serial)))
    }

    /// Whether `unit` may run the batch's file. The file's bytes hold the version its firmware
    /// reports, but not where, so they only tell what it is not.
    fn may_run_the_file(&self, unit: &Unit) -> bool {
        self.armed.version == ImageVersion::Unknown
            && ours(unit).is_some_and(|ours| self.armed.image.mentions_version(&ours.firmware))
    }

    /// Whether `unit` reports another chip than the probe `index` did. Only Verge's serials come
    /// from the chip and stay through an update.
    fn another_chip(&self, unit: &Unit, index: usize) -> bool {
        unit.serial().is_some_and(detect::is_verge_serial)
            && self.met[index]
                .serials
                .iter()
                .any(|serial| detect::is_verge_serial(serial))
            && self.with_serial(unit) != Some(index)
    }

    /// The probes that are off the bus and stand with their jumper as `jumper` says, by index.
    fn away(&self, jumper: impl Fn(Jumper) -> bool) -> Vec<usize> {
        let here: HashSet<usize> = self
            .entries
            .iter()
            .filter_map(|e| self.met_at.get(&e.port).copied())
            .collect();
        (0..self.met.len())
            .filter(|index| !here.contains(index) && jumper(self.met[*index].jumper))
            .collect()
    }

    /// Whether `unit`, arriving at `at`, is a probe on its way through its jumper, and which.
    ///
    /// A probe in ISP mode says nothing, so with one told to fit its jumper and gone from the bus,
    /// the one that arrives is taken for it, on any port: every port of a hub is as likely, and
    /// with a single cable every probe has the same one. The port has to match where a stranger
    /// is as likely: in a batch that takes any probe in ISP mode, and after a failure, which can
    /// take a probe off the bus with nobody near it.
    ///
    /// A flashed probe that ran ours before keeps its serial. Any other has a new one, and is known
    /// by its port. One that ran the same image before this batch and goes on that port first
    /// cannot be told from it.
    fn jumper_tie(&self, at: &str, unit: &Unit, verdict: &Verdict) -> Option<(Tie, usize)> {
        let last_here = |of: &[usize]| of.iter().copied().find(|i| self.met[*i].port == at);
        let flashed = || last_here(&self.away(|j| j == Jumper::ToComeOff));
        if unit.is_bootloader() {
            let asked = self.away(|j| j == Jumper::Asked);
            let strangers = self.filter.bootloaders;
            let skipped = |i: &usize| !strangers && self.met[*i].ended == Some(Settled::Skipped);
            let fitted = last_here(&asked).or_else(|| asked.iter().copied().find(skipped));
            return match fitted {
                Some(index) => Some((Tie::Fitted, index)),
                None if strangers => None,
                None => flashed().map(|index| (Tie::StillFitted, index)),
            };
        }
        if *verdict != Verdict::Current && !self.may_run_the_file(unit) {
            return None;
        }
        match self.with_serial(unit) {
            Some(index) => (self.met[index].jumper == Jumper::ToComeOff).then_some(index),
            None => flashed().filter(|&index| !self.another_chip(unit, index)),
        }
        .map(|index| (Tie::Off, index))
    }

    /// Notes that the arrival tied to `index` could be any other probe off the bus that would look
    /// the same, so that none of them claims what only one of them reported.
    fn doubt(&mut self, tie: Tie, index: usize) {
        let alike = self.away(|j| match tie {
            Tie::Fitted => j != Jumper::None,
            Tie::StillFitted | Tie::Off => j == Jumper::ToComeOff,
        });
        if alike.len() > 1 {
            let mut before: Vec<Said> = Vec::new();
            let mut serials: Vec<String> = Vec::new();
            for met in alike.iter().map(|i| &self.met[*i]) {
                for said in &met.before {
                    if !before.contains(said) {
                        before.push(said.clone());
                    }
                }
                serials.extend(met.serials.iter().cloned());
            }
            for other in alike {
                self.met[other].before.clone_from(&before);
                self.met[other].serials.clone_from(&serials);
            }
        }
        if tie == Tie::Fitted && self.filter.bootloaders {
            self.met[index].before.clear();
        }
    }

    /// Notes what `unit` reports as it arrives, which settles any doubt about whose serial it is.
    fn said(&mut self, index: usize, unit: &Unit) {
        let Some(serial) = unit.serial() else {
            if self.met[index].before.is_empty() {
                self.met[index].before = vec![(None, unit.state.to_string())];
            }
            return;
        };
        for met in &mut self.met {
            met.before
                .retain(|(s, _)| !s.as_deref().is_some_and(|s| detect::same_chip(s, serial)));
            met.serials.retain(|s| !detect::same_chip(s, serial));
        }
        let met = &mut self.met[index];
        // What is left is what another probe reported.
        if !met.before.is_empty() && met.jumper != Jumper::None {
            met.serials.clear();
        }
        met.before = vec![(Some(serial.to_owned()), unit.state.to_string())];
        met.serials.push(serial.to_owned());
    }

    /// What the probe `index` reported before it was flashed, or that it was in ISP mode where the
    /// batch cannot be sure.
    fn before(&self, index: usize) -> Said {
        match self.met[index].before.as_slice() {
            [said] => said.clone(),
            _ => (None, State::Bootloader.to_string()),
        }
    }

    /// Whether it takes no more units: stopped, or at its limit. No update is ever under way
    /// between steps.
    #[must_use]
    pub fn finished(&self) -> bool {
        self.stop.is_cancelled() || self.limit.is_some_and(|limit| self.updated >= limit.get())
    }

    fn entry(&mut self, port: &str) -> Option<&mut Entry> {
        self.entries.iter_mut().find(|e| e.port == port)
    }

    fn settle(
        &mut self,
        observer: &mut dyn Observer,
        port: &str,
        after: Option<&Unit>,
        seconds: Option<f64>,
        written: bool,
    ) {
        let Some(entry) = self.entries.iter().find(|e| e.port == port) else {
            return;
        };
        let (result, reason) = match &entry.status {
            Status::Updated => (Settled::Updated, None),
            Status::JumperFitted => (
                Settled::JumperFitted,
                Some(
                    "flashed. Unplug it, take the jumper off and plug it in again at the same port"
                        .to_owned(),
                ),
            ),
            Status::NotRestarted { maybe_jumper } => (
                Settled::NotRestarted,
                Some(format!(
                    "it was flashed and verified, but {}",
                    update::not_restarted(*maybe_jumper)
                )),
            ),
            Status::Current => (Settled::Current, None),
            Status::Skipped(reason) => (Settled::Skipped, Some(reason.clone())),
            Status::Failed(reason) => (Settled::Failed, Some(reason.clone())),
            Status::Waiting if self.closed => (
                Settled::Waiting,
                Some("the batch stopped before its turn came".to_owned()),
            ),
            Status::Waiting | Status::LeftAlone => return,
        };
        let record = Record {
            time: now_rfc3339(),
            port: entry.port.clone(),
            serial_before: entry.serial_before.clone(),
            firmware_before: entry.firmware_before.clone(),
            serial_after: after.and_then(|u| u.serial().map(str::to_owned)),
            firmware_after: after.map(|u| u.state.to_string()),
            image: written.then(|| self.armed.name.clone()),
            result,
            reason,
            seconds,
        };
        let unplug = blinks(entry);
        if let Some(met) = self.met_at.get(port).and_then(|&i| self.met.get_mut(i)) {
            met.ended = Some(ended(met.ended, result));
            met.serials.extend(record.serial_after.clone());
        }
        observer.record(&record);
        self.records.push(record);
        if unplug {
            observer.unplug(port, !self.finished());
        }
    }

    /// The batch's rule for starting a unit: nothing in ISP mode on the bus, unless it is a
    /// waiting unit the batch takes, and then that one goes first. Nothing starts while a unit
    /// that reports no port is attached either.
    fn guard(&self, devices: &[UsbDevice]) -> Option<String> {
        if let Some(lost) = devices.iter().find(|d| d.location.is_none()) {
            let serial = lost
                .serial
                .as_deref()
                .map(|s| format!(", serial {s}"))
                .unwrap_or_default();
            return Some(format!(
                "A probe ({lost}{serial}) reports no USB port. The batch knows probes by their port, so it waits until that probe is unplugged."
            ));
        }
        if let Some(mini) = devices
            .iter()
            .find(|d| d.role() == Some(Role::MiniBootloader))
        {
            return Some(format!(
                "An MCU-Link mini is in ISP mode at {}. The batch waits until it is unplugged.",
                port(mini)
            ));
        }
        let roms: Vec<&UsbDevice> = devices
            .iter()
            .filter(|d| d.role() == Some(Role::Bootloader))
            .collect();
        match roms.as_slice() {
            [] => None,
            [rom] => {
                let at = port(rom);
                let entry = self.entries.iter().find(|e| e.port == at);
                match entry.map(|e| &e.status) {
                    Some(Status::Waiting) => None,
                    Some(Status::Failed(_)) => {
                        let again = source::flash_command_in(
                            &self.armed.source,
                            &self.armed.version,
                            &self.armed.repo,
                        );
                        Some(match entry.map(|e| &e.hardware) {
                            Some(Hardware::Board(board)) => format!(
                                "The probe at {at} failed and is in ISP mode, maybe with a partial image. The batch waits until it is unplugged. It said it was {} before, and in ISP mode it cannot report its board, so flash it again with the batch's image, which is built for it: `{again}`.",
                                board.a()
                            ),
                            _ => format!(
                                "The probe at {at} failed and is in ISP mode, maybe with a partial image. The batch waits until it is unplugged; `{again}` flashes it again with the batch's image."
                            ),
                        })
                    }
                    Some(Status::JumperFitted) => Some(format!(
                        "The probe at {at} is flashed, and in ISP mode with its jumper fitted. The batch goes on once it is unplugged."
                    )),
                    Some(Status::NotRestarted { maybe_jumper }) => Some(format!(
                        "The probe at {at} was flashed, but {}. The batch waits until it is unplugged; plugged back in, it starts the new image.",
                        update::not_restarted(*maybe_jumper)
                    )),
                    _ => Some(format!(
                        "A probe in ISP mode that this batch does not take is attached at {at}. The batch waits until it is unplugged or flashed with `verge isp flash`."
                    )),
                }
            }
            several => Some(format!(
                "{} probes are in ISP mode, and every LPC55S69 bootloader looks the same. The batch waits until at most one is.",
                several.len()
            )),
        }
    }

    /// The port of the one bootloader attached, where it is a unit of this batch that failed:
    /// the wait [`Batch::guard`] gives that reason for, behind the waits it puts first.
    fn failed_rom(&self, devices: &[UsbDevice]) -> Option<String> {
        if devices
            .iter()
            .any(|d| d.location.is_none() || d.role() == Some(Role::MiniBootloader))
        {
            return None;
        }
        let mut roms = devices
            .iter()
            .filter(|d| d.role() == Some(Role::Bootloader));
        let (Some(rom), None) = (roms.next(), roms.next()) else {
            return None;
        };
        let at = port(rom);
        self.entries
            .iter()
            .any(|e| e.port == at && matches!(e.status, Status::Failed(_)))
            .then_some(at)
    }

    /// The next unit to start: a waiting bootloader first, since it blocks every other entry.
    fn next(&mut self) -> Option<String> {
        let rom = self.queue.iter().position(|p| {
            self.entries
                .iter()
                .any(|e| &e.port == p && e.device.role() == Some(Role::Bootloader))
        });
        match rom {
            Some(index) => self.queue.remove(index),
            None => self.queue.pop_front(),
        }
    }

    /// Looks at the bus once, and starts at most one unit's update. Without an update to run it
    /// waits one poll.
    pub fn step(&mut self, observer: &mut dyn Observer) -> Result<(), BusError> {
        let devices: Vec<UsbDevice> = self
            .bus
            .devices()?
            .into_iter()
            .filter(|d| d.role().is_some())
            .collect();
        let present: HashMap<String, &UsbDevice> = devices.iter().map(|d| (port(d), d)).collect();

        // A unit that left the bus, or came back as a new enumeration the batch did not cause, is
        // forgotten, and is new when it is next seen.
        self.entries.retain(|e| {
            present
                .get(&e.port)
                .is_some_and(|d| d.instance == e.device.instance)
        });
        let tracked: HashSet<&str> = self.entries.iter().map(|e| e.port.as_str()).collect();
        self.queue.retain(|p| tracked.contains(p.as_str()));
        self.bus
            .seen
            .borrow_mut()
            .retain(|p, _| present.contains_key(p));
        let attached = self
            .attached
            .get_or_insert_with(|| devices.iter().map(|d| d.instance.clone()).collect());
        attached.retain(|instance| devices.iter().any(|d| d.instance == *instance));
        let attached = attached.clone();

        let now = self.bus.now();
        let seen = self.bus.seen.borrow().clone();
        let first_seen = |d: &UsbDevice| seen.get(&port(d)).map_or(now, |(_, at)| *at);
        let mut arrivals: Vec<&UsbDevice> = devices
            .iter()
            .filter(|d| {
                d.location
                    .as_deref()
                    .is_some_and(|at| !tracked.contains(at))
            })
            .collect();
        arrivals.sort_by_key(|d| (first_seen(d), port(d)));
        for device in arrivals {
            let at = port(device);
            let was_attached = attached.contains(&device.instance);
            let leave_alone = was_attached && !self.filter.attached;
            let probe = device.role().is_some_and(Role::is_firmware);
            let since = now.saturating_sub(first_seen(device));
            // A firmware that has just enumerated is given the time the update path gives it.
            if probe && !was_attached && since < self.timing.settle {
                continue;
            }
            let Some(unit) = detect::query_device(&self.bus, device.clone()) else {
                continue;
            };
            // Opening a new device can fail for a moment while the system still sets it up.
            let grace = self.timing.settle + self.timing.poll * OPEN_GRACE_POLLS;
            if probe
                && !leave_alone
                && device.dap_v2
                && matches!(unit.state, State::Unreadable { .. })
                && since < grace
            {
                continue;
            }
            let mut before = (unit.serial().map(str::to_owned), unit.state.to_string());
            // Back from its jumper, so what it runs now is what it ran after.
            let mut back = false;
            let status = if leave_alone {
                Status::LeftAlone
            } else {
                let verdict = judge(&unit, &self.filter, &self.armed.version);
                let tie = self.jumper_tie(&at, &unit, &verdict);
                let index = match tie
                    .map(|(_, index)| index)
                    .or_else(|| self.known(&at, &unit, &verdict))
                {
                    Some(index) => index,
                    None => {
                        self.met.push(Met {
                            port: at.clone(),
                            jumper: Jumper::None,
                            before: Vec::new(),
                            serials: Vec::new(),
                            ended: None,
                            retry: RetryState::NotNeeded,
                        });
                        self.met.len() - 1
                    }
                };
                match tie {
                    Some((tie, _)) => {
                        self.doubt(tie, index);
                        before = self.before(index);
                    }
                    None => self.said(index, &unit),
                }
                self.met_at.insert(at.clone(), index);
                let met = &mut self.met[index];
                met.port.clone_from(&at);
                match (tie, verdict) {
                    (Some((Tie::Fitted, _)), _) => {
                        met.retry = RetryState::NotNeeded;
                        self.queue.push_back(at.clone());
                        Status::Waiting
                    }
                    (Some((Tie::StillFitted, _)), _) => Status::JumperFitted,
                    (Some((Tie::Off, _)), _) => {
                        met.jumper = Jumper::None;
                        self.updated += 1;
                        back = true;
                        Status::Updated
                    }
                    (None, verdict) => {
                        // It still runs what it ran, so the one that was flashed was another.
                        if met.jumper == Jumper::ToComeOff {
                            met.ended = None;
                        }
                        met.jumper = match &verdict {
                            Verdict::Jumper(_) => Jumper::Asked,
                            _ if unit.is_bootloader() => Jumper::InIsp,
                            _ => Jumper::None,
                        };
                        match verdict {
                            Verdict::Take if met.retry == RetryState::Attempted => Status::Skipped(
                                "it did not come back from its update, and failed again when it was taken once more, so the batch leaves it alone".into(),
                            ),
                            Verdict::Take => {
                                self.queue.push_back(at.clone());
                                Status::Waiting
                            }
                            Verdict::Current => {
                                met.retry = RetryState::NotNeeded;
                                Status::Current
                            }
                            Verdict::Jumper(reason) | Verdict::Skip(reason) => {
                                Status::Skipped(reason)
                            }
                        }
                    }
                }
            };
            let (serial_before, firmware_before) = before;
            self.entries.push(Entry {
                port: at.clone(),
                device: unit.device.clone(),
                status,
                serial_before,
                firmware_before,
                hardware: unit.hardware(),
                seen: first_seen(device),
            });
            self.settle(observer, &at, back.then_some(&unit), None, back);
        }

        let paused = self.guard(&devices);
        self.failed_in_isp = paused.as_ref().and_then(|_| self.failed_rom(&devices));
        if paused != self.paused {
            observer.paused(paused.as_deref());
            self.paused = paused;
        }

        if self.paused.is_none()
            && !self.finished()
            && let Some(at) = self.next()
        {
            return self.run(&at, observer);
        }
        self.blink();
        observer.idle(&self.tally());
        self.bus.sleep(self.timing.poll);
        Ok(())
    }

    fn run(&mut self, at: &str, observer: &mut dyn Observer) -> Result<(), BusError> {
        let Some(device) = self.entry(at).map(|e| e.device.clone()) else {
            return Ok(());
        };
        // Asked again: it may have changed while it waited.
        let Some(unit) = detect::query_device(&self.bus, device) else {
            return Ok(());
        };
        let verdict = match judge(&unit, &self.filter, &self.armed.version) {
            // One in ISP mode waits only where the batch takes it, and has nothing new to say.
            _ if unit.is_bootloader() => Verdict::Take,
            verdict => verdict,
        };
        if verdict != Verdict::Take {
            if let Verdict::Jumper(_) = verdict
                && let Some(&index) = self.met_at.get(at)
            {
                self.met[index].jumper = Jumper::Asked;
            }
            if let Some(entry) = self.entry(at) {
                entry.status = match verdict {
                    Verdict::Current => Status::Current,
                    Verdict::Jumper(reason) | Verdict::Skip(reason) => Status::Skipped(reason),
                    Verdict::Take => unreachable!(),
                };
            }
            self.settle(observer, at, None, None, false);
            return Ok(());
        }
        // Asking took time, and a stop that arrived meanwhile must still keep the unit out of its
        // bootloader.
        if self.finished() {
            self.queue.push_front(at.to_owned());
            return Ok(());
        }
        if let Some(entry) = self.entries.iter().find(|e| e.port == at) {
            observer.starting(entry);
        }
        let started = self.bus.now();
        // A unit that did not come back is taken once more, and this is that time.
        let index = self.met_at.get(at).copied();
        let previous_retry = index.map_or(RetryState::NotNeeded, |i| self.met[i].retry);
        if let (Some(i), RetryState::Pending) = (index, previous_retry) {
            self.met[i].retry = RetryState::Attempted;
        }
        let finished = self.finished_units();
        let (inner, lit, period) = (self.bus.bus, self.lit, self.timing.poll);
        let mut writes = Writes {
            observer: &mut *observer,
            begun: false,
        };
        let (result, lit) = std::thread::scope(|scope| {
            let (done, until) = mpsc::channel();
            let finished = &finished;
            let blinker = (!finished.is_empty())
                .then(|| scope.spawn(move || keep_blinking(inner, finished, lit, period, &until)));
            let result = update::install(
                &self.bus,
                &unit,
                self.armed.payload(),
                &self.timing,
                &mut writes,
                &self.cancel,
                &self.stop,
            );
            drop(done);
            let lit = blinker.map_or(lit, |blinker| {
                blinker
                    .join()
                    .unwrap_or_else(|panic| std::panic::resume_unwind(panic))
            });
            (result, lit)
        });
        let written = writes.begun;
        self.lit = lit;
        if matches!(result, Err(UpdateError::Stopped)) {
            if let Some(i) = index {
                self.met[i].retry = previous_retry;
            }
            self.queue.push_front(at.to_owned());
            return Ok(());
        }
        let seconds = Some((self.bus.now() - started).as_secs_f64());
        // Whatever is on the port now is this unit, so the next step does not take it for a new
        // one. A failure to look is returned once the install is recorded.
        let looked = self.bus.devices();
        let now_at = looked
            .as_ref()
            .ok()
            .and_then(|devices| devices.iter().find(|d| port(d) == at).cloned());
        if let Some(met) = index.and_then(|i| self.met.get_mut(i)) {
            match &result {
                Ok(_) => met.retry = RetryState::NotNeeded,
                // The first time, it may be taken once more; after that, never.
                Err(UpdateError::NoReturn(_)) => {
                    met.retry = match met.retry {
                        RetryState::NotNeeded => RetryState::Pending,
                        _ => RetryState::Attempted,
                    }
                }
                Err(_) => {}
            }
            // NXP's serial went with its firmware: a probe that still reports it is another. One of
            // ours stays, if the batch is sure whose it is.
            if unit.is_bootloader() && result.is_ok() {
                let sure = met.before.len() == 1;
                met.serials.retain(|s| sure && detect::is_verge_serial(s));
            }
            met.jumper = match &result {
                Ok(Outcome::Running(_)) => Jumper::None,
                Ok(Outcome::JumperStillFitted) => Jumper::ToComeOff,
                // It starts the image once it is plugged in again, if no jumper keeps it from it.
                Ok(Outcome::NotRestarted { .. }) if unit.is_bootloader() => Jumper::ToComeOff,
                Ok(Outcome::NotRestarted { .. }) => Jumper::None,
                Err(error) if error.asks_for_jumper() => Jumper::Asked,
                Err(_) if met.jumper == Jumper::Asked => Jumper::Asked,
                Err(_)
                    if now_at
                        .as_ref()
                        .is_some_and(|d| d.role() == Some(Role::Bootloader)) =>
                {
                    Jumper::InIsp
                }
                Err(_) => Jumper::None,
            };
        }
        let (status, after) = match result {
            Ok(Outcome::Running(back)) => {
                self.updated += 1;
                (Status::Updated, Some(*back))
            }
            Ok(Outcome::JumperStillFitted) => (Status::JumperFitted, None),
            Ok(Outcome::NotRestarted { maybe_jumper }) => {
                (Status::NotRestarted { maybe_jumper }, None)
            }
            Err(UpdateError::Cancelled(left)) => {
                let again = source::flash_command_in(
                    &self.armed.source,
                    &self.armed.version,
                    &self.armed.repo,
                );
                let board = match unit.hardware() {
                    Hardware::Board(board) => Some(board),
                    _ => None,
                };
                let reason = match left.recovery(Some(&again), board) {
                    Some(recovery) => format!("{left}. {recovery}"),
                    None => format!("{left}."),
                };
                (Status::Failed(reason), None)
            }
            Err(error) => (Status::Failed(error.to_string()), None),
        };
        if let Some(entry) = self.entry(at) {
            entry.status = status;
            if let Some(device) = after.as_ref().map(|u| u.device.clone()).or(now_at) {
                entry.device = device;
            }
        }
        self.settle(observer, at, after.as_ref(), seconds, written);
        looked.map(drop)
    }

    /// The finished units still attached, by port and device.
    fn finished_units(&self) -> Vec<(String, UsbDevice)> {
        self.entries
            .iter()
            .filter(|entry| blinks(entry))
            .map(|entry| (entry.port.clone(), entry.device.clone()))
            .collect()
    }

    /// Toggles the LEDs of every finished unit still attached, so a person can see which to
    /// unplug. While a unit is updated, a thread of its own does this instead.
    fn blink(&mut self) {
        self.lit = !self.lit;
        light(self.bus.bus, &self.finished_units(), self.lit);
    }

    /// Ends the batch: a record line for each unit still waiting, and the finished units' LEDs
    /// off. Call it once the batch has finished, and after a step fails.
    pub fn close(&mut self, observer: &mut dyn Observer) {
        if self.closed {
            return;
        }
        self.closed = true;
        let waiting: Vec<String> = self
            .entries
            .iter()
            .filter(|e| e.status == Status::Waiting)
            .map(|e| e.port.clone())
            .collect();
        for at in waiting {
            self.settle(observer, &at, None, None, false);
        }
        self.lit = true;
        self.blink();
    }

    /// Steps until the batch finishes or a step fails, then closes it.
    pub fn run_to_end(&mut self, observer: &mut dyn Observer) -> Result<(), BusError> {
        let mut result = Ok(());
        while !self.finished() {
            result = self.step(observer);
            if result.is_err() {
                break;
            }
        }
        self.close(observer);
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn record_writer_reports_write_newline_and_flush_failures() {
        struct Failing(&'static str);
        impl std::io::Write for Failing {
            fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
                if self.0 == "json" || (self.0 == "newline" && bytes == b"\n") {
                    return Err(std::io::Error::other(self.0));
                }
                Ok(bytes.len())
            }
            fn flush(&mut self) -> std::io::Result<()> {
                Err(std::io::Error::other(self.0))
            }
        }
        let record = Record {
            time: "2026-10-24T00:00:00Z".into(),
            port: "1-1".into(),
            serial_before: None,
            firmware_before: "stock".into(),
            serial_after: None,
            firmware_after: None,
            image: None,
            result: Settled::Updated,
            reason: None,
            seconds: None,
        };
        for phase in ["json", "newline", "flush"] {
            assert_eq!(
                RecordWriter::new(Failing(phase))
                    .write(&record)
                    .unwrap_err()
                    .to_string(),
                phase
            );
        }
        let mut bytes = Vec::new();
        RecordWriter::new(&mut bytes).write(&record).unwrap();
        assert_eq!(bytes.last(), Some(&b'\n'));
        assert_eq!(
            serde_json::from_slice::<serde_json::Value>(&bytes).unwrap()["result"],
            "updated"
        );
    }

    /// The names verge's docs/command.md gives for the record's `result`.
    #[test]
    fn a_result_is_written_as_the_docs_name_it() {
        for (result, name) in [
            (Settled::Updated, "updated"),
            (Settled::JumperFitted, "jumper-fitted"),
            (Settled::NotRestarted, "not-restarted"),
            (Settled::Current, "current"),
            (Settled::Skipped, "skipped"),
            (Settled::Failed, "failed"),
            (Settled::Waiting, "waiting"),
        ] {
            assert_eq!(serde_json::to_value(result).unwrap(), name);
            assert_eq!(result.as_str(), name);
        }
    }
}
