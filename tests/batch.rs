//! Batches on the simulated bench, with units plugged in and out over simulated time. Every run
//! is bounded in the bus's time; none takes real time to time out.

use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::time::Duration;

use escapement_verge_probe::batch::{
    ArmError, Armed, Batch, Board, Entry, Filter, Observer, OursFilter, Record, RecordWriter,
    Settled, Status, StockFilter, Verdict, judge,
};
use escapement_verge_probe::bus::{BusError, SerialPort, UsbDevice};
use escapement_verge_probe::dap::{LinkError, Ours};
use escapement_verge_probe::progress::Progress;
use escapement_verge_probe::sim::{SimBus, SimDap, SimFirmware, SimRom, firmware_image};
use escapement_verge_probe::source::{ImageVersion, Source};
use escapement_verge_probe::update::Timing;
use escapement_verge_probe::version::StockVersion;
use escapement_verge_probe::{Bus, Cancel};

#[derive(Default)]
struct Seen {
    records: Vec<Record>,
    started: Vec<String>,
    pauses: Vec<Option<String>>,
    unplugs: Vec<(String, bool)>,
}

impl Progress for Seen {}

impl Observer for Seen {
    fn starting(&mut self, entry: &Entry) {
        self.started.push(entry.port.clone());
    }
    fn record(&mut self, record: &Record) {
        self.records.push(record.clone());
    }
    fn unplug(&mut self, port: &str, blinking: bool) {
        self.unplugs.push((port.to_owned(), blinking));
    }
    fn paused(&mut self, reason: Option<&str>) {
        self.pauses.push(reason.map(str::to_owned));
    }
}

/// The simulated bench with hooks: on every `open_dap`, and a say in whether `devices` fails.
/// A batch blinks on a thread of its own, so the hooks may be called from one.
struct Hooked<'a> {
    bus: &'a SimBus,
    /// When each `open_dap` came, in the bus's time, and on which instance.
    opened: Mutex<Vec<(Duration, String)>>,
    on_open: Box<dyn Fn(&UsbDevice) + Sync + 'a>,
    fail: Box<dyn Fn() -> bool + Sync + 'a>,
}

impl<'a> Hooked<'a> {
    fn new(bus: &'a SimBus) -> Hooked<'a> {
        Hooked {
            bus,
            opened: Mutex::new(Vec::new()),
            on_open: Box::new(|_| {}),
            fail: Box::new(|| false),
        }
    }
}

impl Bus for Hooked<'_> {
    type Aux = escapement_verge_probe::sim::SimAux;
    type Dap = SimDap;
    type Isp = SimRom;

    fn devices(&self) -> Result<Vec<UsbDevice>, BusError> {
        if (self.fail)() {
            return Err(BusError::Enumerate("the test's bus failed".into()));
        }
        self.bus.devices()
    }

    fn every_device(&self) -> Result<Vec<UsbDevice>, BusError> {
        self.bus.every_device()
    }

    fn serial_ports(&self, device: &UsbDevice) -> Vec<SerialPort> {
        self.bus.serial_ports(device)
    }

    fn open_dap(&self, device: &UsbDevice) -> Result<SimDap, BusError> {
        self.opened
            .lock()
            .unwrap()
            .push((self.bus.now(), device.instance.clone()));
        (self.on_open)(device);
        self.bus.open_dap(device)
    }

    fn open_aux(
        &self,
        device: &UsbDevice,
    ) -> Result<escapement_verge_probe::sim::SimAux, BusError> {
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

    fn open_isp(&self, device: &UsbDevice) -> Result<SimRom, BusError> {
        self.bus.open_isp(device)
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

fn ours(build: &str) -> SimFirmware {
    SimFirmware::Ours {
        build: build.to_owned(),
    }
}

fn stock(version: &str) -> SimFirmware {
    SimFirmware::Stock {
        version: StockVersion::parse(version).unwrap(),
    }
}

fn release() -> Armed {
    Armed {
        image: firmware_image(&ours("v0.3.0")),
        name: "release v0.3.0".into(),
        version: ImageVersion::Ours("v0.3.0".into()),
        source: Source::Release(None),
        repo: Default::default(),
    }
}

fn filter() -> Filter {
    Filter {
        boards: vec![Board::McuLink],
        stock: StockFilter::Any,
        ours: OursFilter::Older,
        bootloaders: false,
        attached: false,
    }
}

fn arm<B: Bus + Sync>(bus: &B, filter: Filter, limit: Option<usize>) -> Batch<'_, B> {
    Batch::arm(
        bus,
        release(),
        filter,
        Timing::default(),
        Cancel::new(),
        Cancel::new(),
        limit.map(|count| std::num::NonZeroUsize::new(count).unwrap()),
    )
    .unwrap()
}

/// Steps until the bus's clock reaches `until`, or the batch finishes.
fn drive<B: Bus + Sync>(batch: &mut Batch<'_, B>, bus: &SimBus, seen: &mut Seen, until: Duration) {
    while bus.now() < until && !batch.finished() {
        batch.step(seen).unwrap();
    }
}

fn status<B: Bus + Sync>(batch: &Batch<'_, B>, port: &str) -> Status {
    batch
        .entries()
        .iter()
        .find(|e| e.port == port)
        .unwrap_or_else(|| panic!("no entry for {port}: {:?}", batch.entries()))
        .status
        .clone()
}

fn index_of(log: &[String], what: &str) -> usize {
    log.iter()
        .position(|l| l == what)
        .unwrap_or_else(|| panic!("no {what:?} in {log:#?}"))
}

#[test]
fn two_units_arriving_together_go_through_the_bootloader_one_at_a_time() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let a = bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    let b = bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(60));

    assert_eq!(status(&batch, "1-1"), Status::Updated);
    assert_eq!(status(&batch, "1-2"), Status::Updated);
    assert_eq!(seen.started, ["1-1", "1-2"]);
    // Never two bootloaders on the bus: the second unit was asked only once the first was back.
    assert_eq!(bus.max_bootloaders(), 1);
    let log = bus.log();
    let first_back = index_of(
        &log,
        "1-1: enumerates as Firmware(Ours { build: \"v0.3.0\" })",
    );
    let second_asked = index_of(&log, "1-2: DAP 8101");
    assert!(first_back < second_asked, "{log:#?}");
    assert_eq!(batch.tally().updated, 2);
    let _ = (a, b);
}

#[test]
fn a_unit_back_with_its_jumper_fitted_is_not_taken_again() {
    let bus = SimBus::default();
    let mut batch = arm(
        &bus,
        Filter {
            bootloaders: true,
            ..filter()
        },
        None,
    );
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let unit = bus.plug_in_bootloader_later(Duration::from_secs(1));
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(30));

    assert_eq!(status(&batch, "1-1"), Status::JumperFitted);
    let flashes = bus
        .log()
        .iter()
        .filter(|l| l.contains("ROM command 0x04"))
        .count();
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(60));
    assert_eq!(
        bus.log()
            .iter()
            .filter(|l| l.contains("ROM command 0x04"))
            .count(),
        flashes,
        "flashed again"
    );
    assert_eq!(seen.records.len(), 1);
    assert_eq!(seen.records[0].result, Settled::JumperFitted);
    assert!(
        batch.paused().unwrap().contains("jumper fitted"),
        "{:?}",
        batch.paused()
    );
    // Unplugged, the batch resumes.
    bus.unplug(unit);
    batch.step(&mut seen).unwrap();
    assert_eq!(batch.paused(), None);
}

/// Unplugs a probe, fits its ISP jumper or takes it off, and plugs it in again.
fn replug(batch: &mut Batch<'_, SimBus>, bus: &SimBus, seen: &mut Seen, unit: usize, jumper: bool) {
    bus.unplug(unit);
    batch.step(seen).unwrap();
    bus.set_jumper(unit, jumper);
    bus.plug_back_later(Duration::from_millis(500), unit);
}

/// Steps until the batch has written `count` lines, for up to a simulated minute.
fn until_records(batch: &mut Batch<'_, SimBus>, bus: &SimBus, seen: &mut Seen, count: usize) {
    let end = bus.now() + Duration::from_secs(60);
    while seen.records.len() < count {
        assert!(
            bus.now() < end && !batch.finished(),
            "no line {count}: {:#?}, paused: {:?}",
            seen.records,
            batch.paused()
        );
        batch.step(seen).unwrap();
    }
}

fn results(seen: &Seen) -> Vec<(&str, Settled)> {
    seen.records
        .iter()
        .map(|r| (r.port.as_str(), r.result))
        .collect()
}

fn resets(bus: &SimBus) -> usize {
    bus.log()
        .iter()
        .filter(|l| l.contains("ROM command 0x0b"))
        .count()
}

/// The whole way of a probe that needs its jumper: told to fit it, flashed, told to take it off,
/// and finished once it runs the image. Others are updated while it is unplugged, and it is one
/// probe throughout.
#[test]
fn a_probe_told_to_fit_its_jumper_is_finished_once_it_is_back_without_it() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), Some(2));
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let old = bus.plug_in_later(Duration::from_secs(1), stock("3.108"));
    until_records(&mut batch, &bus, &mut seen, 1);
    let told = seen.records[0].clone();
    assert_eq!(told.result, Settled::Skipped);
    let reason = told.reason.unwrap();
    assert!(
        reason.contains("needs the ISP jumper (J3). Fit it and plug the probe in again"),
        "{reason}"
    );
    assert_eq!(told.image, None);

    replug(&mut batch, &bus, &mut seen, old, true);
    until_records(&mut batch, &bus, &mut seen, 2);
    let flashed = seen.records[1].clone();
    assert_eq!(flashed.result, Settled::JumperFitted);
    assert_eq!(flashed.serial_before, told.serial_before);
    assert_eq!(flashed.firmware_before, "NXP's firmware V3.108");
    assert_eq!(flashed.image.as_deref(), Some("release v0.3.0"));
    let reason = flashed.reason.unwrap();
    assert!(
        reason.contains("Unplug it, take the jumper off and plug it in again"),
        "{reason}"
    );
    let tally = batch.tally();
    assert_eq!((tally.updated, tally.skipped, tally.waiting), (0, 0, 1));

    // Another goes through while it is off the bus.
    bus.unplug(old);
    bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    until_records(&mut batch, &bus, &mut seen, 3);
    assert_eq!(seen.records[2].result, Settled::Updated);
    assert_eq!(batch.undone().len(), 1, "{:?}", batch.undone());
    assert!(batch.undone()[0].contains("its jumper still to come off"));

    bus.set_jumper(old, false);
    bus.plug_back_later(Duration::from_secs(1), old);
    until_records(&mut batch, &bus, &mut seen, 4);
    let done = &seen.records[3];
    assert_eq!((done.port.as_str(), done.result), ("1-1", Settled::Updated));
    assert_eq!(done.serial_before, told.serial_before);
    assert!(done.serial_before.is_some());
    assert_eq!(done.firmware_before, "NXP's firmware V3.108");
    assert!(done.serial_after.as_deref().unwrap().starts_with("CJ"));
    assert_eq!(done.firmware_after.as_deref(), Some("Verge, build v0.3.0"));
    assert_eq!(done.image.as_deref(), Some("release v0.3.0"));
    let tally = batch.tally();
    assert_eq!(tally.updated, 2, "{tally}");
    assert_eq!((tally.skipped, tally.current, tally.waiting), (0, 0, 0));
    assert_eq!(batch.undone(), Vec::<String>::new());
    // The count takes it only now that it runs the image.
    assert!(batch.finished());
    assert_eq!(resets(&bus), 2);
}

/// In ISP mode any LPC55S69 board looks the same, so one is taken only where a probe was told to
/// fit its jumper and has been unplugged since.
#[test]
fn a_probe_in_isp_mode_nobody_asked_for_is_refused() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let stranger = bus.plug_in_bootloader_later(Duration::from_secs(1));
    until_records(&mut batch, &bus, &mut seen, 1);
    let refused = |record: &Record| {
        assert_eq!(record.result, Settled::Skipped);
        let reason = record.reason.as_deref().unwrap();
        assert!(reason.contains("`--take isp`"), "{reason}");
    };
    refused(&seen.records[0]);
    bus.unplug(stranger);

    // One is told now, and stays plugged in, so the next is still a stranger.
    bus.plug_in_later(Duration::from_secs(1), stock("3.108"));
    until_records(&mut batch, &bus, &mut seen, 2);
    bus.plug_back_later(Duration::from_secs(1), stranger);
    until_records(&mut batch, &bus, &mut seen, 3);
    refused(&seen.records[2]);
    assert_eq!(resets(&bus), 0);
}

/// Every port of a hub is as likely, so the port it was skipped on does not matter.
#[test]
fn a_probe_told_to_fit_its_jumper_is_taken_on_another_port() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let old = bus.plug_in_later(Duration::from_secs(1), stock("3.108"));
    until_records(&mut batch, &bus, &mut seen, 1);
    bus.unplug(old);
    bus.set_port(old, "1-7");
    bus.set_jumper(old, true);
    bus.plug_back_later(Duration::from_secs(1), old);
    until_records(&mut batch, &bus, &mut seen, 2);
    replug(&mut batch, &bus, &mut seen, old, false);
    until_records(&mut batch, &bus, &mut seen, 3);
    assert_eq!(
        results(&seen),
        [
            ("1-1", Settled::Skipped),
            ("1-7", Settled::JumperFitted),
            ("1-7", Settled::Updated)
        ]
    );
    assert_eq!(seen.records[2].serial_before, seen.records[0].serial_before);
    assert_eq!(batch.undone(), Vec::<String>::new());
}

/// With two told to fit their jumpers and both unplugged, nothing says which one comes back in ISP
/// mode, whatever its port. It is flashed all the same, and no line claims a serial for it.
#[test]
fn of_two_probes_told_to_fit_their_jumpers_none_is_guessed() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let a = bus.plug_in_later(Duration::from_secs(1), stock("3.108"));
    let b = bus.plug_in_later(Duration::from_secs(2), stock("3.108"));
    bus.set_serials(a, "CJAAAAAAAA", "QKAAAAAAAAAAA");
    bus.set_serials(b, "CJBBBBBBBB", "QKBBBBBBBBBBB");
    until_records(&mut batch, &bus, &mut seen, 2);
    bus.unplug(a);
    // The second is plugged into the first one's port.
    bus.unplug(b);
    bus.set_port(b, "1-1");
    bus.set_jumper(b, true);
    bus.plug_back_later(Duration::from_secs(1), b);
    until_records(&mut batch, &bus, &mut seen, 3);
    replug(&mut batch, &bus, &mut seen, b, false);
    until_records(&mut batch, &bus, &mut seen, 4);
    let done = &seen.records[3];
    assert_eq!(done.result, Settled::Updated);
    assert_eq!(done.serial_before, None);
    assert!(
        done.firmware_before.contains("ISP mode"),
        "{}",
        done.firmware_before
    );
    assert_eq!(done.serial_after.as_deref(), Some("CJBBBBBBBB"));
    // One is left, and either could be it.
    let undone = batch.undone();
    assert_eq!(undone.len(), 1, "{undone:?}");
    assert!(
        undone[0].starts_with("QKAAAAAAAAAAA or QKBBBBBBBBBBB at"),
        "{undone:?}"
    );

    // Plugged in as it was, it says which.
    bus.set_port(a, "1-2");
    bus.plug_back_later(Duration::from_secs(1), a);
    until_records(&mut batch, &bus, &mut seen, 5);
    assert_eq!(batch.undone(), ["QKAAAAAAAAAAA at 1-2 (skipped)"]);
    let tally = batch.tally();
    assert_eq!((tally.updated, tally.skipped), (1, 1), "{tally}");
}

/// One refused in ISP mode earlier could be the one that arrives after a probe was told to fit its
/// jumper, and one flashed could be back with its jumper on.
#[test]
fn any_other_probe_last_seen_in_isp_mode_is_a_doubt() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let stranger = bus.plug_in_bootloader_later(Duration::from_secs(1));
    until_records(&mut batch, &bus, &mut seen, 1);
    bus.unplug(stranger);
    let old = bus.plug_in_later(Duration::from_secs(1), stock("3.108"));
    until_records(&mut batch, &bus, &mut seen, 2);
    replug(&mut batch, &bus, &mut seen, old, true);
    until_records(&mut batch, &bus, &mut seen, 3);
    assert_eq!(seen.records[2].result, Settled::JumperFitted);
    assert_eq!(seen.records[2].serial_before, None);

    // Flashed one after the other, and both unplugged before either is back.
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let a = bus.plug_in_later(Duration::from_secs(1), stock("3.108"));
    until_records(&mut batch, &bus, &mut seen, 1);
    replug(&mut batch, &bus, &mut seen, a, true);
    until_records(&mut batch, &bus, &mut seen, 2);
    assert!(seen.records[1].serial_before.is_some());
    bus.unplug(a);
    let b = bus.plug_in_later(Duration::from_secs(1), stock("3.108"));
    until_records(&mut batch, &bus, &mut seen, 3);
    replug(&mut batch, &bus, &mut seen, b, true);
    until_records(&mut batch, &bus, &mut seen, 4);
    assert_eq!(seen.records[3].serial_before, None);
    bus.unplug(b);
    for (unit, line) in [(a, 5), (b, 6)] {
        bus.set_jumper(unit, false);
        bus.plug_back_later(Duration::from_secs(1), unit);
        until_records(&mut batch, &bus, &mut seen, line);
        assert_eq!(seen.records[line - 1].result, Settled::Updated);
        assert_eq!(seen.records[line - 1].serial_before, None);
    }
    let tally = batch.tally();
    assert_eq!((tally.updated, tally.waiting), (2, 0), "{tally}");
}

/// A probe that was told to fit its jumper and is back as it was is not the one that was flashed
/// for it, so the flashed one's lines stop naming it.
#[test]
fn a_probe_back_as_it_was_is_not_the_one_flashed() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let told = bus.plug_in_later(Duration::from_secs(1), stock("3.108"));
    until_records(&mut batch, &bus, &mut seen, 1);
    bus.unplug(told);
    let stranger = bus.plug_in_bootloader_later(Duration::from_secs(1));
    until_records(&mut batch, &bus, &mut seen, 2);
    assert_eq!(seen.records[1].result, Settled::JumperFitted);
    bus.unplug(stranger);
    bus.plug_back_later(Duration::from_secs(1), told);
    until_records(&mut batch, &bus, &mut seen, 3);
    replug(&mut batch, &bus, &mut seen, stranger, false);
    until_records(&mut batch, &bus, &mut seen, 4);
    assert_eq!(seen.records[3].result, Settled::Updated);
    assert_eq!(seen.records[3].serial_before, None);
    let tally = batch.tally();
    assert_eq!((tally.updated, tally.skipped), (1, 1), "{tally}");
}

/// Plugged in again with the jumper still on, a flashed probe is not flashed again.
#[test]
fn a_flashed_probe_back_with_its_jumper_on_is_told_again() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let old = bus.plug_in_later(Duration::from_secs(1), stock("3.108"));
    until_records(&mut batch, &bus, &mut seen, 1);
    replug(&mut batch, &bus, &mut seen, old, true);
    until_records(&mut batch, &bus, &mut seen, 2);
    replug(&mut batch, &bus, &mut seen, old, true);
    until_records(&mut batch, &bus, &mut seen, 3);
    let again = &seen.records[2];
    assert_eq!(again.result, Settled::JumperFitted);
    assert!(
        again
            .reason
            .as_deref()
            .unwrap()
            .contains("take the jumper off")
    );
    assert_eq!(again.image, None);
    assert_eq!(resets(&bus), 1);
    assert_eq!(batch.tally().waiting, 1);
    replug(&mut batch, &bus, &mut seen, old, false);
    until_records(&mut batch, &bus, &mut seen, 4);
    assert_eq!(seen.records[3].serial_before, seen.records[0].serial_before);
    assert_eq!(batch.undone(), Vec::<String>::new());
}

/// A probe that ran the image before the batch met it looks like one back from its jumper. The
/// port tells them apart.
#[test]
fn a_probe_up_to_date_elsewhere_is_not_the_one_whose_jumper_comes_off() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let old = bus.plug_in_later(Duration::from_secs(1), stock("3.108"));
    until_records(&mut batch, &bus, &mut seen, 1);
    replug(&mut batch, &bus, &mut seen, old, true);
    until_records(&mut batch, &bus, &mut seen, 2);
    bus.unplug(old);
    bus.plug_in_later(Duration::from_secs(1), ours("v0.3.0"));
    until_records(&mut batch, &bus, &mut seen, 3);
    assert_eq!(seen.records[2].result, Settled::Current);
    assert_eq!(seen.records[2].image, None);
    assert_eq!(batch.undone().len(), 1);
    replug(&mut batch, &bus, &mut seen, old, false);
    until_records(&mut batch, &bus, &mut seen, 4);
    assert_eq!(seen.records[3].result, Settled::Updated);
    let tally = batch.tally();
    assert_eq!((tally.updated, tally.current), (1, 1), "{tally}");
}

/// A file carries no version, so a probe back from its jumper cannot be found up to date. It is
/// finished all the same, not flashed a second time.
#[test]
fn with_a_file_a_probe_back_from_its_jumper_is_not_flashed_again() {
    let bus = SimBus::default();
    let armed = Armed {
        name: "/images/verge.elf".into(),
        version: ImageVersion::Unknown,
        source: Source::File("/images/verge.elf".into()),
        ..release()
    };
    let mut batch = Batch::arm(
        &bus,
        armed,
        Filter {
            ours: OursFilter::Any,
            ..filter()
        },
        Timing::default(),
        Cancel::new(),
        Cancel::new(),
        None,
    )
    .unwrap();
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let old = bus.plug_in_later(Duration::from_secs(1), stock("3.108"));
    until_records(&mut batch, &bus, &mut seen, 1);
    replug(&mut batch, &bus, &mut seen, old, true);
    until_records(&mut batch, &bus, &mut seen, 2);
    replug(&mut batch, &bus, &mut seen, old, false);
    until_records(&mut batch, &bus, &mut seen, 3);
    assert_eq!(seen.records[2].result, Settled::Updated);
    assert_eq!(seen.records[2].image.as_deref(), Some("/images/verge.elf"));
    let end = bus.now() + Duration::from_secs(30);
    drive(&mut batch, &bus, &mut seen, end);
    assert_eq!(resets(&bus), 1);
}

/// With one cable, the next probe goes on the port of one whose jumper is still to come off. One
/// that runs another build than the file's is a probe of its own.
#[test]
fn with_a_file_the_next_probe_on_the_port_is_not_the_one_flashed() {
    for running in ["v0.1.0", "v0.3.0-4-g26ea505"] {
        let bus = SimBus::default();
        let armed = Armed {
            name: "/images/verge.elf".into(),
            version: ImageVersion::Unknown,
            source: Source::File("/images/verge.elf".into()),
            ..release()
        };
        let any = Filter {
            ours: OursFilter::Any,
            ..filter()
        };
        let (live, stop) = (Cancel::new(), Cancel::new());
        let mut batch = Batch::arm(&bus, armed, any, Timing::default(), live, stop, None).unwrap();
        let mut seen = Seen::default();
        batch.step(&mut seen).unwrap();
        let old = bus.plug_in_later(Duration::from_secs(1), stock("3.108"));
        until_records(&mut batch, &bus, &mut seen, 1);
        replug(&mut batch, &bus, &mut seen, old, true);
        until_records(&mut batch, &bus, &mut seen, 2);
        bus.unplug(old);
        batch.step(&mut seen).unwrap();
        let next = bus.plug_in_later(Duration::from_secs(1), ours(running));
        bus.set_port(next, "1-1");
        until_records(&mut batch, &bus, &mut seen, 3);
        assert_eq!(resets(&bus), 2, "{running}: it was not flashed");
        let line = &seen.records[2];
        assert_eq!(line.result, Settled::Updated, "{running}");
        assert!(line.firmware_before.contains(running), "{line:?}");
        let undone = batch.undone();
        assert_eq!(undone.len(), 1, "{running}: {undone:?}");
        assert!(undone[0].contains("jumper still to come off"), "{undone:?}");
    }
}

/// A probe that ran Verge before keeps its serial through its flash, so one with another serial is
/// not taken for it, even on its port and up to date. v0.1 firmware wrote the serial with other
/// letters in front.
#[test]
fn a_probe_that_ran_verge_is_known_by_its_serial_when_its_jumper_is_off() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    bus.set_boot_after_reset(Duration::from_secs(20));
    let old = bus.plug_in_later(Duration::from_secs(1), ours("v0.1.0"));
    bus.set_serials(old, "CJ11111111", "QK11111111111");
    until_records(&mut batch, &bus, &mut seen, 1);
    assert_eq!(seen.records[0].result, Settled::Failed);
    let told = seen.records[0].reason.as_deref().unwrap();
    assert!(told.contains("fit the ISP jumper"), "{told}");
    bus.set_boot_after_reset(Duration::from_secs(1));
    bus.unplug(old);
    let lines = seen.records.len();
    replug(&mut batch, &bus, &mut seen, old, true);
    until_records(&mut batch, &bus, &mut seen, lines + 1);
    assert_eq!(seen.records[lines].result, Settled::JumperFitted);

    bus.unplug(old);
    batch.step(&mut seen).unwrap();
    let next = bus.plug_in_later(Duration::from_secs(1), ours("v0.3.0"));
    bus.set_port(next, "1-1");
    bus.set_serials(next, "EV22222222", "QK22222222222");
    until_records(&mut batch, &bus, &mut seen, lines + 2);
    assert_eq!(seen.records[lines + 1].result, Settled::Current);
    assert_eq!(batch.undone().len(), 1, "{:?}", batch.undone());

    bus.unplug(next);
    bus.set_serials(old, "EV11111111", "QK11111111111");
    replug(&mut batch, &bus, &mut seen, old, false);
    until_records(&mut batch, &bus, &mut seen, lines + 3);
    let back = &seen.records[lines + 2];
    assert_eq!(back.result, Settled::Updated);
    assert_eq!(back.serial_before.as_deref(), Some("CJ11111111"));
    assert_eq!(batch.undone(), Vec::<String>::new());
    let tally = batch.tally();
    assert_eq!((tally.updated, tally.current), (1, 1), "{tally}");
}

/// With `--take isp` a stranger in ISP mode is expected, so a line claims no serial for one, and a
/// probe told to fit its jumper is known by its port alone. It still counts once.
#[test]
fn where_any_probe_in_isp_mode_is_taken_no_serial_is_claimed() {
    let bus = SimBus::default();
    let mut batch = arm(
        &bus,
        Filter {
            bootloaders: true,
            ..filter()
        },
        None,
    );
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let old = bus.plug_in_later(Duration::from_secs(1), stock("3.108"));
    until_records(&mut batch, &bus, &mut seen, 1);
    bus.unplug(old);
    let stranger = bus.plug_in_bootloader_later(Duration::from_secs(1));
    until_records(&mut batch, &bus, &mut seen, 2);
    assert_eq!(batch.tally().skipped, 1, "the stranger stood for the probe");
    replug(&mut batch, &bus, &mut seen, stranger, false);
    until_records(&mut batch, &bus, &mut seen, 3);
    replug(&mut batch, &bus, &mut seen, old, true);
    until_records(&mut batch, &bus, &mut seen, 4);
    replug(&mut batch, &bus, &mut seen, old, false);
    until_records(&mut batch, &bus, &mut seen, 5);
    assert_eq!(seen.records[4].result, Settled::Updated);
    assert_eq!(seen.records[4].serial_before, None);
    let tally = batch.tally();
    assert_eq!((tally.updated, tally.skipped), (2, 0), "{tally}");
}

/// A failure can tell a person to use the jumper as well. It may have left the bus by itself, so
/// one in ISP mode on another port is a stranger.
#[test]
fn a_probe_that_failed_and_was_told_to_fit_its_jumper_is_taken() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    let unit = fail_once(&mut batch, &bus, &mut seen);
    let told = seen.records.last().unwrap();
    assert!(
        told.reason
            .as_deref()
            .unwrap()
            .contains("fit the ISP jumper")
    );
    // Its flash ran to the end before it stayed away.
    assert_eq!(told.image.as_deref(), Some("release v0.3.0"));
    bus.unplug(unit);
    bus.set_boot_after_reset(Duration::from_secs(1));
    let stranger = bus.plug_in_bootloader_later(Duration::from_secs(1));
    until_records(&mut batch, &bus, &mut seen, 2);
    assert_eq!(seen.records[1].result, Settled::Skipped);
    bus.unplug(stranger);
    let lines = seen.records.len();
    replug(&mut batch, &bus, &mut seen, unit, true);
    until_records(&mut batch, &bus, &mut seen, lines + 1);
    assert_eq!(seen.records[lines].result, Settled::JumperFitted);
}

/// The image's name is on a line only where the image was written, in part or whole.
#[test]
fn a_line_names_the_image_where_it_was_written() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let unit = bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    bus.set_fail_writes(unit, true);
    until_records(&mut batch, &bus, &mut seen, 1);
    assert_eq!(seen.records[0].result, Settled::Failed);
    assert_eq!(seen.records[0].image.as_deref(), Some("release v0.3.0"));
    let line = serde_json::to_value(&seen.records[0]).unwrap();
    assert_eq!(line["image"], "release v0.3.0");
}

/// A list has a header and a line for each finished probe, with its serial in one column whether
/// it was updated or up to date already.
#[test]
fn a_csv_record_lists_each_finished_probe_once() {
    let dir = std::env::temp_dir().join(format!("verge-list-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("done.CSV");
    let record = |result, before: &str, after: Option<&str>| Record {
        time: "2026-10-24T00:00:00Z".into(),
        port: "1-1".into(),
        serial_before: Some(before.into()),
        firmware_before: match result {
            Settled::Current => "Verge, build v0.3.0".into(),
            _ => "NXP's firmware, version not reported".into(),
        },
        serial_after: after.map(str::to_owned),
        firmware_after: after.map(|_| "Verge, build v0.3.0".into()),
        image: after.map(|_| "release v0.3.0".into()),
        result,
        reason: None,
        seconds: after.map(|_| 4.699_500_000_000_000_5),
    };
    let mut writer = RecordWriter::open(&path).unwrap();
    for record in [
        record(Settled::Skipped, "QK1", None),
        record(Settled::JumperFitted, "QK1", None),
        record(Settled::Updated, "QK1", Some("EV1")),
        record(Settled::Failed, "QK2", None),
        record(Settled::Current, "EV1", None),
        record(Settled::Current, "EV3", None),
        // The same probe, updated to a later version afterwards.
        Record {
            firmware_after: Some("Verge, build v0.4.0".into()),
            ..record(Settled::Updated, "EV1", Some("EV1"))
        },
    ] {
        writer.write(&record).unwrap();
    }
    drop(writer);
    // A second batch adds to the list, with no second header.
    RecordWriter::open(&path)
        .unwrap()
        .write(&record(Settled::Updated, "QK4", Some("EV4")))
        .unwrap();
    let text = std::fs::read_to_string(&path).unwrap();
    let lines: Vec<&str> = text.lines().collect();
    assert_eq!(
        lines,
        [
            "time,port,serial_before,firmware_before,serial_after,firmware_after,image,result,reason,seconds",
            "2026-10-24T00:00:00Z,1-1,QK1,\"NXP's firmware, version not reported\",EV1,\"Verge, build v0.3.0\",release v0.3.0,updated,,4.7",
            "2026-10-24T00:00:00Z,1-1,EV3,\"Verge, build v0.3.0\",EV3,\"Verge, build v0.3.0\",,current,,",
            "2026-10-24T00:00:00Z,1-1,EV1,\"NXP's firmware, version not reported\",EV1,\"Verge, build v0.4.0\",release v0.3.0,updated,,4.7",
            "2026-10-24T00:00:00Z,1-1,QK4,\"NXP's firmware, version not reported\",EV4,\"Verge, build v0.3.0\",release v0.3.0,updated,,4.7",
        ],
        "{text}"
    );
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn a_failure_does_not_stop_the_batch_and_its_bootloader_is_named() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let a = bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    bus.set_fail_writes(a, true);
    bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(30));

    assert!(
        matches!(status(&batch, "1-1"), Status::Failed(_)),
        "{:?}",
        status(&batch, "1-1")
    );
    assert_eq!(status(&batch, "1-2"), Status::Waiting);
    // In ISP mode nothing tells the board, so the pause names it and the batch's own image.
    let paused = batch.paused().unwrap();
    assert!(
        paused.contains("The probe at 1-1 failed and is in ISP mode")
            && paused.contains("It said it was a standalone MCU-Link before"),
        "{paused}"
    );
    assert!(
        paused.contains("`verge isp flash --release v0.3.0`"),
        "{paused}"
    );
    assert_eq!(seen.records[0].result, Settled::Failed);
    assert!(
        seen.records[0]
            .reason
            .as_deref()
            .unwrap()
            .contains("bootloader")
    );

    bus.unplug(a);
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(60));
    assert_eq!(status(&batch, "1-2"), Status::Updated);
    assert_eq!(bus.max_bootloaders(), 1);
    assert_eq!(batch.tally().updated, 1);
}

#[test]
fn a_unit_already_running_the_image_is_skipped_as_current() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let unit = bus.plug_in_later(Duration::from_secs(1), ours("v0.3.0"));
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(10));
    assert_eq!(status(&batch, "1-1"), Status::Current);
    assert!(!bus.log().iter().any(|l| l.contains("control")));
    assert_eq!(seen.records[0].result, Settled::Current);
    // It is as finished as an updated unit, so it blinks to be unplugged.
    assert!(bus.host_status_count(unit) > 0);
}

#[test]
fn a_mini_pauses_the_batch_until_it_is_unplugged() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let mini = bus.add_mini_bootloader();
    bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(10));
    assert!(
        batch.paused().unwrap().contains("mini"),
        "{:?}",
        batch.paused()
    );
    assert_eq!(status(&batch, "1-2"), Status::Waiting);
    assert!(!bus.log().iter().any(|l| l.contains("DAP 8101")));

    bus.unplug(mini);
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(40));
    assert_eq!(status(&batch, "1-2"), Status::Updated);
    assert_eq!(seen.pauses.last(), Some(&None));
}

#[test]
fn units_attached_when_armed_are_left_alone_unless_asked_for() {
    let bus = SimBus::default();
    bus.add_stock("3.172");
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(10));
    assert_eq!(status(&batch, "1-1"), Status::LeftAlone);
    assert!(seen.records.is_empty());

    let bus = SimBus::default();
    bus.add_stock("3.172");
    let mut batch = arm(
        &bus,
        Filter {
            attached: true,
            ..filter()
        },
        None,
    );
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(30));
    assert_eq!(status(&batch, "1-1"), Status::Updated);
}

#[test]
fn a_count_stops_the_batch_after_that_many_units() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), Some(1));
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(60));
    assert!(batch.finished());
    assert_eq!(batch.tally().updated, 1);
    assert_eq!(status(&batch, "1-2"), Status::Waiting);
}

#[test]
fn stopping_takes_no_new_unit() {
    let bus = SimBus::default();
    let stop = Cancel::new();
    let mut batch = Batch::arm(
        &bus,
        release(),
        filter(),
        Timing::default(),
        stop.clone(),
        Cancel::new(),
        None,
    )
    .unwrap();
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    stop.cancel();
    bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    for _ in 0..40 {
        batch.step(&mut seen).unwrap();
    }
    assert!(batch.finished());
    assert!(!bus.log().iter().any(|l| l.contains("DAP 8101")));
}

#[test]
fn the_filter_takes_only_what_it_names() {
    let bus = SimBus::default();
    let mut batch = arm(
        &bus,
        Filter {
            stock: StockFilter::Below(StockVersion::parse("3.172").unwrap()),
            ours: OursFilter::None,
            ..filter()
        },
        None,
    );
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    bus.plug_in_later(Duration::from_secs(1), stock("3.150"));
    bus.plug_in_later(Duration::from_secs(1), ours("14d05d4"));
    bus.plug_in_later(Duration::from_secs(1), stock("3.108"));
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(60));
    let skipped = |port: &str| match status(&batch, port) {
        Status::Skipped(reason) => reason,
        other => panic!("{port}: {other:?}"),
    };
    assert!(skipped("1-1").contains("not older than V3.172"));
    assert_eq!(status(&batch, "1-2"), Status::Updated);
    assert!(skipped("1-3").contains("does not take"));
    // Below the limit, but with no jumper-free update of its own.
    assert!(skipped("1-4").contains("needs the ISP jumper (J3)"));
}

#[test]
fn a_finished_unit_blinks_until_it_is_unplugged() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let unit = bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(30));
    assert_eq!(status(&batch, "1-1"), Status::Updated);
    let blinks = bus.host_status_count(unit);
    assert!(blinks > 0);
    batch.step(&mut seen).unwrap();
    assert!(bus.host_status_count(unit) > blinks);
    bus.unplug(unit);
    batch.step(&mut seen).unwrap();
    assert!(batch.entries().is_empty());
}

#[test]
fn each_unit_gets_a_record_line() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(30));
    let record = &seen.records[0];
    let json: serde_json::Value = serde_json::to_value(record).unwrap();
    assert_eq!(json["port"], "1-1");
    assert_eq!(json["result"], "updated");
    assert_eq!(json["serial_before"], "QK7RM2VTX8D41");
    assert_eq!(json["firmware_before"], "NXP's firmware V3.172");
    assert_eq!(json["firmware_after"], "Verge, build v0.3.0");
    assert!(json["serial_after"].as_str().unwrap().starts_with("CJ"));
    assert!(json["time"].as_str().unwrap().ends_with('Z'));
    assert!(json["seconds"].as_f64().unwrap() > 2.4);
}

/// A unit that arrives in ISP mode blocks every other entry, so it is flashed first.
#[test]
fn a_waiting_bootloader_goes_before_a_waiting_probe() {
    let bus = SimBus::default();
    let mut batch = arm(
        &bus,
        Filter {
            bootloaders: true,
            ..filter()
        },
        None,
    );
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    let jumpered = bus.plug_in_bootloader_later(Duration::from_secs(1));
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(30));
    assert_eq!(seen.started, ["1-2"]);
    assert_eq!(status(&batch, "1-2"), Status::JumperFitted);
    assert_eq!(status(&batch, "1-1"), Status::Waiting);
    bus.unplug(jumpered);
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(60));
    assert_eq!(seen.started, ["1-2", "1-1"]);
    assert_eq!(status(&batch, "1-1"), Status::Updated);
    assert_eq!(bus.max_bootloaders(), 1);
}

/// Older than the image means nothing for stock or a file, so ours is taken only when the filter
/// takes any build. A release of ours is the case where the two filters disagree.
#[test]
fn ours_older_than_the_image_needs_an_image_of_ours() {
    let bus = SimBus::default();
    bus.add_running(ours("14d05d4"));
    bus.add_running(ours("v0.3.0"));
    let units = escapement_verge_probe::detect::detect(&bus).unwrap();
    let (old, current) = (&units[0], &units[1]);
    let older = filter();
    let any = Filter {
        ours: OursFilter::Any,
        ..filter()
    };
    let stock = ImageVersion::Stock(StockVersion::parse("3.172").unwrap());
    for version in [&stock, &ImageVersion::Unknown] {
        assert_eq!(
            judge(old, &older, version),
            Verdict::Skip("the image carries no Verge version to compare with".into())
        );
        assert_eq!(judge(old, &any, version), Verdict::Take);
        assert_eq!(judge(current, &any, version), Verdict::Take);
    }
    let release = ImageVersion::Ours("v0.3.0".into());
    assert_eq!(judge(old, &older, &release), Verdict::Take);
    assert_eq!(judge(current, &older, &release), Verdict::Current);
    assert_eq!(judge(current, &any, &release), Verdict::Current);
}

fn stock_probe(product: &str) -> escapement_verge_probe::Unit {
    use escapement_verge_probe::bus::UsbDevice;
    use escapement_verge_probe::dap::Identity;
    use escapement_verge_probe::{Firmware, State};
    escapement_verge_probe::Unit {
        serial_ports: Vec::new(),
        device: UsbDevice {
            vid: 0x1fc9,
            pid: 0x0143,
            location: Some("1-4".into()),
            instance: "1".into(),
            serial: Some("PROSERIAL".into()),
            manufacturer: Some("NXP Semiconductors".into()),
            product: Some(product.into()),
            bcd_device: 0x0337,
            dap_v2: true,
            hid: true,
            aux: false,
        },
        state: State::Probe {
            identity: Identity::default(),
            firmware: Firmware::Stock {
                version: Some(StockVersion {
                    major: 3,
                    minor: 172,
                }),
            },
        },
    }
}

/// LinkServer's Readme: one stock image for every LPC55S69 MCU-Link, product string
/// `MCU-LINK [Pro|MR|on-board|<board>] (r<RRR>) CMSIS-DAP V<V>.<BBB>`. The batch's board is "the full
/// MCU-Link".
#[test]
fn a_batch_for_the_full_mculink_does_not_take_a_pro() {
    for product in [
        "MCU-LINK Pro (r1E2) CMSIS-DAP V3.172",
        "MCU-LINK FRDM-MCXN947 (r0E7) CMSIS-DAP V3.172",
    ] {
        let verdict = judge(
            &stock_probe(product),
            &filter(),
            &ImageVersion::Ours("v0.3.0".into()),
        );
        assert!(
            matches!(verdict, Verdict::Skip(_)),
            "{product}: {verdict:?}"
        );
    }
}

/// The update path waits `Timing::settle` after an enumeration before asking a unit what it runs.
/// A batch asks an arrival at once, and a unit it could not ask is skipped until it leaves the bus.
#[test]
fn a_unit_not_ready_for_a_moment_after_arriving_is_still_updated() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let a = bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    // Not openable for its first moments on the bus.
    bus.set_busy(a, true);
    while bus.now() < Duration::from_millis(1300) {
        batch.step(&mut seen).unwrap();
    }
    bus.set_busy(a, false);
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(60));
    assert_eq!(status(&batch, "1-1"), Status::Updated, "{:?}", seen.records);
}

/// Ours reports its board from identify format 3, so a Pro running ours is not taken either.
#[test]
fn a_batch_does_not_take_ours_on_a_pro() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let pro = bus.plug_in_later(Duration::from_secs(1), ours("14d05d4"));
    bus.set_board(pro, Ours::BOARD_MCU_LINK_PRO);
    let plain = bus.plug_in_later(Duration::from_secs(1), ours("14d05d4"));
    bus.set_board(plain, Ours::BOARD_MCU_LINK);
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(30));
    assert_eq!(
        status(&batch, "1-1"),
        Status::Skipped("an MCU-Link Pro, not a standalone MCU-Link".into())
    );
    assert_eq!(status(&batch, "1-2"), Status::Updated);
    assert!(!bus.log().iter().any(|l| l.starts_with("1-1: control")));
}

/// The update path waits `Timing::settle` after an enumeration before it asks the unit anything,
/// and a batch's arrival gets the same.
#[test]
fn an_arrival_is_not_opened_before_it_has_settled() {
    let bus = SimBus::default();
    let hooked = Hooked::new(&bus);
    let mut batch = arm(&hooked, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(30));
    assert_eq!(status(&batch, "1-1"), Status::Updated);
    let first_seen = batch.entries()[0].seen;
    let (first_open, _) = hooked.opened.lock().unwrap()[0].clone();
    assert!(
        first_open >= first_seen + Timing::default().settle,
        "opened at {first_open:?}, seen at {first_seen:?}"
    );
}

/// An open that fails soon after the unit arrives is not final until it has failed for the
/// settle time and a few polls more.
#[test]
fn an_arrival_that_cannot_be_opened_past_its_settle_time_is_still_updated() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let a = bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    bus.set_busy(a, true);
    // Busy two polls past the settle time.
    let timing = Timing::default();
    let until = Duration::from_secs(1) + timing.settle + timing.poll * 2;
    while bus.now() < until {
        batch.step(&mut seen).unwrap();
    }
    assert!(batch.entries().is_empty(), "{:?}", batch.entries());
    bus.set_busy(a, false);
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(60));
    assert_eq!(status(&batch, "1-1"), Status::Updated, "{:?}", seen.records);
}

#[test]
fn an_arrival_that_never_opens_is_skipped_once_its_grace_is_over() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let a = bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    bus.set_busy(a, true);
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(30));
    assert_eq!(
        status(&batch, "1-1"),
        Status::Skipped("it could not be asked what it runs: another program has it open".into())
    );
    assert_eq!(seen.records.len(), 1);
    assert!(!bus.log().iter().any(|l| l.contains("DAP 8101")));
}

/// A stop that lands while the batch asks a unit, between taking it off the queue and starting
/// its update, still keeps it out of its bootloader.
#[test]
fn a_stop_while_a_unit_is_asked_again_starts_no_update() {
    let bus = SimBus::default();
    let stop = Cancel::new();
    let opens = AtomicUsize::new(0);
    let mut hooked = Hooked::new(&bus);
    hooked.on_open = Box::new(|_| {
        let opened = opens.fetch_add(1, Ordering::Relaxed) + 1;
        // The first open asks the arrival what it runs; the second asks again before its update.
        if opened == 2 {
            stop.cancel();
        }
    });
    let mut batch = Batch::arm(
        &hooked,
        release(),
        filter(),
        Timing::default(),
        stop.clone(),
        Cancel::new(),
        None,
    )
    .unwrap();
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(30));
    assert!(batch.finished());
    assert_eq!(opens.load(Ordering::Relaxed), 2);
    assert!(!bus.log().iter().any(|l| l.contains("DAP 8101")));
    assert_eq!(status(&batch, "1-1"), Status::Waiting);
}

/// Units still waiting when the batch ends get a line in the record saying so.
#[test]
fn units_still_waiting_when_the_batch_ends_are_recorded() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), Some(1));
    let mut seen = Seen::default();
    bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    batch.run_to_end(&mut seen).unwrap();
    let results: Vec<(&str, Settled)> = seen
        .records
        .iter()
        .map(|r| (r.port.as_str(), r.result))
        .collect();
    assert_eq!(
        results,
        [("1-1", Settled::Updated), ("1-2", Settled::Waiting)]
    );
    assert_eq!(
        seen.records[1].reason.as_deref(),
        Some("the batch stopped before its turn came")
    );
    // Closing again writes nothing more.
    batch.close(&mut seen);
    assert_eq!(seen.records.len(), 2);
}

/// The bus fails the look that follows an install. The install already ran, so it is recorded.
#[test]
fn a_bus_error_after_an_install_still_records_it() {
    let bus = SimBus::default();
    let back = AtomicBool::new(false);
    let mut hooked = Hooked::new(&bus);
    // The unit comes back running ours; the look after the update has asked it fails, once.
    hooked.on_open = Box::new(|device| {
        if device
            .product
            .as_deref()
            .is_some_and(|p| p.contains("Verge"))
        {
            back.store(true, Ordering::Relaxed);
        }
    });
    hooked.fail = Box::new(|| back.swap(false, Ordering::Relaxed));
    let mut batch = arm(&hooked, filter(), None);
    let mut seen = Seen::default();
    bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    let error = batch.run_to_end(&mut seen).unwrap_err();
    assert_eq!(error, BusError::Enumerate("the test's bus failed".into()));
    assert_eq!(seen.records.len(), 1, "{:?}", seen.records);
    assert_eq!(seen.records[0].result, Settled::Updated);
    assert_eq!(
        seen.records[0].firmware_after.as_deref(),
        Some("Verge, build v0.3.0")
    );
}

/// The bus fails while a finished unit's LEDs are lit. The batch ends, and turns them off.
#[test]
fn a_bus_error_still_turns_the_leds_off() {
    let bus = SimBus::default();
    let unit = bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    let mut hooked = Hooked::new(&bus);
    hooked.fail = Box::new(|| bus.leds_on(unit));
    let mut batch = arm(&hooked, filter(), None);
    let mut seen = Seen::default();
    assert!(batch.run_to_end(&mut seen).is_err());
    assert_eq!(seen.records[0].result, Settled::Updated);
    assert!(!bus.leds_on(unit), "the LEDs were left on");
}

/// A unit blinks only while the batch runs, so the last one under `--count` is not blinking.
#[test]
fn a_finished_unit_is_named_for_unplugging_and_blinks_only_while_the_batch_runs() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), Some(2));
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    bus.plug_in_later(Duration::from_secs(1), ours("v0.3.0"));
    bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    batch.run_to_end(&mut seen).unwrap();
    assert_eq!(
        seen.unplugs,
        [
            ("1-1".to_owned(), true),
            ("1-2".to_owned(), true),
            ("1-3".to_owned(), false)
        ]
    );
}

/// The batch knows units by port, so a unit that reports none pauses it and is never taken.
#[test]
fn a_unit_with_no_port_pauses_the_batch() {
    let bus = SimBus::default();
    bus.set_locations(false);
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let unit = bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(30));
    let paused = batch.paused().unwrap();
    assert!(paused.contains("reports no USB port"), "{paused}");
    assert!(batch.entries().is_empty());
    assert!(!bus.log().iter().any(|l| l.contains("DAP 8101")));
    bus.unplug(unit);
    batch.step(&mut seen).unwrap();
    assert_eq!(batch.paused(), None);
}

/// On Windows a unit that comes back keeps its instance, so the batch sees it leave only by
/// looking while it is gone. One that is gone for a look is taken as new when it returns.
#[test]
fn where_a_unit_keeps_its_instance_it_is_new_once_it_was_seen_gone() {
    let bus = SimBus::default();
    bus.set_stable_instances(true);
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let unit = bus.plug_in_later(Duration::from_secs(1), ours("v0.3.0"));
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(5));
    assert_eq!(status(&batch, "1-1"), Status::Current);
    bus.unplug(unit);
    batch.step(&mut seen).unwrap();
    assert!(batch.entries().is_empty());
    bus.plug_back_later(Duration::from_millis(100), unit);
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(10));
    assert_eq!(seen.records.len(), 2);
    assert_eq!(status(&batch, "1-1"), Status::Current);
}

/// The jumper case where a bootloader that comes back keeps its instance, as on Windows.
#[test]
fn where_a_bootloader_keeps_its_instance_a_jumper_fitted_unit_is_still_seen() {
    let bus = SimBus::default();
    bus.set_stable_instances(true);
    let mut batch = arm(
        &bus,
        Filter {
            bootloaders: true,
            ..filter()
        },
        None,
    );
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let unit = bus.plug_in_bootloader_later(Duration::from_secs(1));
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(30));
    assert_eq!(status(&batch, "1-1"), Status::JumperFitted);
    assert!(batch.paused().unwrap().contains("jumper fitted"));
    bus.unplug(unit);
    batch.step(&mut seen).unwrap();
    assert_eq!(batch.paused(), None);
}

/// A unit whose bootloader did not restart is flashed but not updated: it counts as failed, not
/// toward `--count`, and pauses the batch until it is plugged back in, when it runs the image.
#[test]
fn a_unit_that_did_not_restart_is_not_counted_as_updated() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), Some(1));
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let unit = bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    bus.set_ignores_reset(unit, true);
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(40));
    assert_eq!(
        status(&batch, "1-1"),
        Status::NotRestarted {
            maybe_jumper: false
        }
    );
    assert_eq!(seen.records[0].result, Settled::NotRestarted);
    assert!(
        !batch.finished(),
        "the count took a unit that did not restart"
    );
    assert_eq!(batch.tally().updated, 0);
    assert_eq!(batch.tally().failed, 1);
    let undone = batch.undone();
    assert!(undone[0].contains("not restarted"), "{undone:?}");
    let paused = batch.paused().unwrap();
    assert!(paused.contains("did not restart"), "{paused}");

    bus.unplug(unit);
    bus.plug_back_later(Duration::from_millis(500), unit);
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(60));
    assert_eq!(status(&batch, "1-1"), Status::Current);
    assert_eq!(batch.paused(), None);
    // Plugged back in, it runs the image: one unit, counted as current.
    let tally = batch.tally();
    assert_eq!((tally.failed, tally.current), (0, 1), "{tally}");
}

/// The tally counts every unit the batch settled, including those unplugged since.
#[test]
fn the_tally_keeps_units_that_were_unplugged() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let a = bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    let b = bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    bus.set_fail_writes(b, true);
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(40));
    assert_eq!(batch.tally().updated, 1);
    assert_eq!(batch.tally().failed, 1);
    bus.unplug(a);
    bus.unplug(b);
    batch.step(&mut seen).unwrap();
    assert!(batch.entries().is_empty());
    let tally = batch.tally();
    assert_eq!((tally.updated, tally.failed), (1, 1), "{tally}");
}

/// A stop that lands while the update looks at the bus, before the unit is asked for its
/// bootloader, still keeps it out of the bootloader. The opens are: the arrival asked, asked
/// again, the update's look at the bus, the entry's look at the bus, and the entry's own.
#[test]
fn a_stop_before_the_bootloader_request_starts_no_update() {
    for stop_at in [3, 4, 5] {
        let bus = SimBus::default();
        let stop = Cancel::new();
        let opens = AtomicUsize::new(0);
        let mut hooked = Hooked::new(&bus);
        hooked.on_open = Box::new(|_| {
            let opened = opens.fetch_add(1, Ordering::Relaxed) + 1;
            if opened == stop_at {
                stop.cancel();
            }
        });
        let mut batch = Batch::arm(
            &hooked,
            release(),
            filter(),
            Timing::default(),
            stop.clone(),
            Cancel::new(),
            None,
        )
        .unwrap();
        let mut seen = Seen::default();
        bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
        batch.run_to_end(&mut seen).unwrap();
        assert!(
            !bus.log().iter().any(|l| l.contains("DAP 8101")),
            "stopped at open {stop_at}, and the unit was still asked for its bootloader"
        );
        assert_eq!(
            opens.load(Ordering::Relaxed),
            stop_at,
            "stopped at open {stop_at}"
        );
        let results: Vec<Settled> = seen.records.iter().map(|r| r.result).collect();
        assert_eq!(results, [Settled::Waiting], "stopped at open {stop_at}");
    }
}

/// A single update's cancel, arriving while the entry looks at the bus, sends no request.
#[test]
fn a_cancel_before_the_bootloader_request_sends_none() {
    let bus = SimBus::default();
    bus.add_stock("3.172");
    let unit = escapement_verge_probe::detect(&bus).unwrap().remove(0);
    let cancel = Cancel::new();
    let mut hooked = Hooked::new(&bus);
    hooked.on_open = Box::new(|_| cancel.cancel());
    let result = escapement_verge_probe::update::enter_bootloader(
        &hooked,
        &unit,
        false,
        &Timing::default(),
        &mut Seen::default(),
        &cancel,
    );
    assert!(
        matches!(result, Err(escapement_verge_probe::UpdateError::Stopped)),
        "{result:?}"
    );
    assert!(!bus.log().iter().any(|l| l.contains("DAP 8101")));
}

/// Taking ours older than the image needs an image of ours to compare with: with stock's image
/// or a file the batch does not arm, rather than skip every unit running ours.
#[test]
fn a_batch_that_cannot_date_ours_does_not_arm() {
    use escapement_verge_probe::batch::ArmError;
    let bus = SimBus::default();
    let stock_image = Armed {
        image: firmware_image(&stock("3.172")),
        name: "stock V3.172".into(),
        version: ImageVersion::Stock(StockVersion::parse("3.172").unwrap()),
        source: Source::Stock(None),
        repo: Default::default(),
    };
    let file = Armed {
        version: ImageVersion::Unknown,
        name: "a file".into(),
        ..release()
    };
    for (armed, ours, refused) in [
        (stock_image.clone(), OursFilter::Older, true),
        (file.clone(), OursFilter::Older, true),
        (stock_image, OursFilter::Any, false),
        (file, OursFilter::None, false),
        (release(), OursFilter::Older, false),
    ] {
        let name = armed.name.clone();
        let result = Batch::arm(
            &bus,
            armed,
            Filter { ours, ..filter() },
            Timing::default(),
            Cancel::new(),
            Cancel::new(),
            None,
        );
        assert_eq!(
            result.as_ref().err(),
            refused.then_some(&ArmError::OursUndated),
            "{name}, {ours:?}"
        );
    }
}

/// A batch for both boards takes each, as far as the image is built for it.
#[test]
fn a_batch_takes_both_boards_the_image_is_for() {
    let for_boards = |boards| Armed {
        image: escapement_verge_probe::image::Image::parse(
            escapement_verge_probe::sim::firmware_srecord_declaring(&ours("v0.3.0"), boards)
                .as_bytes(),
        )
        .unwrap(),
        ..release()
    };
    let every = "running NXP's firmware or Verge older than the image, attached from now on";
    let skipped = Status::Skipped("an MCU-Link Pro, not a standalone MCU-Link".into());
    for (declared, described, pro_ends) in [
        (
            0b11,
            "standalone MCU-Link and MCU-Link Pro",
            Status::Updated,
        ),
        (0b01, "standalone MCU-Link", skipped),
    ] {
        let bus = SimBus::default();
        let both = Filter {
            boards: Board::ALL.to_vec(),
            ..filter()
        };
        let mut batch = Batch::arm(
            &bus,
            for_boards(declared),
            both,
            Timing::default(),
            Cancel::new(),
            Cancel::new(),
            None,
        )
        .unwrap();
        assert_eq!(
            batch.filter().describe(),
            format!("every {described} {every}")
        );
        let mut seen = Seen::default();
        batch.step(&mut seen).unwrap();
        let pro = bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
        bus.set_board(pro, Ours::BOARD_MCU_LINK_PRO);
        bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
        drive(&mut batch, &bus, &mut seen, Duration::from_secs(60));
        assert_eq!(status(&batch, "1-1"), pro_ends, "{described}");
        assert_eq!(status(&batch, "1-2"), Status::Updated, "{described}");
    }
}

/// A batch for the Pro arms only with an image that declares the Pro, or stock's, and takes only
/// units that say they are one.
#[test]
fn a_batch_for_the_pro_takes_pros_with_an_image_that_declares_it() {
    use escapement_verge_probe::batch::ArmError;
    let bus = SimBus::default();
    let pro_filter = Filter {
        boards: vec![Board::McuLinkPro],
        ..filter()
    };
    let refused = Batch::arm(
        &bus,
        release(),
        pro_filter.clone(),
        Timing::default(),
        Cancel::new(),
        Cancel::new(),
        None,
    );
    assert_eq!(
        refused.err(),
        Some(ArmError::NotForBoard {
            boards: vec![Board::McuLinkPro],
            image: "declares no boards, so verge takes it as a Verge image for the standalone MCU-Link only".into()
        })
    );

    let both = Armed {
        image: escapement_verge_probe::image::Image::parse(
            escapement_verge_probe::sim::firmware_srecord_declaring(&ours("v0.3.0"), 0b11)
                .as_bytes(),
        )
        .unwrap(),
        ..release()
    };
    let mut batch = Batch::arm(
        &bus,
        both,
        pro_filter,
        Timing::default(),
        Cancel::new(),
        Cancel::new(),
        None,
    )
    .unwrap();
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let pro = bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    bus.set_board(pro, Ours::BOARD_MCU_LINK_PRO);
    bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(40));
    assert_eq!(status(&batch, "1-1"), Status::Updated);
    assert_eq!(
        status(&batch, "1-2"),
        Status::Skipped("a standalone MCU-Link, not an MCU-Link Pro".into())
    );
    let back = escapement_verge_probe::detect(&bus).unwrap().remove(0);
    assert_eq!(
        back.hardware(),
        escapement_verge_probe::detect::Hardware::Board(Board::McuLinkPro)
    );
}

/// A unit that did not come back from its update and returns during the batch: running the
/// image, it is current; running anything else, it is taken once more, and if that fails too it
/// is left alone for the rest of the batch.
#[test]
fn a_unit_that_did_not_come_back_is_taken_once_more_and_no_more() {
    let entries = |bus: &SimBus| {
        bus.log()
            .iter()
            .filter(|l| l.as_str() == "1-1: DAP 8101")
            .count()
    };
    // Back late, running the image.
    let bus = SimBus::default();
    bus.set_boot_after_reset(Duration::from_secs(20));
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(60));
    let results: Vec<Settled> = seen.records.iter().map(|r| r.result).collect();
    assert_eq!(results, [Settled::Failed, Settled::Current]);
    assert!(
        seen.records[0]
            .reason
            .as_deref()
            .unwrap()
            .contains("did not come back")
    );

    // Back late, each time running stock as if the flash had not taken.
    let bus = SimBus::default();
    bus.set_boot_after_reset(Duration::from_secs(20));
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let unit = bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    for failures in 1..=2 {
        while seen.records.len() < failures {
            batch.step(&mut seen).unwrap();
        }
        assert_eq!(seen.records[failures - 1].result, Settled::Failed);
        bus.reflash(unit, &stock("3.172"));
    }
    drive(
        &mut batch,
        &bus,
        &mut seen,
        bus.now() + Duration::from_secs(30),
    );
    let results: Vec<Settled> = seen.records.iter().map(|r| r.result).collect();
    assert_eq!(
        results,
        [Settled::Failed, Settled::Failed, Settled::Skipped],
        "{:?}",
        seen.records
    );
    assert_eq!(entries(&bus), 2);
    assert!(
        seen.records[2]
            .reason
            .as_deref()
            .unwrap()
            .contains("leaves it alone")
    );
}

/// A finished unit keeps blinking while another unit goes through its bootloader: a thread of
/// its own blinks it, with handles of its own. The blink period is real time, so this bench runs
/// paced, and a period of a few milliseconds fits many blinks into the second unit's update.
#[test]
fn a_finished_unit_keeps_blinking_while_another_updates() {
    let bus = SimBus::default().paced(0.02);
    let timing = Timing {
        poll: Duration::from_millis(10),
        ..Timing::default()
    };
    let mut batch = Batch::arm(
        &bus,
        release(),
        filter(),
        timing,
        Cancel::new(),
        Cancel::new(),
        std::num::NonZeroUsize::new(2),
    )
    .unwrap();
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    bus.plug_in_later(Duration::from_secs(10), stock("3.172"));
    batch.run_to_end(&mut seen).unwrap();
    assert_eq!(batch.tally().updated, 2);
    let log = bus.log();
    let entered = index_of(&log, "1-2: DAP 8101");
    let back = index_of(
        &log,
        "1-2: enumerates as Firmware(Ours { build: \"v0.3.0\" })",
    );
    // Each blink sets two LEDs, so two `DAP_HostStatus` commands.
    let commands = log[entered..back]
        .iter()
        .filter(|l| l.starts_with("1-1: DAP 01"))
        .count();
    assert!(
        commands >= 6,
        "1-1 answered {commands} DAP_HostStatus commands while 1-2 went through its bootloader"
    );
    assert!(!bus.leds_on(0), "the LEDs were left on");
}

/// On Windows a bootloader never seen to leave the bus may have restarted with its jumper fitted
/// between two looks. Either way it is not counted as updated, and the record says both causes.
#[test]
fn where_instances_are_kept_a_unit_never_seen_restarting_is_not_counted_as_updated() {
    let bus = SimBus::default();
    bus.set_stable_instances(true);
    let mut batch = arm(&bus, filter(), Some(1));
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let unit = bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    bus.set_ignores_reset(unit, true);
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(40));
    assert_eq!(
        status(&batch, "1-1"),
        Status::NotRestarted { maybe_jumper: true }
    );
    assert!(
        !batch.finished(),
        "the count took a unit that did not restart"
    );
    assert_eq!(batch.tally().updated, 0);
    let reason = seen.records[0].reason.as_deref().unwrap();
    assert!(
        reason.contains("take the jumper off if it is fitted"),
        "{reason}"
    );
}

/// Steps until the first unit's first record, which is its failure: it did not come back.
fn fail_once(batch: &mut Batch<'_, SimBus>, bus: &SimBus, seen: &mut Seen) -> usize {
    bus.set_boot_after_reset(Duration::from_secs(20));
    batch.step(seen).unwrap();
    let unit = bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    while seen.records.is_empty() {
        batch.step(seen).unwrap();
    }
    assert_eq!(seen.records[0].result, Settled::Failed);
    assert!(
        seen.records[0]
            .reason
            .as_deref()
            .unwrap()
            .contains("did not come back")
    );
    unit
}

fn entry_requests(bus: &SimBus) -> usize {
    bus.log().iter().filter(|l| *l == "1-1: DAP 8101").count()
}

/// A unit that did not come back is taken once more, and that once is counted when its update
/// starts. One that came back and left again before its turn was never
/// taken once more.
#[test]
fn a_retry_counts_only_once_it_has_run() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    let unit = fail_once(&mut batch, &bus, &mut seen);
    // It comes back running stock, as if the flash had not taken, while a unit in ISP mode the
    // batch does not take pauses it.
    bus.reflash(unit, &stock("3.172"));
    let rom = bus.add_bootloader(true);
    let until = bus.now() + Duration::from_secs(10);
    while bus.now() < until {
        batch.step(&mut seen).unwrap();
    }
    assert_eq!(status(&batch, "1-1"), Status::Waiting);
    assert!(batch.paused().is_some());

    bus.unplug(unit);
    bus.unplug(rom);
    batch.step(&mut seen).unwrap();
    assert!(batch.entries().iter().all(|e| e.port != "1-1"));
    assert_eq!(entry_requests(&bus), 1, "one entry request so far");

    bus.set_boot_after_reset(Duration::from_secs(1));
    bus.plug_back_later(Duration::from_millis(500), unit);
    let until = bus.now() + Duration::from_secs(40);
    while bus.now() < until {
        batch.step(&mut seen).unwrap();
    }
    let last = seen.records.last().unwrap();
    assert_eq!(
        last.result,
        Settled::Updated,
        "after {} entry requests: {:?}",
        entry_requests(&bus),
        last.reason
    );
}

/// After a unit on a port does not come back, another unit in that port, known by its serial, is
/// a unit of its own. Its failure leaves the port free for the next.
#[test]
fn another_unit_on_the_port_is_not_the_one_that_did_not_come_back() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    let unit = fail_once(&mut batch, &bus, &mut seen);
    bus.set_boot_after_reset(Duration::from_secs(1));
    // Unit A is put aside. Unit B goes into the port, and its flash fails.
    bus.unplug(unit);
    batch.step(&mut seen).unwrap();
    bus.reflash(unit, &stock("3.172"));
    bus.set_serials(unit, "CJBBBBBBBB", "BBBBBBBBBBBBB");
    bus.set_fail_writes(unit, true);
    bus.plug_back_later(Duration::from_millis(500), unit);
    while seen.records.len() < 2 {
        batch.step(&mut seen).unwrap();
    }
    assert_eq!(seen.records[1].result, Settled::Failed);
    assert_eq!(
        seen.records[1].serial_before.as_deref(),
        Some("BBBBBBBBBBBBB")
    );
    // B is unplugged; unit C, which nothing is wrong with, goes into the port.
    bus.unplug(unit);
    batch.step(&mut seen).unwrap();
    bus.reflash(unit, &stock("3.172"));
    bus.set_serials(unit, "CJCCCCCCCC", "CCCCCCCCCCCCC");
    bus.set_fail_writes(unit, false);
    bus.plug_back_later(Duration::from_millis(500), unit);
    while seen.records.len() < 3 {
        batch.step(&mut seen).unwrap();
    }
    let c = &seen.records[2];
    assert_eq!(c.serial_before.as_deref(), Some("CCCCCCCCCCCCC"));
    assert_eq!(
        c.result,
        Settled::Updated,
        "unit C: {:?} {:?}",
        c.result,
        c.reason
    );
    // Three units, each counted once: A and B failed, C updated.
    let tally = batch.tally();
    assert_eq!((tally.failed, tally.updated), (2, 1), "{tally}");
}

/// The same where the probe that left ran Verge and the next one is up to date already: its serial
/// says it is another, with a release and with a file.
#[test]
fn an_up_to_date_unit_on_the_port_is_not_the_one_that_did_not_come_back() {
    let file = Armed {
        version: ImageVersion::Unknown,
        source: Source::File("x.s19".into()),
        ..release()
    };
    for armed in [release(), file] {
        let bus = SimBus::default();
        bus.set_boot_after_reset(Duration::from_secs(20));
        let any = Filter {
            ours: OursFilter::Any,
            ..filter()
        };
        let (live, stop) = (Cancel::new(), Cancel::new());
        let mut batch = Batch::arm(&bus, armed, any, Timing::default(), live, stop, None).unwrap();
        let mut seen = Seen::default();
        batch.step(&mut seen).unwrap();
        let unit = bus.plug_in_later(Duration::from_secs(1), ours("v0.1.0"));
        bus.set_serials(unit, "CJ11111111", "QK11111111111");
        until_records(&mut batch, &bus, &mut seen, 1);
        assert_eq!(seen.records[0].result, Settled::Failed);
        bus.unplug(unit);
        batch.step(&mut seen).unwrap();
        bus.set_boot_after_reset(Duration::from_secs(1));
        let next = bus.plug_in_later(Duration::from_secs(1), ours("v0.3.0"));
        bus.set_port(next, "1-1");
        bus.set_serials(next, "EV22222222", "QK22222222222");
        until_records(&mut batch, &bus, &mut seen, 2);
        let undone = batch.undone();
        assert_eq!(undone.len(), 1, "{undone:?}");
        assert!(undone[0].contains("CJ11111111"), "{undone:?}");
        assert_eq!(batch.tally().failed, 1);
    }
}

/// The tally counts units, each once, by how it ended; the record keeps a line per event. A unit
/// that failed and came back running the image counts as current. One updated, unplugged and
/// plugged back in counts as updated, once.
#[test]
fn the_tally_counts_each_unit_once_by_how_it_ended() {
    // Did not come back, then came back late running the image.
    let bus = SimBus::default();
    bus.set_boot_after_reset(Duration::from_secs(20));
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(60));
    let results: Vec<Settled> = seen.records.iter().map(|r| r.result).collect();
    assert_eq!(results, [Settled::Failed, Settled::Current]);
    let tally = batch.tally();
    assert_eq!((tally.failed, tally.current), (0, 1), "{tally}");

    // Updated, then unplugged and plugged back in.
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let unit = bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(30));
    bus.unplug(unit);
    batch.step(&mut seen).unwrap();
    bus.plug_back_later(Duration::from_millis(500), unit);
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(40));
    let results: Vec<Settled> = seen.records.iter().map(|r| r.result).collect();
    assert_eq!(results, [Settled::Updated, Settled::Current]);
    let tally = batch.tally();
    assert_eq!((tally.updated, tally.current), (1, 0), "{tally}");
}

/// A program for some other chip never goes onto a line of probes.
#[test]
fn a_batch_does_not_arm_with_a_file_that_is_no_firmware_for_a_probe() {
    let foreign = Armed {
        version: ImageVersion::Foreign,
        source: Source::File("blinky.s19".into()),
        ..release()
    };
    let any = Filter {
        ours: OursFilter::Any,
        ..filter()
    };
    assert!(matches!(foreign.fit(any), Err(ArmError::Foreign)));
}

/// A file has no version, so a unit back on its port running ours cannot be told current by the
/// image. It is still the unit that left there: counted once, by how it ended, not twice, as
/// failed and updated.
#[test]
fn a_file_batch_counts_a_unit_that_came_back_once() {
    let file = || Armed {
        version: ImageVersion::Unknown,
        name: "a file".into(),
        source: Source::File("x.s19".into()),
        ..release()
    };
    let any = Filter {
        ours: OursFilter::Any,
        ..filter()
    };
    // The bootloader did not restart; plugged back in, the unit runs the file's image.
    let bus = SimBus::default();
    let mut batch = Batch::arm(
        &bus,
        file(),
        any.clone(),
        Timing::default(),
        Cancel::new(),
        Cancel::new(),
        None,
    )
    .unwrap();
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let unit = bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    bus.set_ignores_reset(unit, true);
    while seen.records.is_empty() {
        batch.step(&mut seen).unwrap();
    }
    assert_eq!(seen.records[0].result, Settled::NotRestarted);
    bus.set_ignores_reset(unit, false);
    bus.unplug(unit);
    batch.step(&mut seen).unwrap();
    bus.plug_back_later(Duration::from_millis(500), unit);
    drive(
        &mut batch,
        &bus,
        &mut seen,
        bus.now() + Duration::from_secs(40),
    );
    let tally = batch.tally();
    assert_eq!(
        (tally.updated, tally.failed),
        (1, 0),
        "{tally}: {:?}",
        seen.records
    );

    // It did not come back; later it does, running the file's image.
    let bus = SimBus::default();
    bus.set_boot_after_reset(Duration::from_secs(20));
    let mut batch = Batch::arm(
        &bus,
        file(),
        any,
        Timing::default(),
        Cancel::new(),
        Cancel::new(),
        None,
    )
    .unwrap();
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    while seen.records.is_empty() {
        batch.step(&mut seen).unwrap();
    }
    assert_eq!(seen.records[0].result, Settled::Failed);
    // Its retry restarts in time.
    bus.set_boot_after_reset(Duration::from_secs(1));
    drive(
        &mut batch,
        &bus,
        &mut seen,
        bus.now() + Duration::from_secs(40),
    );
    let results: Vec<Settled> = seen.records.iter().map(|r| r.result).collect();
    assert_eq!(results, [Settled::Failed, Settled::Updated]);
    let tally = batch.tally();
    assert_eq!(
        tally.failed + tally.updated + tally.current + tally.skipped,
        1,
        "{tally}: {:?}",
        seen.records
    );
    assert_eq!(tally.failed, 0, "{tally}");
}

/// A unit with its SWD jumper cannot say which build it runs, so a batch leaves it alone.
#[test]
fn a_batch_skips_a_unit_with_its_swd_jumper() {
    let bus = SimBus::scenario("swd-jumper").unwrap();
    let unit = escapement_verge_probe::detect::detect(&bus)
        .unwrap()
        .remove(0);
    let any = Filter {
        ours: OursFilter::Any,
        ..filter()
    };
    let Verdict::Skip(reason) = judge(&unit, &any, &ImageVersion::Ours("v0.3.0".into())) else {
        panic!("taken");
    };
    assert!(reason.contains("SWD jumper"), "{reason}");
}

/// daplink-rs names no board, so no batch takes it, whatever the filters, and it says why.
#[test]
fn a_batch_skips_daplink_rs_and_says_why() {
    let bus = SimBus::default();
    bus.add_daplink_rs("507437947680");
    let units = escapement_verge_probe::detect::detect(&bus).unwrap();
    let any = Filter {
        ours: OursFilter::Any,
        stock: StockFilter::Any,
        ..filter()
    };
    assert_eq!(
        judge(&units[0], &any, &ImageVersion::Unknown),
        Verdict::Skip("runs daplink-rs, which names no board, so a batch does not take it".into())
    );
}

/// A cancel during a unit's flash ends its record with what the cancel left and the command that
/// flashes the batch's image again, naming the board.
#[test]
fn a_cancelled_unit_is_recorded_with_its_recovery() {
    struct CancelAtWrite {
        records: Vec<Record>,
        cancel: Cancel,
    }
    impl Progress for CancelAtWrite {
        fn start(&mut self, step: escapement_verge_probe::Step, _: u64) {
            if step == escapement_verge_probe::Step::Write {
                self.cancel.cancel();
            }
        }
    }
    impl Observer for CancelAtWrite {
        fn record(&mut self, record: &Record) {
            self.records.push(record.clone());
        }
    }
    let bus = SimBus::default();
    let cancel = Cancel::new();
    // From another repository, which the recovery command has to name to find the same release.
    let armed = Armed {
        repo: "someone/mculink-verge".parse().unwrap(),
        ..release()
    };
    let mut batch = Batch::arm(
        &bus,
        armed,
        filter(),
        Timing::default(),
        Cancel::new(),
        cancel.clone(),
        None,
    )
    .unwrap();
    let mut observer = CancelAtWrite {
        records: Vec::new(),
        cancel,
    };
    batch.step(&mut observer).unwrap();
    bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    while bus.now() < Duration::from_secs(30) && observer.records.is_empty() {
        batch.step(&mut observer).unwrap();
    }
    let record = &observer.records[0];
    assert_eq!(record.result, Settled::Failed);
    let reason = record.reason.as_deref().unwrap();
    assert!(
        reason.starts_with(
            "stopped during the flash: the probe is in ISP mode, with a partial image."
        ),
        "{reason}"
    );
    assert!(
        reason.contains(
            "This probe said it was a standalone MCU-Link before it went into ISP mode, where it cannot report its board. Flash it again with the same image, which is built for it: `verge isp flash --release v0.3.0 --repo someone/mculink-verge`"
        ),
        "{reason}"
    );
}

/// A frontend that words the wait for a failed unit its own way finds that unit, and only while
/// the batch waits on it.
#[test]
fn the_failed_unit_in_isp_mode_the_batch_waits_on_is_named() {
    let bus = SimBus::default();
    let mut batch = arm(&bus, filter(), None);
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let a = bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    bus.set_fail_writes(a, true);
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(30));
    assert!(batch.paused().is_some());
    let failed = batch.failed_in_isp().expect("the failed unit");
    assert_eq!(failed.port, "1-1");
    assert!(matches!(failed.status, Status::Failed(_)));

    // A second unit in ISP mode beside it: the batch waits on both, and on neither by name.
    let b = bus.add_bootloader(false);
    batch.step(&mut seen).unwrap();
    assert!(batch.paused().is_some());
    assert!(batch.failed_in_isp().is_none());
    bus.unplug(b);
    batch.step(&mut seen).unwrap();
    assert_eq!(batch.failed_in_isp().map(|e| e.port.as_str()), Some("1-1"));

    bus.unplug(a);
    batch.step(&mut seen).unwrap();
    assert_eq!(batch.paused(), None);
    assert!(batch.failed_in_isp().is_none());
}

/// The wait for a unit that failed in ISP mode gives the command that flashes it again with the
/// batch's own release, naming the repository it came from.
#[test]
fn the_wait_for_a_failed_unit_names_the_releases_repository() {
    let bus = SimBus::default();
    let armed = Armed {
        repo: "someone/mculink-verge".parse().unwrap(),
        ..release()
    };
    let mut batch = Batch::arm(
        &bus,
        armed,
        filter(),
        Timing::default(),
        Cancel::new(),
        Cancel::new(),
        None,
    )
    .unwrap();
    let mut seen = Seen::default();
    batch.step(&mut seen).unwrap();
    let a = bus.plug_in_later(Duration::from_secs(1), stock("3.172"));
    bus.set_fail_writes(a, true);
    drive(&mut batch, &bus, &mut seen, Duration::from_secs(30));
    let paused = batch.paused().expect("waiting on the failed unit");
    assert!(paused.contains("--repo someone/mculink-verge`"), "{paused}");
}
