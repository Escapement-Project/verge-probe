//! `0x90` mode 16 on the simulated Pro: a capture that reads the analog input with each pair, from
//! the request to the stream's header, its longer pairs and what a host makes of them.

use escapement_verge_probe::sim::{SimAux, SimBus};
use escapement_verge_probe::stream::{
    Began, Converter, EnergyStream, Header, Message, Reader, ReaderError, analog_microvolts,
};
use escapement_verge_probe::verge_aux::Aux;
use escapement_verge_probe::{Bus, CommandError, EnergyError, VergeControl, detect};
use std::time::Duration;

fn aux(bus: &SimBus) -> Aux<SimAux> {
    let device = detect(bus).unwrap().remove(0).device;
    Aux::open(bus.open_aux(&device).unwrap()).unwrap()
}

/// The requests sent to Verge Aux, in hex.
fn requests(bus: &SimBus) -> Vec<String> {
    bus.log()
        .into_iter()
        .filter_map(|line| line.split_once("AUX ").map(|(_, hex)| hex.to_owned()))
        .collect()
}

/// Starts a capture with nothing asked but its rate, and returns its header.
fn start(aux: &mut Aux<SimAux>, rate: u32) -> Header {
    VergeControl::new(aux)
        .start_energy_stream_identified(rate, 0)
        .unwrap();
    header(aux)
}

fn header(aux: &mut Aux<SimAux>) -> Header {
    // A replaced capture's last pairs and its end come first.
    loop {
        match aux.message(Duration::from_secs(1)).unwrap() {
            Some(Message::Header(header)) => return header,
            Some(_) => {}
            None => panic!("no header"),
        }
    }
}

fn set(aux: &mut Aux<SimAux>, on: bool) {
    VergeControl::new(aux).set_analog_input(on).unwrap();
}

#[test]
fn the_setting_is_the_next_starts_alone() {
    let bus = SimBus::scenario("ours-pro-powered").unwrap();
    let mut aux = aux(&bus);
    assert_eq!(start(&mut aux, 1000).analog_full_scale_mv, None);
    set(&mut aux, true);
    assert_eq!(start(&mut aux, 1000).analog_full_scale_mv, Some(6000));
    assert_eq!(start(&mut aux, 1000).analog_full_scale_mv, None);
    set(&mut aux, true);
    set(&mut aux, false);
    assert_eq!(start(&mut aux, 1000).analog_full_scale_mv, None);
}

/// A start that is refused, and a request with an input the probe doesn't have, change nothing.
#[test]
fn a_refused_start_or_request_leaves_the_setting() {
    let bus = SimBus::scenario("ours-pro-powered").unwrap();
    let mut aux = aux(&bus);
    set(&mut aux, true);
    let refused = VergeControl::new(&mut aux).start_energy_stream_identified(100_001, 0);
    assert!(
        matches!(refused, Err(CommandError::Firmware(EnergyError::BadRate))),
        "{refused:?}"
    );
    for inputs in [2, 3, 0x80] {
        assert_eq!(aux.exchange(&[0x90, 16, inputs]).unwrap(), [0x90, 0, 5]);
    }
    assert_eq!(start(&mut aux, 1000).analog_full_scale_mv, Some(6000));
}

/// Asked while a capture runs, it waits for the start after, and the running one's streams stay as
/// they are.
#[test]
fn a_running_capture_keeps_its_own() {
    let bus = SimBus::scenario("ours-pro-powered").unwrap();
    let mut aux = aux(&bus);
    start(&mut aux, 1000);
    set(&mut aux, true);
    VergeControl::new(&mut aux)
        .stream_energy_capture_identified(0)
        .unwrap();
    assert_eq!(header(&mut aux).analog_full_scale_mv, None);
    assert_eq!(start(&mut aux, 1000).analog_full_scale_mv, Some(6000));
}

/// Firmware from before the input isn't asked for it, and a start that wants it stops before it
/// changes anything.
#[test]
fn firmware_without_the_input_is_told_apart_before_anything_is_sent() {
    let bus = SimBus::scenario("ours-pro-no-analog").unwrap();
    let mut aux = aux(&bus);
    let mut control = VergeControl::new(&mut aux);
    assert!(!control.info().unwrap().unwrap().supports_analog_input());
    let mut reader = Reader::new(aux);
    let before = requests(&bus).len();
    let refused = reader.start_energy(&EnergyStream::new(1000).analog(true));
    let Err(ReaderError::Analog(error)) = refused else {
        panic!("{refused:?}");
    };
    assert!(error.to_string().contains("update the firmware"), "{error}");
    let sent = requests(&bus)[before..].to_vec();
    assert!(sent.iter().all(|hex| hex == "82"), "{sent:?}");
    assert!(!reader.active());
    // Without the input it starts as ever.
    reader.start_energy(&EnergyStream::new(1000)).unwrap();
    drop(reader);
    let reply = self::aux(&bus).exchange(&[0x90, 16, 1]).unwrap();
    assert_eq!(reply, [0x90, 0xff]);
}

/// What a stream says for `after`, and the requests it took.
fn run(scenario: &str, stream: &EnergyStream, after: Duration) -> (Reader<SimAux>, Vec<Message>) {
    let bus = SimBus::scenario(scenario).unwrap();
    let mut reader = Reader::new(aux(&bus));
    reader.start_energy(stream).unwrap();
    let until = bus.now() + after;
    let messages = reader
        .messages(|| bus.now() >= until)
        .collect::<Result<_, _>>()
        .unwrap();
    let mut asked = requests(&bus);
    asked.retain(|hex| hex.starts_with("9010"));
    let wanted: &[&str] = if stream.analog { &["901001"] } else { &[] };
    assert_eq!(asked, wanted, "the input is asked for only when wanted");
    (reader, messages)
}

/// The sensor on the simulated board's input settles after each wake-up and falls away after.
#[test]
fn a_start_with_the_input_reads_the_boards_sensor_settle() {
    let stream = EnergyStream::new(1000).analog(true);
    let (reader, messages) = run("ours-pro-powered", &stream, Duration::from_secs(1));
    let mut converter = Converter::new(reader.header().unwrap());
    for message in &messages {
        if let Message::Pairs(pairs) = message {
            assert_eq!(pairs.analog.len(), pairs.pairs.len());
            converter.add_message(pairs);
        }
    }
    converter.end();
    let (samples, codes) = converter.take_samples_with_analog();
    assert_eq!(samples.len(), codes.len());
    let volts = |sequence: usize| f64::from(analog_microvolts(codes[sequence], 6000)) / 1e6;
    // Awake from 100 to 110 ms, time constant 2 ms, then falling with 10 ms.
    for (at, want) in [
        (100, 0.0),
        (102, 0.790),
        (109, 1.236),
        (120, 0.457),
        (199, 0.0),
    ] {
        assert!((volts(at) - want).abs() < 0.002, "{} at {at} ms", volts(at));
    }
    let input = reader.counts().analog().unwrap();
    assert!((input.lowest - 0.0).abs() < 1e-3, "{input:?}");
    assert!((input.highest - 1.241).abs() < 1e-3, "{input:?}");
    let mean = codes.iter().map(|&c| f64::from(c)).sum::<f64>() / codes.len() as f64;
    assert!(
        (input.mean - mean * 6.0 / 65_536.0).abs() < 1e-9,
        "{input:?}"
    );
}

/// The simulator's stream without the input is as it was: format 4 and 5-byte pairs.
#[test]
fn a_start_without_the_input_streams_as_before() {
    let mut link = {
        let bus = SimBus::scenario("ours-pro-powered").unwrap();
        let device = detect(&bus).unwrap().remove(0).device;
        bus.open_aux(&device).unwrap()
    };
    use escapement_verge_probe::verge_aux::AuxLink;
    let mut raw = |analog: u8| {
        for request in [&[0x90, 16, analog][..], &[0x90, 9, 0xE8, 3, 0, 0, 0]] {
            link.write(request).unwrap();
            while link.read(Duration::from_secs(1)).unwrap()[0] != 0x90 {}
        }
        let header = loop {
            let message = link.read(Duration::from_secs(1)).unwrap();
            if message[0] == 0xA1 {
                break message;
            }
        };
        let pairs = link.read(Duration::from_secs(1)).unwrap();
        let count = usize::from(u16::from_le_bytes([pairs[14], pairs[15]]));
        (header, pairs.len(), count)
    };
    let (plain, bytes, count) = raw(0);
    assert_eq!((plain.len(), plain[1], bytes), (103, 4, 16 + 5 * count));
    let (analog, bytes, count) = raw(1);
    assert_eq!((analog.len(), analog[1], bytes), (105, 6, 16 + 7 * count));
    assert_eq!(analog[103..], 6000u16.to_le_bytes());
    let counts = run(
        "ours-pro",
        &EnergyStream::new(1000),
        Duration::from_millis(50),
    )
    .0
    .counts()
    .clone();
    assert_eq!(counts.analog(), None);
}

/// A host that joins gets the capture's own header, so it reads the longer pairs without having
/// asked for them, and asks for nothing.
#[test]
fn a_join_reads_the_input_of_the_capture_it_finds() {
    let bus = SimBus::scenario("ours-pro-powered").unwrap();
    let mut first = aux(&bus);
    set(&mut first, true);
    start(&mut first, 1000);
    drop(first);
    let mut reader = Reader::new(aux(&bus));
    let before = requests(&bus).len();
    let began = reader.start_energy(&EnergyStream::new(1000)).unwrap();
    assert_eq!(began, Began::Joined);
    let until = bus.now() + Duration::from_millis(500);
    for message in reader.messages(|| bus.now() >= until) {
        if let Message::Pairs(pairs) = message.unwrap() {
            assert_eq!(pairs.analog.len(), pairs.pairs.len());
        }
    }
    assert_eq!(reader.header().unwrap().analog_full_scale_mv, Some(6000));
    assert!(reader.counts().analog().unwrap().highest > 1.2);
    let sent = requests(&bus)[before..].to_vec();
    assert!(!sent.iter().any(|hex| hex.starts_with("9010")), "{sent:?}");
}

/// The simulated probe keeps up with a reader at the top rate, whose messages are the shorter for
/// the input.
#[test]
fn the_top_rate_loses_nothing() {
    let stream = EnergyStream::new(100_000).analog(true);
    let (reader, messages) = run("ours-pro-powered", &stream, Duration::from_secs(1));
    assert!(reader.counts().total.pairs > 95_000);
    assert_eq!(reader.counts().lost, 0);
    let most = messages.iter().filter_map(|message| match message {
        Message::Pairs(pairs) => Some(pairs.pairs.len()),
        _ => None,
    });
    assert_eq!(most.max(), Some(70));
}
