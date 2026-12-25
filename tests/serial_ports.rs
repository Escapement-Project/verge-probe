//! Which serial ports a probe offers, and which connector each is on.

use escapement_verge_probe::detect;
use escapement_verge_probe::sim::SimBus;

#[test]
fn a_pro_and_a_small_probe_each_keep_their_own_ports() {
    let units = detect(&SimBus::scenario("ours-pro-and-plain").unwrap()).unwrap();
    let ports: Vec<Vec<(&str, Option<&str>)>> = units
        .iter()
        .map(|unit| {
            unit.named_serial_ports()
                .map(|(port, connector)| (port.path.as_str(), connector))
                .collect()
        })
        .collect();
    assert_eq!(
        ports,
        [
            vec![("/dev/ttyACM0", Some("J19")), ("/dev/ttyACM1", Some("J26"))],
            vec![("/dev/ttyACM2", None)],
        ]
    );
}
