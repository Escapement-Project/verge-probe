//! Which serial ports a probe offers, and which connector each is on.

use escapement_verge_probe::board::Board;
use escapement_verge_probe::bus::Bus;
use escapement_verge_probe::sim::SimBus;

#[test]
fn a_pro_and_a_small_probe_each_keep_their_own_ports() {
    let bus = SimBus::scenario("ours-pro-and-plain").unwrap();
    let devices = bus.devices().unwrap();
    let ports: Vec<Vec<(String, Option<&str>)>> = devices
        .iter()
        .zip([Board::McuLinkPro, Board::McuLink])
        .map(|(device, board)| {
            bus.serial_ports(device)
                .into_iter()
                .map(|port| (port.path.clone(), port.connector(board)))
                .collect()
        })
        .collect();
    assert_eq!(
        ports,
        [
            vec![
                ("/dev/ttyACM0".to_owned(), Some("J19")),
                ("/dev/ttyACM1".to_owned(), Some("J26")),
            ],
            vec![("/dev/ttyACM2".to_owned(), None)],
        ]
    );
}
