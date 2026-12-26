//! The real bus: `nusb` for enumeration and the CMSIS-DAP v2 interface, and NXP's McuBoot client
//! over `hidapi` for the ROM bootloader, which is a HID device.

use std::time::{Duration, Instant};

use nusb::descriptors::TransferType;
use nusb::transfer::{
    Buffer, Bulk, ControlOut, ControlType, Direction, In, Out, Recipient, TransferError,
};
use nusb::{DeviceInfo, ErrorKind, MaybeFuture};

use crate::bus::{Bus, BusError, SerialPort, UsbDevice};
use crate::dap::{DapLink, LinkError};
use crate::hid::HidRom;
use crate::ids;
use crate::verge_aux::{self, AuxLink};

const USB_CLASS_HID: u8 = 0x03;
const USB_CLASS_VENDOR: u8 = 0xFF;
const COMMAND_TIMEOUT: Duration = Duration::from_secs(2);
const DRAIN_TIMEOUT: Duration = Duration::from_millis(50);
/// Erasing and writing a 4 KB chunk is one bootloader command; this bounds each reply.
const ROM_TIMEOUT: Duration = Duration::from_secs(10);

/// USB as the operating system presents it.
pub struct UsbBus {
    started: Instant,
}

impl Default for UsbBus {
    fn default() -> UsbBus {
        UsbBus {
            started: Instant::now(),
        }
    }
}

fn is_cmsis_dap(text: &str) -> bool {
    text.to_ascii_lowercase().contains("cmsis-dap")
}

fn describe(info: &DeviceInfo) -> UsbDevice {
    let product = info.product_string().map(str::to_owned);
    let dap_v2 = info.interfaces().any(|interface| {
        interface.class() == USB_CLASS_VENDOR
            && match interface.interface_string() {
                Some(name) => is_cmsis_dap(name),
                None => product.as_deref().is_some_and(is_cmsis_dap),
            }
    });
    let location = (!info.port_chain().is_empty()).then(|| {
        let ports: Vec<String> = info.port_chain().iter().map(u8::to_string).collect();
        format!("{}-{}", info.bus_id(), ports.join("."))
    });
    UsbDevice {
        vid: info.vendor_id(),
        pid: info.product_id(),
        location,
        instance: format!("{:?}", info.id()),
        serial: info.serial_number().map(str::to_owned),
        manufacturer: info.manufacturer_string().map(str::to_owned),
        product,
        bcd_device: info.device_version(),
        dap_v2,
        hid: info
            .interfaces()
            .any(|interface| interface.class() == USB_CLASS_HID),
        aux: info.interfaces().any(|interface| {
            interface.class() == USB_CLASS_VENDOR
                && interface.interface_string() == Some(verge_aux::INTERFACE_NAME)
        }),
    }
}

type BulkPair = (
    nusb::Interface,
    nusb::Endpoint<Bulk, Out>,
    nusb::Endpoint<Bulk, In>,
);

impl UsbBus {
    /// Claims the vendor interface whose string `named` accepts, and its bulk OUT and IN endpoints.
    fn claim_bulk_pair(
        &self,
        device: &UsbDevice,
        named: impl Fn(Option<&str>) -> bool,
        missing: &str,
    ) -> Result<BulkPair, BusError> {
        let name = device.to_string();
        let open_error = |reason: String| BusError::Open {
            device: name.clone(),
            reason,
        };
        let info = self.find(device)?;
        let usb = info.open().wait().map_err(|error| match error.kind() {
            ErrorKind::Busy => BusError::Busy {
                device: name.clone(),
            },
            ErrorKind::PermissionDenied => BusError::Denied {
                device: name.clone(),
            },
            _ => open_error(error.to_string()),
        })?;
        let configuration = usb
            .active_configuration()
            .map_err(|error| open_error(error.to_string()))?;
        for interface in configuration.interfaces() {
            let number = interface.interface_number();
            let wanted = info
                .interfaces()
                .find(|i| i.interface_number() == number)
                .is_some_and(|i| named(i.interface_string()));
            for alt in interface.alt_settings() {
                if alt.class() != USB_CLASS_VENDOR || !wanted {
                    continue;
                }
                let mut endpoints = alt.endpoints();
                let (Some(out_ep), Some(in_ep)) = (endpoints.next(), endpoints.next()) else {
                    continue;
                };
                if out_ep.transfer_type() != TransferType::Bulk
                    || out_ep.direction() != Direction::Out
                    || in_ep.transfer_type() != TransferType::Bulk
                    || in_ep.direction() != Direction::In
                {
                    continue;
                }
                let (out_address, in_address) = (out_ep.address(), in_ep.address());
                let claimed =
                    usb.claim_interface(number)
                        .wait()
                        .map_err(|error| match error.kind() {
                            ErrorKind::Busy => BusError::Busy {
                                device: name.clone(),
                            },
                            ErrorKind::PermissionDenied => BusError::Denied {
                                device: name.clone(),
                            },
                            _ => open_error(error.to_string()),
                        })?;
                let out = claimed
                    .endpoint::<Bulk, Out>(out_address)
                    .map_err(|error| open_error(error.to_string()))?;
                let input = claimed
                    .endpoint::<Bulk, In>(in_address)
                    .map_err(|error| open_error(error.to_string()))?;
                return Ok((claimed, out, input));
            }
        }
        Err(open_error(missing.into()))
    }

    fn find(&self, device: &UsbDevice) -> Result<DeviceInfo, BusError> {
        nusb::list_devices()
            .wait()
            .map_err(|error| BusError::Enumerate(error.to_string()))?
            .find(|info| format!("{:?}", info.id()) == device.instance)
            .ok_or_else(|| BusError::Gone {
                device: device.to_string(),
            })
    }
}

/// The hidraw node of `info`'s HID interface, matched through sysfs: the node's device directory
/// sits under the USB device's own.
#[cfg(target_os = "linux")]
fn rom_path<'a>(
    info: &DeviceInfo,
    candidates: &[&'a hidapi::DeviceInfo],
) -> Result<&'a std::ffi::CStr, String> {
    use std::path::Path;
    let usb = std::fs::canonicalize(info.sysfs_path())
        .map_err(|error| format!("{}: {error}", info.sysfs_path().display()))?;
    let theirs: Vec<&std::ffi::CStr> = candidates
        .iter()
        .map(|candidate| candidate.path())
        .filter(|path| {
            path.to_str()
                .ok()
                .and_then(|node| Path::new(node).file_name())
                .and_then(|name| {
                    std::fs::canonicalize(Path::new("/sys/class/hidraw").join(name)).ok()
                })
                .is_some_and(|hidraw| crate::hid::belongs_to(&hidraw, &usb))
        })
        .collect();
    match theirs.as_slice() {
        [path] => Ok(path),
        [] => Err("its HID interface is not ready yet".into()),
        several => Err(format!("{} HID interfaces belong to it", several.len())),
    }
}

/// Elsewhere this takes the first device with the bootloader's ID, as NXP's client does. On
/// Windows neither crate ties a HID device to its USB device. macOS could match hidapi's location
/// ID to nusb's, which is not written yet. [`crate::update::flash_bootloader`] then checks that
/// the bootloader that answered is still the only one, and the one it checked.
#[cfg(not(target_os = "linux"))]
fn rom_path<'a>(
    _info: &DeviceInfo,
    candidates: &[&'a hidapi::DeviceInfo],
) -> Result<&'a std::ffi::CStr, String> {
    candidates
        .first()
        .map(|candidate| candidate.path())
        .ok_or_else(|| "its HID interface is not ready yet".into())
}

/// `info`'s serial ports, from sysfs. The serialport crate opens the computer's built-in ports to
/// list them, which changes the control lines of whatever is connected there.
#[cfg(target_os = "linux")]
fn serial_ports(info: &DeviceInfo) -> Vec<SerialPort> {
    info.interfaces()
        .flat_map(|interface| {
            ttys(info.sysfs_path(), interface.interface_number())
                .into_iter()
                .map(|tty| SerialPort {
                    path: format!("/dev/{tty}"),
                    interface: interface.interface_string().map(str::to_owned),
                })
        })
        .collect()
}

/// The terminals of interface `number` of the USB device at sysfs path `usb`. An interface's
/// directory is named for its device, configuration and number, as in `1-2:1.3`.
#[cfg(target_os = "linux")]
fn ttys(usb: &std::path::Path, number: u8) -> Vec<String> {
    let names = |directory: &std::path::Path| -> Vec<String> {
        std::fs::read_dir(directory)
            .into_iter()
            .flatten()
            .flatten()
            .filter_map(|entry| entry.file_name().into_string().ok())
            .collect()
    };
    names(usb)
        .into_iter()
        .filter(|name| {
            name.split_once(':')
                .and_then(|(_, interface)| interface.split_once('.'))
                .is_some_and(|(_, interface)| interface.parse() == Ok(number))
        })
        .flat_map(|name| names(&usb.join(name).join("tty")))
        .collect()
}

#[cfg(not(target_os = "linux"))]
fn serial_ports(info: &DeviceInfo) -> Vec<SerialPort> {
    let all = serialport::available_ports().unwrap_or_else(|error| {
        tracing::debug!("could not list serial ports: {error}");
        Vec::new()
    });
    let mut ports: Vec<(Option<u8>, SerialPort)> = all
        .into_iter()
        .filter_map(|port| {
            let serialport::SerialPortType::UsbPort(usb) = port.port_type else {
                return None;
            };
            let same_serial = match (usb.serial_number.as_deref(), info.serial_number()) {
                (Some(port), Some(device)) => port.eq_ignore_ascii_case(device),
                _ => false,
            };
            // macOS lists each port twice. Opening the /dev/tty one waits for a modem's carrier.
            let twin = port.port_name.starts_with("/dev/tty.");
            let ids = (usb.vid, usb.pid) == (info.vendor_id(), info.product_id());
            (ids && same_serial && !twin).then(|| {
                // macOS gives the data interface, one after the control interface that has the name.
                let control = usb
                    .interface
                    .map(|number| number.saturating_sub(u8::from(cfg!(target_os = "macos"))));
                let interface = info
                    .interfaces()
                    .find(|interface| Some(interface.interface_number()) == control)
                    .and_then(|interface| interface.interface_string())
                    .map(str::to_owned);
                (
                    control,
                    SerialPort {
                        path: port.port_name,
                        interface,
                    },
                )
            })
        })
        .collect();
    ports.sort_by_key(|(number, _)| *number);
    ports.into_iter().map(|(_, port)| port).collect()
}

impl Bus for UsbBus {
    type Dap = NusbDap;
    type Isp = HidRom;
    type Aux = NusbAux;

    fn devices(&self) -> Result<Vec<UsbDevice>, BusError> {
        Ok(nusb::list_devices()
            .wait()
            .map_err(|error| BusError::Enumerate(error.to_string()))?
            .filter(|info| ids::role(info.vendor_id(), info.product_id()).is_some())
            .map(|info| describe(&info))
            .collect())
    }

    fn every_device(&self) -> Result<Vec<UsbDevice>, BusError> {
        Ok(nusb::list_devices()
            .wait()
            .map_err(|error| BusError::Enumerate(error.to_string()))?
            .map(|info| describe(&info))
            .collect())
    }

    fn serial_ports(&self, device: &UsbDevice) -> Vec<SerialPort> {
        match self.find(device) {
            Ok(info) => serial_ports(&info),
            Err(error) => {
                tracing::debug!("no serial ports: {error}");
                Vec::new()
            }
        }
    }

    fn open_dap(&self, device: &UsbDevice) -> Result<NusbDap, BusError> {
        let product = device.product.clone();
        let (interface, out, input) = self.claim_bulk_pair(
            device,
            |name| match name {
                Some(name) => is_cmsis_dap(name),
                None => product.as_deref().is_some_and(is_cmsis_dap),
            },
            "it has no CMSIS-DAP v2 bulk interface",
        )?;
        Ok(NusbDap {
            interface,
            out,
            input,
        })
    }

    fn open_aux(&self, device: &UsbDevice) -> Result<NusbAux, BusError> {
        let (interface, out, input) = self.claim_bulk_pair(
            device,
            |name| name == Some(verge_aux::INTERFACE_NAME),
            "it has no Verge Aux interface",
        )?;
        Ok(NusbAux {
            _interface: interface,
            out,
            input,
        })
    }

    fn device_control_out(
        &self,
        device: &UsbDevice,
        request_type: u8,
        request: u8,
        value: u16,
        index: u16,
    ) -> Result<Result<(), LinkError>, BusError> {
        let info = self.find(device)?;
        let usb = info.open().wait().map_err(|error| BusError::Open {
            device: device.to_string(),
            reason: error.to_string(),
        })?;
        Ok(control_out(request_type, request, value, index)
            .and_then(|control| to_device(&usb, &info, control)))
    }

    fn open_isp(&self, device: &UsbDevice) -> Result<HidRom, BusError> {
        let open_error = |reason: String| BusError::Open {
            device: device.to_string(),
            reason,
        };
        let info = self.find(device)?;
        let api = hidapi::HidApi::new().map_err(|error| open_error(error.to_string()))?;
        let candidates: Vec<&hidapi::DeviceInfo> = api
            .device_list()
            .filter(|d| d.vendor_id() == device.vid && d.product_id() == device.pid)
            .collect();
        let path = rom_path(&info, &candidates).map_err(open_error)?;
        let hid = api
            .open_path(path)
            .map_err(|error| open_error(error.to_string()))?;
        Ok(HidRom::new(hid, device.to_string(), ROM_TIMEOUT))
    }

    fn reset_port(&self, device: &UsbDevice) -> Result<(), BusError> {
        let open_error = |error: nusb::Error| BusError::Open {
            device: device.to_string(),
            reason: error.to_string(),
        };
        let usb = self.find(device)?.open().wait().map_err(open_error)?;
        match usb.reset().wait() {
            // Linux calls the device gone when another one answers on its port, and lists that one next.
            Err(error) if error.kind() == nusb::ErrorKind::Disconnected => Ok(()),
            reset => reset.map_err(open_error),
        }
    }

    fn now(&self) -> Duration {
        self.started.elapsed()
    }

    fn sleep(&self, duration: Duration) {
        std::thread::sleep(duration);
    }

    /// nusb's `DeviceId` on Windows is the devnode of the device instance ID, which a device that
    /// comes back keeps.
    fn keeps_instances(&self) -> bool {
        cfg!(windows)
    }

    /// Only Linux ties a HID device to its USB device.
    fn tells_bootloaders_apart(&self) -> bool {
        cfg!(target_os = "linux")
    }
}

/// A claimed CMSIS-DAP v2 interface. Dropping it releases the interface.
pub struct NusbDap {
    interface: nusb::Interface,
    out: nusb::Endpoint<Bulk, Out>,
    input: nusb::Endpoint<Bulk, In>,
}

fn link_error(error: TransferError) -> LinkError {
    match error {
        TransferError::Cancelled => LinkError::Timeout,
        TransferError::Disconnected => LinkError::Disconnected,
        other => LinkError::Usb(other.to_string()),
    }
}

impl NusbDap {
    fn read(&mut self, timeout: Duration) -> Result<Vec<u8>, LinkError> {
        // A reply as long as the packet ends without a short packet, so ask for exactly one packet.
        let len = self.input.max_packet_size();
        let completion = self.input.transfer_blocking(Buffer::new(len), timeout);
        completion
            .into_result()
            .map(Buffer::into_vec)
            .map_err(link_error)
    }
}

/// A control request with no data stage, from its setup fields.
fn control_out(
    request_type: u8,
    request: u8,
    value: u16,
    index: u16,
) -> Result<ControlOut<'static>, LinkError> {
    let control_type = match (request_type >> 5) & 0x3 {
        0 => ControlType::Standard,
        1 => ControlType::Class,
        2 => ControlType::Vendor,
        _ => {
            return Err(LinkError::Usb(format!(
                "bmRequestType 0x{request_type:02x}"
            )));
        }
    };
    let recipient = match request_type & 0x1f {
        0 => Recipient::Device,
        1 => Recipient::Interface,
        2 => Recipient::Endpoint,
        _ => Recipient::Other,
    };
    if request_type & 0x80 != 0 {
        return Err(LinkError::Usb("an IN request on control_out".into()));
    }
    Ok(ControlOut {
        control_type,
        recipient,
        request,
        value,
        index,
        data: &[],
    })
}

#[cfg(not(windows))]
fn to_device(
    usb: &nusb::Device,
    _info: &nusb::DeviceInfo,
    control: ControlOut<'_>,
) -> Result<(), LinkError> {
    usb.control_out(control, COMMAND_TIMEOUT)
        .wait()
        .map_err(link_error)
}

/// WinUSB sends a control request only through an interface the tool has claimed, and one to the
/// device goes through any of them: Verge Aux first, since a debugger holds CMSIS-DAP.
#[cfg(windows)]
fn to_device(
    usb: &nusb::Device,
    info: &nusb::DeviceInfo,
    control: ControlOut<'_>,
) -> Result<(), LinkError> {
    let mut vendor: Vec<_> = info
        .interfaces()
        .filter(|interface| interface.class() == USB_CLASS_VENDOR)
        .collect();
    vendor.sort_by_key(|interface| interface.interface_string() != Some(verge_aux::INTERFACE_NAME));
    let mut refused = None;
    for interface in vendor {
        match usb.claim_interface(interface.interface_number()).wait() {
            Ok(claimed) => {
                return claimed
                    .control_out(control, COMMAND_TIMEOUT)
                    .wait()
                    .map_err(link_error);
            }
            Err(error) => refused = Some(error),
        }
    }
    Err(LinkError::Usb(match refused {
        None => "on Windows a control request reaches a device only through a vendor interface, and this one has none".into(),
        Some(error) => format!(
            "on Windows a control request reaches a device only through an interface claimed for it, and none could be claimed: {error}"
        ),
    }))
}

impl DapLink for NusbDap {
    fn exchange(&mut self, request: &[u8]) -> Result<Vec<u8>, LinkError> {
        // Verge takes each packet it receives as a command, so the tail of a longer request would
        // run as a command of its own (at full speed, past 64 bytes). A reply is read as one packet
        // too.
        let packet = self.out.max_packet_size();
        if request.len() > packet {
            return Err(LinkError::Usb(format!(
                "a {}-byte request is longer than the probe's {packet}-byte packet",
                request.len()
            )));
        }
        self.out
            .transfer_blocking(Buffer::from(request), COMMAND_TIMEOUT)
            .into_result()
            .map_err(link_error)?;
        self.read(COMMAND_TIMEOUT)
    }

    fn drain(&mut self) -> Result<usize, LinkError> {
        let mut count = 0;
        loop {
            match self.read(DRAIN_TIMEOUT) {
                Ok(_) => count += 1,
                Err(LinkError::Timeout) => return Ok(count),
                Err(error) => return Err(error),
            }
        }
    }

    fn control_out(
        &mut self,
        request_type: u8,
        request: u8,
        value: u16,
        index: u16,
    ) -> Result<(), LinkError> {
        self.interface
            .control_out(
                control_out(request_type, request, value, index)?,
                COMMAND_TIMEOUT,
            )
            .wait()
            .map_err(link_error)
    }
}

/// The longest message Verge Aux sends, a stream message (the firmware's
/// `ENERGY_STREAM_MESSAGE_MAX`).
const AUX_MESSAGE_MAX: usize = 512;

/// A claimed Verge Aux interface. Dropping it releases the interface.
pub struct NusbAux {
    _interface: nusb::Interface,
    out: nusb::Endpoint<Bulk, Out>,
    input: nusb::Endpoint<Bulk, In>,
}

impl AuxLink for NusbAux {
    fn write(&mut self, request: &[u8]) -> Result<(), LinkError> {
        // The probe takes each packet it receives as a request, so the tail of a longer one would
        // run as a request of its own (at full speed, past 64 bytes).
        let packet = self.out.max_packet_size();
        if request.len() > packet {
            return Err(LinkError::Usb(format!(
                "a {}-byte request is longer than Verge Aux's {packet}-byte packet",
                request.len()
            )));
        }
        self.out
            .transfer_blocking(Buffer::from(request), COMMAND_TIMEOUT)
            .into_result()
            .map(drop)
            .map_err(link_error)
    }

    fn read(&mut self, timeout: Duration) -> Result<Vec<u8>, LinkError> {
        if self.input.pending() == 0 {
            // At full speed a message spans several packets and the probe ends it with a short
            // or zero-length one, so one read has to hold the longest message.
            let len = AUX_MESSAGE_MAX.max(self.input.max_packet_size());
            self.input.submit(Buffer::new(len));
        }
        self.input
            .wait_next_complete(timeout)
            .ok_or(LinkError::Timeout)?
            .into_result()
            .map(Buffer::into_vec)
            .map_err(link_error)
    }
}

impl Drop for NusbAux {
    fn drop(&mut self) {
        self.input.cancel_all();
        while self.input.pending() > 0 {
            self.input.wait_next_complete(COMMAND_TIMEOUT);
        }
    }
}

#[cfg(all(test, target_os = "linux"))]
mod tests {
    use super::*;

    #[test]
    fn a_serial_port_is_found_under_its_own_interface() {
        let usb = tempfile::tempdir().unwrap();
        for directory in [
            "3-1.4:1.0",
            "3-1.4:1.1/tty/ttyACM4",
            "3-1.4:1.2",
            "3-1.4:1.4/tty/ttyACM11",
            "3-1.4:1.14/tty/ttyACM9",
            "power",
        ] {
            std::fs::create_dir_all(usb.path().join(directory)).unwrap();
        }
        let found = [0, 1, 2, 4].map(|number| ttys(usb.path(), number));
        assert_eq!(
            found,
            [
                vec![],
                vec!["ttyACM4".to_owned()],
                vec![],
                vec!["ttyACM11".to_owned()]
            ]
        );
        assert!(ttys(&usb.path().join("gone"), 1).is_empty());
    }
}
