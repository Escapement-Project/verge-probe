# verge-probe

verge-probe is a Rust library for the MCU-Link and MCU-Link Pro.
[verge](https://github.com/Escapement-Project/verge), the command and the app, is built on it. Your
program can do what they do: find probes and update them, drive pins, switch the Pro's power supply,
and record what a board draws. It can debug the chip as well, through [probe-rs](https://probe.rs).

Not writing Rust? [Use it from your own
program](https://escapement-project.github.io/verge/docs/own-program/) shows how to do the same from
a script.

## Try it

```toml
[dependencies.escapement-verge-probe]
git = "https://github.com/Escapement-Project/verge-probe"
```

This lists the probes that are plugged in, and what each one runs. It changes nothing on them.

```rust,no_run
use escapement_verge_probe::detect;
use escapement_verge_probe::usb::UsbBus;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    for probe in detect(&UsbBus::default())? {
        let serial = probe.serial().unwrap_or("no serial");
        println!("{serial}: {}, {}", probe.hardware(), probe.state);
    }
    Ok(())
}
```

Use the probe-rs that comes with the library, `escapement_verge_probe::probe_rs`, rather than adding
your own. We need a few things that aren't in a probe-rs release yet.

[The library's guide](docs/library.md) goes on from here, with a whole program for each thing it
does.

## Work on it

Before you send a change, run these:

```sh
cargo fmt --all -- --check
cargo clippy --locked --all-targets --all-features -- -D warnings
cargo test --locked --all-targets --all-features
cargo test --locked --doc --all-features
```

None of it needs a probe: the `simulate` feature stands in for one. `examples/pro_bridges.rs` checks
the pins, SPI, I2C and current on a real Pro.

## Licence

Apache-2.0, in `LICENSE`.
