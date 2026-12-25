//! Dump link speed and interface/endpoint descriptors of every Microsoft
//! (VID 045E) device. Diagnostic for "which interfaces does the Kinect expose
//! on this port?" — the layout differs between USB 3 and USB 2 links.
//!
//! `cargo run -p k4a-usb --example descriptors`

use nusb::MaybeFuture;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    for info in nusb::list_devices().wait()?.filter(|d| d.vendor_id() == k4a_proto::ids::VID_MICROSOFT) {
        println!(
            "{:04x}:{:04x} {:?} speed={:?} serial={:?}",
            info.vendor_id(),
            info.product_id(),
            info.product_string().unwrap_or("?"),
            info.speed(),
            info.serial_number()
        );
        let dev = match info.open().wait() {
            Ok(d) => d,
            Err(e) => {
                println!("  (cannot open: {e})");
                continue;
            }
        };
        for cfg in dev.configurations() {
            println!("  configuration {}", cfg.configuration_value());
            for alt in cfg.interface_alt_settings() {
                let eps: Vec<String> = alt
                    .endpoints()
                    .map(|e| format!("{:#04x} {:?} mps={}", e.address(), e.transfer_type(), e.max_packet_size()))
                    .collect();
                println!(
                    "    iface {} alt {} class {:#04x}/{:#04x}  [{}]",
                    alt.interface_number(),
                    alt.alternate_setting(),
                    alt.class(),
                    alt.subclass(),
                    eps.join(", ")
                );
            }
        }
    }
    Ok(())
}
