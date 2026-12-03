//! ENDORFY mice on the Endorfy app's "report 8" battery protocol (2.4 GHz receivers such as
//! 3299:006C). The receiver exposes a vendor command collection (FF02) and a notification
//! collection (FF01); both carry 17-byte reports.
//!
//! The frame is CompX-shaped (see compx.rs): the same 17 bytes, report 08, command 04 and the
//! same checksum. The exchange is not, which is why this is a separate driver. Here the request
//! is a feature report on the command collection (FF02) and the answer is input report 09 on the
//! notification collection (FF01). CompX writes an output report and expects report 08 back on
//! the command collection.
//!
//! A battery read is one request/reply exchange:
//!
//!   request  08 04 00 ... 00 SS          SS (byte 16) = 0x55 - sum(bytes 0..15)
//!   reply    09 04 00 00 00 02 LL CH ..  LL = level 0..100, CH = non-zero while charging
//!
//! The request is written as feature report 08 to the command collection. The answer arrives as
//! input report 09 on the notification collection, echoes the command at byte 1, and carries a
//! checksum over bytes 0..15. Only a reply with report id 09, the echoed command and a valid
//! checksum is accepted. Read-only: no setting is written. A mouse that is off or asleep leaves
//! the receiver without an answer.
//!
//! Charging and a USB data connection are separate. The charge byte goes high on any USB power
//! source, including a power-only cable or charger, so it is not used as cable detection. It is
//! still reported as charging. Some mice enumerate as another product id on their data cable;
//! such ids are listed with `Product::cable`, share the receiver's key, and merge into the
//! receiver's single entry. A listed cable id counts as charging as well.
use crate::device::{DeviceKind, DeviceStatus, PollContext};
use crate::hid::{HidColl, HidDev};
use crate::util::Deadline;

struct Product {
    vid: u16,
    pid: u16,
    name: &'static str,
    /// Key suffix; several ids of one mouse can share it.
    group: &'static str,
    /// This id is the mouse's USB cable rather than its receiver.
    cable: bool,
}

const fn p(vid: u16, pid: u16, name: &'static str, group: &'static str, cable: bool) -> Product {
    Product { vid, pid, name, group, cable }
}

const PRODUCTS: [Product; 1] = [
    // ENDORFY LIX Plus Wireless on its 2.4 GHz receiver.
    p(0x3299, 0x006C, "ENDORFY LIX Plus Wireless", "lix-plus", false),
];

const LEN: usize = 17;
const REPORT: u8 = 0x08;
const NOTIFY: u8 = 0x09;
pub const CMD_POWER: u8 = 0x04;
const REPLY_MS: u64 = 2000;

pub fn checksum(b: &[u8]) -> u8 {
    b[..LEN - 1].iter().fold(0x55u8, |a, &x| a.wrapping_sub(x))
}

pub fn request(cmd: u8) -> [u8; LEN] {
    let mut r = [0u8; LEN];
    r[0] = REPORT;
    r[1] = cmd;
    r[LEN - 1] = checksum(&r);
    r
}

fn valid(r: &[u8], cmd: u8) -> bool {
    r.len() >= LEN && r[0] == NOTIFY && r[1] == cmd && r[LEN - 1] == checksum(r)
}

/// Reply to cmd 04: Some((level, charging)).
pub fn parse_power(r: &[u8]) -> Option<(i32, bool)> {
    (valid(r, CMD_POWER) && r[6] <= 100).then(|| (r[6] as i32, r[7] != 0))
}

fn parse_reply<T>(cmd: u8, r: &[u8], parse: fn(&[u8]) -> Option<T>) -> Option<T> {
    if r.len() >= LEN && r[..LEN] == request(cmd) {
        return None;
    }
    parse(r)
}

/// Sends the request on `tx` and waits for the answer on `rx`: the two are different collections.
fn query<T>(tx: &HidDev, rx: &HidDev, cmd: u8, parse: fn(&[u8]) -> Option<T>) -> Option<T> {
    let req = request(cmd);
    // Exactly the 17 bytes the app sends; padded only if the collection publishes a larger report.
    if !tx.set_feature_exact(&req) && !tx.set_feature(&req) {
        return None;
    }
    let end = Deadline::in_ms(REPLY_MS);
    while !end.passed() {
        if let Some(v) = rx.read(end.left_ms()).and_then(|r| parse_reply(cmd, &r, parse)) {
            return Some(v);
        }
    }
    None
}

/// The answer arrives as an input report, so the reader is opened before the request is sent.
fn read(writer: &HidColl, notifier: &HidColl) -> Option<(i32, bool)> {
    if writer.path == notifier.path {
        if let Some(d) = HidDev::open(notifier) {
            d.flush();
            return query(&d, &d, CMD_POWER, parse_power);
        }
    }
    let rx = HidDev::open_read_only(notifier).or_else(|| HidDev::open(notifier))?;
    let tx = HidDev::open_feature_only(writer).or_else(|| HidDev::open(writer))?;
    rx.flush();
    query(&tx, &rx, CMD_POWER, parse_power)
}

fn battery_collection(c: &HidColl) -> bool {
    c.page() == 0xFF02
}

fn notify_collection(c: &HidColl) -> bool {
    c.page() == 0xFF01
}

/// Whether this product id is the mouse's USB data cable. The charge byte is deliberately not
/// used: it goes high on any USB power source, even a power-only cable or charger.
fn on_cable(prod: &Product) -> bool {
    prod.cable
}

/// The reply's charge bit always counts as charging, whatever the connection path. A listed
/// cable id counts too, so plugging the data cable in shows charging immediately.
fn is_charging(prod: &Product, reply_charging: bool) -> bool {
    reply_charging || prod.cable
}

fn add_or_merge(ctx: &mut PollContext, s: DeviceStatus, vid: u16, pid: u16) {
    if let Some(existing) = ctx.out.iter_mut().find(|o| o.key == s.key) {
        // The receiver is authoritative for the level; the cable only adds that the mouse is
        // plugged in. Both ids share `group`, so they stay one entry.
        existing.charging |= s.charging;
        existing.connected |= s.connected;
        if existing.percent < 0 && s.percent >= 0 {
            existing.percent = s.percent;
            existing.measured_at = s.measured_at;
            existing.millivolts = s.millivolts;
        }
        ctx.claim(vid, pid);
    } else {
        ctx.add(s, vid, pid);
    }
}

fn key(prod: &Product) -> String {
    format!("endorfy:{}", prod.group)
}

pub fn poll(ctx: &mut PollContext) {
    for prod in &PRODUCTS {
        poll_product(ctx, prod);
    }
}

fn poll_product(ctx: &mut PollContext, prod: &Product) {
    let (vid, pid) = (prod.vid, prod.pid);
    if ctx.is_claimed(vid, pid) {
        return;
    }
    // FF02:0002 is the command collection; interface 1 is the fallback the app uses.
    let mut writers = ctx.find(vid, pid, battery_collection);
    if writers.is_empty() {
        writers = ctx.find(vid, pid, |c| c.iface == 1);
    }
    let Some(writer) = writers.first() else {
        return;
    };
    let notifiers = ctx.find(vid, pid, notify_collection);
    let notifier = notifiers.first().unwrap_or(writer);
    let cable = on_cable(prod);
    let via = |cable: bool| if cable { "USB cable" } else { "2.4 GHz receiver" };
    let base = DeviceStatus {
        key: key(prod),
        name: prod.name.into(),
        kind: DeviceKind::Mouse,
        via: via(cable).into(),
        hw: Some((vid, pid)),
        grace_sec: 1800,
        ..Default::default()
    };
    let s = match read(writer, notifier) {
        Some((percent, reply_charging)) => DeviceStatus { percent, charging: is_charging(prod, reply_charging), ..base },
        None => DeviceStatus { connected: false, ..base },
    };
    add_or_merge(ctx, s, vid, pid);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(bytes: &[u8]) -> Vec<u8> {
        let mut f = vec![0u8; LEN];
        f[..bytes.len()].copy_from_slice(bytes);
        f[LEN - 1] = checksum(&f);
        f
    }

    #[test]
    fn requests() {
        let r = request(CMD_POWER);
        assert_eq!(r[..2], [0x08, 0x04]);
        assert_eq!(r[16], 0x49);
        assert!(r[2..16].iter().all(|&b| b == 0));
    }

    #[test]
    fn power_reply() {
        // 09 04 00 00 00 02 LL CH, report id 09, command echoed, checksummed.
        let r = frame(&[0x09, 0x04, 0, 0, 0, 0x02, 0x5F, 0x00]);
        assert_eq!(parse_power(&r), Some((95, false)));
        assert_eq!(parse_power(&frame(&[0x09, 0x04, 0, 0, 0, 0x02, 0x40, 0x01])), Some((64, true)));
        assert_eq!(parse_power(&frame(&[0x09, 0x04, 0, 0, 0, 0x02, 0x65, 0x00])), None); // 101 %
        assert_eq!(parse_power(&frame(&[0x09, 0x03, 0, 0, 0, 0x02, 0x40, 0x00])), None); // other command
        assert_eq!(parse_power(&r[..10]), None);

        let mut bad = r.clone();
        bad[16] ^= 1;
        assert_eq!(parse_power(&bad), None);
    }

    #[test]
    fn request_echo_is_not_a_battery_reply() {
        assert_eq!(parse_reply(CMD_POWER, &request(CMD_POWER), parse_power), None);
        assert_eq!(parse_power(&request(CMD_POWER)), None); // report 08, not the notification
    }

    #[test]
    fn listed_product() {
        let prod = PRODUCTS.iter().find(|p| p.vid == 0x3299 && p.pid == 0x006C).unwrap();
        assert_eq!(prod.name, "ENDORFY LIX Plus Wireless");
        assert_eq!(key(prod), "endorfy:lix-plus");
        assert!(!prod.cable);
    }

    fn cable_product() -> Product {
        Product { vid: 0x3299, pid: 0x006D, name: "ENDORFY LIX Plus Wireless", group: "lix-plus", cable: true }
    }

    #[test]
    fn cable_detection() {
        let receiver = PRODUCTS.iter().find(|p| p.vid == 0x3299 && p.pid == 0x006C).unwrap();
        assert!(!on_cable(receiver));
        assert!(on_cable(&cable_product()));
        // The charge bit means USB power (a charger or a power-only cable), not a data cable.
        assert_eq!(parse_power(&frame(&[0x09, 0x04, 0, 0, 0, 0x02, 0x40, 0x01])), Some((64, true)));
        assert!(!on_cable(receiver));
    }

    #[test]
    fn charge_bit_always_counts() {
        let receiver = PRODUCTS.iter().find(|p| p.vid == 0x3299 && p.pid == 0x006C).unwrap();
        assert!(is_charging(receiver, true)); // the reply's charge bit
        assert!(!is_charging(receiver, false));
        assert!(is_charging(&cable_product(), false)); // a listed data-cable id
    }

    #[test]
    fn cable_and_receiver_are_one_mouse() {
        let receiver = PRODUCTS.iter().find(|p| p.vid == 0x3299 && p.pid == 0x006C).unwrap();
        let cable = cable_product();
        let mut ctx = PollContext::default();
        let dongle = DeviceStatus {
            key: key(receiver),
            name: receiver.name.into(),
            percent: 50,
            connected: true,
            via: "2.4 GHz receiver".into(),
            ..Default::default()
        };
        add_or_merge(&mut ctx, dongle, receiver.vid, receiver.pid);
        let wired = DeviceStatus {
            key: key(&cable),
            name: cable.name.into(),
            percent: 100,
            charging: true,
            connected: true,
            via: "USB cable".into(),
            ..Default::default()
        };
        add_or_merge(&mut ctx, wired, cable.vid, cable.pid);
        assert_eq!(ctx.out.len(), 1);
        assert_eq!(ctx.out[0].percent, 50); // the receiver stays authoritative
        assert_eq!(ctx.out[0].via, "2.4 GHz receiver");
        assert!(ctx.out[0].charging);
        assert!(ctx.is_claimed(cable.vid, cable.pid));
    }

    #[test]
    fn only_the_two_collections() {
        let coll = |iface, page, in_len, feat_len| HidColl {
            iface,
            usage_page: page,
            input_len: in_len,
            feature_len: feat_len,
            ..Default::default()
        };
        assert!(battery_collection(&coll(1, 0xFF02, 17, 17)));
        // A collection can accept a feature report while reporting a feature length of 0.
        assert!(battery_collection(&coll(1, 0xFF02, 17, 0)));
        assert!(!battery_collection(&coll(1, 0xFF01, 17, 17)));
        assert!(notify_collection(&coll(0, 0xFF01, 17, 0)));
        assert!(notify_collection(&coll(0, 0xFF01, 0, 0)));
        assert!(!notify_collection(&coll(0, 0xFF02, 17, 17)));
    }
}
