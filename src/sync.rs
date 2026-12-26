//! Capture sync: pair each depth frame with the color frame exposed at the same
//! moment.
//!
//! The firmware locks the color and depth exposures to one frame clock (once
//! the sync config is sent before the cameras start), so every depth frame has
//! exactly one color partner. Finding it needs both on one time axis:
//!
//! * **Depth** carries the device's centre-of-exposure time. It maps onto the
//!   host clock as `device time + min(host arrival − device time)`, with the
//!   minimum taken over a sliding window so slow drift between the two clocks
//!   is followed. This estimate trails the true exposure by the smallest USB
//!   transfer delay, a constant per mode that the color offset below absorbs.
//! * **Color** on macOS carries only AVFoundation's host-clock presentation
//!   time; the camera's own timestamps are not passed through.
//!
//! The gap between the two (color time − depth estimate) is constant to well
//! under a millisecond while the camera's exposure stays the same, and steps by
//! a few milliseconds when auto-exposure changes it. Its starting value
//! depends on resolution, frame rate and depth mode (USB transfer time grows
//! with the raw depth frame size, about 5 ms per MB), measured per configuration
//! in [`expected_color_offset_usec`]. From there the pairer follows the
//! measured gap: the median of the last few matched pairs.
//!
//! The pure logic here has no I/O, so it is tested with synthetic timestamps.

// Without USB there are no live streams to pair; the table stays public.
#![cfg_attr(not(feature = "usb"), allow(dead_code))]

use crate::color::ColorResolution;
use crate::proto::{DepthMode, Fps};
use std::collections::VecDeque;
use std::time::{Duration, Instant};

/// Nanoseconds; the pairer's time axis.
type Ns = i64;

/// Where on the host clock the color frame matching a depth frame lands, relative to
/// that depth frame's exposure estimate (see the module docs), in µs.
///
/// Measured on macOS (AVFoundation presentation times, Apple Silicon, USB-C).
/// Pairing then tracks the real value, so this only has to be within half a
/// frame period of it, which selects the right frame; see
/// `CaptureConfig::color_offset_usec`
/// to override it.
///
/// `depth_delay_off_color_usec` is the sync config's depth delay: a later depth
/// exposure moves the color frame earlier relative to it.
pub fn expected_color_offset_usec(
    mode: DepthMode,
    resolution: ColorResolution,
    fps: Fps,
    depth_delay_off_color_usec: i32,
) -> i64 {
    use ColorResolution as R;
    // Color term with NFOV depth, in ms, by frame rate [30, 15, 5]. Measured with
    // the 5 fps column first: its ±100 ms window cannot be off by a whole frame.
    let color: [i64; 3] = match resolution {
        R::R720p => [-13, 5, 6],
        R::R1080p => [14, 27, 24],
        R::R1440p => [13, 28, 24],
        R::R1536p => [0, 12, 17],
        R::R2160p => [14, 27, 24],
        // 15 fps at most.
        R::R3072p => [44, 44, 38],
    };
    let color = color[match fps {
        Fps::F30 => 0,
        Fps::F15 => 1,
        Fps::F5 => 2,
    }] * 1000;
    // Depth term: the raw frame's USB transfer time relative to NFOV, which is
    // the same at every frame rate. Binned NFOV sends the same raw frame as unbinned.
    let depth = match mode {
        DepthMode::NfovBinned | DepthMode::NfovUnbinned => 0,
        DepthMode::WfovBinned => 6_500,
        DepthMode::WfovUnbinned => -24_500,
        DepthMode::PassiveIr => 19_500,
    };
    color + depth - depth_delay_off_color_usec as i64
}

/// Signed nanoseconds of `t` relative to `epoch`.
fn ns_since(epoch: Instant, t: Instant) -> Ns {
    match t.checked_duration_since(epoch) {
        Some(d) => d.as_nanos() as Ns,
        None => -(epoch.duration_since(t).as_nanos() as Ns),
    }
}

/// Maps device timestamps onto the host clock: device time + the smallest
/// (host − device) seen over the last [`DepthClock::WINDOW`] of device time.
#[derive(Debug, Default)]
pub(crate) struct DepthClock {
    /// (device time, host − device), increasing in both: a monotonic deque for
    /// the sliding-window minimum, whose front is the minimum.
    window: VecDeque<(Ns, Ns)>,
    last_device: Option<Ns>,
}

impl DepthClock {
    /// Long enough to catch the occasional fast transfer, short enough that
    /// 50 ppm of clock drift moves the estimate by only 0.25 ms.
    const WINDOW: Ns = 5_000_000_000;

    /// Record a frame and return its exposure time on the host axis.
    pub(crate) fn exposure(&mut self, device: Ns, host: Ns) -> Ns {
        // The device clock restarts when the cameras restart; start over.
        if self.last_device.is_some_and(|last| device <= last || device - last > 10 * Self::WINDOW) {
            self.window.clear();
        }
        self.last_device = Some(device);
        let lag = host - device;
        while self.window.back().is_some_and(|&(_, l)| l >= lag) {
            self.window.pop_back();
        }
        self.window.push_back((device, lag));
        while self.window.front().is_some_and(|&(d, _)| d < device - Self::WINDOW) {
            self.window.pop_front();
        }
        device + self.window.front().expect("just pushed").1
    }
}

/// Matched offsets remembered for the running median.
const PHASE_HISTORY: usize = 9;

/// The color-minus-depth offset, following the median of recent matches.
#[derive(Debug)]
struct Phase {
    current: Ns,
    recent: VecDeque<Ns>,
}

impl Phase {
    fn new(expected: Ns) -> Self {
        Self { current: expected, recent: VecDeque::with_capacity(PHASE_HISTORY) }
    }

    fn update(&mut self, offset: Ns) {
        if self.recent.len() == PHASE_HISTORY {
            self.recent.pop_front();
        }
        self.recent.push_back(offset);
        if self.recent.len() >= 3 {
            let mut v: Vec<Ns> = self.recent.iter().copied().collect();
            v.sort_unstable();
            self.current = v[v.len() / 2];
        }
    }
}

/// One output of the pairer.
#[derive(Debug, PartialEq)]
pub(crate) struct Matched<D, C> {
    pub depth: Option<D>,
    pub color: Option<C>,
}

/// Pairing counters for a capture stream (`CaptureStream::sync_stats`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct SyncStats {
    /// Captures with both a depth and a color image.
    pub paired: u64,
    /// Depth frames delivered without a color partner.
    pub depth_only: u64,
    /// Color frames delivered without a depth partner.
    pub color_only: u64,
    /// Unpartnered frames discarded because only synchronized captures were asked for.
    pub discarded: u64,
}

/// Pairs depth and color frames by exposure time. See the module docs.
#[derive(Debug)]
pub(crate) struct Pairer<D, C> {
    epoch: Instant,
    period: Ns,
    /// Which streams are running; with only one there is nothing to pair.
    depth_on: bool,
    color_on: bool,
    synchronized_only: bool,
    clock: DepthClock,
    phase: Phase,
    /// Depth frames with their exposure time on the host axis.
    depth: VecDeque<(D, Ns)>,
    /// Color frames with their host time.
    color: VecDeque<(C, Ns)>,
    stats: SyncStats,
}

/// How long after its partner's expected time a frame waits before going out alone.
/// Color reaches us 15–65 ms after its presentation time (macOS decodes MJPEG
/// first); depth needs its USB transfer and decoding.
const COLOR_GRACE: Ns = 150_000_000;
const DEPTH_GRACE: Ns = 150_000_000;
/// Waiting frames per stream before the oldest goes out unpartnered regardless.
const MAX_WAITING: usize = 8;

impl<D, C> Pairer<D, C> {
    pub(crate) fn new(
        fps: Fps,
        depth_on: bool,
        color_on: bool,
        synchronized_only: bool,
        expected_color_offset_usec: i64,
    ) -> Self {
        Self {
            epoch: Instant::now(),
            period: 1_000_000_000 / fps.as_u32() as Ns,
            depth_on,
            color_on,
            synchronized_only,
            clock: DepthClock::default(),
            phase: Phase::new(expected_color_offset_usec * 1000),
            depth: VecDeque::new(),
            color: VecDeque::new(),
            stats: SyncStats::default(),
        }
    }

    pub(crate) fn stats(&self) -> SyncStats {
        self.stats
    }

    /// Current color-minus-depth offset in µs (the starting value until pairs are seen).
    pub(crate) fn color_offset_usec(&self) -> i64 {
        self.phase.current / 1000
    }

    pub(crate) fn push_depth(&mut self, frame: D, device_timestamp_usec: u64, host_time: Instant) {
        let host = ns_since(self.epoch, host_time);
        // 0 means the frame footer was unreadable: fall back to the arrival time.
        let exposure = match device_timestamp_usec {
            0 => host,
            us => self.clock.exposure(us as Ns * 1000, host),
        };
        self.depth.push_back((frame, exposure));
    }

    #[cfg_attr(not(feature = "color"), allow(dead_code))]
    pub(crate) fn push_color(&mut self, frame: C, host_time: Instant) {
        let t = ns_since(self.epoch, host_time);
        self.color.push_back((frame, t));
    }

    /// The next capture that is ready at `now`, if any.
    pub(crate) fn pop(&mut self, now: Instant) -> Option<Matched<D, C>> {
        let now = ns_since(self.epoch, now);
        loop {
            let out = self.pop_one(now)?;
            match (&out.depth, &out.color) {
                (Some(_), Some(_)) => self.stats.paired += 1,
                _ if self.synchronized_only => {
                    self.stats.discarded += 1;
                    continue;
                }
                (Some(_), None) => self.stats.depth_only += 1,
                (None, _) => self.stats.color_only += 1,
            }
            return Some(out);
        }
    }

    fn pop_one(&mut self, now: Ns) -> Option<Matched<D, C>> {
        let half = self.period / 2;
        if !(self.depth_on && self.color_on) {
            return match self.depth.pop_front() {
                Some((d, _)) => Some(Matched { depth: Some(d), color: None }),
                None => self.color.pop_front().map(|(c, _)| Matched { depth: None, color: Some(c) }),
            };
        }
        let depth_alone = |d: (D, Ns)| Matched { depth: Some(d.0), color: None };
        let color_alone = |c: (C, Ns)| Matched { depth: None, color: Some(c.0) };
        match (self.depth.front(), self.color.front()) {
            (Some(&(_, e)), Some(&(_, t))) => {
                let offset = t - e;
                let residual = offset - self.phase.current;
                if residual.abs() <= half {
                    self.phase.update(offset);
                    let (d, c) = (self.depth.pop_front()?, self.color.pop_front()?);
                    Some(Matched { depth: Some(d.0), color: Some(c.0) })
                } else if residual < 0 {
                    // This color frame is older than any waiting depth frame's partner.
                    self.color.pop_front().map(color_alone)
                } else {
                    self.depth.pop_front().map(depth_alone)
                }
            }
            (Some(&(_, e)), None) => {
                let partner_due = e + self.phase.current + half + COLOR_GRACE;
                (now > partner_due || self.depth.len() > MAX_WAITING)
                    .then(|| self.depth.pop_front().map(depth_alone))?
            }
            (None, Some(&(_, t))) => {
                let partner_due = t - self.phase.current + half + DEPTH_GRACE;
                (now > partner_due || self.color.len() > MAX_WAITING)
                    .then(|| self.color.pop_front().map(color_alone))?
            }
            (None, None) => None,
        }
    }

    /// When a waiting frame will give up on its partner, so the caller knows
    /// how long it may block. `None` if nothing is waiting.
    pub(crate) fn next_deadline(&self) -> Option<Instant> {
        if !(self.depth_on && self.color_on) {
            return None;
        }
        let half = self.period / 2;
        let due = match (self.depth.front(), self.color.front()) {
            (Some(&(_, e)), None) => e + self.phase.current + half + COLOR_GRACE,
            (None, Some(&(_, t))) => t - self.phase.current + half + DEPTH_GRACE,
            _ => return None,
        };
        let due = due.max(0) as u64;
        Some(self.epoch + Duration::from_nanos(due) + Duration::from_millis(1))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: Ns = 1_000_000;

    /// A synthetic rig: frames every `period`, depth device clock starting at
    /// 1 s, host clock = device clock + `skew`; depth arrives `transfer` after
    /// exposure (plus jitter), color is stamped `color_offset` after the depth
    /// estimate.
    struct Rig {
        pairer: Pairer<u32, u32>,
        epoch: Instant,
        period: Ns,
    }

    impl Rig {
        fn new(synchronized_only: bool, expected_ms: i64) -> Self {
            let pairer = Pairer::new(Fps::F30, true, true, synchronized_only, expected_ms * 1000);
            let epoch = pairer.epoch;
            Self { pairer, epoch, period: 1_000_000_000 / 30 }
        }
        fn at(&self, ns: Ns) -> Instant {
            self.epoch + Duration::from_nanos(ns as u64)
        }
        /// Depth frame `i` with exposure at host time `exposure` arriving `lag` later.
        fn depth(&mut self, i: u32, exposure: Ns, lag: Ns) {
            let device_us = (exposure + 1_000_000_000) / 1000; // device clock leads by 1 s
            self.pairer.push_depth(i, device_us as u64, self.at(exposure + lag));
        }
        fn color(&mut self, i: u32, t: Ns) {
            self.pairer.push_color(i, self.at(t));
        }
        fn drain(&mut self, now: Ns) -> Vec<(Option<u32>, Option<u32>)> {
            let now = self.at(now);
            std::iter::from_fn(|| self.pairer.pop(now)).map(|m| (m.depth, m.color)).collect()
        }
    }

    /// Run frames through a rig: each frame `i` exposes at `i * period`,
    /// depth arrives after `transfer + jitter(i)`, color is stamped at
    /// exposure + transfer + `offset` and arrives 40 ms after that.
    fn run(
        rig: &mut Rig,
        frames: u32,
        offset: Ns,
        skip_depth: &[u32],
        skip_color: &[u32],
    ) -> Vec<(Option<u32>, Option<u32>)> {
        let transfer = 20 * MS;
        let mut events: Vec<(Ns, bool, u32, Ns)> = Vec::new();
        for i in 0..frames {
            let e = 10 * MS + i as Ns * rig.period;
            let jitter = (i as Ns * 7919 % 5) * MS; // 0–4 ms
            if !skip_depth.contains(&i) {
                events.push((e + transfer + jitter, true, i, e));
            }
            if !skip_color.contains(&i) {
                let stamp = e + transfer + offset;
                events.push((stamp + 40 * MS, false, i, stamp));
            }
        }
        events.sort_by_key(|e| e.0);
        let mut out = Vec::new();
        for (arrive, is_depth, i, t) in events {
            if is_depth {
                rig.depth(i, t, arrive - t);
            } else {
                rig.color(i, t);
            }
            out.extend(rig.drain(arrive));
        }
        out.extend(rig.drain(Ns::MAX / 4));
        out
    }

    #[test]
    fn pairs_frames_exposed_together() {
        let mut rig = Rig::new(false, 14);
        let out = run(&mut rig, 60, 14 * MS, &[], &[]);
        assert_eq!(out.len(), 60);
        assert!(out.iter().all(|&(d, c)| d.is_some() && d == c), "{out:?}");
        assert_eq!(rig.pairer.stats().paired, 60);
    }

    #[test]
    fn learns_the_real_offset_when_the_table_is_off() {
        // The table says -13 ms; the real offset is -2 ms (11 ms away, under half a period).
        let mut rig = Rig::new(false, -13);
        let out = run(&mut rig, 60, -2 * MS, &[], &[]);
        assert!(out.iter().all(|&(d, c)| d.is_some() && d == c), "{out:?}");
        assert!((rig.pairer.color_offset_usec() + 2000).abs() < 1000, "{}", rig.pairer.color_offset_usec());
    }

    #[test]
    fn follows_exposure_steps() {
        // Auto-exposure moves the color stamp by 8 ms every 20 frames, 40 ms in all:
        // more than a whole half period, so only tracking keeps the pairs right.
        let mut rig = Rig::new(false, 0);
        let transfer = 20 * MS;
        let mut out = Vec::new();
        for i in 0..120u32 {
            let e = 10 * MS + i as Ns * rig.period;
            let offset = (i as Ns / 20) * 8 * MS;
            rig.depth(i, e, transfer);
            out.extend(rig.drain(e + transfer));
            let stamp = e + transfer + offset;
            rig.color(i, stamp);
            out.extend(rig.drain(stamp + 40 * MS));
        }
        out.extend(rig.drain(Ns::MAX / 4));
        assert!(out.iter().all(|&(d, c)| d.is_some() && d == c), "{out:?}");
        assert!((rig.pairer.color_offset_usec() - 40_000).abs() < 1000);
    }

    #[test]
    fn unpartnered_frames_go_out_alone_in_order() {
        let mut rig = Rig::new(false, 14);
        let out = run(&mut rig, 30, 14 * MS, &[5, 6], &[10, 20]);
        let pairs = out.iter().filter(|(d, c)| d.is_some() && c.is_some()).count();
        assert_eq!(pairs, 26);
        assert!(out.contains(&(None, Some(5))) && out.contains(&(None, Some(6))));
        assert!(out.contains(&(Some(10), None)) && out.contains(&(Some(20), None)));
        assert!(out.iter().all(|&(d, c)| d.is_none() || c.is_none() || d == c));
        let s = rig.pairer.stats();
        assert_eq!((s.paired, s.depth_only, s.color_only), (26, 2, 2));
        // Depth comes out in order.
        let depth: Vec<u32> = out.iter().filter_map(|x| x.0).collect();
        assert!(depth.windows(2).all(|w| w[0] < w[1]));
    }

    #[test]
    fn synchronized_only_discards_singles() {
        let mut rig = Rig::new(true, 14);
        let out = run(&mut rig, 30, 14 * MS, &[5], &[10]);
        assert_eq!(out.len(), 28);
        assert!(out.iter().all(|&(d, c)| d.is_some() && d == c));
        assert_eq!(rig.pairer.stats().discarded, 2);
    }

    #[test]
    fn color_before_depth_starts_is_released() {
        // Color runs for a second before depth starts, as when the depth
        // engine is still loading its calibration.
        let mut rig = Rig::new(false, 0);
        for i in 0..30u32 {
            rig.color(1000 + i, i as Ns * rig.period);
        }
        let early = rig.drain(29 * rig.period + 10 * MS);
        assert!(early.len() >= 20 && early.iter().all(|x| x.0.is_none()), "{early:?}");
        // Then both run and pair.
        let transfer = 20 * MS;
        for i in 0..10u32 {
            let e = 2_000 * MS + i as Ns * rig.period;
            rig.depth(i, e, transfer);
            rig.color(i, e + transfer);
        }
        let out = rig.drain(Ns::MAX / 4);
        assert_eq!(out.iter().filter(|x| x.0.is_some() && x.0 == x.1).count(), 10, "{out:?}");
    }

    #[test]
    fn waiting_frames_give_up_after_the_grace_period() {
        let mut rig = Rig::new(false, 14);
        rig.depth(0, 0, 20 * MS);
        assert!(rig.drain(30 * MS).is_empty());
        let deadline = rig.pairer.next_deadline().expect("a frame is waiting");
        let wait = deadline.duration_since(rig.epoch).as_nanos() as Ns;
        assert!(rig.drain(wait - 2 * MS).is_empty());
        assert_eq!(rig.drain(wait), vec![(Some(0), None)]);
        assert_eq!(rig.pairer.next_deadline(), None);
    }

    #[test]
    fn one_stream_passes_straight_through() {
        let mut p: Pairer<u32, u32> = Pairer::new(Fps::F30, true, false, false, 0);
        let t = Instant::now();
        p.push_depth(1, 1_000_000, t);
        assert_eq!(p.pop(t), Some(Matched { depth: Some(1), color: None }));
        assert_eq!(p.next_deadline(), None);
    }

    #[test]
    fn depth_clock_uses_the_fastest_recent_transfer() {
        let mut c = DepthClock::default();
        // host − device: 50, 47, 49 ms → estimate uses 47.
        assert_eq!(c.exposure(0, 50 * MS), 50 * MS);
        assert_eq!(c.exposure(33 * MS, 80 * MS), 80 * MS);
        assert_eq!(c.exposure(66 * MS, 115 * MS), 66 * MS + 47 * MS);
        // After the window passes, the old minimum is forgotten.
        let later = DepthClock::WINDOW + 100 * MS;
        assert_eq!(c.exposure(later, later + 49 * MS), later + 49 * MS);
        // A device clock restart starts over.
        assert_eq!(c.exposure(5 * MS, 1_000 * MS), 1_000 * MS);
    }

    #[test]
    fn table_covers_every_configuration_within_a_frame() {
        for mode in DepthMode::ALL {
            for res in ColorResolution::ALL {
                for fps in [Fps::F5, Fps::F15, Fps::F30] {
                    let o = expected_color_offset_usec(mode, res, fps, 0);
                    assert!(o.abs() < 100_000, "{mode:?} {res:?} {fps:?}: {o}");
                }
            }
        }
        // Measured values the model has to reproduce (folded into ±half a period
        // where the measurement could not tell whole frames apart). Auto-exposure
        // moves a measurement by several ms, hence the tolerance.
        let fold = |o: i64, p: i64| (o + p / 2).rem_euclid(p) - p / 2;
        let check = |m, r, f, measured: i64, p: i64| {
            let o = expected_color_offset_usec(m, r, f, 0);
            assert!((fold(o, p) - measured).abs() <= 7_000, "{m:?} {r:?} {f:?}: {o} vs {measured}");
        };
        check(DepthMode::WfovBinned, ColorResolution::R1080p, Fps::F30, -12_800, 33_333);
        check(DepthMode::PassiveIr, ColorResolution::R1080p, Fps::F30, -100, 33_333);
        check(DepthMode::WfovUnbinned, ColorResolution::R720p, Fps::F15, -19_700, 66_667);
        check(DepthMode::WfovUnbinned, ColorResolution::R1080p, Fps::F15, 9_200, 66_667);
        // A later depth exposure moves color earlier relative to it.
        assert_eq!(expected_color_offset_usec(DepthMode::NfovUnbinned, ColorResolution::R720p, Fps::F30, 500), -13_500);
    }
}
