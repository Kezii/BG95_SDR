//! QTimer frame 0 as an `embassy_time_driver::Driver` — **polled mode**.
//!
//! # Why polled, in one paragraph
//!
//! Taking a timer interrupt on the Q6 needs three things that no held image
//! gives us: the `EVB`/`IMASK` programming inside `QDSP6SS` (`svd/mss_hexagon.svd`
//! has no `qdsp6ss_pub` layout, and `reports/reimpl/02_boot_images.md` §7 notes
//! the Q6SS config table is SBL1-written and in no image), the L2VIC
//! enable/clear registers (`svd/specs/mss/l2vic.yaml` publishes only `0x400`/`0x480`/
//! `0x500`, roles unknown — see [`super::l2vic`]), and the source→Q6 line
//! mapping (`[U]`). Any one of those guessed wrong ends in an interrupt storm on
//! a core with no handler, i.e. a hang nobody can debug before there is a
//! console. A polled driver needs **one** proven register.
//!
//! # What is used
//!
//! Exactly the register pair the shipping DSP firmware itself reads, and in the
//! same order. `svd/specs/mss/qtmr.yaml` is `confidence: high` on this and
//! nothing else in the frame page:
//!
//! * `0x000` `CNTPCT_LO` — low half of the free-running 64-bit counter;
//! * `0x004` `CNTPCT_HI` — high half, used as a **seqlock**: the stock code
//!   reads `0x004`, `0x000`, `0x004` and retries if the high half moved
//!   (`rflm_ccs_rf_seq.c:29`, `unassigned.c:1057-1059`).
//!
//! "Nothing else in the frame page is touched, so enable/compare/clear offsets
//! are deliberately not published" (same spec) — so this driver writes **no**
//! QTimer register at all. It does not program a compare, does not touch
//! `CNTP_CTL`, and does not enable an L2VIC source.
//!
//! # The contract this imposes on the firmware main loop
//!
//! `now()` works anywhere. Timers only fire when somebody calls
//! [`DspTimer::poll`], and `embassy-executor`'s `platform-spin` `Executor::run()`
//! is `loop { executor.poll() }` — it never returns, so nothing outside the loop
//! can call `poll()` for you. Two working shapes:
//!
//! ```ignore
//! // (1) drive the raw executor yourself — preferred.
//! static EXECUTOR: StaticCell<embassy_executor::raw::Executor> = StaticCell::new();
//! let executor = EXECUTOR.init(embassy_executor::raw::Executor::new());
//! executor.spawner().spawn(my_task()).unwrap();
//! loop {
//!     unsafe { executor.poll() };   // run ready tasks
//!     TIMER.poll();                 // wake tasks whose deadline passed
//! }
//!
//! // (2) or, with `Executor::run()`, keep a self-waking task in the pool:
//! #[embassy_executor::task]
//! async fn ticker() -> ! {
//!     loop {
//!         TIMER.poll();
//!         // Yield so the other tasks get polled, without sleeping on the timer.
//!         core::future::poll_fn(|cx| { cx.waker().wake_by_ref(); core::task::Poll::Ready(()) }).await;
//!     }
//! }
//! ```
//!
//! Poll latency is one loop iteration — the executor's own `WFE`/sleep machinery
//! is not involved on this core (`platform-spin` has no `__pender`).
//!
//! # Interrupt mode, later
//!
//! [`DspTimer::on_interrupt`] exists and does the right thing for an
//! interrupt-driven future (drain the queue, re-arm if a compare register is
//! ever programmed), and [`DspTimer::init_irq`] is where an interrupt mode would
//! be enabled. `init_irq` is documented as **not implemented** and returns
//! `false` today rather than writing an unverified compare/control offset.

use core::cell::{Cell, RefCell};
use core::task::Waker;

use critical_section::Mutex;
use embassy_time_driver::Driver;
use embassy_time_queue_utils::Queue;

use super::l2vic::L2Vic;
use crate::tick;

/// QTimer frame 0 base in the DSP **virtual** address space.
///
/// `0xEC12_1000` = `MSS_TOP (0xEC00_0000)` + `0x121000` from the MSS HWIO table
/// (`qdsp6sw.elf` @0x803383e8, `svd/specs/mss/qtmr.yaml`); this is what the stock
/// DSP code uses (`maybe_timer_base_addr = 0xEC12_0000` + frame stride).
///
/// With the Q6 **MMU off** the same frame is at physical [`MSS_QTMR_F0_PA`].
pub const MSS_QTMR_F0_BASE: usize = bg95_pac::dsp::MssQtmrF0::ADDR;

/// Short alias of [`MSS_QTMR_F0_BASE`] (frame 0, virtual).
pub const QTMR_F0_BASE: usize = MSS_QTMR_F0_BASE;

/// QTimer frame 0 base in the DSP **physical** address space (`0x0412_1000`).
///
/// `reports/reimpl/01_soc.md` §3.2 item 2 and `sim/dsp/README.md` (the simulator
/// maps `0x0412_0000`+ and calls it `QTimer AC + 3 frames`). Use this with
/// [`DspTimer::new_at`] when the image runs with the MMU off.
pub const MSS_QTMR_F0_PA: usize = 0x0412_1000;

/// Short alias of [`MSS_QTMR_F0_PA`] (frame 0, physical).
pub const QTMR_F0_PA: usize = MSS_QTMR_F0_PA;

/// `CNTPCT_LO` — low half of the free-running 64-bit frame counter.
/// `svd/specs/mss/qtmr.yaml` CNTPCT_LO offset 0x000, `confidence: high`.
const CNTPCT_LO: usize = 0x000;

/// `CNTPCT_HI` — high half; doubles as the seqlock word.
/// `svd/specs/mss/qtmr.yaml` CNTPCT_HI offset 0x004, `confidence: high`.
const CNTPCT_HI: usize = 0x004;

/// How many seqlock retries [`DspTimer::counter`] attempts before giving up.
///
/// The high half changes once every `2^32 / 19.2 MHz ≈ 223 s`, so in practice the
/// loop runs once; the bound exists so a wedged read cannot hang the boot.
const SEQLOCK_RETRIES: u32 = 8;

/// The single timer queue this driver owns (`embassy`'s "simplest" pattern).
static QUEUE: Mutex<RefCell<Queue>> = Mutex::new(RefCell::new(Queue::new()));

/// Deadline of the earliest queued waker, in embassy ticks; `u64::MAX` = none.
///
/// Kept so a polling loop can decide how long it may do other work without
/// re-draining the queue. A `Cell` in a critical section rather than an
/// `AtomicU64`: the Hexagon target has no `target_has_atomic="64"`
/// (`rustc --print cfg --target hexagon-unknown-none-elf`).
static NEXT_DEADLINE: Mutex<Cell<u64>> = Mutex::new(Cell::new(u64::MAX));

/// QTimer frame 0 as a polled embassy time driver.
///
/// Holds the block base so the same driver works with the MMU on
/// ([`QTMR_F0_BASE`]) and off ([`QTMR_F0_PA`]).
#[derive(Debug, Clone, Copy)]
pub struct DspTimer {
    base: usize,
}

impl DspTimer {
    /// The contract's constructor: frame 0 in the DSP **virtual** address space.
    ///
    /// Use [`Self::new_at`] with [`QTMR_F0_PA`] when the image runs with the Q6
    /// MMU off (the usual case today).
    pub const fn new() -> Self {
        Self {
            base: QTMR_F0_BASE,
        }
    }

    /// Frame 0 (or any QTimer frame) at an explicit base.
    ///
    /// `base` must be the `0x1000`-byte frame page, e.g. `QTMR_F0_PA`
    /// (`0x0412_1000`, MMU off), `QTMR_F0_BASE` (`0xEC12_1000`, MMU on), or
    /// `frame + 0x2000`/`+0x3000` for frames 1 and 2
    /// (`svd/specs/mss/qtmr.yaml` instances).
    ///
    /// # Safety contract (not `unsafe`: no MMIO happens here)
    ///
    /// The caller vouches that `base` is a QTimer frame reachable from the DSP;
    /// the driver then does volatile 32-bit reads at `base + 0x000` and
    /// `base + 0x004` only.
    pub const fn new_at(base: usize) -> Self {
        Self { base }
    }

    /// The base this instance was built with.
    pub const fn base(&self) -> usize {
        self.base
    }

    /// Prepare the driver. **Polled mode: programs nothing.**
    ///
    /// `vic` is accepted to keep the CONTRACT §2.2 signature and so that callers
    /// do not change when interrupt mode lands, but it is **not touched**: the
    /// L2VIC has no recovered enable register (`super::l2vic`) and the Q6
    /// `EVB`/`IMASK` sequence is not recovered either, so arming a source here
    /// could only produce an interrupt nobody can clear.
    ///
    /// The counter is read once, both to prove the frame is reachable and to
    /// fail loudly (a bus abort) at a known point rather than inside the first
    /// `now()` call.
    pub fn init(&self, vic: &mut L2Vic) {
        let _ = vic; // intentionally untouched: see the doc comment
        let _ = self.counter();
    }

    /// The raw 64-bit free-running counter (19.2 MHz basis).
    ///
    /// Seqlock read exactly as the stock DSP firmware does it: `HI`, `LO`, `HI`,
    /// retry while the high half moved. Bounded by [`SEQLOCK_RETRIES`]; on
    /// exhaustion the last sample is returned rather than spinning forever.
    pub fn counter(&self) -> u64 {
        let mut tries = 0u32;
        loop {
            let hi1 = self.read(CNTPCT_HI);
            let lo = self.read(CNTPCT_LO);
            let hi2 = self.read(CNTPCT_HI);
            if hi1 == hi2 {
                return ((hi1 as u64) << 32) | (lo as u64);
            }
            tries += 1;
            if tries >= SEQLOCK_RETRIES {
                // Take the newer high half with the low half we already have.
                return ((hi2 as u64) << 32) | (lo as u64);
            }
        }
    }

    /// Drain every expired waker. **The firmware main loop must call this.**
    ///
    /// Wakes all tasks whose deadline has passed and records the next deadline.
    /// Cheap when the queue is empty (one critical section, no MMIO beyond the
    /// counter read).
    pub fn poll(&self) {
        let now = tick::counter_to_ticks(self.counter());
        critical_section::with(|cs| {
            let next = QUEUE.borrow(cs).borrow_mut().next_expiration(now);
            NEXT_DEADLINE.borrow(cs).set(next);
        });
    }

    /// Earliest deadline in embassy ticks, or `u64::MAX` if the queue is empty.
    ///
    /// Updated by [`Self::poll`] and by [`DspTimer::schedule_wake`]; a loop that
    /// wants to idle can compare it with [`Driver::now`].
    pub fn next_deadline(&self) -> u64 {
        critical_section::with(|cs| NEXT_DEADLINE.borrow(cs).get())
    }

    /// IRQ-handler body for a future interrupt mode.
    ///
    /// Today it is exactly [`Self::poll`]: there is no compare register to
    /// re-arm (none is recovered), so the "handler" is the same drain. If an
    /// interrupt mode is ever enabled, this is where `CNTP_CVAL` would be pushed
    /// to [`Self::next_deadline`].
    pub fn on_interrupt(&self) {
        self.poll();
    }

    /// Enable interrupt mode: **not implemented**, returns `false`.
    ///
    /// Doing this honestly needs the QTimer compare/control offsets for the MSS
    /// instance (the A7 spec `svd/specs/a7/qtmr.yaml` has them at `0x020`/
    /// `0x02C`, but `svd/specs/mss/qtmr.yaml` explicitly declines to publish
    /// them for this instance), the L2VIC enable register, and the Q6
    /// `EVB`/`IMASK` programming. None is recovered, so this refuses instead of
    /// writing a guessed offset. `true` would mean "polling is no longer
    /// required".
    pub fn init_irq(&self, vic: &mut L2Vic) -> bool {
        let _ = vic;
        false
    }

    #[inline(always)]
    fn read(&self, off: usize) -> u32 {
        // SAFETY: `off` is 0x000 or 0x004 of a QTimer frame (the only two offsets
        // svd/specs/mss/qtmr.yaml publishes) and `base` is a frame base passed to
        // `new_at`. Volatile: free-running hardware counter.
        unsafe { core::ptr::read_volatile((self.base + off) as *const u32) }
    }
}

impl Default for DspTimer {
    fn default() -> Self {
        Self::new()
    }
}

impl Driver for DspTimer {
    /// Free-running counter scaled to embassy ticks (19.2 MHz → tick rate).
    ///
    /// Monotonic (the counter is), never faults for a valid base, and does not
    /// depend on [`Self::init`] having run — the frame counter free-runs from
    /// reset, which is why no `CNTP_CTL` write is needed for `now()`.
    #[inline]
    fn now(&self) -> u64 {
        tick::counter_to_ticks(self.counter())
    }

    /// Record the waker and its deadline. **Arms no hardware.**
    ///
    /// The waker is woken by [`DspTimer::poll`] once `now() >= at`, so the
    /// latency is whatever the main loop's poll period is (documented in the
    /// module docs). A deadline in the past is woken by the next `poll()`, not
    /// during this call: waking from inside `schedule_wake` would re-enter the
    /// executor, which the queue API does not expect.
    fn schedule_wake(&self, at: u64, waker: &Waker) {
        critical_section::with(|cs| {
            let mut queue = QUEUE.borrow(cs).borrow_mut();
            if queue.schedule_wake(at, waker) {
                // Track the earliest deadline so `next_deadline()` stays honest.
                let next = NEXT_DEADLINE.borrow(cs).get();
                if at < next {
                    NEXT_DEADLINE.borrow(cs).set(at);
                }
            }
        });
    }
}
