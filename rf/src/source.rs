//! The producer's view of the RF source: one `arm`, one block at a time.
//!
//! There is no continuous hardware producer on this part. The RXFE bridge is a
//! **one-shot copy-out**: program `{count, dma}`, arm `0xF040`, the engine
//! completes and auto-clears, and a second block needs a second arm
//! (`path_CD` §5/§6, `path_CM` §0). The trait is therefore polled, not
//! streaming, and `arm` is explicit so the cost (and the lost in-flight
//! capture) is visible at every call site.
//!
//! Two implementations are expected:
//!
//! * **RXFE direct** — `arm` is the bridge cycle plus the source-arm sequence
//!   ([`crate::rxfe::sample_path_arm`]); the DMA writes the ring, so
//!   `poll_block` only waits for `0xF048` to clear. Proven destination, source
//!   not yet live (`path_CF` 3.3/3.11).
//! * **ACQUIRE + copy** — `arm` posts the FTM ACQUIRE, the FTM loop fills
//!   `buf0`, and `poll_block` copies `buf0` into the ring. Proven data
//!   (`path_CF` b29/b32), open clock.
//!
//! A zero block is **not** data by default: every arm-only boot in the
//! evidence wrote zeros because the source was idle (`path_CM` §11.6). The
//! helper [`is_zero_fill`] lets a producer count that case instead of shipping
//! silence as IQ.

use crate::error::RfResult;
use crate::format::FormatWord;

/// A one-shot IQ block source.
pub trait IqSource {
    /// Arm the source for exactly one block.
    ///
    /// Must be `Ok(())` before [`IqSource::poll_block`] can return a block.
    /// Re-arming aborts an in-flight capture (the submit body clears the enable
    /// before it waits), so a caller must not arm twice for one block.
    fn arm(&mut self) -> RfResult<()>;

    /// Poll for the armed block.
    ///
    /// Returns the number of bytes written to `out`; a conforming
    /// implementation returns **exactly** [`IqSource::block_bytes`] or one of
    /// [`RfError::NotReady`], [`RfError::Busy`], [`RfError::Timeout`],
    /// [`RfError::NoSource`]. It never returns a partial block.
    fn poll_block(&mut self, out: &mut [u8]) -> RfResult<usize>;

    /// Stop/disarm the source. The default is a no-op (an idle engine is
    /// already disarmed when its enable bit auto-clears).
    fn stop(&mut self) -> RfResult<()> {
        Ok(())
    }

    /// The format the source produces (declared, not measured).
    fn format(&self) -> FormatWord;

    /// Bytes per block; `poll_block` returns this on success.
    fn block_bytes(&self) -> usize;
}

/// True when every byte is zero.
///
/// Diagnostic only: a real capture of a silent input is legal, but on this
/// bench an all-zero block after an arm has always meant "the source was
/// idle", never "the receiver heard nothing" (`path_CF` §3.11, `path_CM`
/// §11.6). A producer should increment a `zero_fill` counter and keep the
/// block out of the IQ stream unless it can prove the source was live.
pub fn is_zero_fill(block: &[u8]) -> bool {
    block.iter().all(|&b| b == 0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::RfError;
    use crate::format::{FMT_16SC, RATE_KHZ_MEASURED};
    use crate::ring::{MemRing, RingConsumer, RingMem, RingProducer};
    use crate::smem;
    use core::cell::RefCell;

    const BLK: usize = 0x100;
    const RING: usize = 0x1000;

    /// A deterministic stand-in for a live source: one block per `arm`.
    struct PatternSource {
        next: u8,
        armed: bool,
    }

    impl IqSource for PatternSource {
        fn arm(&mut self) -> RfResult<()> {
            if self.armed {
                return Err(RfError::Busy);
            }
            self.armed = true;
            Ok(())
        }
        fn poll_block(&mut self, out: &mut [u8]) -> RfResult<usize> {
            if !self.armed {
                return Err(RfError::NotReady);
            }
            if out.len() < BLK {
                return Err(RfError::BadArgument);
            }
            for (i, v) in out[..BLK].iter_mut().enumerate() {
                *v = self.next.wrapping_add(i as u8);
            }
            self.next = self.next.wrapping_add(1);
            self.armed = false;
            Ok(BLK)
        }
        fn format(&self) -> FormatWord {
            FormatWord::new(FMT_16SC, 0, RATE_KHZ_MEASURED)
        }
        fn block_bytes(&self) -> usize {
            BLK
        }
    }

    struct Shared(RefCell<MemRing<RING>>);

    impl Shared {
        fn new() -> Self {
            Self(RefCell::new(MemRing::new()))
        }
    }

    impl RingMem for &Shared {
        fn load_word(&self, index: usize) -> u32 {
            self.0.borrow().load_word(index)
        }
        fn store_word(&mut self, index: usize, value: u32) {
            self.0.borrow_mut().store_word(index, value)
        }
        fn write_data(&mut self, offset: usize, bytes: &[u8]) {
            self.0.borrow_mut().write_data(offset, bytes)
        }
        fn read_data(&self, offset: usize, out: &mut [u8]) {
            self.0.borrow().read_data(offset, out)
        }
        fn fence(&mut self) {
            self.0.borrow_mut().fence()
        }
    }

    #[test]
    fn a_source_drives_the_ring_end_to_end() {
        let s = Shared::new();
        let mut p = RingProducer::new(
            &s,
            smem::RING_OFF,
            RING,
            BLK,
            FormatWord::new(FMT_16SC, 0, RATE_KHZ_MEASURED),
        )
        .unwrap();
        p.init();
        let mut src = PatternSource { next: 0, armed: false };
        let mut buf = [0u8; BLK];
        for _ in 0..4 {
            src.arm().unwrap();
            let n = src.poll_block(&mut buf).unwrap();
            assert_eq!(n, src.block_bytes());
            assert!(!is_zero_fill(&buf[..n]));
            p.publish(&buf[..n]).unwrap();
        }
        assert_eq!(p.snapshot().unwrap().seq, 4);

        let mut c = RingConsumer::new(&s, smem::RING_OFF).unwrap();
        let mut out = [0u8; BLK];
        for i in 0..4u8 {
            assert_eq!(c.read_block(&mut out).unwrap(), BLK);
            for (j, v) in out.iter().enumerate() {
                assert_eq!(*v, i.wrapping_add(j as u8));
            }
        }
        assert_eq!(c.read_block(&mut out), Err(RfError::NotReady));
    }

    #[test]
    fn arm_is_required_and_not_reentrant() {
        let mut s = PatternSource { next: 0, armed: false };
        let mut b = [0u8; BLK];
        assert_eq!(s.poll_block(&mut b), Err(RfError::NotReady));
        s.arm().unwrap();
        assert_eq!(s.arm(), Err(RfError::Busy));
        assert_eq!(s.arm(), Err(RfError::Busy));
        assert_eq!(s.poll_block(&mut b).unwrap(), BLK);
        assert_eq!(s.poll_block(&mut b), Err(RfError::NotReady));
    }

    #[test]
    fn the_zero_fill_signature_is_detected() {
        assert!(is_zero_fill(&[0u8; 16]));
        let mut b = [0u8; 16];
        b[15] = 1;
        assert!(!is_zero_fill(&b));
    }
}
