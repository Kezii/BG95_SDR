//! Errors for the IQ-path contracts.
//!
//! No error carries data: the firmware images are `panic = "abort"` and the
//! caller counts/reports, it does not format. A loss must be *reported*, never
//! hidden (`path_BY` §1.5), so every loss has its own variant.

/// Result alias used by this crate.
pub type RfResult<T> = Result<T, RfError>;

/// A recoverable IQ-path failure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RfError {
    /// No block is available yet (producer has not published, or the consumer
    /// read everything).
    NotReady,
    /// The hardware/engine is still busy (e.g. RXFE `0xF048` not clear).
    Busy,
    /// A bounded poll expired.
    Timeout,
    /// The producer's ring was full: the block was dropped (drop-newest) and
    /// `overflow` was incremented; `head` did not move.
    Overflow,
    /// The ring header magic/version/size/base is not the contract.
    BadHeader,
    /// The `format` word is not a sample format this build understands.
    BadFormat,
    /// A size, offset or alignment violates the contract.
    BadArgument,
    /// The capture completed but the source delivered no samples: the arm-only
    /// zero-fill of `path_CF` 3.3/3.11 / `path_CM` §11.6.
    NoSource,
    /// The requested operation exists in the interface but its encoding is not
    /// in held evidence (SDR105 script / A2 program).
    Unsupported,
}
