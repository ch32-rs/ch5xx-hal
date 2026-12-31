use embedded_hal::i2c::NoAcknowledgeSource;

/// Errors a master transfer can return.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[non_exhaustive]
pub enum Error {
    /// Bus error, including a stuck SCL or misplaced START or STOP.
    Bus,
    /// Another master won the bus.
    ArbitrationLoss,
    /// The addressed device, or a written byte, was not acknowledged.
    NoAcknowledge(NoAcknowledgeSource),
    /// A byte arrived before the previous one was read.
    Overrun,
    /// The bus did not reach the expected state within one millisecond.
    Timeout,
    /// The address is wider than 7 bits.
    Address,
    /// A read operation was empty, so there is no byte to NACK.
    ZeroLength,
}

impl embedded_hal::i2c::Error for Error {
    fn kind(&self) -> embedded_hal::i2c::ErrorKind {
        use embedded_hal::i2c::ErrorKind;
        match self {
            Error::Bus => ErrorKind::Bus,
            Error::ArbitrationLoss => ErrorKind::ArbitrationLoss,
            Error::NoAcknowledge(source) => ErrorKind::NoAcknowledge(*source),
            Error::Overrun => ErrorKind::Overrun,
            Error::Timeout => ErrorKind::Other,
            Error::Address | Error::ZeroLength => ErrorKind::Other,
        }
    }
}
