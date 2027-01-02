//! Blocking software I2C on GPIO pins. External pull-ups are recommended.
//! GPIO has no open-drain mode, so each line alternates between input and output low.

use embedded_hal::i2c::{ErrorType, I2c as I2cTrait, NoAcknowledgeSource, Operation};

use crate::delay::Delay;
use crate::gpio::{Flex, Pin, Pull, Speed};
pub use crate::i2c_error::Error;
use crate::Peri;

/// Software I2C configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// SCL target in Hz, clamped to 10–400 kHz. Half periods round up to whole microseconds.
    pub frequency: u32,
    /// Use [`Pull::None`] with external pull-ups or [`Pull::Up`] for short, slow buses.
    pub pull: Pull,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            frequency: 100_000,
            pull: Pull::Up,
        }
    }
}

/// Bit-banged I2C master.
pub struct SoftI2c<'d> {
    scl: Flex<'d>,
    sda: Flex<'d>,
    pull: Pull,
    half_us: u32,
}

impl<'d> SoftI2c<'d> {
    /// Create a bus and attempt recovery if SDA is held low.
    pub fn new(scl: Peri<'d, impl Pin>, sda: Peri<'d, impl Pin>, config: Config) -> Self {
        let frequency = config.frequency.clamp(10_000, 400_000);

        let mut bus = Self {
            scl: Flex::new(scl),
            sda: Flex::new(sda),
            pull: config.pull,
            half_us: 1_000_000u32.div_ceil(2 * frequency),
        };
        bus.release_scl();
        bus.release_sda();
        if bus.sda.is_low() {
            bus.recover();
        }
        bus
    }

    /// Microseconds per SCL half period.
    pub fn half_period_us(&self) -> u32 {
        self.half_us
    }

    /// Blocking write.
    pub fn blocking_write(&mut self, address: u8, bytes: &[u8]) -> Result<(), Error> {
        let mut ops = [Operation::Write(bytes)];
        self.transaction(address, &mut ops)
    }

    /// Blocking read.
    pub fn blocking_read(&mut self, address: u8, bytes: &mut [u8]) -> Result<(), Error> {
        let mut ops = [Operation::Read(bytes)];
        self.transaction(address, &mut ops)
    }

    /// Blocking write followed by a repeated start and a read.
    #[cfg_attr(feature = "highcode", inline(never), link_section = ".highcode")]
    pub fn blocking_write_read(&mut self, address: u8, write: &[u8], read: &mut [u8]) -> Result<(), Error> {
        let mut ops = [Operation::Write(write), Operation::Read(read)];
        self.transaction(address, &mut ops)
    }

    /// Run a blocking transaction.
    fn transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), Error> {
        if address > 0x7f {
            return Err(Error::Address);
        }
        if operations.iter().any(|op| matches!(op, Operation::Read([]))) {
            return Err(Error::ZeroLength);
        }

        if operations.is_empty() {
            return Ok(());
        }

        // Adjacent operations in the same direction share one address phase.
        let result = operations
            .chunk_by_mut(|a, b| matches!(a, Operation::Read(_)) == matches!(b, Operation::Read(_)))
            .try_for_each(|frame| self.frame(address, frame));
        result.and(self.stop())
    }

    fn frame(&mut self, address: u8, frame: &mut [Operation<'_>]) -> Result<(), Error> {
        self.start()?;
        let read = matches!(frame[0], Operation::Read(_));
        if !self.write_byte((address << 1) | u8::from(read))? {
            return Err(Error::NoAcknowledge(NoAcknowledgeSource::Address));
        }
        let count = frame.len();
        for (i, operation) in frame.iter_mut().enumerate() {
            match operation {
                Operation::Write(bytes) => {
                    for &byte in bytes.iter() {
                        if !self.write_byte(byte)? {
                            return Err(Error::NoAcknowledge(NoAcknowledgeSource::Data));
                        }
                    }
                }
                Operation::Read(bytes) => {
                    let len = bytes.len();
                    for (j, byte) in bytes.iter_mut().enumerate() {
                        *byte = self.read_byte(i + 1 < count || j + 1 < len)?;
                    }
                }
            }
        }
        Ok(())
    }

    #[cfg_attr(feature = "highcode", inline(never), link_section = ".highcode")]
    fn release_scl(&mut self) {
        self.scl.set_as_input(self.pull);
    }

    #[cfg_attr(feature = "highcode", inline(never), link_section = ".highcode")]
    fn release_sda(&mut self) {
        self.sda.set_as_input(self.pull);
    }

    #[cfg_attr(feature = "highcode", inline(never), link_section = ".highcode")]
    fn drive_scl_low(&mut self) {
        self.scl.set_low();
        self.scl.set_as_output(Speed::High);
    }

    #[cfg_attr(feature = "highcode", inline(never), link_section = ".highcode")]
    fn drive_sda_low(&mut self) {
        self.sda.set_low();
        self.sda.set_as_output(Speed::High);
    }

    #[cfg_attr(feature = "highcode", inline(never), link_section = ".highcode")]
    fn delay_half(&self) {
        let mut delay = Delay;
        delay.delay_us(self.half_us);
    }

    /// Release SCL and wait until it actually reads high (clock stretching).
    #[cfg_attr(feature = "highcode", inline(never), link_section = ".highcode")]
    fn scl_high(&mut self) -> Result<(), Error> {
        self.release_scl();
        for _ in 0..100_000 {
            if self.scl.is_high() {
                return Ok(());
            }
        }
        Err(Error::Bus)
    }

    fn start(&mut self) -> Result<(), Error> {
        // Idle high, then SDA falling while SCL is high.
        self.release_sda();
        self.scl_high()?;
        self.delay_half();
        self.drive_sda_low();
        self.delay_half();
        self.drive_scl_low();
        self.delay_half();
        Ok(())
    }

    fn stop(&mut self) -> Result<(), Error> {
        // SDA rising while SCL is high.
        self.drive_scl_low();
        self.drive_sda_low();
        self.delay_half();
        let result = self.scl_high();
        self.delay_half();
        self.release_sda();
        self.delay_half();
        result
    }

    /// Send one byte, return whether the slave acknowledged it.
    #[cfg_attr(feature = "highcode", inline(never), link_section = ".highcode")]
    fn write_byte(&mut self, byte: u8) -> Result<bool, Error> {
        for bit in (0..8).rev() {
            if byte & (1 << bit) != 0 {
                self.release_sda();
            } else {
                self.drive_sda_low();
            }
            self.delay_half();
            self.scl_high()?;
            self.delay_half();
            self.drive_scl_low();
            self.delay_half();
        }

        // Ninth clock: release SDA and sample the slave's ACK.
        self.release_sda();
        self.delay_half();
        self.scl_high()?;
        self.delay_half();
        let ack = self.sda.is_low();
        self.drive_scl_low();
        self.delay_half();
        Ok(ack)
    }

    /// Read one byte and send ACK (or NACK for the last byte).
    #[cfg_attr(feature = "highcode", inline(never), link_section = ".highcode")]
    fn read_byte(&mut self, ack: bool) -> Result<u8, Error> {
        let mut byte = 0u8;

        self.release_sda();
        for _ in 0..8 {
            self.delay_half();
            self.scl_high()?;
            self.delay_half();
            byte = (byte << 1) | u8::from(self.sda.is_high());
            self.drive_scl_low();
            self.delay_half();
        }

        // Ninth clock: drive ACK low, or leave SDA released for NACK.
        if ack {
            self.drive_sda_low();
        } else {
            self.release_sda();
        }
        self.delay_half();
        self.scl_high()?;
        self.delay_half();
        self.drive_scl_low();
        self.release_sda();
        self.delay_half();

        Ok(byte)
    }

    /// Clock SCL until a stuck-low SDA is released, then send STOP.
    fn recover(&mut self) {
        for _ in 0..9 {
            self.drive_scl_low();
            self.delay_half();
            let _ = self.scl_high();
            self.delay_half();
        }
        let _ = self.stop();
    }
}

impl ErrorType for SoftI2c<'_> {
    type Error = Error;
}

impl I2cTrait for SoftI2c<'_> {
    fn transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), Self::Error> {
        Self::transaction(self, address, operations)
    }
}
