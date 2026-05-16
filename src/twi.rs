//! HAL interface to the TWI peripheral.

// Based on twi.rs from nrf-hal-common (https://github.com/nrf-rs/nrf-hal)
// Copyright (c) the nrf-hal contributors
// Licensed under Apache 2.0 or MIT at your option.
//
// Modified to fix transaction() to use bb_suspend for multi-byte reads
// and wait for STOP completion before returning.

use core::ops::Deref;
use embedded_hal::i2c::{self, ErrorKind, ErrorType, I2c, Operation};
use microbit::{
    hal::twi::Pins,
    pac::{GPIO, TWI0, TWI1, twi0},
};

pub use twi0::frequency::FREQUENCY_A as Frequency;

pub struct Twi<T>(T);

impl<T> Twi<T>
where
    T: Instance,
{
    pub fn new(twi: T, pins: Pins, frequency: Frequency) -> Self {
        // Recover a locked I²C bus before enabling the TWI peripheral.
        // If SDA is low the sensor is mid-transaction from a previous reset.
        // Clock SCL up to 9 times until the sensor releases SDA, then send STOP.
        unsafe {
            let scl = pins.scl.pin();
            let sda = pins.sda.pin();
            let gpio = &*GPIO::ptr();

            // SCL as open-drain output, SDA as input — both with pullup.
            gpio.pin_cnf[scl as usize].write(|w| {
                w.dir()
                    .output()
                    .input()
                    .connect()
                    .pull()
                    .pullup()
                    .drive()
                    .s0d1()
                    .sense()
                    .disabled()
            });
            gpio.pin_cnf[sda as usize].write(|w| {
                w.dir()
                    .input()
                    .input()
                    .connect()
                    .pull()
                    .pullup()
                    .drive()
                    .s0d1()
                    .sense()
                    .disabled()
            });

            gpio.outset.write(|w| w.bits(1 << scl)); // release SCL

            if gpio.in_.read().bits() & (1 << sda) == 0 {
                for _ in 0..9 {
                    gpio.outclr.write(|w| w.bits(1 << scl)); // SCL low
                    cortex_m::asm::delay(160); // ~10 µs at 16 MHz
                    gpio.outset.write(|w| w.bits(1 << scl)); // SCL high
                    cortex_m::asm::delay(160);

                    if gpio.in_.read().bits() & (1 << sda) != 0 {
                        break; // SDA released
                    }
                }

                // Generate STOP: SDA low→high while SCL is high.
                gpio.pin_cnf[sda as usize].write(|w| {
                    w.dir()
                        .output()
                        .input()
                        .connect()
                        .pull()
                        .pullup()
                        .drive()
                        .s0d1()
                        .sense()
                        .disabled()
                });
                gpio.outclr.write(|w| w.bits(1 << sda)); // SDA low
                cortex_m::asm::delay(160);
                gpio.outset.write(|w| w.bits(1 << sda)); // SDA high → STOP
                cortex_m::asm::delay(160);
            }
        }

        // The TWIM peripheral requires the pins to be in a mode that is not
        // exposed through the GPIO API, and might it might not make sense to
        // expose it there.
        //
        // Until we've figured out what to do about this, let's just configure
        // the pins through the raw peripheral API. All of the following is
        // safe, as we own the pins now and have exclusive access to their
        // registers.
        for &pin in &[pins.scl.pin(), pins.sda.pin()] {
            unsafe { &*GPIO::ptr() }.pin_cnf[pin as usize].write(|w| {
                w.dir()
                    .input()
                    .input()
                    .connect()
                    .pull()
                    .pullup()
                    .drive()
                    .s0d1()
                    .sense()
                    .disabled()
            });
        }

        // Set pins.
        twi.pselscl
            .write(|w| unsafe { w.bits(pins.scl.pin().into()) });
        twi.pselsda
            .write(|w| unsafe { w.bits(pins.sda.pin().into()) });

        // Set frequency.
        twi.frequency.write(|w| w.frequency().variant(frequency));

        twi.enable.write(|w| w.enable().enabled());

        Self(twi)
    }

    fn send_byte(&self, byte: u8) -> Result<(), Error> {
        // Clear sent event.
        self.0.events_txdsent.write(|w| unsafe { w.bits(0) });

        // Copy data into the send buffer.
        self.0.txd.write(|w| unsafe { w.bits(u32::from(byte)) });

        // Wait until transmission was confirmed.
        while self.0.events_txdsent.read().bits() == 0 {
            // Bail out if we get an error instead.
            if self.0.events_error.read().bits() != 0 {
                self.0.events_error.write(|w| unsafe { w.bits(0) });
                return Err(Error::Transmit);
            }
        }

        // Clear sent event.
        self.0.events_txdsent.write(|w| unsafe { w.bits(0) });

        Ok(())
    }

    fn recv_byte(&self) -> Result<u8, Error> {
        // Wait until something ended up in the buffer.
        while self.0.events_rxdready.read().bits() == 0 {
            // Bail out if it's an error instead of data.
            if self.0.events_error.read().bits() != 0 {
                self.0.events_error.write(|w| unsafe { w.bits(0) });
                return Err(Error::Receive);
            }
        }

        // Read out data.
        let out = self.0.rxd.read().bits() as u8;

        // Clear reception event.
        self.0.events_rxdready.write(|w| unsafe { w.bits(0) });

        Ok(out)
    }

    fn send_stop(&self) -> Result<(), Error> {
        // Clear stopped event.
        self.0.events_stopped.write(|w| unsafe { w.bits(0) });

        // Start stop condition.
        self.0.tasks_stop.write(|w| unsafe { w.bits(1) });

        // Wait until stop was sent.
        while self.0.events_stopped.read().bits() == 0 {
            // Bail out if we get an error instead.
            if self.0.events_error.read().bits() != 0 {
                self.0.events_error.write(|w| unsafe { w.bits(0) });
                return Err(Error::Transmit);
            }
        }

        Ok(())
    }

    /// Write to an I2C slave.
    pub fn write(&mut self, address: u8, buffer: &[u8]) -> Result<(), Error> {
        // Make sure all previously used shortcuts are disabled.
        self.0
            .shorts
            .write(|w| w.bb_stop().disabled().bb_suspend().disabled());

        // Set Slave I2C address.
        self.0
            .address
            .write(|w| unsafe { w.address().bits(address.into()) });

        // Start data transmission.
        self.0.tasks_starttx.write(|w| unsafe { w.bits(1) });

        // Clock out all bytes.
        for byte in buffer {
            self.send_byte(*byte)?;
        }

        // Send stop.
        self.send_stop()?;
        Ok(())
    }

    /// Read from an I2C slave.
    pub fn read(&mut self, address: u8, buffer: &mut [u8]) -> Result<(), Error> {
        // Make sure all previously used shortcuts are disabled.
        self.0
            .shorts
            .write(|w| w.bb_stop().disabled().bb_suspend().disabled());

        // Set Slave I2C address.
        self.0
            .address
            .write(|w| unsafe { w.address().bits(address.into()) });

        // Read into buffer.
        if let Some((last, before)) = buffer.split_last_mut() {
            // If we want to read multiple bytes we need to use the suspend mode.
            if !before.is_empty() {
                self.0.shorts.write(|w| w.bb_suspend().enabled());
            } else {
                self.0.shorts.write(|w| w.bb_stop().enabled());
            }

            // Clear reception event.
            self.0.events_rxdready.write(|w| unsafe { w.bits(0) });

            // Start data reception.
            self.0.tasks_startrx.write(|w| unsafe { w.bits(1) });

            for byte in before.iter_mut() {
                self.0.tasks_resume.write(|w| unsafe { w.bits(1) });
                *byte = self.recv_byte()?;
                // PAN56 condition 2: ensure ≥2× TWI clock period (~5 µs at 400 kHz)
                // between RXDRDY and the next RESUME task to avoid TWI module lock-up.
                cortex_m::asm::delay(80); // 80 cycles ≈ 5 µs at 16 MHz
            }

            self.0.shorts.write(|w| w.bb_stop().enabled());
            cortex_m::asm::delay(80);
            self.0.tasks_resume.write(|w| unsafe { w.bits(1) });
            *last = self.recv_byte()?;
        } else {
            self.send_stop()?;
        }

        Ok(())
    }
}

impl<T> ErrorType for Twi<T> {
    type Error = Error;
}

impl<T: Instance> I2c for Twi<T> {
    fn transaction(
        &mut self,
        address: u8,
        operations: &mut [Operation],
    ) -> Result<(), Self::Error> {
        for operation in operations {
            match operation {
                Operation::Read(buffer) => self.read(address, buffer)?,
                Operation::Write(buffer) => self.write(address, buffer)?,
            }
        }
        Ok(())
    }
}

#[derive(Debug)]
pub enum Error {
    Transmit,
    Receive,
}

impl i2c::Error for Error {
    fn kind(&self) -> ErrorKind {
        // TODO
        ErrorKind::Other
    }
}

/// Implemented by all TWIM instances.
pub trait Instance: Deref<Target = twi0::RegisterBlock> + sealed::Sealed {}

mod sealed {
    pub trait Sealed {}
}

impl sealed::Sealed for TWI0 {}
impl Instance for TWI0 {}

impl sealed::Sealed for TWI1 {}
impl Instance for TWI1 {}
