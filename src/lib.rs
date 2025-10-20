// Copyright Open Logistics Foundation
//
// Licensed under the Open Logistics Foundation License 1.3.
// For details on the licensing terms, see the LICENSE file.
// SPDX-License-Identifier: OLFL-1.3

#![no_std]

//! Platform-agnostic embedded-hal driver for the STMicroelectronics LSM6DSOX iNEMO inertial module.
//!
//! Provided functionality is inspired by the C implementation from ST,
//! but tries to provide a higher level interface where possible.
//!
//! To provide measurements the [accelerometer] traits and [measurements] crate are utilized.
//!
//!
//!
//! # Resources
//!
//! [Datasheet](https://www.st.com/resource/en/datasheet/lsm6dsox.pdf)
//!
//! [LSM6DSOX at st.com](https://www.st.com/en/mems-and-sensors/lsm6dsox.html)
//!
//!
//! For application hints please also refer to the
//! [application note](https://www.st.com/resource/en/application_note/an5272-lsm6dsox-alwayson-3d-accelerometer-and-3d-gyroscope-stmicroelectronics.pdf)
//! provided by ST.
//!
//! # Features
//!
//! - [`Accelerometer`](https://docs.rs/accelerometer/latest/accelerometer/trait.Accelerometer.html) trait implementation
//! - [`embedded-hal`](https://crates.io/crates/embedded-hal) I²C support
//! - Gyroscope
//! - Tap recognition
//! - Interrupts
//! - Further features may be added in the future
//!
//! # Examples
//! ```no_run
//! # extern crate embedded_hal;
//! # extern crate embedded_hal_mock;
//! # use embedded_hal::prelude::*;
//! # use embedded_hal_mock::i2c::{Mock as I2cMock, Transaction as I2cTransaction};
//! # use embedded_hal_mock::delay::MockNoop;
//! use accelerometer::Accelerometer;
//! use lsm6dsox::*;
//!
//! # fn main() {
//! # example().unwrap();
//! # }
//! # fn example() -> Result<(), Error> {
//! # let i2c = I2cMock::new(&Vec::new());
//! # let delay = MockNoop::new();
//! let mut lsm = lsm6dsox::Lsm6dsox::new(i2c, SlaveAddress::Low, delay);
//!
//! lsm.setup()?;
//! lsm.set_accel_sample_rate(DataRate::Freq52Hz)?;
//! lsm.set_accel_scale(AccelerometerScale::Accel16g)?;
//! if let Ok(reading) = lsm.accel_norm() {
//!     println!("Acceleration: {:?}", reading);
//! }
//! # Ok(())
//! # }
//! ```
//! # License
//!
//! Open Logistics Foundation License\
//! Version 1.3, January 2023
//!
//! See the LICENSE file in the top-level directory.
//!
//! # Contact
//!
//! Fraunhofer IML Embedded Rust Group - <embedded-rust@iml.fraunhofer.de>

mod accel;
mod gyro;
pub mod register;
pub mod types;

pub use core::fmt::Debug;
pub use register::*;
pub use types::*;

/*pub use accelerometer;
use accelerometer::{
    vector::{F32x3, I16x3},
    Accelerometer, RawAccelerometer,
};*/
use byteorder::{ByteOrder, LittleEndian};
use core::marker::PhantomData;
//use embedded_hal::blocking::{delay::DelayMs, i2c};
//use core::fmt::Debug;
use enumflags2::BitFlags;

/// Representation of a LSM6DSOX. Stores the address and device peripherals.
pub struct Lsm6dsox<I2c>
where
    I2c: AsyncI2c, /*where
                   I2C: i2c::Write + i2c::WriteRead,
                   Delay: DelayMs<u32>,*/
{
    //delay: Delay,
    //addr: u8,
    config: Configuration,
    registers: RegisterAccess<I2c>,
    _e_i2c: PhantomData<()>, // not sure this is needed any longer
}

impl<I2c> Lsm6dsox<I2c>
where
    I2c: AsyncI2c,
    //I2cErr: Debug,
{
    pub fn new(i2c: I2c, addr: SlaveAddress) -> Result<Self, Error> {
        // Construct object
        let s = Self {
            config: Configuration {
                xl_odr: DataRate::PowerDown,
                xl_scale: AccelerometerScale::Accel2g,
                g_odr: DataRate::PowerDown,
                g_scale: GyroscopeScale::Dps250,
            },
            registers: RegisterAccess::new(i2c, addr),
            _e_i2c: PhantomData,
        };
        Ok(s)
    }

    /// Create a new instance of this sensor.
    /*pub fn new(i2c: I2C, address: SlaveAddress, delay: Delay) -> Self {
        Self {
            delay,
            config: Configuration {
                xl_odr: DataRate::PowerDown,
                xl_scale: AccelerometerScale::Accel2g,
                g_odr: DataRate::PowerDown,
                g_scale: GyroscopeScale::Dps250,
            },
            registers: RegisterAccess::new(i2c, address),
        }
    }*/

    /// Destroy the sensor and return the hardware peripherals
    //pub fn destroy(self) -> AsyncI2c {
    //    (self.registers.destroy())
    //}

    /// Check whether the configured Sensor returns its correct id.
    ///
    /// Returns `Ok(id)` if `id` matches the Standard LSM6DSOX id,
    /// `Err(Some(id))` or `Err(None)` if `id` doesn't match or couldn't be read.
    pub async fn check_id(&mut self) -> Result<u8, Option<u8>> {
        match self.registers.read_reg(PrimaryRegister::WHO_AM_I).await {
            Ok(val) => {
                if val == 0x6C {
                    Ok(val)
                } else {
                    Err(Some(val))
                }
            }
            Err(_) => Err(None),
        }
    }

    /// Initializes the sensor.
    ///
    /// A software reset is performed and common settings are applied. The accelerometer and
    /// gyroscope are initialized with [`DataRate::PowerDown`].
    pub async fn setup<D>(&mut self, mut delay: D) -> Result<(), Error>
    where
        D: embedded_hal_async::delay::DelayNs,
    {
        self.update_reg_command(Command::SwReset).await?;

        // Give it 5 tries
        // A delay is necessary here, otherwise reset may never finish because the lsm is too busy.
        let mut ctrl3_c_val = 0xFF;
        for _ in 0..5 {
            delay.delay_ms(10).await;
            ctrl3_c_val = self.registers.read_reg(PrimaryRegister::CTRL3_C).await?;
            if ctrl3_c_val & 1 == 0 {
                break;
            }
        }

        if ctrl3_c_val & 1 != 0 {
            Err(Error::ResetFailed)
        } else {
            /* Disable I3C interface */
            self.registers
                .update_reg(PrimaryRegister::CTRL9_XL, 0x02, 0x02)
                .await?;
            self.registers
                .update_reg(PrimaryRegister::I3C_BUS_AVB, 0x00, 0b0001_1000)
                .await?;

            /* Enable Block Data Update */
            self.registers
                .update_reg(PrimaryRegister::CTRL3_C, 0b0100_0000, 0b0100_0000)
                .await?;

            self.set_accel_sample_rate(self.config.xl_odr).await?;
            self.set_accel_scale(self.config.xl_scale).await?;
            self.set_gyro_sample_rate(self.config.g_odr).await?;
            self.set_gyro_scale(self.config.g_scale).await?;

            /* Wait stable output */
            delay.delay_ms(100).await;

            Ok(())
        }
    }

    /// Checks the interrupt status of all possible sources.
    ///
    /// The interrupt flags will be cleared after this check, or according to the LIR mode of the specific source.
    pub async fn check_interrupt_sources(&mut self) -> Result<BitFlags<InterruptCause>, Error> {
        let all_int_src = self
            .registers
            .read_reg(PrimaryRegister::ALL_INT_SRC)
            .await?;
        let flags = BitFlags::from_bits(all_int_src).map_err(|_| Error::InvalidData)?;

        Ok(flags)
    }

    /// Sets both Accelerometer and Gyroscope in power-down mode.
    pub async fn power_down_mode(&mut self) -> core::result::Result<(), Error> {
        self.update_reg_command(Command::SetDataRateXl(DataRate::PowerDown))
            .await?;
        self.config.xl_odr = DataRate::PowerDown;

        self.update_reg_command(Command::SetDataRateG(DataRate::PowerDown))
            .await?;
        self.config.g_odr = DataRate::PowerDown;

        Ok(())
    }

    /// Maps an available interrupt source to a available interrupt line.
    ///
    /// Toggles whether a interrupt source will generate interrupts on the specified line.
    ///
    /// Note: Interrupt sources [SHUB](InterruptSource::SHUB) and [Timestamp](InterruptSource::Timestamp) are not available on both [interrupt lines](InterruptLine).
    ///
    /// Interrupts need to be enabled globally for a mapping to take effect. See [`Lsm6dsox::enable_interrupts()`].
    pub async fn map_interrupt(
        &mut self,
        int_src: InterruptSource,
        int_line: InterruptLine,
        active: bool,
    ) -> Result<(), types::Error> {
        // TODO track interrupt mapping state in config
        //  This would allow us to automatically enable or disable interrupts globally.

        match (int_line, int_src) {
            (InterruptLine::INT1, InterruptSource::Timestamp) => Err(Error::NotSupported),
            (InterruptLine::INT2, InterruptSource::SHUB) => Err(Error::NotSupported),
            (_, _) => {
                self.update_reg_command(Command::MapInterrupt(int_line, int_src, active))
                    .await
            }
        }
    }

    /// Enable basic interrupts
    ///
    /// Enables/disables interrupts for 6D/4D, free-fall, wake-up, tap, inactivity.
    pub async fn enable_interrupts(&mut self, enabled: bool) -> Result<(), Error> {
        self.update_reg_command(Command::InterruptEnable(enabled))
            .await
    }

    /// Updates a register according to a given [`Command`].
    async fn update_reg_command(&mut self, command: Command) -> Result<(), Error> {
        self.registers
            .update_reg(command.register(), command.bits(), command.mask())
            .await
    }

    /// Gives direct access to the internal sensor registers
    ///
    /// # Safety
    /// Directly accessing the internal registers may misconfigure the sensor or invalidate some
    /// of the assumptions made in the driver implementation. It is mainly provided to allow
    /// configuring the machine learning core with a configuration generated from an external tool
    /// but it may also be useful for testing, debugging, prototyping or to use features which have
    /// not been implemented on a higher level.
    pub unsafe fn register_access(&mut self) -> &mut RegisterAccess<I2c> {
        &mut self.registers
    }
}
