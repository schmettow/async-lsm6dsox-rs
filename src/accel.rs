// Copyright Open Logistics Foundation
//
// Licensed under the Open Logistics Foundation License 1.3.
// For details on the licensing terms, see the LICENSE file.
// SPDX-License-Identifier: OLFL-1.3

//use accelerometer::Vector;
use super::*;
use core::convert::TryFrom;
use measurements::Acceleration;
//use accelerometer::{Component, F32x3, I16x3, Vector};

impl<I2c> Lsm6dsox<I2c>
//impl<I2c> Lsm6dsox<I2c>
where
    I2c: AsyncI2c,
{
    //type Error = Error;

    pub async fn accel_norm(&mut self) -> Result<Accel3, Error> {
        // First read the status register to determine if data is available,
        // if so, read the six bytes of data and convert it.
        let data_rdy = self.registers.read_reg(PrimaryRegister::STATUS_REG).await?;
        if (data_rdy & 0b0000_0001) == 0 {
            // check if XLDA bit is set in STATUS_REG
            Err(Error::NoDataReady)
        } else {
            let mut data_raw: [u8; 6] = [0; 6]; // All 3 axes x, y, z i16 values, decoded little endian, 2nd Complement
            self.registers
                .read_regs(PrimaryRegister::OUTX_L_A, &mut data_raw)
                .await?;
            let mut data: [f32; 3] = [0.0; 3];
            let factor = self.config.xl_scale.to_factor();
            // Now convert the raw i16 values to f32 engineering units
            for i in 0..3 {
                data[i] = LittleEndian::read_i16(&data_raw[i * 2..i * 2 + 2]) as f32 * factor
            }
            let accel3 = Accel3 {
                x: Acceleration::from_meters_per_second_per_second(data[0].into()),
                y: Acceleration::from_meters_per_second_per_second(data[1].into()),
                z: Acceleration::from_meters_per_second_per_second(data[0].into()),
            };
            Ok(accel3)
        }
    }

    pub async fn sample_rate(&mut self) -> Result<f32, Error> {
        // Read the sample rate first, update the config if necessary and then report the current rate.
        // Since the user shouldn't have to update the config manually,
        // this is done here in case the config differs from the device state (which it shouldn't, but who knows).
        // It may be better to only query the config here if this function is called often.
        let sample_rate_raw = self.registers.read_reg(PrimaryRegister::CTRL1_XL).await?;
        let sample_rate =
            DataRate::try_from(sample_rate_raw & 0xF0).map_err(|_| Error::NotSupported)?;
        self.config.xl_odr = sample_rate;
        Ok(sample_rate.into())
    }

    pub async fn accel_raw(&mut self) -> Result<[i16; 3], Error> {
        // First read the status register to determine if data is available,
        // if so, read the six bytes of data and convert it.
        let data_rdy = self.registers.read_reg(PrimaryRegister::STATUS_REG).await?;
        if (data_rdy & 0b0000_0001) == 0 {
            // check if XLDA bit is set in STATUS_REG
            Err(Error::NoDataReady)
        } else {
            let mut data_raw: [u8; 6] = [0; 6]; // All 3 axes x, y, z i16 values, decoded little endian, 2nd Complement
            self.registers
                .read_regs(PrimaryRegister::OUTX_L_A, &mut data_raw)
                .await?;
            let mut data: [i16; 3] = [0; 3];
            // Now convert the raw i16 values to f32 engineering units
            for i in 0..3 {
                data[i] = LittleEndian::read_i16(&data_raw[i * 2..i * 2 + 2])
            }

            Ok([data[0], data[1], data[2]])
        }
    }
}

impl<I2c> Lsm6dsox<I2c>
where
    I2c: AsyncI2c,
    //I2cErr: Debug,
    /*impl<I2C, Delay> Lsm6dsox<I2C, Delay>
    where
        I2C: i2c::Write + i2c::WriteRead,
        Delay: DelayMs<u32>,*/
{
    /// Sets the measurement output rate.
    pub async fn set_accel_sample_rate(&mut self, data_rate: DataRate) -> Result<(), Error> {
        self.update_reg_command(Command::SetDataRateXl(data_rate))
            .await?;
        self.config.xl_odr = data_rate;
        Ok(())
    }

    /// Sets the acceleration measurement range.
    ///
    /// Values up to this scale will be reported correctly.
    pub async fn set_accel_scale(&mut self, scale: AccelerometerScale) -> Result<(), Error> {
        self.update_reg_command(Command::SetAccelScale(scale))
            .await?;
        self.config.xl_scale = scale;
        Ok(())
    }

    /// Sets up double-tap recognition and enables Interrupts on INT2 pin.
    ///
    /// Configures everything necessary to reasonable defaults.
    /// This includes setting the accelerometer scale to 2G, configuring power modes, setting values for thresholds
    /// and optionally mapping a interrupt pin, maps only single-tap or double-tap to the pin.
    pub async fn setup_tap_detection(
        &mut self,
        tap_cfg: TapCfg,
        tap_mode: TapMode,
        int_line: Option<InterruptLine>,
    ) -> Result<(), Error> {
        /* Set Output Data Rate */
        self.update_reg_command(Command::SetDataRateXl(DataRate::Freq104Hz))
            .await?;
        // Output data rate and full scale could be set with one register update, maybe change this
        /* Set full scale */
        self.update_reg_command(Command::SetAccelScale(AccelerometerScale::Accel2g))
            .await?;
        self.config.xl_scale = AccelerometerScale::Accel2g;

        /*
        Set XL_ULP_EN = 1 and XL_HM_MODE = 0 = high-performance mode
        Refer to application note table 8 and 9 for further information on operating modes.
        */
        self.registers
            .update_reg(PrimaryRegister::CTRL5_C, 0b1000_0000, 0b1000_0000)
            .await?;
        self.registers
            .update_reg(PrimaryRegister::CTRL6_C, 0b0000_0000, 0b0000_0000)
            .await?;

        /* Enable tap detection */
        self.update_reg_command(Command::TapEnable(tap_cfg)).await?;

        /* Set tap threshold 0x08 = 500mg for configured FS_XL*/
        self.update_reg_command(Command::TapThreshold(Axis::X, 0x08))
            .await?;
        self.update_reg_command(Command::TapThreshold(Axis::Y, 0x08))
            .await?;
        self.update_reg_command(Command::TapThreshold(Axis::Z, 0x08))
            .await?;

        self.update_reg_command(Command::TapDuration(0x07)).await?;
        self.update_reg_command(Command::TapQuiet(0x03)).await?;
        self.update_reg_command(Command::TapShock(0x03)).await?;

        self.update_reg_command(Command::TapMode(tap_mode)).await?;

        /* Enable Interrupts */
        if let Some(int_line) = int_line {
            self.update_reg_command(Command::InterruptEnable(true))
                .await?; // This must always be enabled
            match (tap_mode, int_line) {
                (TapMode::Single, line) => {
                    self.update_reg_command(Command::MapInterrupt(
                        line,
                        InterruptSource::SingleTap,
                        true,
                    ))
                    .await?
                }
                (TapMode::SingleAndDouble, line) => {
                    self.update_reg_command(Command::MapInterrupt(
                        line,
                        InterruptSource::DoubleTap,
                        true,
                    ))
                    .await?
                }
            }
        }
        Ok(())
    }

    /// Checks the tap source register.
    ///
    /// - The Register will be cleared according to the LIR setting.
    /// - The interrupt flag will be cleared after this check, or according to the LIR mode.
    /// - If LIR is set to `False` the interrupt will be set for the quiet-time window and clears automatically after that.
    pub async fn check_tap(&mut self) -> Result<BitFlags<TapSource>, Error> {
        let buf = self.registers.read_reg(PrimaryRegister::TAP_SRC).await?;

        BitFlags::from_bits(buf).map_err(|_| Error::InvalidData)
    }

    /// Sets the tap Threshold for each individual axis.
    ///
    /// [...] [These registers] are used to select the unsigned threshold value used to detect
    /// the tap event on the respective axis. The value of 1 LSB of these 5 bits depends on the selected accelerometer
    /// full scale: 1 LSB = (FS_XL)/(2⁵). The unsigned threshold is applied to both positive and negative slope data.[^note]
    ///
    /// [^note]: Definition from the LSM6DSOX Application Note
    pub async fn set_tap_threshold(&mut self, x: u8, y: u8, z: u8) -> Result<(), Error> {
        self.update_reg_command(Command::TapThreshold(Axis::X, x))
            .await?;
        self.update_reg_command(Command::TapThreshold(Axis::Y, y))
            .await?;
        self.update_reg_command(Command::TapThreshold(Axis::Z, z))
            .await
    }

    /// Sets the duration of maximum time gap for double tap recognition. Default value: `0b0000`
    ///
    /// In the double-tap case, the Duration time window defines the maximum time between two consecutive detected
    /// taps. The Duration time period starts just after the completion of the Quiet time of the first tap. The `DUR[3:0]` bits
    /// of the `INT_DUR2` register are used to set the Duration time window value: the default value of these bits is `0000b`
    /// and corresponds to `16/ODR_XL` time, where `ODR_XL` is the accelerometer output data rate. If the `DUR[3:0]` bits
    /// are set to a different value, 1 LSB corresponds to `32/ODR_XL` time.[^note]
    ///
    /// [^note]: Definition from the LSM6DSOX Application Note
    pub async fn set_tap_duration(&mut self, dur: u8) -> Result<(), Error> {
        self.update_reg_command(Command::TapDuration(dur)).await
    }

    /// Sets the expected quiet time after a tap detection. Default value: `0b00`
    ///
    /// In the double-tap case, the Quiet time window defines the time after the first tap recognition in which there must
    /// not be any overcoming threshold event. When latched mode is disabled (`LIR` bit of `TAP_CFG` is set to 0), the
    /// Quiet time also defines the length of the interrupt pulse (in both single and double-tap case).[^note]
    ///
    /// The `QUIET[1:0]` bits of the `INT_DUR2` register are used to set the Quiet time window value:
    /// the default value of these bits is `00b` and corresponds to `2/ODR_XL` time, where `ODR_XL` is the accelerometer output data rate.
    /// If the `QUIET[1:0]` bits are set to a different value, 1 LSB corresponds to `4/ODR_XL` time.[^note]
    ///
    /// [^note]: Definition from the LSM6DSOX Application Note
    pub async fn set_tap_quiet(&mut self, quiet: u8) -> Result<(), Error> {
        self.update_reg_command(Command::TapQuiet(quiet)).await
    }

    /// Sets the maximum duration of the over-threshold event. Default value: `0b00`
    ///
    /// The Shock time window defines the maximum duration of the overcoming threshold event: the acceleration must
    /// return below the threshold before the Shock window has expired, otherwise the tap event is not detected. The
    /// `SHOCK[1:0]` bits of the `INT_DUR2` register are used to set the Shock time window value: the default value of
    /// these bits is 00b and corresponds to `4/ODR_XL` time, where `ODR_XL` is the accelerometer output data rate. If the
    /// `SHOCK[1:0]` bits are set to a different value, 1 LSB corresponds to `8/ODR_XL` time.[^note]
    ///
    /// [^note]: Definition from the LSM6DSOX Application Note
    pub async fn set_tap_shock(&mut self, shock: u8) -> Result<(), Error> {
        self.update_reg_command(Command::TapShock(shock)).await
    }
}
