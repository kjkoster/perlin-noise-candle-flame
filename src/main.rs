#![no_std]
#![no_main]

use core::cmp::max;
use cortex_m_rt::entry;
use defmt::{info, trace};
use defmt_rtt as _;
use embedded_hal::{delay::DelayNs, digital::OutputPin};
use lsm303agr::{
    AccelMode::HighResolution, AccelOutputDataRate::Hz100, Lsm303agr, interface::I2cInterface,
    mode::MagOneShot,
};
use microbit::{
    Board,
    hal::{
        Clocks, Rtc, Timer,
        clocks::LFCLK_FREQ,
        gpio::{
            Level::High,
            Output, PushPull,
            p0::{P0_01, P0_02, P0_03, P0_16, P0_18, P0_20},
        },
        twi::Twi,
    },
    pac::{RTC0, TWI0, twi0::frequency::FREQUENCY_A::K100},
};
use panic_probe as _;

// This scheduler works to approximate the frequency configured as
// `RUNTIME_STEP_RATE_HZ`. The Micro:bit V1 can run 100 Hz quite comfortably.

const STEP_RATE_HZ: u32 = 100;
const STEP_RATE_TICKS: u32 = SCALED_FREQUENCY_HZ / STEP_RATE_HZ;

// The base low frequency clock (LFCLK) runs at 32_768 Hz, which will be divided
// by the prescaler + 1 to determine the tick rate. This example happens to use
// a prescaler value of 3. but you are free to choose a value that fits your
// use-case. The choice of prescaler is a balance between battery life and
// scheduling resolution. A higher resolution means more precise timing, but
// also more interrupts and thus higher battery load.
//
// A prescaler of 3 gives us 32_768/3+1 = 8_192 Hz or ~122 µs ticks. For more
// details see the section 4.2 of the
// [nRF51822 data sheet](https://docs-be.nordicsemi.com/bundle/nRF51-Series/raw/resource/enus/nRF51822_PS_v3.4.pdf).

const RTC0_PRESCALER: u32 = 3;
const SCALED_FREQUENCY_HZ: u32 = LFCLK_FREQ / (RTC0_PRESCALER + 1);

type Sensor = Lsm303agr<I2cInterface<Twi<TWI0>>, MagOneShot>;
type Leds = (
    P0_03<Output<PushPull>>,
    P0_02<Output<PushPull>>,
    P0_20<Output<PushPull>>,
    P0_01<Output<PushPull>>,
    P0_16<Output<PushPull>>,
    P0_18<Output<PushPull>>,
); // so, yeah...

#[entry]
fn main() -> ! {
    let board = Board::take().expect("unable to connect to board");

    // Getting the real-time clock (RTC) to run is a two-step process. First, we
    // have to start the low frequency clock (LFCLK). With the clock source
    // running, we can then start the RTC.

    let clocks = Clocks::new(board.CLOCK);
    clocks.start_lfclk();

    let rtc0: Rtc<RTC0> = Rtc::new(board.RTC0, RTC0_PRESCALER).expect("unable to connect to RTC0");
    rtc0.enable_counter();
    trace!(
        "scaled clock running at {} Hz, allowing up to {} ticks per runtime step",
        SCALED_FREQUENCY_HZ, STEP_RATE_TICKS
    );

    // In order to sleep between steps, we can use one of the board's timers.

    let mut timer = Timer::new(board.TIMER0);

    // For logging, we keep track of some of the step timings. This will help
    // you troubleshoot your code when the device panics on a step time overrun.

    let mut max_step_tics: u32 = 0;
    let mut avg_step_ticks: f32 = 0.0;

    // The Micro:bit V1.3 and older use an MMA8652 instead of the LSM303AGR. The
    // LSM303AGR was introduced with hardware revision 1.5. The hardware
    // revision number can be found on the CPU side of the board, in the lower
    // right corner, next to the pad 0 banana plug hole. If no version is
    // printed on the silkscreen, you have a 1.3 or older. Another way to
    // determine the hardware revision of your board is to check if the compass
    // and accelerometer are separate (hardware revision 1.3) or one chip
    // (revisions 1.5 and 2). The code below panics and halts if the LSM303AGR
    // is not found, so only works on boards of hardware revision 1.5 and up.
    //
    // See also https://tech.microbit.org/hardware/ Click on the ovals with
    // revision number to get the details of that specific hardware version of
    // the board.

    let i2c = { Twi::new(board.TWI0, board.i2c.into(), K100) };
    let mut sensor: Sensor = Lsm303agr::new_with_i2c(i2c);
    let id = sensor
        .accelerometer_id()
        .expect("unable to read accelerometer ID");
    assert!(
        id.is_correct(),
        "unexpected accelerometer ID {:#x}",
        id.raw()
    );
    sensor.init().expect("unable to initialise the sensor");
    sensor
        .set_accel_mode_and_odr(&mut timer, HighResolution, Hz100)
        .expect("unable to set mode and output data rate");
    trace!("accelerometer ID {:#x}", id.raw(),);

    let mut previous_reading = sensor
        .acceleration()
        .expect("unable to read sensor")
        .xyz_mg();

    let mut leds: Leds = (
        board.edge.e00.into_push_pull_output(High), // lower R
        board.edge.e01.into_push_pull_output(High), // lower G
        board.edge.e12.into_push_pull_output(High), // lower Y
        board.edge.e02.into_push_pull_output(High), // upper R
        board.edge.e16.into_push_pull_output(High), // upper G
        board.edge.e08.into_push_pull_output(High), // upper Y
    );

    trace!("entering main loop...");
    loop {
        let start_tick = rtc0.get_counter();

        runtime_step(&mut sensor, &mut previous_reading, &mut leds);

        let end_tick = rtc0.get_counter();
        let step_ticks = end_tick.wrapping_sub(start_tick);
        if avg_step_ticks == 0.0 {
            // for the first run, the average is just the value
            avg_step_ticks = step_ticks as f32;
        } else {
            avg_step_ticks = step_ticks as f32 * 0.05 + avg_step_ticks * 0.95;
        }

        if step_ticks >= STEP_RATE_TICKS {
            // When your code exceeds the alotted time, the system will panic
            // and halt. Reduce the amount of work being done inside
            // `runtime_step()` to resolve this error.
            //
            // Keep in mind that `dev` builds of your code will run quite a bit
            // slower than `release` builds. Another potential surprise is that
            // your MCU may not have a floating point unit. Floating point
            // operations may have been implemented in software. Using floating
            // point math is fine for a few values, but when you are dealing
            // with sensor readings or matrices, integer math will be much
            // quicker.

            panic!(
                "step time overrun, step ticks: {}, maximum allowed: {}, average: {}, previous max: {}",
                step_ticks, STEP_RATE_TICKS, avg_step_ticks, max_step_tics
            );

            // XXX problem is, it does overrun at times. I like the panic, but I also like to just be able to test my code.
        }

        max_step_tics = max(max_step_tics, step_ticks);
        trace!(
            "runtime_step(): ticks: {}, average: {}, max: {}",
            step_ticks,
            round_to_1_digit(avg_step_ticks),
            max_step_tics,
        );

        let sleep_ticks = start_tick
            .wrapping_add(STEP_RATE_TICKS)
            .wrapping_sub(rtc0.get_counter());
        let sleep_us = (sleep_ticks * 1_000_000) / SCALED_FREQUENCY_HZ;
        timer.delay_us(sleep_us);
    }
}

// Round to 1 digit using only trivial operations, without using `round()`.
fn round_to_1_digit(value: f32) -> f32 {
    ((value * 10.0) as i32) as f32 / 10.0
}

fn runtime_step(sensor: &mut Sensor, previous_reading: &mut (i32, i32, i32), leds: &mut Leds) {
    let reading = sensor
        .acceleration()
        .expect("unable to sample sensor")
        .xyz_mg();

    let delta_x = reading.0 - previous_reading.0;
    if delta_x > 100 {
        leds.0.set_low();
        leds.3.set_high();
    } else {
        if delta_x < -100 {
            leds.0.set_high();
            leds.3.set_low();
        } else {
            leds.0.set_high();
            leds.3.set_high();
        }
    }

    let delta_y = reading.1 - previous_reading.1;
    if delta_y > 100 {
        leds.1.set_low();
        leds.4.set_high();
    } else {
        if delta_y < -100 {
            leds.1.set_high();
            leds.4.set_low();
        } else {
            leds.1.set_high();
            leds.4.set_high();
        }
    }

    let delta_z = reading.2 - previous_reading.2;
    if delta_z > 100 {
        leds.2.set_low();
        leds.5.set_high();
    } else {
        if delta_z < -100 {
            leds.2.set_high();
            leds.5.set_low();
        } else {
            leds.2.set_high();
            leds.5.set_high();
        }
    }

    *previous_reading = reading;
}
