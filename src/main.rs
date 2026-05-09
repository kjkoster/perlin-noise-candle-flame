#![no_std]
#![no_main]

use cortex_m_rt::entry;
use embedded_hal::{delay::DelayNs, digital::OutputPin};
use lsm303agr::{
    AccelMode::HighResolution, AccelOutputDataRate::Hz100, Lsm303agr, interface::I2cInterface,
    mode::MagOneShot,
};
use microbit::{
    Board,
    hal::{
        Timer,
        gpio::{
            Level::High,
            Output, PushPull,
            p0::{P0_01, P0_02, P0_18, P0_20},
        },
        timer::OneShot,
        twi::Twi,
    },
    pac::{TIMER0, TWI0, twi0::frequency::FREQUENCY_A::K100},
};
use panic_halt as _;

type Sensor = Lsm303agr<I2cInterface<Twi<TWI0>>, MagOneShot>;
pub struct Leds {
    lower_red: P0_02<Output<PushPull>>,
    lower_yellow: P0_20<Output<PushPull>>,
    upper_red: P0_01<Output<PushPull>>,
    upper_yellow: P0_18<Output<PushPull>>,
} // so, yeah...

static mut RNG_STATE: u32 = 0x12345678;
fn rand_u32() -> u32 {
    unsafe {
        RNG_STATE = RNG_STATE.wrapping_mul(1664525).wrapping_add(1013904223);
        RNG_STATE
    }
}

fn rand_range(max: u32) -> u32 {
    rand_u32() % max
}

trait SetBool {
    fn set_bool(&mut self, high: bool);
}

impl<T: OutputPin> SetBool for T {
    fn set_bool(&mut self, on: bool) {
        // we deal with active-low here
        if on {
            self.set_low().ok();
        } else {
            self.set_high().ok();
        }
    }
}

#[entry]
fn main() -> ! {
    let board = Board::take().expect("unable to connect to board");

    // In order to sleep between steps, we can use one of the board's timers.

    let mut timer: Timer<TIMER0, OneShot> = Timer::new(board.TIMER0);

    timer.delay_ms(100); // wait 50 ms after power on HACK TODO XXX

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

    let mut previous_reading = sensor
        .acceleration()
        .expect("unable to read sensor")
        .xyz_mg();

    // lower yellow is special: only if the lower part of the flame was hot
    // enough can the top part light.
    let mut previous_lower_yellow = false;

    let mut leds: Leds = Leds {
        lower_red: board.edge.e01.into_push_pull_output(High),
        lower_yellow: board.edge.e12.into_push_pull_output(High),
        upper_red: board.edge.e02.into_push_pull_output(High),
        upper_yellow: board.edge.e08.into_push_pull_output(High),
    };

    loop {
        let motion = runtime_step(
            &mut sensor,
            &mut previous_reading,
            &mut previous_lower_yellow,
            &mut leds,
        );
        timer.delay_ms(rand_range(if motion { 40 } else { 300 }) + 20);
    }
}

fn runtime_step(
    sensor: &mut Sensor,
    previous_reading: &mut (i32, i32, i32),
    previous_lower_yellow: &mut bool,
    leds: &mut Leds,
) -> bool {
    let reading = sensor
        .acceleration()
        .expect("unable to sample sensor")
        .xyz_mg();

    let delta_x = (reading.0 - previous_reading.0).abs();
    let delta_y = (reading.1 - previous_reading.1).abs();
    let delta_z = (reading.2 - previous_reading.2).abs();

    let motion = delta_x > 100 || delta_y > 100 || delta_z > 100;

    leds.lower_red
        .set_bool(rand_range(100) < if motion { 50 } else { 15 });

    let lower_yellow = rand_range(100) < if motion { 70 } else { 20 };
    leds.lower_yellow.set_bool(lower_yellow);

    if *previous_lower_yellow || lower_yellow {
        leds.upper_red
            .set_bool(rand_range(100) < if motion { 30 } else { 5 });
        leds.upper_yellow
            .set_bool(rand_range(100) < if motion { 50 } else { 10 });
    } else {
        leds.upper_red.set_bool(false);
        leds.upper_yellow.set_bool(false);
    }

    *previous_reading = reading;
    *previous_lower_yellow = lower_yellow;
    motion
}
