#![no_std]
#![no_main]

use core::sync::atomic::AtomicU32;
use cortex_m_rt::entry;
use defmt::{info, timestamp};
use defmt_rtt as _;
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
    pac::{TIMER0, TIMER1, TWI0, twi0::frequency::FREQUENCY_A::K100},
};
use panic_halt as _;

static FRAME_COUNTER: AtomicU32 = AtomicU32::new(0);
timestamp!(
    "{=u32}",
    FRAME_COUNTER.load(core::sync::atomic::Ordering::Relaxed)
);

type Sensor = Lsm303agr<I2cInterface<Twi<TWI0>>, MagOneShot>;
pub struct Leds {
    lower_red: P0_02<Output<PushPull>>,
    lower_yellow: P0_20<Output<PushPull>>,
    upper_red: P0_01<Output<PushPull>>,
    upper_yellow: P0_18<Output<PushPull>>,
}

#[entry]
fn main() -> ! {
    info!("board is starting up");
    let board = Board::take().expect("unable to connect to board");

    info!("setting up timers");
    let mut motion_sensor_delay_source: Timer<TIMER0, OneShot> = Timer::new(board.TIMER0);
    let mut scheduling_timer: Timer<TIMER1, OneShot> = Timer::new(board.TIMER1); // XXX will use Periodc once we build the scheduler

    // There is a timing issue between the board powering up and setting up the
    // board's I²C bus. Empirical testing shows that adding a sleep here makes
    // the board initialise reliably.

    info!("allowing peripherals to settle after boot");
    scheduling_timer.delay_ms(100);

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

    info!("setting up motion sensor");
    let i2c = Twi::new(board.TWI0, board.i2c.into(), K100);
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
        .set_accel_mode_and_odr(&mut motion_sensor_delay_source, HighResolution, Hz100)
        .expect("unable to set mode and output data rate");

    let mut previous_reading = sensor
        .acceleration()
        .expect("unable to read sensor")
        .xyz_mg();

    let mut leds: Leds = Leds {
        lower_red: board.edge.e01.into_push_pull_output(High),
        lower_yellow: board.edge.e12.into_push_pull_output(High),
        upper_red: board.edge.e02.into_push_pull_output(High),
        upper_yellow: board.edge.e08.into_push_pull_output(High),
    };

    info!("entering main loop");
    loop {
        let reading = sensor
            .acceleration()
            .expect("unable to sample sensor")
            .xyz_mg();

        let delta_x = (reading.0 - previous_reading.0).abs();
        let delta_y = (reading.1 - previous_reading.1).abs();
        let delta_z = (reading.2 - previous_reading.2).abs();

        let motion = delta_x > 100 || delta_y > 100 || delta_z > 100;
    }
}
