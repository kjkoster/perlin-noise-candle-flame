#![no_std]
#![no_main]

use core::ptr::addr_of_mut;
use cortex_m::asm::{delay, wfi};
use cortex_m_rt::entry;
use defmt::{Debug2Format, info, timestamp, warn};
timestamp!("0"); // defmt wants a timestamp, but we have no time to stamp
use defmt_rtt as _;
use lsm303agr::{
    AccelMode::HighResolution, AccelOutputDataRate::Hz100, Lsm303agr, interface::I2cInterface,
    mode::MagOneShot,
};
use microbit::{
    Board,
    hal::{Timer, timer::Periodic},
    pac::{
        GPIO, Interrupt, NVIC, TIMER0, TIMER1, TWI0, interrupt, twi0::frequency::FREQUENCY_A::K400,
    },
};
use nrf_hal_common::Rng;
use panic_probe as _;

// The pattern is not actually in the source code, because we'd like to have the
// option to compile different patterns into the code.
//
// To generate the sawtooth pattern, which is useful for testing, run:
//
// ```sh
// python gen_sawtooth.py
// ```

mod pattern;
use pattern::PATTERN;

mod twi;
use twi::Twi;

#[derive(Clone, Copy)]
struct Q16_16(u32);
impl Q16_16 {
    fn new(index: u16, fraction: u16) -> Self {
        Self((index as u32) << 16 | fraction as u32)
    }

    fn floor(&self) -> usize {
        (self.0 >> 16) as usize
    }

    fn wrapping_add_whole(self, rhs: u16) -> Self {
        Self(self.0.wrapping_add((rhs as u32) << 16))
    }

    fn wrapping_add(self, rhs: u32) -> Self {
        Self(self.0.wrapping_add(rhs))
    }
}

type Sensor = Lsm303agr<I2cInterface<Twi<TWI0>>, MagOneShot>;

const PIN_LOWER_RED: u32 = 1 << 2; // P0.02, edge e01
const PIN_LOWER_YELLOW: u32 = 1 << 20; // P0.20, edge e12
const PIN_MIDDLE_RED: u32 = 1 << 3; // P0.03, edge e00
const PIN_MIDDLE_YELLOW: u32 = 1 << 16; // P0.16, edge e16
const PIN_UPPER_RED: u32 = 1 << 1; // P0.01, edge e02
const PIN_UPPER_YELLOW: u32 = 1 << 18; // P0.18, edge e08
const ALL_LEDS: [u32; 6] = [
    PIN_LOWER_RED,
    PIN_LOWER_YELLOW,
    PIN_MIDDLE_RED,
    PIN_MIDDLE_YELLOW,
    PIN_UPPER_RED,
    PIN_UPPER_YELLOW,
];
const PINS_ALL_LEDS: u32 = {
    let mut mask = 0u32;
    let mut i = 0;
    while i < ALL_LEDS.len() {
        mask |= ALL_LEDS[i];
        i += 1;
    }
    mask
};

const PWM_VALUES: u32 = 64; // 6-bit PWM

// For the pattern index, we need two things: the natural passage of time and
// the motion. We represent motion by speeding up time based on the energy of
// the motion. When there is a lot of motion energy, we travel along the pattern
// faster than when there is no motion at all.
//
// `t` is Q16.16: the upper 16 bits index into the pattern. The lower 16 bits
// accumulate fractional frame advances from motion_energy, carrying into the
// index when they overflow.
//
// `motion_energy` is the motion energy accumulator.

struct Flame {
    t: Q16_16,
    motion_energy: u32,
}
impl Flame {
    const MOTION_GAIN: u32 = 12;
    const MOTION_DECAY: u32 = 253;
    const AMPLITUDE_DIVISOR: i64 = 400;

    const LED_FLOOR: [i32; ALL_LEDS.len()] = [-43000, -10000, -5000, 0, 5000, 20000];
    const LED_CEIL: [i32; ALL_LEDS.len()] = [10000, 30000, 33000, 37000, 40000, 43000];

    fn new(seed: u16) -> Self {
        const TAU_FRAMES: u32 = 256 / (256 - Flame::MOTION_DECAY);
        const E_SS_100MG: u32 =
            100 * Flame::MOTION_GAIN * Flame::MOTION_DECAY / (256 - Flame::MOTION_DECAY);
        info!(
            "flame parameters: seed: {}, motion: gain={}, decay={}/256, τ≈{} frames ({} ms), E_ss(100 mg)≈{}, amplitude scale(100 mg)≈{}",
            seed,
            Flame::MOTION_GAIN,
            Flame::MOTION_DECAY,
            TAU_FRAMES,
            TAU_FRAMES * 10,
            E_SS_100MG,
            256 + E_SS_100MG / Flame::AMPLITUDE_DIVISOR as u32,
        );
        Self {
            t: Q16_16::new(seed, 0),
            motion_energy: 0,
        }
    }

    fn add_impulse(&mut self, impulse: u32) {
        self.motion_energy = self
            .motion_energy
            .saturating_add(impulse.saturating_mul(Flame::MOTION_GAIN))
            .saturating_mul(Flame::MOTION_DECAY)
            >> 8;

        self.t = self.t.wrapping_add_whole(1);
        self.t = self.t.wrapping_add(self.motion_energy);
    }

    fn frame_time(&self) -> usize {
        self.t.floor()
    }

    // We want to be able to modulate the brightness of the flame effect based
    // on the values read from the motion sensor. To be able to do that we need
    // a decent dynamic range on the pattern values for intermediate
    // calculations. The narrow range of PWM output values does not give us
    // sufficient dynamic range for intermediate calculations, so we use `i16`
    // for pattern values and `i64` for intermediate brightness calculations,

    fn brightness(&self, led_index: usize, raw: i16) -> u32 {
        let amplitude_scale: i64 = 256 + self.motion_energy as i64 / Flame::AMPLITUDE_DIVISOR;
        let scaled: i64 = (raw as i64 * amplitude_scale) >> 8;
        let floor: i64 = Flame::LED_FLOOR[led_index] as i64;
        let ceiling: i64 = Flame::LED_CEIL[led_index] as i64;
        let pwm_values = PWM_VALUES as i64;

        ((scaled - floor) * pwm_values / (ceiling - floor)).clamp(0, pwm_values - 1) as u32
    }
}

// The Cortex-M0 does not have the `LDREX` and `STREX` instructions needed for
// `AtomicU32`. The tick counter is only ever written and read inside the ISR.
// The Cortex-M0 is a 32-bit machine, so reads and writes to 32-bit integers are
// atomic. As long as that holds this usage is acceptable, and we might as well
// go the `unsafe {}` route for the tick counter.
//
// In fact, almost everything we do is considered `unsafe {}` by Rust: direct
// register writes, lots of shared, mutable state. Rightly so, but this code is
// simple enough that we can work this way.

static mut SENSOR: Option<Sensor> = None;
static mut FLAME: Option<Flame> = None;

static mut FRAME: [u32; ALL_LEDS.len()] = [0; ALL_LEDS.len()];

// `TIMER0`'s ISR is responsible to read the motion sensor, and to pace
// advancing the frame pointer along the pattern based on the passage of time
// and the values read from the motion sensor.
//
// Every time the interrupt fires, we check for any new data on the motion
// sensor, knowing that comes in at 100Hz. This way, we advance the frame 100
// times per second. We do not synchronise with the ISR writing the LED values.
//
// This lack of synchronisation does have two unfortunate edge cases:
// - Writing the six frame values is not atomic, so LEDS might not show values
//   from the same frame. To solve this (and make sure I²C transactions do not
//   get interrupted), we run `TIMER0`'s ISR at a higher priority than the PWM
//   one.
// - The LED brightness might change mid-PWM cycle since we do not sync on PWM
//   cycle boundaries. For a candle flicker that is not a big deal, but for more
//   sensitive control loops (motor control, for example), this is something to
//   be aware of.

#[interrupt]
fn TIMER0() {
    static mut PREVIOUS_READING: (i32, i32, i32) = (0, 0, 0);

    unsafe {
        (*TIMER0::ptr()).events_compare[0].reset();

        let Some(sensor) = (*addr_of_mut!(SENSOR)).as_mut() else {
            // should not happen, but just in case the ISR fires prematurely...
            return;
        };
        let Some(flame) = (*addr_of_mut!(FLAME)).as_mut() else {
            // should not happen, but just in case the ISR fires prematurely...
            return;
        };

        let status = sensor.accel_status();
        match status {
            Ok(status) => {
                if status.xyz_new_data() {
                    let acc = sensor.acceleration();
                    match acc {
                        Ok(acc) => {
                            let reading = acc.xyz_mg();

                            let delta_x = reading.0 - PREVIOUS_READING.0;
                            let delta_y = reading.1 - PREVIOUS_READING.1;
                            let delta_z = reading.2 - PREVIOUS_READING.2;
                            *PREVIOUS_READING = reading;

                            let delta = delta_x.abs().max(delta_y.abs()).max(delta_z.abs()) as u32;
                            flame.add_impulse(delta);

                            let frame = PATTERN[flame.frame_time() % PATTERN.len()];
                            FRAME = core::array::from_fn(|i| flame.brightness(i, frame[i]));
                        }
                        Err(e) => warn!("acceleration read failed: {:?}", Debug2Format(&e)),
                    }
                }
            }
            Err(e) => warn!("accel_status read failed: {:?}", Debug2Format(&e)),
        }
    }
}

// `TIMER1`'s ISR is responsible for lighting the leds, based on the brightness
// values in `FRAME` and the value of `PWM_TICKS`.
//
// The Cortex-M0 uses two output registers `OUTSET` and `OUTCLR` to avoid the
// race condition that single register's read-modify-write cycle would pose.

#[interrupt]
fn TIMER1() {
    static mut PWM_TICKS: u32 = 0;

    unsafe {
        (*TIMER1::ptr()).events_compare[0].reset();

        *PWM_TICKS = (*PWM_TICKS + 1) % PWM_VALUES;

        let mut bits_to_clear: u32 = 0x0000_0000;
        let mut bits_to_set: u32 = 0x0000_0000;
        for (i, &pin) in ALL_LEDS.iter().enumerate() {
            // The leds are wired active-low
            if FRAME[i] > *PWM_TICKS {
                bits_to_clear |= pin;
            } else {
                bits_to_set |= pin;
            }
        }

        let gpio = &*GPIO::ptr();
        gpio.outclr.write(|w| w.bits(bits_to_clear));
        gpio.outset.write(|w| w.bits(bits_to_set));
    }
}

#[entry]
fn main() -> ! {
    // Give the board a few milliseconds to settle before we start configuring
    // the devices.
    delay(160_000);

    info!("board is starting up");
    let mut board = Board::take().expect("unable to connect to board");

    unsafe {
        let gpio = &*GPIO::ptr();
        gpio.dirset.write(|w| w.bits(PINS_ALL_LEDS));
        gpio.outset.write(|w| w.bits(PINS_ALL_LEDS)); // all off (active-low)
    }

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
    //
    // `TIMER0` is set up as one-shot timer so it can act as a spinlock delay
    // source for the motion sensor. Once the sensor has initialised it
    // continues on its own oscillator and we repurpose the timer for the sensor
    // interrupt.

    info!("connecting to motion sensor via I²C at 400 kHz");
    let i2c = Twi::new(board.TWI0, board.i2c.into(), K400);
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
    let timer0 = {
        let mut delay = Timer::one_shot(board.TIMER0);
        sensor
            .set_accel_mode_and_odr(&mut delay, HighResolution, Hz100)
            .expect("unable to set mode and output data rate");
        delay.free()
    };

    let flame = Flame::new(Rng::new(board.RNG).random_u16());

    let secs_x10 = (PATTERN.len() * 10 / 100) as u32;
    info!(
        "using a pattern of {} frames, ~{}.{} seconds to repeat",
        PATTERN.len(),
        secs_x10 / 10,
        secs_x10 % 10,
    );

    const SENSOR_PRESCALER: u32 = 10_000;
    info!(
        "starting sensor timer at ~{} Hz",
        1_000_000 / SENSOR_PRESCALER,
    );
    let mut sensor_timer: Timer<TIMER0, Periodic> = Timer::periodic(timer0);
    sensor_timer.enable_interrupt();
    sensor_timer.start(SENSOR_PRESCALER);

    if cfg!(debug_assertions) {
        warn!(
            "debug build: PWM timing will be unreliable and cause flicker, use release builds for visual tests"
        );
    }
    const PWM_PRESCALER: u32 = 160;
    info!(
        "starting PWM tick timer at ~{} Hz, giving a PWM cycle frequency of ~{} Hz",
        1_000_000 / PWM_PRESCALER,
        1_000_000 / PWM_PRESCALER / PWM_VALUES,
    );
    let mut tick_timer: Timer<TIMER1, Periodic> = Timer::periodic(board.TIMER1);
    tick_timer.enable_interrupt();
    tick_timer.start(PWM_PRESCALER);

    // sleep automatically on ISR return, bypassing the main loop
    board.SCB.set_sleeponexit();

    unsafe {
        SENSOR = Some(sensor);
        FLAME = Some(flame);

        board.NVIC.set_priority(Interrupt::TIMER0, 0); // higher
        board.NVIC.set_priority(Interrupt::TIMER1, 64); // lower

        NVIC::unmask(Interrupt::TIMER0);
        NVIC::unmask(Interrupt::TIMER1);
    }

    // The main function now sleeps forever, keeping the timers alive so that
    // they can trigger the ISRs.

    info!("initialisation done, sleeping for ever");
    loop {
        wfi();
        info!("spurious wake-up");
    }
}
