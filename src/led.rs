//! The activity LED. Each pulse lights the LED for a fixed stretch, and a
//! pulse inside a running stretch extends it. The LED is dark at idle. The
//! caller gives the time as its tick count, so the driver needs no clock of
//! its own.

use osc_bus_controller::traits::tick_reached;

use crate::traits::{DigitalOut, Level};

/// The activity LED on pin `P`.
pub struct Led<P: DigitalOut> {
    pin: P,
    active: Level,
    pulse_ticks: u32,
    /// End of the running stretch. It is cleared once reached, because a
    /// bare tick comparison would fire again every half wrap of the tick
    /// domain and strobe the idle LED.
    until: Option<u32>,
    on: bool,
}

impl<P: DigitalOut> core::fmt::Debug for Led<P> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Led")
            .field("active", &self.active)
            .field("pulse_ticks", &self.pulse_ticks)
            .field("until", &self.until)
            .field("on", &self.on)
            .finish_non_exhaustive()
    }
}

impl<P: DigitalOut> Led<P> {
    /// Returns a dark LED on `pin`. `active` is the level that lights the
    /// LED. `pin` must already be at the other level, because the driver
    /// writes only on a change. `pulse_ticks` is the length of one stretch, in the
    /// ticks of `now`.
    pub fn new(pin: P, active: Level, pulse_ticks: u32) -> Self {
        Self {
            pin,
            active,
            pulse_ticks,
            until: None,
            on: false,
        }
    }

    /// Starts a stretch at `now`, or extends the running one.
    pub fn pulse(&mut self, now: u32) {
        self.until = Some(now.wrapping_add(self.pulse_ticks));
    }

    /// Ends a stretch that has run out and drives the pin on a change. The
    /// caller calls it on every pass of the main loop.
    pub fn poll(&mut self, now: u32) {
        if let Some(until) = self.until
            && tick_reached(now, until)
        {
            self.until = None;
        }
        let on = self.until.is_some();
        if on != self.on {
            self.pin.set(if on {
                self.active
            } else {
                self.active.inverted()
            });
            self.on = on;
        }
    }
}

#[cfg(test)]
mod tests {
    use std::cell::RefCell;
    use std::rc::Rc;
    use std::vec::Vec;

    use super::*;

    #[derive(Clone, Default)]
    struct Pin(Rc<RefCell<Vec<Level>>>);

    impl DigitalOut for Pin {
        fn set(&mut self, level: Level) {
            self.0.borrow_mut().push(level);
        }
    }

    impl Pin {
        fn log(&self) -> Vec<Level> {
            self.0.borrow().clone()
        }
    }

    const PULSE: u32 = 30;

    fn led() -> (Led<Pin>, Pin) {
        let pin = Pin::default();
        (Led::new(pin.clone(), Level::Low, PULSE), pin)
    }

    #[test]
    fn an_idle_led_leaves_the_parked_pin_alone() {
        let (mut led, pin) = led();
        led.poll(0);
        led.poll(u32::MAX);
        assert!(pin.log().is_empty());
    }

    #[test]
    fn a_pulse_lights_the_led_for_its_stretch() {
        let (mut led, pin) = led();
        led.pulse(100);
        led.poll(100);
        assert_eq!(pin.log(), [Level::Low], "lit at the active level");
        led.poll(100 + PULSE - 1);
        assert_eq!(pin.log(), [Level::Low], "one write per change");
        led.poll(100 + PULSE);
        assert_eq!(pin.log(), [Level::Low, Level::High]);
    }

    #[test]
    fn a_pulse_inside_a_stretch_extends_it() {
        let (mut led, pin) = led();
        led.pulse(0);
        led.poll(0);
        led.pulse(20);
        led.poll(PULSE);
        assert_eq!(pin.log(), [Level::Low], "still lit");
        led.poll(20 + PULSE);
        assert_eq!(pin.log(), [Level::Low, Level::High]);
    }

    #[test]
    fn a_stretch_across_the_tick_wrap_ends_once() {
        let (mut led, pin) = led();
        let start = u32::MAX - 10;
        led.pulse(start);
        led.poll(start);
        led.poll(u32::MAX);
        assert_eq!(pin.log(), [Level::Low], "lit across the wrap");
        let end = start.wrapping_add(PULSE);
        led.poll(end);
        assert_eq!(pin.log(), [Level::Low, Level::High]);
        // Half a wrap later a bare comparison with `end` reads as not yet
        // reached and would light the LED again.
        for now in [end.wrapping_add(u32::MAX / 2 + 1), end.wrapping_sub(1)] {
            led.poll(now);
        }
        assert_eq!(
            pin.log(),
            [Level::Low, Level::High],
            "dark until the next pulse"
        );
    }
}
