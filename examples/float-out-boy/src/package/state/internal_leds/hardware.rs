//! Host driver hooks keep simulated LED strips independent across tests.

use super::driver::FloatOutBoyInternalLedDriver;
use crate::leds::FloatOutBoyLedRenderer;

impl FloatOutBoyInternalLedDriver {
    pub(super) fn open(&mut self) -> bool {
        self.setup(|_, _, _| true, |_| {})
    }

    pub(super) fn render(&mut self, renderer: &FloatOutBoyLedRenderer) -> bool {
        self.paint(renderer, |_| true, |_, _| true)
    }

    pub(super) fn close(&mut self) -> bool {
        self.destroy(|_| true)
    }
}
