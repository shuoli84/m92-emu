//! NEC uPD71059C / Intel 8259A Programmable Interrupt Controller (PIC).
//!
//! Used on Irem M92 main boards (I/O ports `0x40` / `0x42`) to multiplex:
//! - IR0: VBLANK (scanline 248)
//! - IR1: Sprite/Palette DMA completion
//! - IR2: Raster scanline IRQ
//! - IR3: Sound CPU reply latch (`soundlatch2`)

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum InitState {
    Ready,
    Icw2,
    Icw3,
    Icw4,
}

#[derive(Clone, Debug)]
pub struct Pic8259 {
    state: InitState,
    isr: u8,
    irr: u8,
    imr: u8,
    irq_lines: u8,
    prio: u8,
    ocw3: u8,
    level_trig: bool,
    cascade: bool,
    icw4_needed: bool,
    auto_eoi: bool,
    is_x86: bool,
    base: u8,
    slave: u8,
    current_level: i8,
    int_out: bool,
}

impl Default for Pic8259 {
    fn default() -> Self {
        Self::new()
    }
}

impl Pic8259 {
    pub fn new() -> Self {
        Self {
            state: InitState::Ready,
            isr: 0,
            irr: 0,
            imr: 0,
            irq_lines: 0,
            prio: 0,
            ocw3: 0,
            level_trig: false,
            cascade: false,
            icw4_needed: false,
            auto_eoi: false,
            is_x86: true,
            base: 0,
            slave: 0,
            current_level: -1,
            int_out: false,
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    #[inline]
    pub fn int_asserted(&self) -> bool {
        self.int_out
    }

    fn update_int(&mut self) {
        for n in 0..8u8 {
            let irq = (self.prio + n) & 7;
            let mask = 1u8 << irq;
            if (self.isr & mask) != 0 {
                break;
            }
            if self.state == InitState::Ready && (self.irr & mask) != 0 && (self.imr & mask) == 0 {
                self.current_level = irq as i8;
                self.int_out = true;
                return;
            }
        }
        self.current_level = -1;
        self.int_out = false;
    }

    pub fn set_irq_line(&mut self, irq: u8, high: bool) {
        let mask = 1u8 << (irq & 7);
        if high && (self.irq_lines & mask) == 0 {
            self.irr |= mask;
            self.irq_lines |= mask;
        } else if !high && (self.irq_lines & mask) != 0 {
            self.irq_lines &= !mask;
            self.irr &= !mask;
        }
        self.update_int();
    }

    pub fn acknowledge(&mut self) -> u8 {
        if self.current_level >= 0 {
            let lvl = self.current_level as u8;
            let mask = 1u8 << lvl;
            if !self.level_trig {
                self.irr &= !mask;
            }
            if !self.auto_eoi {
                self.isr |= mask;
            }
            let vec = self.base.wrapping_add(lvl);
            self.update_int();
            vec
        } else {
            self.base.wrapping_add(7)
        }
    }

    pub fn read(&mut self, offset: u8) -> u8 {
        match offset & 1 {
            0 => {
                if (self.ocw3 & 0x04) != 0 {
                    // Polling mode
                    self.ocw3 &= !0x04;
                    if self.current_level >= 0 {
                        let lvl = self.current_level as u8;
                        let mask = 1u8 << lvl;
                        if !self.level_trig {
                            self.irr &= !mask;
                        }
                        if !self.auto_eoi {
                            self.isr |= mask;
                        }
                        self.update_int();
                        0x80 | lvl
                    } else {
                        0x00
                    }
                } else if (self.ocw3 & 0x01) != 0 {
                    self.isr & !self.imr
                } else {
                    self.irr
                }
            }
            _ => self.imr,
        }
    }

    pub fn write(&mut self, offset: u8, data: u8) {
        match offset & 1 {
            0 => {
                if (data & 0x10) != 0 {
                    // ICW1
                    self.imr = 0;
                    self.isr = 0;
                    self.slave = 0;
                    self.level_trig = (data & 0x08) != 0;
                    self.cascade = (data & 0x02) == 0;
                    self.icw4_needed = (data & 0x01) != 0;
                    self.state = InitState::Icw2;
                    self.current_level = -1;
                    self.irr = if self.level_trig { self.irq_lines } else { 0 };
                    self.int_out = false;
                } else if self.state == InitState::Ready {
                    if (data & 0x98) == 0x08 {
                        // OCW3
                        if (data & 0x02) != 0 {
                            self.ocw3 = (self.ocw3 & 0xFE) | (data & 0x01);
                        }
                        if (data & 0x04) != 0 {
                            self.ocw3 |= 0x04;
                        }
                        if (data & 0x40) != 0 {
                            self.ocw3 = (self.ocw3 & 0xDF) | (data & 0x20);
                        }
                    } else if (data & 0x18) == 0x00 {
                        // OCW2
                        let n = data & 7;
                        let mask = 1u8 << n;
                        match data & 0xE0 {
                            0x00 => self.prio = 0,
                            0x20 => {
                                // Non-specific EOI
                                for i in 0..8u8 {
                                    let bit = 1u8 << ((self.prio + i) & 7);
                                    if (self.isr & bit) != 0 {
                                        self.isr &= !bit;
                                        break;
                                    }
                                }
                            }
                            0x40 => {}
                            0x60 => {
                                // Specific EOI
                                self.isr &= !mask;
                            }
                            0x80 => self.prio = (self.prio + 1) & 7,
                            0xA0 => {
                                for i in 0..8u8 {
                                    let bit = 1u8 << ((self.prio + i) & 7);
                                    if (self.isr & bit) != 0 {
                                        self.isr &= !bit;
                                        self.prio = (self.prio + 1) & 7;
                                        break;
                                    }
                                }
                            }
                            0xC0 => self.prio = (n + 1) & 7,
                            0xE0 => {
                                if (self.isr & mask) != 0 {
                                    self.isr &= !mask;
                                    self.prio = (n + 1) & 7;
                                }
                            }
                            _ => {}
                        }
                    }
                }
            }
            _ => match self.state {
                InitState::Icw2 => {
                    self.base = data & 0xF8;
                    self.state = if self.cascade {
                        InitState::Icw3
                    } else if self.icw4_needed {
                        InitState::Icw4
                    } else {
                        InitState::Ready
                    };
                }
                InitState::Icw3 => {
                    self.slave = data;
                    self.state = if self.icw4_needed {
                        InitState::Icw4
                    } else {
                        InitState::Ready
                    };
                }
                InitState::Icw4 => {
                    self.auto_eoi = (data & 0x02) != 0;
                    self.is_x86 = (data & 0x01) != 0;
                    self.state = InitState::Ready;
                }
                InitState::Ready => {
                    // OCW1: interrupt mask register
                    self.imr = data;
                }
            },
        }
        self.update_int();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pic8259_init_ack_and_eoi() {
        let mut pic = Pic8259::new();
        // ICW1: edge triggered, single, ICW4 needed
        pic.write(0, 0x13);
        // ICW2: base vector 0x20
        pic.write(1, 0x20);
        // ICW4: 8086 mode, normal EOI
        pic.write(1, 0x01);
        // OCW1: unmask IR0..IR3
        pic.write(1, 0xF0);

        pic.set_irq_line(2, true);
        assert!(pic.int_asserted());
        assert_eq!(pic.acknowledge(), 0x22);
        assert!(!pic.int_asserted());

        // Higher priority IR0 preempts IR2
        pic.set_irq_line(0, true);
        assert!(pic.int_asserted());
        assert_eq!(pic.acknowledge(), 0x20);
        assert!(!pic.int_asserted());

        // EOI clears IR0 then IR2
        pic.write(0, 0x20);
        pic.write(0, 0x20);
        pic.set_irq_line(0, false);
        pic.set_irq_line(2, false);
        assert!(!pic.int_asserted());
    }
}
