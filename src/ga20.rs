//! Irem / Nanao GA20 4-channel 8-bit PCM sound chip.
//!
//! Clocked at `3,579,545 Hz` (`14.318181 MHz / 4`), native tick rate `clock / 4 = 894,886.25 Hz`.
//! Each channel plays unsigned 8-bit PCM from sample ROM starting at `(reg[0..2] << 4)`
//! and stops when reading byte `0x00` (end-of-sample marker).

use std::sync::Arc;

pub const GA20_CLOCK_HZ: u32 = 3_579_545;
pub const GA20_TICK_HZ: u64 = (GA20_CLOCK_HZ / 4) as u64; // 894_886 Hz

#[derive(Clone, Copy, Default)]
struct Ga20Channel {
    rate: u32,
    pos: u32,
    counter: u32,
    end: u32,
    volume: i32,
    play: bool,
}

pub struct IremGa20 {
    rom: Arc<[u8]>,
    regs: [u8; 32],
    channels: [Ga20Channel; 4],
    tick_accum: u64,
    last_sample: i16,
}

impl IremGa20 {
    pub fn new(rom: Arc<[u8]>) -> Self {
        Self {
            rom,
            regs: [0; 32],
            channels: [Ga20Channel::default(); 4],
            tick_accum: 0,
            last_sample: 0,
        }
    }

    pub fn reset(&mut self) {
        self.regs = [0; 32];
        self.channels = [Ga20Channel::default(); 4];
        self.tick_accum = 0;
        self.last_sample = 0;
    }

    #[inline]
    fn read_rom(&self, addr: u32) -> u8 {
        if self.rom.is_empty() {
            return 0;
        }
        let mask = self.rom.len() - 1;
        if (self.rom.len() & mask) == 0 {
            self.rom[(addr as usize) & mask]
        } else {
            self.rom[(addr as usize) % self.rom.len()]
        }
    }

    pub fn read(&self, offset: u8) -> u8 {
        let off = (offset & 0x1F) as usize;
        let ch = off >> 3;
        match off & 7 {
            7 => u8::from(self.channels[ch].play),
            _ => 0,
        }
    }

    pub fn write(&mut self, offset: u8, data: u8) {
        let off = (offset & 0x1F) as usize;
        self.regs[off] = data;
        let ch = off >> 3;
        match off & 7 {
            4 => {
                self.channels[ch].rate = u32::from(data);
            }
            5 => {
                let d = i32::from(data);
                self.channels[ch].volume = (d * 256) / (d + 10);
            }
            6 => {
                if (data & 2) != 0 {
                    let base = ch << 3;
                    let start = (u32::from(self.regs[base])
                        | (u32::from(self.regs[base | 1]) << 8))
                        << 4;
                    let end = (u32::from(self.regs[base | 2])
                        | (u32::from(self.regs[base | 3]) << 8))
                        << 4;
                    self.channels[ch].play = true;
                    self.channels[ch].pos = start;
                    self.channels[ch].end = end;
                    self.channels[ch].counter = 0x100;
                } else {
                    self.channels[ch].play = false;
                }
            }
            _ => {}
        }
    }

    #[inline]
    fn tick_native(&mut self) -> i32 {
        let mut out = 0i32;
        for ch_idx in 0..4 {
            if self.channels[ch_idx].play {
                let pos = self.channels[ch_idx].pos;
                let sample = self.read_rom(pos);
                if sample == 0x00 {
                    self.channels[ch_idx].play = false;
                } else {
                    let ch = &mut self.channels[ch_idx];
                    out += (i32::from(sample) - 0x80) * ch.volume;
                    ch.counter = ch.counter.saturating_sub(1);
                    if ch.counter <= ch.rate {
                        ch.pos = ch.pos.wrapping_add(1);
                        ch.counter = 0x100;
                    }
                }
            }
        }
        out
    }

    /// Advances GA20 by one host audio sample at `host_rate` (e.g. 44,100 Hz)
    /// and returns a mono 16-bit PCM sample.
    pub fn step_host_sample(&mut self, host_rate: u32) -> i16 {
        let any_playing = self.channels.iter().any(|c| c.play);
        if !any_playing {
            self.tick_accum = 0;
            self.last_sample = 0;
            return 0;
        }
        self.tick_accum += GA20_TICK_HZ;
        let hr = u64::from(host_rate.max(1));
        let mut sum = 0i64;
        let mut count = 0i64;
        while self.tick_accum >= hr {
            self.tick_accum -= hr;
            sum += i64::from(self.tick_native());
            count += 1;
        }
        if count > 0 {
            let avg = sum / count;
            // Original MAME scaling: sampleout / (32768 * 4) mapped to [-1, 1] -> * 32768 => avg / 4.
            // Slightly boost by / 2 (clamped) for crisp arcade SFX presence alongside YM2151.
            let scaled = (avg >> 1).clamp(-32768, 32767) as i16;
            self.last_sample = scaled;
        }
        self.last_sample
    }

    /// Fast-forwards channel playback positions without mixing (for preview capture).
    pub fn advance_silent(&mut self, host_rate: u32) {
        if !self.channels.iter().any(|c| c.play) {
            return;
        }
        self.tick_accum += GA20_TICK_HZ;
        let hr = u64::from(host_rate.max(1));
        while self.tick_accum >= hr {
            self.tick_accum -= hr;
            let _ = self.tick_native();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ga20_plays_until_zero_terminator() {
        let mut rom = vec![0u8; 64];
        for i in 0..16 {
            rom[16 + i] = if i % 2 == 0 { 0xC0 } else { 0x40 };
        }
        rom[32] = 0x00; // terminator
        let mut ga = IremGa20::new(Arc::from(rom));
        ga.write(0, 0x01); // start = 0x10
        ga.write(1, 0x00);
        ga.write(4, 0xE0); // rate
        ga.write(5, 0xFF); // volume
        ga.write(6, 0x02); // key on
        assert_eq!(ga.read(7), 1);

        let mut peak = 0i32;
        for _ in 0..2000 {
            let s = ga.step_host_sample(44_100);
            peak = peak.max(i32::from(s).abs());
            if ga.read(7) == 0 {
                break;
            }
        }
        assert!(peak > 500, "expected audible GA20 output, got {peak}");
        assert_eq!(ga.read(7), 0, "channel should stop at 0x00 terminator");
    }
}
