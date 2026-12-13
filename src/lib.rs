//! Pure-Rust Irem M92 Arcade System Emulator Core.
//!
//! Hardware architecture:
//! - Main CPU: NEC V33 @ 9.0 MHz (`18 MHz / 2`, 16-bit bus, optional bankswitch via port `0x20`)
//! - Sound CPU: NEC V35 @ 14.318181 MHz (internal opcode decryption table + SFRs + priority IRQs)
//! - PIC: NEC uPD71059C (8259A) on ports `0x40`/`0x42` (IR0=VBLANK, IR1=DMA, IR2=Raster, IR3=SoundReply)
//! - Video: Nanao GA21/GA22/GA23 (`320 × 240`, 3 playfields + rowscroll + multi-tile sprites + 8192 xBGR555 palette)
//! - Sound: Yamaha YM2151 (OPM) @ 3.579545 MHz + Nanao GA20 4-channel PCM @ 3.579545 MHz

pub mod decrypt;
pub mod ga20;
pub mod nec;
pub mod pic8259;
pub mod rom;
pub mod video;
pub mod ym2151;

pub use rom::{M92BoardConfig, PreparedM92Cartridge};
pub use video::{SCREEN_H, SCREEN_W};

use crate::ga20::IremGa20;
use crate::nec::{NecBus, NecCpu, NecVariant};
use crate::pic8259::Pic8259;
use crate::video::{M92Video, TOTAL_LINES, VIS_MAX_Y};
use crate::ym2151::{YM2151_NATIVE_RATE, Ym2151};
use std::sync::Arc;

pub const SAMPLE_RATE: u32 = 44_100;
const MAIN_CLOCK_HZ: u64 = 9_000_000;
const SOUND_XTAL_HZ: u64 = 14_318_181;
const FRAME_RATE_NUM: u64 = 6_666_667;
const FRAME_RATE_DEN: u64 = 424 * 262; // ~60.0125 Hz

/// Standardized arcade button bitmasks (active high inside `ArcadeInput`).
pub mod inp {
    pub const RIGHT: u8 = 1 << 0;
    pub const LEFT: u8 = 1 << 1;
    pub const DOWN: u8 = 1 << 2;
    pub const UP: u8 = 1 << 3;
    pub const BTN3: u8 = 1 << 5;
    pub const BTN2: u8 = 1 << 6; // Jump
    pub const BTN1: u8 = 1 << 7; // Attack

    pub const SYS_START1: u8 = 1 << 0;
    pub const SYS_START2: u8 = 1 << 1;
    pub const SYS_COIN1: u8 = 1 << 2;
    pub const SYS_COIN2: u8 = 1 << 3;
    pub const SYS_SERVICE1: u8 = 1 << 4;
    pub const SYS_SERVICE: u8 = 1 << 5;
}

#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct ArcadeInput {
    pub p1: u8,
    pub p2: u8,
    pub system: u8,
}

#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub enum CpuMode {
    #[default]
    Natural,
    HighPerformance,
}

/// Shared hardware state accessed by Main CPU and Sound CPU buses.
struct M92Hardware {
    config: M92BoardConfig,
    main_rom: Arc<[u8]>,
    sound_rom: Arc<[u8]>,
    main_ram: Vec<u8>,   // 64 KB at 0xE0000..0xEFFFF
    sound_ram: Vec<u8>,  // 16 KB at 0xA0000..0xA3FFF
    main_bank: usize,
    pic: Pic8259,
    video: M92Video,
    ym2151: Ym2151,
    ga20: IremGa20,
    input: ArcadeInput,
    dsw: u16,

    // Sound CPU latches & reset control
    soundlatch: u8,
    soundlatch_pending: bool,
    soundlatch_writes: u32,
    ym_writes: u32,
    ga20_writes: u32,
    soundlatch2: u8,
    soundlatch2_pending: bool,
    sound_reset_req: Option<bool>,

    // DMA completion countdown (in V33 cycles)
    dma_cycles_remaining: i32,
}

impl M92Hardware {
    fn new(cart: &PreparedM92Cartridge) -> Self {
        Self {
            config: cart.config,
            main_rom: Arc::clone(&cart.main_rom),
            sound_rom: Arc::clone(&cart.sound_rom),
            main_ram: vec![0u8; 0x1_0000],
            sound_ram: vec![0u8; 0x4000],
            main_bank: 0,
            pic: Pic8259::new(),
            video: M92Video::new(Arc::clone(&cart.tiles_4bpp), Arc::clone(&cart.sprites_4bpp)),
            ym2151: Ym2151::new(),
            ga20: IremGa20::new(Arc::clone(&cart.samples_rom)),
            input: ArcadeInput::default(),
            dsw: cart.config.default_dsw,
            soundlatch: 0,
            soundlatch_pending: false,
            soundlatch_writes: 0,
            ym_writes: 0,
            ga20_writes: 0,
            soundlatch2: 0,
            soundlatch2_pending: false,
            sound_reset_req: None,
            dma_cycles_remaining: 0,
        }
    }

    #[inline]
    fn read_main_rom(&self, off: usize) -> u8 {
        if self.main_rom.is_empty() {
            return 0xFF;
        }
        self.main_rom[off % self.main_rom.len()]
    }

    #[inline]
    fn read_sound_rom(&self, off: usize) -> u8 {
        if self.sound_rom.is_empty() {
            return 0xFF;
        }
        self.sound_rom[off % self.sound_rom.len()]
    }

    fn read_p1_p2(&self) -> u16 {
        let p1 = !self.input.p1;
        let p2 = !self.input.p2;
        u16::from_le_bytes([p1, p2])
    }

    fn read_coins_dsw3(&self) -> u16 {
        // Low byte: bits 0..5 active-low START/COIN/SERVICE, bit 6 unused (1), bit 7 = dma_idle (active HIGH)
        let low = ((!self.input.system) & 0x7F) | if self.video.dma_idle { 0x80 } else { 0x00 };
        let high = 0xFFu8; // DSW3 default all off/high
        u16::from_le_bytes([low, high])
    }
}

struct MainBus<'a> {
    hw: &'a mut M92Hardware,
}

impl<'a> NecBus for MainBus<'a> {
    fn read_byte(&mut self, addr: u32) -> u8 {
        let a = (addr & 0xF_FFFF) as usize;
        if self.hw.config.vram_at_80000 {
            if a < 0x8_0000 {
                return self.hw.read_main_rom(a);
            }
            if (0x8_0000..0x9_0000).contains(&a) {
                return self.hw.video.vram_read_u8(a - 0x8_0000);
            }
        } else {
            if self.hw.config.banked {
                if a < 0xA_0000 {
                    return self.hw.read_main_rom(a);
                }
                if a < 0xC_0000 {
                    let bank_off = 0x8_0000 + (self.hw.main_bank & 3) * 0x2_0000 + (a - 0xA_0000);
                    return self.hw.read_main_rom(bank_off);
                }
            } else if a < 0xC_0000 {
                return self.hw.read_main_rom(a);
            }
            if a < 0xD_0000 {
                // Mirror of ROM 0x00000..0x0FFFF
                return self.hw.read_main_rom(a - 0xC_0000);
            }
            if a < 0xE_0000 {
                return self.hw.video.vram_read_u8(a - 0xD_0000);
            }
        }

        match a {
            0xE_0000..=0xE_FFFF => self.hw.main_ram[a - 0xE_0000],
            0xF_8000..=0xF_87FF => {
                let w = self.hw.video.spriteram_read_word((a - 0xF_8000) >> 1);
                if (a & 1) == 0 { (w & 0xFF) as u8 } else { (w >> 8) as u8 }
            }
            0xF_8800..=0xF_8FFF => {
                let w = self.hw.video.paletteram_read_word((a - 0xF_8800) >> 1);
                if (a & 1) == 0 { (w & 0xFF) as u8 } else { (w >> 8) as u8 }
            }
            0xF_FFF0..=0xF_FFFF => self.hw.read_main_rom(0x7_FFF0 + (a - 0xF_FFF0)),
            _ => 0xFF,
        }
    }

    fn read_word(&mut self, addr: u32) -> u16 {
        let a = (addr & 0xF_FFFF) as usize;
        if (a & 1) == 0 {
            if !self.hw.config.vram_at_80000 && (0xD_0000..0xE_0000).contains(&a) {
                return self.hw.video.vram_read_u16(a - 0xD_0000);
            }
            match a {
                0xE_0000..=0xE_FFFE => {
                    let o = a - 0xE_0000;
                    u16::from_le_bytes([self.hw.main_ram[o], self.hw.main_ram[o + 1]])
                }
                0xF_8000..=0xF_87FE => self.hw.video.spriteram_read_word((a - 0xF_8000) >> 1),
                0xF_8800..=0xF_8FFE => self.hw.video.paletteram_read_word((a - 0xF_8800) >> 1),
                _ => {
                    let lo = self.read_byte(addr);
                    let hi = self.read_byte(addr.wrapping_add(1) & 0xF_FFFF);
                    u16::from_le_bytes([lo, hi])
                }
            }
        } else {
            let lo = self.read_byte(addr);
            let hi = self.read_byte(addr.wrapping_add(1) & 0xF_FFFF);
            u16::from_le_bytes([lo, hi])
        }
    }

    fn write_byte(&mut self, addr: u32, val: u8) {
        let a = (addr & 0xF_FFFF) as usize;
        if self.hw.config.vram_at_80000 && (0x8_0000..0x9_0000).contains(&a) {
            self.hw.video.vram_write_u8(a - 0x8_0000, val);
            return;
        }
        if !self.hw.config.vram_at_80000 && (0xD_0000..0xE_0000).contains(&a) {
            self.hw.video.vram_write_u8(a - 0xD_0000, val);
            return;
        }
        match a {
            0xE_0000..=0xE_FFFF => self.hw.main_ram[a - 0xE_0000] = val,
            0xF_8000..=0xF_87FF => {
                let off = (a - 0xF_8000) >> 1;
                let (w, m) = if (a & 1) == 0 {
                    (u16::from(val), 0x00FF)
                } else {
                    (u16::from(val) << 8, 0xFF00)
                };
                self.hw.video.spriteram_write_word(off, w, m);
            }
            0xF_8800..=0xF_8FFF => {
                let off = (a - 0xF_8800) >> 1;
                let (w, m) = if (a & 1) == 0 {
                    (u16::from(val), 0x00FF)
                } else {
                    (u16::from(val) << 8, 0xFF00)
                };
                self.hw.video.paletteram_write_word(off, w, m);
            }
            0xF_9000..=0xF_900F => {
                let off = (a - 0xF_9000) >> 1;
                let (w, m) = if (a & 1) == 0 {
                    (u16::from(val), 0x00FF)
                } else {
                    (u16::from(val) << 8, 0xFF00)
                };
                if let Some(cyc) = self.hw.video.dmacontrol_write(off, w, m) {
                    self.hw.dma_cycles_remaining = cyc;
                    self.hw.pic.set_irq_line(1, false);
                }
            }
            0xF_9800..=0xF_9801 => {
                let (w, m) = if (a & 1) == 0 {
                    (u16::from(val), 0x00FF)
                } else {
                    (u16::from(val) << 8, 0xFF00)
                };
                self.hw.video.videocontrol_write(w, m);
            }
            _ => {}
        }
    }

    fn write_word(&mut self, addr: u32, val: u16) {
        let a = (addr & 0xF_FFFF) as usize;
        if (a & 1) == 0 {
            if !self.hw.config.vram_at_80000 && (0xD_0000..0xE_0000).contains(&a) {
                self.hw.video.vram_write_u16(a - 0xD_0000, val);
                return;
            }
            match a {
                0xE_0000..=0xE_FFFE => {
                    let o = a - 0xE_0000;
                    let [lo, hi] = val.to_le_bytes();
                    self.hw.main_ram[o] = lo;
                    self.hw.main_ram[o + 1] = hi;
                    return;
                }
                0xF_8000..=0xF_87FE => {
                    self.hw.video.spriteram_write_word((a - 0xF_8000) >> 1, val, 0xFFFF);
                    return;
                }
                0xF_8800..=0xF_8FFE => {
                    self.hw.video.paletteram_write_word((a - 0xF_8800) >> 1, val, 0xFFFF);
                    return;
                }
                0xF_9000..=0xF_900E => {
                    if let Some(cyc) = self.hw.video.dmacontrol_write((a - 0xF_9000) >> 1, val, 0xFFFF) {
                        self.hw.dma_cycles_remaining = cyc;
                        self.hw.pic.set_irq_line(1, false);
                    }
                    return;
                }
                0xF_9800 => {
                    self.hw.video.videocontrol_write(val, 0xFFFF);
                    return;
                }
                _ => {}
            }
        }
        let [lo, hi] = val.to_le_bytes();
        self.write_byte(addr, lo);
        self.write_byte(addr.wrapping_add(1) & 0xF_FFFF, hi);
    }

    fn read_port_byte(&mut self, port: u16) -> u8 {
        match port {
            0x00 => (self.hw.read_p1_p2() & 0xFF) as u8,
            0x01 => (self.hw.read_p1_p2() >> 8) as u8,
            0x02 => (self.hw.read_coins_dsw3() & 0xFF) as u8,
            0x03 => (self.hw.read_coins_dsw3() >> 8) as u8,
            0x04 => (self.hw.dsw & 0xFF) as u8,
            0x05 => (self.hw.dsw >> 8) as u8,
            0x06 | 0x07 => 0xFF, // P3 / P4 idle
            0x08 => {
                self.hw.soundlatch2_pending = false;
                self.hw.pic.set_irq_line(3, false);
                self.hw.soundlatch2
            }
            0x40 => self.hw.pic.read(0),
            0x42 => self.hw.pic.read(1),
            _ => 0xFF,
        }
    }

    fn read_port_word(&mut self, port: u16) -> u16 {
        match port {
            0x00 => self.hw.read_p1_p2(),
            0x02 => self.hw.read_coins_dsw3(),
            0x04 => self.hw.dsw,
            0x06 => 0xFFFF,
            _ => {
                let lo = self.read_port_byte(port);
                let hi = self.read_port_byte(port.wrapping_add(1));
                u16::from_le_bytes([lo, hi])
            }
        }
    }

    fn write_port_byte(&mut self, port: u16, val: u8) {
        match port {
            0x00 => {
                self.hw.soundlatch = val;
                self.hw.soundlatch_pending = true;
                self.hw.soundlatch_writes = self.hw.soundlatch_writes.wrapping_add(1);
            }
            0x02 => {} // coin counters
            0x20 if self.hw.config.banked => {
                self.hw.main_bank = usize::from((val & 0x06) >> 1);
            }
            0x40 => self.hw.pic.write(0, val),
            0x42 => self.hw.pic.write(1, val),
            0x80..=0x87 => {
                let off = ((port - 0x80) >> 1) as usize;
                let (w, m) = if (port & 1) == 0 { (u16::from(val), 0x00FF) } else { (u16::from(val) << 8, 0xFF00) };
                self.hw.video.pf_control_write(0, off, w, m);
            }
            0x88..=0x8F => {
                let off = ((port - 0x88) >> 1) as usize;
                let (w, m) = if (port & 1) == 0 { (u16::from(val), 0x00FF) } else { (u16::from(val) << 8, 0xFF00) };
                self.hw.video.pf_control_write(1, off, w, m);
            }
            0x90..=0x97 => {
                let off = ((port - 0x90) >> 1) as usize;
                let (w, m) = if (port & 1) == 0 { (u16::from(val), 0x00FF) } else { (u16::from(val) << 8, 0xFF00) };
                self.hw.video.pf_control_write(2, off, w, m);
            }
            0x98..=0x9F => {
                let off = ((port - 0x98) >> 1) as usize;
                let (w, m) = if (port & 1) == 0 { (u16::from(val), 0x00FF) } else { (u16::from(val) << 8, 0xFF00) };
                if self.hw.video.master_control_write(off, w, m) {
                    self.hw.pic.set_irq_line(2, false);
                }
            }
            0xC0 | 0xC1 => {
                self.hw.sound_reset_req = Some(val == 0);
            }
            _ => {}
        }
    }

    fn write_port_word(&mut self, port: u16, val: u16) {
        match port {
            0x80 | 0x82 | 0x84 | 0x86 => {
                self.hw.video.pf_control_write(0, ((port - 0x80) >> 1) as usize, val, 0xFFFF);
            }
            0x88 | 0x8A | 0x8C | 0x8E => {
                self.hw.video.pf_control_write(1, ((port - 0x88) >> 1) as usize, val, 0xFFFF);
            }
            0x90 | 0x92 | 0x94 | 0x96 => {
                self.hw.video.pf_control_write(2, ((port - 0x90) >> 1) as usize, val, 0xFFFF);
            }
            0x98 | 0x9A | 0x9C | 0x9E => {
                if self.hw.video.master_control_write(((port - 0x98) >> 1) as usize, val, 0xFFFF) {
                    self.hw.pic.set_irq_line(2, false);
                }
            }
            0xC0 => {
                self.hw.sound_reset_req = Some(val == 0);
            }
            _ => {
                let [lo, hi] = val.to_le_bytes();
                self.write_port_byte(port, lo);
                self.write_port_byte(port.wrapping_add(1), hi);
            }
        }
    }

    fn ack_irq(&mut self) -> u8 {
        self.hw.pic.acknowledge()
    }
}

struct SoundBus<'a> {
    hw: &'a mut M92Hardware,
}

impl<'a> NecBus for SoundBus<'a> {
    fn read_byte(&mut self, addr: u32) -> u8 {
        let a = (addr & 0xF_FFFF) as usize;
        match a {
            0x0_0000..=0x1_FFFF => self.hw.read_sound_rom(a),
            0xA_0000..=0xA_3FFF => self.hw.sound_ram[a - 0xA_0000],
            0xA_8000..=0xA_803F if (a & 1) == 0 => {
                self.hw.ga20.read(((a - 0xA_8000) >> 1) as u8)
            }
            0xA_8040 | 0xA_8042 => self.hw.ym2151.read_status(),
            0xA_8044 => self.hw.soundlatch,
            0xF_FFF0..=0xF_FFFF => self.hw.read_sound_rom(0x1_FFF0 + (a - 0xF_FFF0)),
            _ => 0xFF,
        }
    }

    fn write_byte(&mut self, addr: u32, val: u8) {
        let a = (addr & 0xF_FFFF) as usize;
        match a {
            0xA_0000..=0xA_3FFF => self.hw.sound_ram[a - 0xA_0000] = val,
            0xA_8000..=0xA_803F if (a & 1) == 0 => {
                self.hw.ga20_writes = self.hw.ga20_writes.wrapping_add(1);
                self.hw.ga20.write(((a - 0xA_8000) >> 1) as u8, val);
            }
            0xA_8040 => {
                self.hw.ym_writes = self.hw.ym_writes.wrapping_add(1);
                self.hw.ym2151.write_address(val);
            }
            0xA_8042 => {
                self.hw.ym_writes = self.hw.ym_writes.wrapping_add(1);
                self.hw.ym2151.write_data(val);
            }
            0xA_8044 => {
                // Acknowledge soundlatch -> clears V35 INTP1
                self.hw.soundlatch_pending = false;
            }
            0xA_8046 => {
                self.hw.soundlatch2 = val;
                self.hw.soundlatch2_pending = true;
                self.hw.pic.set_irq_line(3, true);
            }
            _ => {}
        }
    }
}

pub struct DebugSnapshot {
    pub main_pc: u32,
    pub sound_pc: u32,
    pub main_bank: usize,
    pub main_halted: bool,
    pub sound_halted: bool,
    pub videocontrol: u16,
    pub unknown_main_ops: u32,
    pub unknown_sound_ops: u32,
}

pub struct M92Core {
    main_cpu: NecCpu,
    sound_cpu: NecCpu,
    hw: M92Hardware,
    cpu_mode: CpuMode,

    // Fractional cycle accumulators per scanline
    main_cyc_rem: u64,
    sound_xtal_rem: u64,
    ym_sample_rem: u64,
    audio_out_rem: u64,
    ym_last: [i16; 2],
    audio_buf: Vec<i16>,
    frame_count: u64,
    preview_sound_active: u16,
    last_soundlatch_writes: u32,
}

impl M92Core {
    pub fn new(cart: PreparedM92Cartridge) -> Self {
        let decrypt_table = cart.config.sound_decrypt.table();
        let hw = M92Hardware::new(&cart);
        let main_cpu = NecCpu::new(NecVariant::V33, None);
        let sound_cpu = NecCpu::new(NecVariant::V35, decrypt_table);
        Self {
            main_cpu,
            sound_cpu,
            hw,
            cpu_mode: CpuMode::Natural,
            main_cyc_rem: 0,
            sound_xtal_rem: 0,
            ym_sample_rem: 0,
            audio_out_rem: 0,
            ym_last: [0, 0],
            audio_buf: Vec::with_capacity(2048),
            frame_count: 0,
            preview_sound_active: 24,
            last_soundlatch_writes: 0,
        }
    }

    pub fn set_input(&mut self, input: ArcadeInput) {
        self.hw.input = input;
    }

    pub fn set_cpu_mode(&mut self, mode: CpuMode) {
        self.cpu_mode = mode;
    }

    pub fn framebuffer_rgba(&self) -> &[u8] {
        &self.hw.video.framebuffer
    }

    pub fn audio_samples(&self) -> &[i16] {
        &self.audio_buf
    }

    pub fn clear_audio(&mut self) {
        self.audio_buf.clear();
    }

    pub fn load_save(&mut self, _data: &[u8]) {}

    pub fn take_dirty_save(&mut self) -> Option<&[u8]> {
        None
    }

    pub fn ram_crc16(&self) -> u16 {
        let mut crc: u16 = 0xFFFF;
        for &b in &self.hw.main_ram {
            crc ^= u16::from(b) << 8;
            for _ in 0..8 {
                if (crc & 0x8000) != 0 {
                    crc = (crc << 1) ^ 0x1021;
                } else {
                    crc <<= 1;
                }
            }
        }
        crc
    }

    pub fn sound_debug_info(&self) -> String {
        format!(
            "latch_w={} latch={:#04x}(pend={}) ym_w={} ym_irq={} ga20_w={} | {}",
            self.hw.soundlatch_writes,
            self.hw.soundlatch,
            self.hw.soundlatch_pending,
            self.hw.ym_writes,
            self.hw.ym2151.irq_asserted(),
            self.hw.ga20_writes,
            self.sound_cpu.debug_irq_summary()
        )
    }

    pub fn debug_snapshot(&self) -> DebugSnapshot {
        DebugSnapshot {
            main_pc: self.main_cpu.pc(),
            sound_pc: self.sound_cpu.pc(),
            main_bank: self.hw.main_bank,
            main_halted: self.main_cpu.halted,
            sound_halted: self.sound_cpu.halted,
            videocontrol: self.hw.video.videocontrol,
            unknown_main_ops: self.main_cpu.unknown_opcodes,
            unknown_sound_ops: self.sound_cpu.unknown_opcodes,
        }
    }

    pub fn step_frame(&mut self, scanlines: bool) {
        self.step_frame_inner(scanlines, true, true, true, None);
    }

    pub fn step_frame_boot_skip(&mut self) {
        self.step_frame_inner(false, false, false, true, None);
    }

    pub fn step_frame_preview(&mut self, render_video: bool) {
        if self.hw.soundlatch_writes != self.last_soundlatch_writes
            || self.hw.soundlatch_pending
            || self.hw.sound_reset_req.is_some()
        {
            self.last_soundlatch_writes = self.hw.soundlatch_writes;
            self.preview_sound_active = 6;
        }
        let run_sound = self.preview_sound_active > 0;
        if self.preview_sound_active > 0 {
            self.preview_sound_active -= 1;
        }
        // Once past power-on self-test (`videocontrol & 0x2000 != 0`), attract/title screens
        // spend most of each frame spinning on VBLANK; with calibrated V33 timings, 1/3 clock
        // (3 MHz) maintains smooth 60fps intro/title pacing while keeping WASM preview capture
        // comfortably under host fuel budgets.
        let main_hz_override = if (self.hw.video.videocontrol & 0x2000) != 0 {
            Some(MAIN_CLOCK_HZ / 3)
        } else {
            Some(MAIN_CLOCK_HZ * 2)
        };
        self.step_frame_inner(false, render_video, false, run_sound, main_hz_override);
        if self.hw.soundlatch_writes != self.last_soundlatch_writes || self.hw.soundlatch_pending {
            self.last_soundlatch_writes = self.hw.soundlatch_writes;
            self.preview_sound_active = 6;
        }
    }

    fn step_frame_inner(
        &mut self,
        scanlines: bool,
        render_video: bool,
        render_audio: bool,
        run_sound_cpu: bool,
        main_hz_override: Option<u64>,
    ) {
        let lines_per_sec_num = FRAME_RATE_NUM * (TOTAL_LINES as u64);
        let lines_per_sec_den = FRAME_RATE_DEN;
        // Scanline rate ~ 15,723.27 Hz (6_666_667 / 424).
        // Exact per-scanline budgets using integer Bresenham accumulators.
        let main_hz = main_hz_override.unwrap_or_else(|| match self.cpu_mode {
            CpuMode::Natural => MAIN_CLOCK_HZ,
            CpuMode::HighPerformance => MAIN_CLOCK_HZ * 2,
        });

        for sy in 0..TOTAL_LINES {
            // 1. Render current visible scanline BEFORE any Raster ISR on this line modifies scroll registers.
            if render_video {
                self.hw.video.render_scanline(sy, scanlines);
            }

            // 2. Scanline raster IRQ (IR2) & VBLANK IRQ (IR0)
            let is_raster = (sy as i32) == self.hw.video.raster_irq_position;
            self.hw.pic.set_irq_line(2, is_raster);
            let is_vblank = sy == VIS_MAX_Y + 1;
            self.hw.pic.set_irq_line(0, is_vblank);
            self.main_cpu.set_irq_line(self.hw.pic.int_asserted());

            // 3. Advance Main CPU (NEC V33) for 1 scanline (~572 cycles natural / ~858 high)
            self.main_cyc_rem += main_hz * lines_per_sec_den;
            let main_budget = (self.main_cyc_rem / lines_per_sec_num) as i32;
            self.main_cyc_rem %= lines_per_sec_num;

            let mut remaining = main_budget;
            while remaining > 0 {
                // Split execution if DMA completion occurs during this scanline.
                let slice = if self.hw.dma_cycles_remaining > 0 && self.hw.dma_cycles_remaining < remaining {
                    self.hw.dma_cycles_remaining
                } else {
                    remaining
                };

                self.main_cpu.set_irq_line(self.hw.pic.int_asserted());
                let used = {
                    let mut bus = MainBus { hw: &mut self.hw };
                    self.main_cpu.run_cycles(&mut bus, slice)
                };
                let step = used.max(1);
                remaining -= step;

                if self.hw.dma_cycles_remaining > 0 {
                    self.hw.dma_cycles_remaining -= step;
                    if self.hw.dma_cycles_remaining <= 0 {
                        self.hw.dma_cycles_remaining = 0;
                        self.hw.video.dma_idle = true;
                        self.hw.pic.set_irq_line(1, true);
                    }
                }
                if let Some(rst) = self.hw.sound_reset_req.take() {
                    self.sound_cpu.set_reset_line(rst);
                    if !rst {
                        self.preview_sound_active = 24;
                    }
                }
            }

            // 4. Advance Sound CPU (NEC V35) + YM2151 + GA20 for 1 scanline
            if run_sound_cpu {
                self.sound_xtal_rem += SOUND_XTAL_HZ * lines_per_sec_den;
                let xtal_ticks = self.sound_xtal_rem / lines_per_sec_num;
                self.sound_xtal_rem %= lines_per_sec_num;

                self.ym_sample_rem += u64::from(YM2151_NATIVE_RATE) * lines_per_sec_den;
                let ym_steps = (self.ym_sample_rem / lines_per_sec_num) as usize;
                self.ym_sample_rem %= lines_per_sec_num;

                // Interleave YM2151 timer steps and V35 execution in sub-chunks (~2-4 per line)
                // so YM2151 Timer A/B IRQs are delivered promptly to V35 INTP0.
                let sub_steps = ym_steps.max(1);
                let pck = u64::from(self.sound_cpu.pck_divider());
                let total_sound_cycles = (xtal_ticks / pck) as i32;
                let base_cyc = total_sound_cycles / (sub_steps as i32);
                let extra_cyc = total_sound_cycles % (sub_steps as i32);

                for s in 0..sub_steps {
                    if s < ym_steps {
                        if render_audio {
                            self.ym_last = self.hw.ym2151.step_sample();
                        } else {
                            self.hw.ym2151.step_timers_only();
                        }
                    }
                    self.sound_cpu.set_intp_line(0, self.hw.ym2151.irq_asserted());
                    self.sound_cpu.set_intp_line(1, self.hw.soundlatch_pending);
                    let cyc = base_cyc + if (s as i32) < extra_cyc { 1 } else { 0 };
                    if cyc > 0 && !self.sound_cpu.is_in_reset() {
                        let mut sbus = SoundBus { hw: &mut self.hw };
                        self.sound_cpu.run_cycles(&mut sbus, cyc);
                    }
                }
            }

            // 5. Generate host stereo audio samples (44,100 Hz) for this scanline
            if render_audio {
                self.audio_out_rem += u64::from(SAMPLE_RATE) * lines_per_sec_den;
                let out_samples = (self.audio_out_rem / lines_per_sec_num) as usize;
                self.audio_out_rem %= lines_per_sec_num;

                for _ in 0..out_samples {
                    let ga = i32::from(self.hw.ga20.step_host_sample(SAMPLE_RATE));
                    // Mix YM2151 (stereo, ~40% weight per MAME) + GA20 (mono PCM)
                    let ym_l = (i32::from(self.ym_last[0]) * 5) >> 3;
                    let ym_r = (i32::from(self.ym_last[1]) * 5) >> 3;
                    let mix_l = (ym_l + ga).clamp(-32768, 32767) as i16;
                    let mix_r = (ym_r + ga).clamp(-32768, 32767) as i16;
                    self.audio_buf.push(mix_l);
                    self.audio_buf.push(mix_r);
                }
            } else if run_sound_cpu {
                self.audio_out_rem += u64::from(SAMPLE_RATE) * lines_per_sec_den;
                let out_samples = (self.audio_out_rem / lines_per_sec_num) as usize;
                self.audio_out_rem %= lines_per_sec_num;
                for _ in 0..out_samples {
                    self.hw.ga20.advance_silent(SAMPLE_RATE);
                }
            }
        }

        self.frame_count = self.frame_count.wrapping_add(1);
    }
}
