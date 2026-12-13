//! Pure-Rust Yamaha YM2151 (OPM) 8-Channel 4-Operator FM Synthesizer.
//!
//! Hardware specs on Irem M92 (and compatible arcade boards):
//! - Master clock: `3,579,545 Hz` (`14.318181 MHz / 4` NTSC colorburst crystal)
//! - Native sample clock: `clock / 64 = 55,930.39 Hz`
//! - 8 FM channels × 4 operators (M1, C1, M2, C2), 8 algorithms, 3-bit self-feedback
//! - Hardware LFO (Saw / Square / Triangle / Noise) with AM + PM modulation
//! - 17-bit LFSR Noise generator on Channel 7 Op C2 (arcade percussion / snare / hi-hat)
//! - Dual hardware timers (Timer A 10-bit, Timer B 8-bit) driving Sound CPU IRQ (`INTP0` on V35)

/// Native YM2151 master clock (`3.579545 MHz`).
pub const YM2151_CLOCK_HZ: u32 = 3_579_545;
/// Native YM2151 internal output rate (`3,579,545 / 64 = 55,930.39 Hz`).
pub const YM2151_NATIVE_RATE: u32 = YM2151_CLOCK_HZ / 64;

/// Mapping from OPM slot register group `(reg >> 3) & 3` to logical operator index:
/// 0 = M1, 1 = C1, 2 = M2, 3 = C2.
const REG_SLOT_TO_OP: [usize; 4] = [0, 2, 1, 3];

/// Mapping from 4-bit OPM note nibble (skips 3, 7, 11, 15) to 0..11 semitone index (0 = C#, 11 = C).
const NOTE_TO_SEMITONE: [u8; 16] = [0, 1, 2, 2, 3, 4, 5, 5, 6, 7, 8, 8, 9, 10, 11, 11];

/// Coarse detune (DT2) offsets in 1/64-semitone (KF) units (exact Yamaha OPM table).
const DT2_KF_OFFSET: [i32; 4] = [0, 384, 500, 608];

/// Fine detune (DT1) increment table indexed by `[keycode 0..31][dt1_mag 0..3]`.
const DT1_TABLE: [[i32; 4]; 32] = [
    [0, 0, 1, 2],
    [0, 0, 1, 2],
    [0, 0, 1, 2],
    [0, 0, 1, 2],
    [0, 1, 2, 2],
    [0, 1, 2, 3],
    [0, 1, 2, 3],
    [0, 1, 2, 3],
    [0, 1, 2, 4],
    [0, 1, 3, 4],
    [0, 1, 3, 4],
    [0, 1, 3, 5],
    [0, 2, 4, 5],
    [0, 2, 4, 6],
    [0, 2, 4, 6],
    [0, 2, 5, 7],
    [0, 2, 5, 8],
    [0, 3, 6, 8],
    [0, 3, 6, 9],
    [0, 3, 7, 10],
    [0, 4, 8, 11],
    [0, 4, 8, 12],
    [0, 4, 9, 13],
    [0, 5, 10, 14],
    [0, 5, 11, 16],
    [0, 6, 12, 17],
    [0, 6, 13, 19],
    [0, 7, 14, 20],
    [0, 8, 16, 22],
    [0, 8, 16, 22],
    [0, 8, 16, 22],
    [0, 8, 16, 22],
];

/// YM2151 EG increment pattern table (8 cycles per rate group).
const EG_INC_TABLE: [[u8; 8]; 21] = [
    [0, 1, 0, 1, 0, 1, 0, 1], // 0
    [0, 1, 0, 1, 1, 1, 0, 1], // 1
    [0, 1, 1, 1, 0, 1, 1, 1], // 2
    [0, 1, 1, 1, 1, 1, 1, 1], // 3
    [0, 1, 0, 1, 0, 1, 0, 1], // 4 (rate 0..3 low)
    [0, 1, 0, 1, 1, 1, 0, 1], // 5
    [0, 1, 1, 1, 0, 1, 1, 1], // 6
    [0, 1, 1, 1, 1, 1, 1, 1], // 7
    [1, 1, 1, 1, 1, 1, 1, 1], // 8 (rate 48..51)
    [1, 1, 1, 2, 1, 1, 1, 1], // 9
    [1, 2, 1, 1, 1, 2, 1, 1], // 10
    [1, 2, 1, 2, 1, 2, 1, 1], // 11
    [2, 2, 2, 2, 2, 2, 2, 2], // 12 (rate 52..55)
    [2, 2, 2, 4, 2, 2, 2, 2], // 13
    [2, 4, 2, 2, 2, 4, 2, 2], // 14
    [2, 4, 2, 4, 2, 4, 2, 2], // 15
    [4, 4, 4, 4, 4, 4, 4, 4], // 16 (rate 56..59)
    [4, 4, 4, 8, 4, 4, 4, 4], // 17
    [4, 8, 4, 4, 4, 8, 4, 4], // 18
    [4, 8, 4, 8, 4, 8, 4, 4], // 19
    [8, 8, 8, 8, 8, 8, 8, 8], // 20 (rate 60..63)
];

/// AM sensitivity right-shift per channel `AMS` (0..3).
const AMS_SHIFT: [u8; 4] = [8, 2, 1, 0];

/// PM sensitivity scale factors for channel `PMS` (0..7) in 1/64-semitone units at peak PMD=127.
const PMS_DEPTH: [i32; 8] = [0, 5, 10, 20, 40, 80, 160, 320];

#[derive(Clone, Copy, PartialEq, Eq)]
enum EgState {
    Off,
    Attack,
    Decay,
    Sustain,
    Release,
}

#[derive(Clone, Copy)]
struct Operator {
    dt1: u8,
    mul: u8,
    tl: u8,
    ks: u8,
    ar: u8,
    ame: bool,
    d1r: u8,
    dt2: u8,
    d2r: u8,
    d1l: u8,
    rr: u8,

    phase: u32,
    phase_inc: u32,
    eg_state: EgState,
    eg_level: u16, // 0 = max volume, 1023 = silence
    key_on: bool,
}

impl Default for Operator {
    fn default() -> Self {
        Self {
            dt1: 0,
            mul: 0,
            tl: 0x7F,
            ks: 0,
            ar: 0,
            ame: false,
            d1r: 0,
            dt2: 0,
            d2r: 0,
            d1l: 0,
            rr: 0,
            phase: 0,
            phase_inc: 0,
            eg_state: EgState::Off,
            eg_level: 0x3FF,
            key_on: false,
        }
    }
}

impl Operator {
    #[inline]
    fn sustain_level(&self) -> u16 {
        if self.d1l == 15 {
            0x3E0
        } else {
            u16::from(self.d1l) << 5
        }
    }

    #[inline]
    fn effective_rate(&self, base_rate: u8, kc_5bit: u8) -> u8 {
        if base_rate == 0 {
            return 0;
        }
        let ks_add = kc_5bit >> (3 - self.ks);
        ((base_rate << 1) + ks_add).min(63)
    }

    fn key_on_trigger(&mut self, kc_5bit: u8) {
        if !self.key_on {
            self.key_on = true;
            self.phase = 0;
            let eff_ar = self.effective_rate(self.ar, kc_5bit);
            if eff_ar >= 62 {
                self.eg_level = 0;
                self.eg_state = if self.sustain_level() == 0 {
                    EgState::Sustain
                } else {
                    EgState::Decay
                };
            } else {
                self.eg_state = EgState::Attack;
            }
        }
    }

    fn key_off_trigger(&mut self) {
        if self.key_on {
            self.key_on = false;
            if self.eg_state != EgState::Off {
                self.eg_state = EgState::Release;
            }
        }
    }

    #[inline]
    fn step_eg(&mut self, eg_counter: u32, kc_5bit: u8) {
        let rate = match self.eg_state {
            EgState::Off => return,
            EgState::Attack => self.effective_rate(self.ar, kc_5bit),
            EgState::Decay => self.effective_rate(self.d1r, kc_5bit),
            EgState::Sustain => self.effective_rate(self.d2r, kc_5bit),
            EgState::Release => self.effective_rate((self.rr << 1) | 1, kc_5bit),
        };
        if rate == 0 {
            return;
        }
        let shift = if rate < 48 {
            11u32.saturating_sub(u32::from(rate >> 2))
        } else {
            0
        };
        if shift > 0 && (eg_counter & ((1u32 << shift) - 1)) != 0 {
            return;
        }
        let step_idx = ((eg_counter >> shift) & 7) as usize;
        let row = if rate < 4 {
            0
        } else if rate < 48 {
            usize::from(rate & 3)
        } else if rate < 60 {
            8 + usize::from(rate - 48)
        } else {
            20
        };
        let inc = u16::from(EG_INC_TABLE[row][step_idx]);
        if inc == 0 {
            return;
        }

        match self.eg_state {
            EgState::Attack => {
                if rate >= 62 {
                    self.eg_level = 0;
                } else {
                    let step_down = ((i32::from(self.eg_level) * i32::from(inc)) >> 4) + 1;
                    self.eg_level = self.eg_level.saturating_sub(step_down as u16);
                }
                if self.eg_level == 0 {
                    self.eg_state = if self.sustain_level() == 0 {
                        EgState::Sustain
                    } else {
                        EgState::Decay
                    };
                }
            }
            EgState::Decay => {
                self.eg_level = (self.eg_level + inc).min(0x3FF);
                if self.eg_level >= self.sustain_level() {
                    self.eg_state = EgState::Sustain;
                }
            }
            EgState::Sustain => {
                self.eg_level = (self.eg_level + inc).min(0x3FF);
                if self.eg_level >= 0x3FF {
                    self.eg_state = EgState::Off;
                }
            }
            EgState::Release => {
                self.eg_level = (self.eg_level + inc).min(0x3FF);
                if self.eg_level >= 0x3FF {
                    self.eg_state = EgState::Off;
                }
            }
            EgState::Off => {}
        }
    }
}

#[derive(Clone, Copy, Default)]
struct Channel {
    rl: u8,      // bit 0 = Left, bit 1 = Right
    fb: u8,      // 0..7
    con: u8,     // 0..7
    kc: u8,      // 7-bit key code
    kf: u8,      // 6-bit key fraction (0..63)
    pms: u8,     // 0..7
    ams: u8,     // 0..3
    fb_out: [i32; 2],
    ops: [Operator; 4], // [M1, C1, M2, C2]
}

impl Channel {
    #[inline]
    fn keycode_5bit(&self) -> u8 {
        let oct = (self.kc >> 4) & 7;
        let note = self.kc & 0x0F;
        // OPM 5-bit key code: top 3 bits = octave, low 2 bits = note >> 2
        ((oct << 2) | (note >> 2)).min(31)
    }
}

pub struct Ym2151 {
    addr_latch: u8,
    status: u8,

    // Hardware timers
    timer_a_load: u16,
    timer_a_cnt: u16,
    timer_a_run: bool,
    timer_a_irq_en: bool,
    timer_b_load: u8,
    timer_b_cnt: u16,
    timer_b_sub: u8,
    timer_b_run: bool,
    timer_b_irq_en: bool,
    csm_mode: bool,

    // LFO
    lfo_freq: u8,
    lfo_phase: u32,
    lfo_amd: u8,
    lfo_pmd: u8,
    lfo_wave: u8,
    lfo_reset: bool,
    lfo_am_val: u16,
    lfo_pm_val: i32,

    // Noise (Channel 7 Op C2)
    noise_enable: bool,
    noise_freq: u8,
    noise_cnt: u8,
    noise_lfsr: u32,
    noise_bit: bool,

    // EG global prescaler (ticks every 3 native samples)
    eg_prescale: u8,
    eg_counter: u32,

    // 8 FM channels
    channels: [Channel; 8],

    // Precomputed lookup tables:
    // - `sin_tab[0..1024]`: quarter-wave log-sin in 4.8 fixed-point attenuation + sign
    // - `exp_tab[0..4096]`: attenuation (0..1023 * 4) -> linear 14-bit magnitude
    // - `pitch_tab[0..768]`: phase increment per native sample for 12 octaves × 64 KF steps (centered on octave 7)
    sin_tab: Vec<u16>,
    exp_tab: Vec<i32>,
    base_inc_tab: Vec<u32>,
}

impl Ym2151 {
    pub fn new() -> Self {
        // Precompute full 1024-entry log-sine attenuation table (quarter-wave mirrored).
        let mut sin_tab = vec![0u16; 1024];
        for i in 0..256usize {
            let angle = (i as f64 + 0.5) * std::f64::consts::FRAC_PI_2 / 256.0;
            let s = angle.sin().max(1e-9);
            let atten = (-s.log2() * 256.0).round().clamp(0.0, 4095.0) as u16;
            sin_tab[i] = atten;
            sin_tab[511 - i] = atten;
            sin_tab[512 + i] = atten | 0x8000;
            sin_tab[1023 - i] = atten | 0x8000;
        }

        // Precompute exponential table: index = total attenuation in 1/256-octave (0..4095).
        // Each 256 steps halves amplitude (6 dB). Max magnitude at index 0 is 4096.
        let mut exp_tab = vec![0i32; 4096];
        for (i, slot) in exp_tab.iter_mut().enumerate() {
            let lin = (4096.0 * 2.0f64.powf(-(i as f64) / 256.0)).round() as i32;
            *slot = lin;
        }

        // Precompute phase increments (20-bit phase: top 10 bits = sine table index)
        // for 768 KF steps per octave (12 semitones × 64 KF steps) at reference octave 7.
        // In YM2151 at 3.579545 MHz: Octave 4, Semitone 8 (note 10 = A4, C#=0..C=11) = 440.0 Hz.
        // At Octave 7, Semitone 8 = 440 * 8 = 3520.0 Hz.
        // Semitone 0 (C#7) is 8 semitones below A7: 3520 * 2^(-8/12) Hz.
        let mut base_inc_tab = vec![0u32; 768 * 2];
        let native_rate = (YM2151_CLOCK_HZ as f64) / 64.0;
        for step in 0..base_inc_tab.len() {
            let semitones_from_a7 = (step as f64) / 64.0 - 8.0;
            let freq_hz = 3520.0 * 2.0f64.powf(semitones_from_a7 / 12.0);
            let inc = (freq_hz * 1_048_576.0 / native_rate).round().max(1.0) as u32;
            base_inc_tab[step] = inc;
        }

        let mut ym = Self {
            addr_latch: 0,
            status: 0,
            timer_a_load: 0,
            timer_a_cnt: 0,
            timer_a_run: false,
            timer_a_irq_en: false,
            timer_b_load: 0,
            timer_b_cnt: 0,
            timer_b_sub: 0,
            timer_b_run: false,
            timer_b_irq_en: false,
            csm_mode: false,
            lfo_freq: 0,
            lfo_phase: 0,
            lfo_amd: 0,
            lfo_pmd: 0,
            lfo_wave: 0,
            lfo_reset: false,
            lfo_am_val: 0,
            lfo_pm_val: 0,
            noise_enable: false,
            noise_freq: 0,
            noise_cnt: 0,
            noise_lfsr: 1,
            noise_bit: false,
            eg_prescale: 0,
            eg_counter: 0,
            channels: [Channel::default(); 8],
            sin_tab,
            exp_tab,
            base_inc_tab,
        };
        for ch in 0..8 {
            ym.channels[ch].rl = 3;
            ym.recompute_channel_pitch(ch);
        }
        ym
    }

    #[inline]
    pub fn read_status(&self) -> u8 {
        self.status & 0x03
    }

    #[inline]
    pub fn irq_asserted(&self) -> bool {
        (self.status & 0x03) != 0
    }

    #[inline]
    pub fn write_address(&mut self, addr: u8) {
        self.addr_latch = addr;
    }

    pub fn write_data(&mut self, data: u8) {
        let reg = self.addr_latch;
        match reg {
            0x01 => {
                // Test register: bit 1 resets & holds LFO
                self.lfo_reset = (data & 0x02) != 0;
                if self.lfo_reset {
                    self.lfo_phase = 0;
                }
            }
            0x08 => {
                // Key On / Off: bits 0..2 = channel, bits 3..6 = M1/C1/M2/C2
                let ch = usize::from(data & 7);
                let kc5 = self.channels[ch].keycode_5bit();
                for op in 0..4 {
                    if (data & (1 << (3 + op))) != 0 {
                        self.channels[ch].ops[op].key_on_trigger(kc5);
                    } else {
                        self.channels[ch].ops[op].key_off_trigger();
                    }
                }
            }
            0x0F => {
                // Noise control: bit 7 = enable, bits 0..4 = frequency
                self.noise_enable = (data & 0x80) != 0;
                self.noise_freq = data & 0x1F;
            }
            0x10 => {
                self.timer_a_load = (self.timer_a_load & 0x0003) | (u16::from(data) << 2);
            }
            0x11 => {
                self.timer_a_load = (self.timer_a_load & 0x03FC) | u16::from(data & 3);
            }
            0x12 => {
                self.timer_b_load = data;
            }
            0x14 => {
                // Timer control & IRQ reset
                if (data & 0x10) != 0 {
                    self.status &= !0x01;
                }
                if (data & 0x20) != 0 {
                    self.status &= !0x02;
                }
                let run_a = (data & 0x01) != 0;
                let run_b = (data & 0x02) != 0;
                if run_a && !self.timer_a_run {
                    self.timer_a_cnt = 1024 - self.timer_a_load;
                }
                if run_b && !self.timer_b_run {
                    self.timer_b_cnt = 256 - u16::from(self.timer_b_load);
                    self.timer_b_sub = 0;
                }
                self.timer_a_run = run_a;
                self.timer_b_run = run_b;
                self.timer_a_irq_en = (data & 0x04) != 0;
                self.timer_b_irq_en = (data & 0x08) != 0;
                self.csm_mode = (data & 0x80) != 0;
            }
            0x18 => {
                self.lfo_freq = data;
            }
            0x19 => {
                if (data & 0x80) != 0 {
                    self.lfo_pmd = data & 0x7F;
                } else {
                    self.lfo_amd = data & 0x7F;
                }
            }
            0x1B => {
                self.lfo_wave = data & 3;
            }
            0x20..=0x27 => {
                let ch = usize::from(reg & 7);
                let c = &mut self.channels[ch];
                c.rl = (data >> 6) & 3;
                c.fb = (data >> 3) & 7;
                c.con = data & 7;
            }
            0x28..=0x2F => {
                let ch = usize::from(reg & 7);
                self.channels[ch].kc = data & 0x7F;
                self.recompute_channel_pitch(ch);
            }
            0x30..=0x37 => {
                let ch = usize::from(reg & 7);
                self.channels[ch].kf = (data >> 2) & 0x3F;
                self.recompute_channel_pitch(ch);
            }
            0x38..=0x3F => {
                let ch = usize::from(reg & 7);
                let c = &mut self.channels[ch];
                c.pms = (data >> 4) & 7;
                c.ams = data & 3;
            }
            0x40..=0x5F => {
                let ch = usize::from(reg & 7);
                let op = REG_SLOT_TO_OP[usize::from((reg >> 3) & 3)];
                self.channels[ch].ops[op].dt1 = (data >> 4) & 7;
                self.channels[ch].ops[op].mul = data & 0x0F;
                self.recompute_op_pitch(ch, op);
            }
            0x60..=0x7F => {
                let ch = usize::from(reg & 7);
                let op = REG_SLOT_TO_OP[usize::from((reg >> 3) & 3)];
                self.channels[ch].ops[op].tl = data & 0x7F;
            }
            0x80..=0x9F => {
                let ch = usize::from(reg & 7);
                let op = REG_SLOT_TO_OP[usize::from((reg >> 3) & 3)];
                self.channels[ch].ops[op].ks = (data >> 6) & 3;
                self.channels[ch].ops[op].ar = data & 0x1F;
            }
            0xA0..=0xBF => {
                let ch = usize::from(reg & 7);
                let op = REG_SLOT_TO_OP[usize::from((reg >> 3) & 3)];
                self.channels[ch].ops[op].ame = (data & 0x80) != 0;
                self.channels[ch].ops[op].d1r = data & 0x1F;
            }
            0xC0..=0xDF => {
                let ch = usize::from(reg & 7);
                let op = REG_SLOT_TO_OP[usize::from((reg >> 3) & 3)];
                self.channels[ch].ops[op].dt2 = (data >> 6) & 3;
                self.channels[ch].ops[op].d2r = data & 0x1F;
                self.recompute_op_pitch(ch, op);
            }
            0xE0..=0xFF => {
                let ch = usize::from(reg & 7);
                let op = REG_SLOT_TO_OP[usize::from((reg >> 3) & 3)];
                self.channels[ch].ops[op].d1l = (data >> 4) & 0x0F;
                self.channels[ch].ops[op].rr = data & 0x0F;
            }
            _ => {}
        }
    }

    fn recompute_channel_pitch(&mut self, ch: usize) {
        for op in 0..4 {
            self.recompute_op_pitch(ch, op);
        }
    }

    fn recompute_op_pitch(&mut self, ch: usize, op_idx: usize) {
        let c = &self.channels[ch];
        let oct = i32::from((c.kc >> 4) & 7);
        let semi = i32::from(NOTE_TO_SEMITONE[usize::from(c.kc & 0x0F)]);
        let kf = i32::from(c.kf);
        let dt2 = DT2_KF_OFFSET[usize::from(c.ops[op_idx].dt2)];
        let kc5 = usize::from(c.keycode_5bit());

        let mut total_kf = semi * 64 + kf + dt2;
        let mut eff_oct = oct;
        while total_kf >= 768 {
            total_kf -= 768;
            eff_oct += 1;
        }
        let base_oct7 = self.base_inc_tab[total_kf as usize];
        let shifted = if eff_oct <= 7 {
            base_oct7 >> (7 - eff_oct)
        } else {
            base_oct7 << (eff_oct - 7).min(3)
        };

        let op = &self.channels[ch].ops[op_idx];
        let dt1_mag = DT1_TABLE[kc5][usize::from(op.dt1 & 3)];
        let dt1_delta = if (op.dt1 & 4) != 0 { -dt1_mag } else { dt1_mag };
        let with_dt1 = (shifted as i32 + dt1_delta).max(1) as u32;
        let mul_inc = if op.mul == 0 {
            (with_dt1 >> 1).max(1)
        } else {
            with_dt1.wrapping_mul(u32::from(op.mul))
        };
        self.channels[ch].ops[op_idx].phase_inc = mul_inc;
    }

    #[inline]
    fn step_timers(&mut self) {
        if self.timer_a_run {
            if self.timer_a_cnt <= 1 {
                self.timer_a_cnt = 1024 - self.timer_a_load;
                if self.timer_a_irq_en {
                    self.status |= 0x01;
                }
                if self.csm_mode {
                    for ch in 0..8 {
                        let kc5 = self.channels[ch].keycode_5bit();
                        for op in 0..4 {
                            if !self.channels[ch].ops[op].key_on {
                                self.channels[ch].ops[op].key_on_trigger(kc5);
                                self.channels[ch].ops[op].key_off_trigger();
                            }
                        }
                    }
                }
            } else {
                self.timer_a_cnt -= 1;
            }
        }

        if self.timer_b_run {
            self.timer_b_sub = self.timer_b_sub.wrapping_add(1) & 15;
            if self.timer_b_sub == 0 {
                if self.timer_b_cnt <= 1 {
                    self.timer_b_cnt = 256 - u16::from(self.timer_b_load);
                    if self.timer_b_irq_en {
                        self.status |= 0x02;
                    }
                } else {
                    self.timer_b_cnt -= 1;
                }
            }
        }
    }

    #[inline]
    fn step_lfo(&mut self) {
        if self.lfo_reset {
            self.lfo_am_val = 0;
            self.lfo_pm_val = 0;
            return;
        }
        // OPM LFO phase rate: high nibble = octave, low nibble = mantissa
        let exp = (self.lfo_freq >> 4) & 0x0F;
        let mant = u32::from(0x10 | (self.lfo_freq & 0x0F));
        let inc = mant << exp;
        self.lfo_phase = self.lfo_phase.wrapping_add(inc);
        let step = ((self.lfo_phase >> 24) & 0xFF) as u8;

        let (am_raw, pm_raw): (u8, i32) = match self.lfo_wave {
            // Sawtooth
            0 => {
                let am = 255 - step;
                let pm = if step < 128 {
                    i32::from(step)
                } else {
                    i32::from(step) - 256
                };
                (am, pm)
            }
            // Square
            1 => {
                if step < 128 {
                    (255, 127)
                } else {
                    (0, -128)
                }
            }
            // Triangle
            2 => {
                let am = if step < 128 {
                    step << 1
                } else {
                    (255 - step) << 1
                };
                let pm = if step < 64 {
                    i32::from(step) << 1
                } else if step < 192 {
                    255 - (i32::from(step) << 1)
                } else {
                    (i32::from(step) << 1) - 512
                };
                (am, pm)
            }
            // Noise
            _ => {
                let n = ((self.noise_lfsr >> 8) & 0xFF) as u8;
                (n, i32::from(n as i8))
            }
        };
        // Scale AM into 10-bit EG attenuation units (AMD 0..127 -> up to ~12 dB)
        self.lfo_am_val = ((u16::from(am_raw) * u16::from(self.lfo_amd)) >> 8) as u16;
        self.lfo_pm_val = (pm_raw * i32::from(self.lfo_pmd)) >> 7;
    }

    #[inline]
    fn step_noise(&mut self) {
        let period = (31 - self.noise_freq).max(1);
        self.noise_cnt += 1;
        if self.noise_cnt >= period {
            self.noise_cnt = 0;
            let bit = ((self.noise_lfsr ^ (self.noise_lfsr >> 3)) & 1) != 0;
            self.noise_lfsr = (self.noise_lfsr >> 1) | if bit { 1 << 16 } else { 0 };
            self.noise_bit = (self.noise_lfsr & 1) != 0;
        }
    }

    #[inline]
    fn eval_op(&self, op: &Operator, phase_mod: i32, am_atten: u16) -> i32 {
        let total_eg = op.eg_level + (u16::from(op.tl) << 3) + if op.ame { am_atten } else { 0 };
        if total_eg >= 0x3FF {
            return 0;
        }
        let phase_idx = (((op.phase >> 10) as i32).wrapping_add(phase_mod) & 0x3FF) as usize;
        let sin_val = self.sin_tab[phase_idx];
        let atten = usize::from(sin_val & 0x7FFF) + (usize::from(total_eg) << 2);
        if atten >= 4096 {
            return 0;
        }
        let mag = self.exp_tab[atten];
        if (sin_val & 0x8000) != 0 { -mag } else { mag }
    }

    #[inline]
    fn eval_noise_op(&self, op: &Operator, am_atten: u16) -> i32 {
        let total_eg = op.eg_level + (u16::from(op.tl) << 3) + if op.ame { am_atten } else { 0 };
        if total_eg >= 0x3FF {
            return 0;
        }
        let atten = (usize::from(total_eg) << 2).min(4095);
        let mag = self.exp_tab[atten];
        if self.noise_bit { mag } else { -mag }
    }

    /// Advances hardware timers without synthesizing FM audio (used during headless preview capture).
    #[inline]
    pub fn step_timers_only(&mut self) {
        self.step_timers();
    }

    /// Steps the YM2151 by one native sample (`1 / 55,930.39 s` = 64 master clocks)
    /// and returns stereo `[left, right]` 16-bit PCM.
    #[inline]
    pub fn step_sample(&mut self) -> [i16; 2] {
        self.step_timers();
        self.step_lfo();
        self.step_noise();

        // Advance Envelope Generator every 3 native samples (clock / 192).
        self.eg_prescale += 1;
        let tick_eg = if self.eg_prescale >= 3 {
            self.eg_prescale = 0;
            self.eg_counter = self.eg_counter.wrapping_add(1);
            true
        } else {
            false
        };

        let mut out_l = 0i32;
        let mut out_r = 0i32;

        for ch in 0..8 {
            // Fast-path: skip channels whose 4 operators are all completely silent (Off).
            {
                let ops = &self.channels[ch].ops;
                if ops[0].eg_state == EgState::Off
                    && ops[1].eg_state == EgState::Off
                    && ops[2].eg_state == EgState::Off
                    && ops[3].eg_state == EgState::Off
                {
                    continue;
                }
            }
            let kc5 = self.channels[ch].keycode_5bit();
            let pms = usize::from(self.channels[ch].pms);
            let pm_mul = if pms == 0 || self.lfo_pm_val == 0 {
                0i32
            } else {
                // Fractional phase-inc delta: ~0.000903 * kf_delta (approx 1/1107 per KF step)
                (self.lfo_pm_val * PMS_DEPTH[pms]) >> 7
            };

            for op_idx in 0..4 {
                let op = &mut self.channels[ch].ops[op_idx];
                if tick_eg {
                    op.step_eg(self.eg_counter, kc5);
                }
                let inc = if pm_mul == 0 {
                    op.phase_inc
                } else {
                    let delta = ((i64::from(op.phase_inc) * i64::from(pm_mul)) >> 10) as i32;
                    (op.phase_inc as i32 + delta).max(1) as u32
                };
                op.phase = op.phase.wrapping_add(inc) & 0xF_FFFF;
            }

            let c = &self.channels[ch];
            if c.rl == 0 {
                continue;
            }
            let am_atten = self.lfo_am_val >> AMS_SHIFT[usize::from(c.ams)];

            // Op 0 (M1) with self-feedback
            let fb_mod = if c.fb == 0 {
                0
            } else {
                (c.fb_out[0] + c.fb_out[1]) >> (9 - c.fb)
            };
            let m1 = self.eval_op(&c.ops[0], fb_mod, am_atten);
            let m1_mod = m1 >> 1;

            let is_noise_c2 = ch == 7 && self.noise_enable;
            let sample = match c.con {
                0 => {
                    // M1 -> C1 -> M2 -> C2
                    let c1 = self.eval_op(&c.ops[1], m1_mod, am_atten);
                    let m2 = self.eval_op(&c.ops[2], c1 >> 1, am_atten);
                    if is_noise_c2 {
                        self.eval_noise_op(&c.ops[3], am_atten)
                    } else {
                        self.eval_op(&c.ops[3], m2 >> 1, am_atten)
                    }
                }
                1 => {
                    // (M1 + C1) -> M2 -> C2
                    let c1 = self.eval_op(&c.ops[1], 0, am_atten);
                    let m2 = self.eval_op(&c.ops[2], (m1 + c1) >> 1, am_atten);
                    if is_noise_c2 {
                        self.eval_noise_op(&c.ops[3], am_atten)
                    } else {
                        self.eval_op(&c.ops[3], m2 >> 1, am_atten)
                    }
                }
                2 => {
                    // (M1 + (C1 -> M2)) -> C2
                    let c1 = self.eval_op(&c.ops[1], 0, am_atten);
                    let m2 = self.eval_op(&c.ops[2], c1 >> 1, am_atten);
                    if is_noise_c2 {
                        self.eval_noise_op(&c.ops[3], am_atten)
                    } else {
                        self.eval_op(&c.ops[3], (m1 + m2) >> 1, am_atten)
                    }
                }
                3 => {
                    // ((M1 -> C1) + M2) -> C2
                    let c1 = self.eval_op(&c.ops[1], m1_mod, am_atten);
                    let m2 = self.eval_op(&c.ops[2], 0, am_atten);
                    if is_noise_c2 {
                        self.eval_noise_op(&c.ops[3], am_atten)
                    } else {
                        self.eval_op(&c.ops[3], (c1 + m2) >> 1, am_atten)
                    }
                }
                4 => {
                    // (M1 -> C1) + (M2 -> C2)
                    let c1 = self.eval_op(&c.ops[1], m1_mod, am_atten);
                    let m2 = self.eval_op(&c.ops[2], 0, am_atten);
                    let c2 = if is_noise_c2 {
                        self.eval_noise_op(&c.ops[3], am_atten)
                    } else {
                        self.eval_op(&c.ops[3], m2 >> 1, am_atten)
                    };
                    c1 + c2
                }
                5 => {
                    // M1 -> (C1 + M2 + C2)
                    let c1 = self.eval_op(&c.ops[1], m1_mod, am_atten);
                    let m2 = self.eval_op(&c.ops[2], m1_mod, am_atten);
                    let c2 = if is_noise_c2 {
                        self.eval_noise_op(&c.ops[3], am_atten)
                    } else {
                        self.eval_op(&c.ops[3], m1_mod, am_atten)
                    };
                    c1 + m2 + c2
                }
                6 => {
                    // (M1 -> C1) + M2 + C2
                    let c1 = self.eval_op(&c.ops[1], m1_mod, am_atten);
                    let m2 = self.eval_op(&c.ops[2], 0, am_atten);
                    let c2 = if is_noise_c2 {
                        self.eval_noise_op(&c.ops[3], am_atten)
                    } else {
                        self.eval_op(&c.ops[3], 0, am_atten)
                    };
                    c1 + m2 + c2
                }
                _ => {
                    // M1 + C1 + M2 + C2
                    let c1 = self.eval_op(&c.ops[1], 0, am_atten);
                    let m2 = self.eval_op(&c.ops[2], 0, am_atten);
                    let c2 = if is_noise_c2 {
                        self.eval_noise_op(&c.ops[3], am_atten)
                    } else {
                        self.eval_op(&c.ops[3], 0, am_atten)
                    };
                    m1 + c1 + m2 + c2
                }
            };

            let rl = c.rl;
            self.channels[ch].fb_out[1] = self.channels[ch].fb_out[0];
            self.channels[ch].fb_out[0] = m1;

            if (rl & 1) != 0 {
                out_l += sample;
            }
            if (rl & 2) != 0 {
                out_r += sample;
            }
        }

        // Scale summed 8-channel FM output into crisp 16-bit headroom.
        [
            ((out_l * 3) >> 2).clamp(-32768, 32767) as i16,
            ((out_r * 3) >> 2).clamp(-32768, 32767) as i16,
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ym2151_timers_trigger_and_clear_irq() {
        let mut ym = Ym2151::new();
        // Set Timer A load = 1020 -> 4 samples until overflow
        ym.write_address(0x10);
        ym.write_data(0xFF); // bits 9..2 = 0x3FC (1020)
        ym.write_address(0x11);
        ym.write_data(0x00);
        // Enable & start Timer A + IRQ A
        ym.write_address(0x14);
        ym.write_data(0x05);
        for _ in 0..3 {
            let _ = ym.step_sample();
            assert!(!ym.irq_asserted());
        }
        let _ = ym.step_sample();
        assert!(ym.irq_asserted());
        assert_eq!(ym.read_status() & 0x01, 0x01);
        // Reset Timer A IRQ flag
        ym.write_address(0x14);
        ym.write_data(0x15);
        assert!(!ym.irq_asserted());
    }

    #[test]
    fn ym2151_synthesizes_audible_fm_tone() {
        let mut ym = Ym2151::new();
        // Ch 0: L+R, Algo 7 (4 carriers), A4 (KC=0x4A)
        ym.write_address(0x20);
        ym.write_data(0xC7);
        ym.write_address(0x28);
        ym.write_data(0x4A);
        // Op M1 (slot 0, ch 0): MUL=1, TL=0, AR=31, D1R=0, RR=7
        ym.write_address(0x40);
        ym.write_data(0x01);
        ym.write_address(0x60);
        ym.write_data(0x00);
        ym.write_address(0x80);
        ym.write_data(0x1F);
        ym.write_address(0xE0);
        ym.write_data(0x07);
        // Key On M1 on Ch 0
        ym.write_address(0x08);
        ym.write_data(0x08);

        let mut peak = 0i32;
        for _ in 0..256 {
            let [l, r] = ym.step_sample();
            peak = peak.max(i32::from(l).abs()).max(i32::from(r).abs());
        }
        assert!(peak > 1000, "expected audible YM2151 FM tone, got peak={peak}");
    }
}
