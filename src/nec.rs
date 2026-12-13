//! Pure-Rust NEC V33 (main CPU) and NEC V35 (encrypted sound MCU) emulator core.
//!
//! Supports the full 8086 / 80186 / NEC V30 / V33 / V35 instruction set:
//! - Standard 8086 + 80186 instructions (`PUSHA/POPA`, `ENTER/LEAVE`, `BOUND`, `IMUL imm`,
//!   `PUSH imm`, `INS/OUTS`, `SHL/SHR/SAR/ROL/ROR/RCL/RCR imm8`)
//! - NEC V30/V33 extensions (`REPNC/REPC`, `0x0F` `TEST1/CLR1/SET1/NOT1`, `ADD4S/SUB4S/CMP4S`,
//!   `ROL4/ROR4`, `INS/EXT` bitfields)
//! - NEC V35 MCU features:
//!   - 256-byte on-chip opcode decryption table (active when `MF == 0`)
//!   - 256-byte internal RAM holding 8 register banks (remappable via `IDB`, default `0xFFE00`)
//!   - Special Function Registers (`EXIC0..2`, `TM0/MD0/TM1/MD1/TMC0/TMC1/TMIC0..2`, `PRC`, `TBIC`,
//!     `ISPR`, `IRQS`, `FLAG`, `P1`, `IDB`)
//!   - Priority interrupt controller (`INTP0..2`, `INTTU0..2`, `INTTB`) and `FINT`, `RETRBI`,
//!     `BRKCS`, `TSKSW`, `MOVSPA`, `MOVSPB`, `BTCLR`, `BRKN`, `BRKS`

/// Hardware bus interface for NEC V33 / V35 CPUs.
pub trait NecBus {
    fn read_byte(&mut self, addr: u32) -> u8;
    fn write_byte(&mut self, addr: u32, val: u8);

    #[inline]
    fn read_word(&mut self, addr: u32) -> u16 {
        let lo = self.read_byte(addr);
        let hi = self.read_byte(addr.wrapping_add(1) & 0xF_FFFF);
        u16::from_le_bytes([lo, hi])
    }

    #[inline]
    fn write_word(&mut self, addr: u32, val: u16) {
        let [lo, hi] = val.to_le_bytes();
        self.write_byte(addr, lo);
        self.write_byte(addr.wrapping_add(1) & 0xF_FFFF, hi);
    }

    #[inline]
    fn read_port_byte(&mut self, _port: u16) -> u8 {
        0xFF
    }

    #[inline]
    fn write_port_byte(&mut self, _port: u16, _val: u8) {}

    #[inline]
    fn read_port_word(&mut self, port: u16) -> u16 {
        let lo = self.read_port_byte(port);
        let hi = self.read_port_byte(port.wrapping_add(1));
        u16::from_le_bytes([lo, hi])
    }

    #[inline]
    fn write_port_word(&mut self, port: u16, val: u16) {
        let [lo, hi] = val.to_le_bytes();
        self.write_port_byte(port, lo);
        self.write_port_byte(port.wrapping_add(1), hi);
    }

    /// Returns the interrupt vector from the external PIC (INTA cycle).
    #[inline]
    fn ack_irq(&mut self) -> u8 {
        0xFF
    }

    /// Returns `true` if reading `addr` can observe external/hardware side effects
    /// or asynchronously changing device state (MMIO status registers, latches, etc.).
    #[inline(always)]
    fn is_volatile_read(&self, _addr: u32) -> bool {
        false
    }

    /// Returns `true` if `addr` is plain, side-effect-free scratch RAM (never VRAM, MMIO,
    /// ROM, or SFRs), allowing cycle-exact acceleration of RAM-counter idle loops such as
    /// `INC WORD [rng]; TEST [vblank_flag], 0xFFFF; JZ`.
    #[inline(always)]
    fn is_plain_ram(&self, _addr: u32) -> bool {
        false
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum NecVariant {
    V33,
    V35,
}

// Interrupt source bitmasks (matching NEC V25/V35 hardware).
const IRQ_INT: u32 = 1 << 0;
const IRQ_NMI: u32 = 1 << 1;
const IRQ_INTTU0: u32 = 1 << 2;
const IRQ_INTTU1: u32 = 1 << 3;
const IRQ_INTTU2: u32 = 1 << 4;
const IRQ_INTD0: u32 = 1 << 5;
const IRQ_INTD1: u32 = 1 << 6;
const IRQ_INTP0: u32 = 1 << 7;
const IRQ_INTP1: u32 = 1 << 8;
const IRQ_INTP2: u32 = 1 << 9;
const IRQ_INTTB: u32 = 1 << 16;

const IRQ_V35_PRIORITY_MASK: u32 =
    IRQ_INTTU0 | IRQ_INTTU1 | IRQ_INTTU2 | IRQ_INTD0 | IRQ_INTD1 | IRQ_INTP0 | IRQ_INTP1 | IRQ_INTP2 | IRQ_INTTB;

// V35 fixed interrupt vectors
const VEC_DIVIDE: u8 = 0;
const VEC_TRAP: u8 = 1;
const VEC_NMI: u8 = 2;
const VEC_BRKV: u8 = 4;
const VEC_CHKIND: u8 = 5;
const VEC_INTD0: u8 = 20;
const VEC_INTD1: u8 = 21;
const VEC_INTP0: u8 = 24;
const VEC_INTP1: u8 = 25;
const VEC_INTP2: u8 = 26;
const VEC_INTTU0: u8 = 28;
const VEC_INTTU1: u8 = 29;
const VEC_INTTU2: u8 = 30;
const VEC_INTTB: u8 = 31;

// Register offsets within a 32-byte V35 register bank (little-endian).
const OFF_VECTOR_PC: usize = 0x02;
const OFF_PSW_SAVE: usize = 0x04;
const OFF_PC_SAVE: usize = 0x06;
const OFF_DS0: usize = 0x08; // DS
const OFF_SS: usize = 0x0A;  // SS
const OFF_PS: usize = 0x0C;  // CS
const OFF_DS1: usize = 0x0E; // ES
const OFF_IY: usize = 0x10;  // DI
const OFF_IX: usize = 0x12;  // SI
const OFF_BP: usize = 0x14;  // BP
const OFF_SP: usize = 0x16;  // SP
const OFF_BW: usize = 0x18;  // BX
const OFF_DW: usize = 0x1A;  // DX
const OFF_CW: usize = 0x1C;  // CX
const OFF_AW: usize = 0x1E;  // AX

/// Word register index (x86 ModRM encoding 0..7) -> bank byte offset.
const WREG_OFF: [usize; 8] = [
    OFF_AW, OFF_CW, OFF_DW, OFF_BW, OFF_SP, OFF_BP, OFF_IX, OFF_IY,
];

/// Byte register index (x86 ModRM encoding: AL,CL,DL,BL,AH,CH,DH,BH) -> bank byte offset.
const BREG_OFF: [usize; 8] = [
    OFF_AW,     // AL (0x1E)
    OFF_CW,     // CL (0x1C)
    OFF_DW,     // DL (0x1A)
    OFF_BW,     // BL (0x18)
    OFF_AW + 1, // AH (0x1F)
    OFF_CW + 1, // CH (0x1D)
    OFF_DW + 1, // DH (0x1B)
    OFF_BW + 1, // BH (0x19)
];

/// Segment register index (x86 encoding: 0=ES, 1=CS, 2=SS, 3=DS) -> bank byte offset.
const SREG_OFF: [usize; 4] = [OFF_DS1, OFF_PS, OFF_SS, OFF_DS0];

const SEG_ES: u8 = 0;
const SEG_CS: u8 = 1;
const SEG_SS: u8 = 2;
const SEG_DS: u8 = 3;

const REP_NONE: u8 = 0;
const REP_NC: u8 = 1;
const REP_C: u8 = 2;
const REP_NE: u8 = 3;
const REP_E: u8 = 4;

const PARITY_TABLE: [bool; 256] = {
    let mut t = [false; 256];
    let mut i = 0usize;
    while i < 256 {
        let mut x = i;
        let mut bits = 0u32;
        while x != 0 {
            bits += (x & 1) as u32;
            x >>= 1;
        }
        t[i] = (bits & 1) == 0;
        i += 1;
    }
    t
};

#[derive(Clone)]
pub struct NecCpu {
    pub variant: NecVariant,
    /// 256 bytes of V35 internal RAM (holds 8 register banks; bank 7 is at 0xE0..0xFF).
    /// V33 uses bank 7 as its register file.
    internal_ram: [u8; 256],
    rb: u8,
    pub ip: u16,

    // Flags
    cf: bool,
    pf: bool,
    af: bool,
    zf: bool,
    sf: bool,
    tf: bool,
    if_flag: bool,
    df: bool,
    of: bool,
    ibrk: bool,
    f0: bool,
    f1: bool,
    mf: bool,
    mode_state: bool,

    // Decryption table for V35 encrypted opcodes (when MF == 0).
    decryption_table: Option<std::sync::Arc<[u8; 256]>>,

    // Execution state
    pub halted: bool,
    no_interrupt: bool,
    in_reset: bool,
    seg_override: Option<u8>,

    // Interrupt state
    pending_irq: u32,
    unmasked_irq: u32,
    bankswitch_irq: u32,
    irq_line: bool,
    nmi_line: bool,
    intp_lines: [bool; 3],
    priority_inttu: u8,
    priority_intd: u8,
    priority_intp: u8,
    irqs: u8,
    ispr: u8,
    intm: u8,

    // V35 timers & system control SFRs
    tm0: u16,
    md0: u16,
    tm1: u16,
    md1: u16,
    tmc0: u8,
    tmc1: u8,
    /// Remaining crystal clocks for Timer 0 (INTTU0), Timer 0 MD0 (INTTU1), Timer 1 (INTTU2), Timebase (INTTB).
    timer_clocks: [i64; 4],
    timer_reload: [i64; 4],
    timer_active: [bool; 4],

    ramen: bool,
    tb: u8,
    pck: u8,
    rfm: u8,
    wtc: u16,
    idb: u32,

    /// Remaining cycle budget inside `run_cycles`.
    cycles_left: i32,
    /// Cycle count at the start of the current instruction (for V35 timer clamping on spin-skip).
    step_start_cycles: i32,
    /// Safe idle spin-wait detection state (scoped to a single `run_cycles` slice).
    spin_dirty: bool,
    spin_branch_pc: u32,
    spin_regs: [u8; 24],
    spin_flags: u16,
    spin_prev_cycles: i32,
    spin_inc_addr: u32,
    spin_inc_is_word: bool,
    spin_inc_count: u8,
    spin_inc_flags_live: bool,
    spin_inc_confirmed: bool,
    /// Total cycles executed (diagnostics).
    pub total_cycles: u64,
    /// Diagnostic counter for unknown opcodes.
    pub unknown_opcodes: u32,
    /// Diagnostic counter for fast-forwarded idle spin cycles.
    pub spin_skipped_cycles: u64,
}

impl NecCpu {
    pub fn new(variant: NecVariant, decryption_table: Option<&[u8; 256]>) -> Self {
        let mut cpu = Self {
            variant,
            internal_ram: [0; 256],
            rb: 7,
            ip: 0,
            cf: false,
            pf: false,
            af: false,
            zf: false,
            sf: false,
            tf: false,
            if_flag: false,
            df: false,
            of: false,
            ibrk: true,
            f0: false,
            f1: false,
            mf: true,
            mode_state: true,
            decryption_table: decryption_table.map(|t| std::sync::Arc::new(*t)),
            halted: false,
            no_interrupt: false,
            in_reset: false,
            seg_override: None,
            pending_irq: 0,
            unmasked_irq: IRQ_INT | IRQ_NMI,
            bankswitch_irq: 0,
            irq_line: false,
            nmi_line: false,
            intp_lines: [false; 3],
            priority_inttu: 7,
            priority_intd: 7,
            priority_intp: 7,
            irqs: 0,
            ispr: 0,
            intm: 0,
            tm0: 0,
            md0: 0,
            tm1: 0,
            md1: 0,
            tmc0: 0,
            tmc1: 0,
            timer_clocks: [0; 4],
            timer_reload: [0; 4],
            timer_active: [false; 4],
            ramen: true,
            tb: 20,
            pck: 8,
            rfm: 0xFC,
            wtc: 0xFFFF,
            idb: 0xFFE00,
            cycles_left: 0,
            step_start_cycles: 0,
            spin_dirty: true,
            spin_branch_pc: u32::MAX,
            spin_regs: [0; 24],
            spin_flags: 0,
            spin_prev_cycles: 0,
            spin_inc_addr: u32::MAX,
            spin_inc_is_word: false,
            spin_inc_count: 0,
            spin_inc_flags_live: false,
            spin_inc_confirmed: false,
            total_cycles: 0,
            unknown_opcodes: 0,
            spin_skipped_cycles: 0,
        };
        cpu.reset();
        cpu
    }

    pub fn reset(&mut self) {
        if self.variant == NecVariant::V33 {
            self.internal_ram = [0; 256];
        }
        self.rb = 7;
        self.ip = 0;
        self.cf = false;
        self.pf = false;
        self.af = false;
        self.zf = false;
        self.sf = false;
        self.tf = false;
        self.if_flag = false;
        self.df = false;
        self.of = false;
        self.ibrk = true;
        self.f0 = false;
        self.f1 = false;
        self.mode_state = match self.variant {
            NecVariant::V33 => true,
            NecVariant::V35 => self.decryption_table.is_none(),
        };
        self.mf = self.mode_state;

        self.halted = false;
        self.no_interrupt = false;
        self.seg_override = None;

        self.pending_irq = 0;
        self.unmasked_irq = IRQ_INT | IRQ_NMI;
        self.bankswitch_irq = 0;
        self.irq_line = false;
        self.nmi_line = false;
        self.intp_lines = [false; 3];
        self.priority_inttu = 7;
        self.priority_intd = 7;
        self.priority_intp = 7;
        self.irqs = 0;
        self.ispr = 0;
        self.intm = 0;

        self.tm0 = 0;
        self.md0 = 0;
        self.tm1 = 0;
        self.md1 = 0;
        self.tmc0 = 0;
        self.tmc1 = 0;
        self.timer_clocks = [0; 4];
        self.timer_reload = [0; 4];
        self.timer_active = [false; 4];

        self.ramen = true;
        self.tb = 20;
        self.pck = 8;
        self.rfm = 0xFC;
        self.wtc = 0xFFFF;
        self.idb = 0xFFE00;

        // Timebase timer (INTTB) starts running on V35 reset.
        if self.variant == NecVariant::V35 {
            let period = i64::from(self.pck) << self.tb;
            self.timer_clocks[3] = period;
            self.timer_reload[3] = period;
            self.timer_active[3] = true;
        }

        self.set_sreg(SEG_CS, 0xFFFF);
        self.set_sreg(SEG_SS, 0x0000);
        self.set_sreg(SEG_DS, 0x0000);
        self.set_sreg(SEG_ES, 0x0000);
    }

    pub fn set_reset_line(&mut self, asserted: bool) {
        if asserted && !self.in_reset {
            self.in_reset = true;
            self.reset();
        } else if !asserted && self.in_reset {
            self.in_reset = false;
            self.reset();
        }
    }

    #[inline]
    pub fn is_in_reset(&self) -> bool {
        self.in_reset
    }

    #[inline]
    pub fn pck_divider(&self) -> u32 {
        u32::from(self.pck.max(2))
    }

    #[inline]
    pub fn pc(&self) -> u32 {
        ((u32::from(self.sreg(SEG_CS)) << 4).wrapping_add(u32::from(self.ip))) & 0xF_FFFF
    }

    pub fn debug_irq_summary(&self) -> String {
        format!(
            "if={} rb={} idb={:#07x} pend={:#010x} unm={:#010x} ispr={:#04x} prio_p={} pck={} rst={} lines={:?}",
            self.if_flag,
            self.rb,
            self.idb,
            self.pending_irq,
            self.unmasked_irq,
            self.ispr,
            self.priority_intp,
            self.pck,
            self.in_reset,
            self.intp_lines
        )
    }

    #[inline]
    pub fn set_irq_line(&mut self, high: bool) {
        self.irq_line = high;
        if high {
            self.pending_irq |= IRQ_INT;
            self.halted = false;
        } else {
            self.pending_irq &= !IRQ_INT;
        }
    }

    #[inline]
    pub fn set_nmi_line(&mut self, high: bool) {
        if self.nmi_line == high {
            return;
        }
        self.nmi_line = high;
        if high {
            self.pending_irq |= IRQ_NMI;
            self.halted = false;
        }
    }

    /// V35 external interrupt pins `INTP0` (idx 0), `INTP1` (idx 1), `INTP2` (idx 2).
    #[inline]
    pub fn set_intp_line(&mut self, idx: usize, high: bool) {
        if idx >= 3 || self.intp_lines[idx] == high {
            return;
        }
        self.intp_lines[idx] = high;
        if high {
            self.pending_irq |= IRQ_INTP0 << idx;
        }
    }

    // ---- Register file helpers (backed by internal_ram[rb * 32 ..]) ----

    #[inline]
    fn bank_base(&self) -> usize {
        (usize::from(self.rb & 7)) << 5
    }

    #[inline]
    fn read_bank_u16(&self, off: usize) -> u16 {
        let idx = self.bank_base() + off;
        u16::from_le_bytes([self.internal_ram[idx], self.internal_ram[idx + 1]])
    }

    #[inline]
    fn write_bank_u16(&mut self, off: usize, val: u16) {
        let idx = self.bank_base() + off;
        let [lo, hi] = val.to_le_bytes();
        self.internal_ram[idx] = lo;
        self.internal_ram[idx + 1] = hi;
    }

    #[inline]
    pub fn wreg(&self, idx: u8) -> u16 {
        self.read_bank_u16(WREG_OFF[(idx & 7) as usize])
    }

    #[inline]
    pub fn set_wreg(&mut self, idx: u8, val: u16) {
        self.write_bank_u16(WREG_OFF[(idx & 7) as usize], val);
    }

    #[inline]
    pub fn breg(&self, idx: u8) -> u8 {
        self.internal_ram[self.bank_base() + BREG_OFF[(idx & 7) as usize]]
    }

    #[inline]
    pub fn set_breg(&mut self, idx: u8, val: u8) {
        let pos = self.bank_base() + BREG_OFF[(idx & 7) as usize];
        self.internal_ram[pos] = val;
    }

    #[inline]
    pub fn sreg(&self, idx: u8) -> u16 {
        self.read_bank_u16(SREG_OFF[(idx & 3) as usize])
    }

    #[inline]
    pub fn set_sreg(&mut self, idx: u8, val: u16) {
        self.write_bank_u16(SREG_OFF[(idx & 3) as usize], val);
    }

    #[inline]
    fn ax(&self) -> u16 { self.read_bank_u16(OFF_AW) }
    #[inline]
    fn set_ax(&mut self, v: u16) { self.write_bank_u16(OFF_AW, v); }
    #[inline]
    fn cx(&self) -> u16 { self.read_bank_u16(OFF_CW) }
    #[inline]
    fn set_cx(&mut self, v: u16) { self.write_bank_u16(OFF_CW, v); }
    #[inline]
    fn dx(&self) -> u16 { self.read_bank_u16(OFF_DW) }
    #[inline]
    fn set_dx(&mut self, v: u16) { self.write_bank_u16(OFF_DW, v); }
    #[inline]
    fn bx(&self) -> u16 { self.read_bank_u16(OFF_BW) }
    #[inline]
    fn sp(&self) -> u16 { self.read_bank_u16(OFF_SP) }
    #[inline]
    fn set_sp(&mut self, v: u16) { self.write_bank_u16(OFF_SP, v); }
    #[inline]
    fn bp(&self) -> u16 { self.read_bank_u16(OFF_BP) }
    #[inline]
    fn set_bp(&mut self, v: u16) { self.write_bank_u16(OFF_BP, v); }
    #[inline]
    fn si(&self) -> u16 { self.read_bank_u16(OFF_IX) }
    #[inline]
    fn set_si(&mut self, v: u16) { self.write_bank_u16(OFF_IX, v); }
    #[inline]
    fn di(&self) -> u16 { self.read_bank_u16(OFF_IY) }
    #[inline]
    fn set_di(&mut self, v: u16) { self.write_bank_u16(OFF_IY, v); }

    #[inline]
    fn al(&self) -> u8 { self.internal_ram[self.bank_base() + OFF_AW] }
    #[inline]
    fn set_al(&mut self, v: u8) { let i = self.bank_base() + OFF_AW; self.internal_ram[i] = v; }
    #[inline]
    fn ah(&self) -> u8 { self.internal_ram[self.bank_base() + OFF_AW + 1] }
    #[inline]
    fn set_ah(&mut self, v: u8) { let i = self.bank_base() + OFF_AW + 1; self.internal_ram[i] = v; }
    #[inline]
    fn cl(&self) -> u8 { self.internal_ram[self.bank_base() + OFF_CW] }

    #[inline]
    pub fn compress_flags(&self) -> u16 {
        let mut f = 0u16;
        if self.cf { f |= 0x0001; }
        if self.ibrk || self.variant == NecVariant::V33 { f |= 0x0002; }
        if self.pf { f |= 0x0004; }
        if self.f0 && self.variant == NecVariant::V35 { f |= 0x0008; }
        if self.af { f |= 0x0010; }
        if self.f1 && self.variant == NecVariant::V35 { f |= 0x0020; }
        if self.zf { f |= 0x0040; }
        if self.sf { f |= 0x0080; }
        if self.tf { f |= 0x0100; }
        if self.if_flag { f |= 0x0200; }
        if self.df { f |= 0x0400; }
        if self.of { f |= 0x0800; }
        f |= u16::from(self.rb & 7) << 12;
        if self.mf { f |= 0x8000; }
        f
    }

    #[inline]
    fn expand_flags(&mut self, f: u16) {
        self.cf = (f & 0x0001) != 0;
        self.pf = (f & 0x0004) != 0;
        self.af = (f & 0x0010) != 0;
        self.zf = (f & 0x0040) != 0;
        self.sf = (f & 0x0080) != 0;
        self.tf = (f & 0x0100) != 0;
        self.if_flag = (f & 0x0200) != 0;
        self.df = (f & 0x0400) != 0;
        self.of = (f & 0x0800) != 0;
        if self.variant == NecVariant::V35 {
            self.ibrk = (f & 0x0002) != 0;
            self.f0 = (f & 0x0008) != 0;
            self.f1 = (f & 0x0020) != 0;
            self.mf = (f & 0x8000) != 0;
        } else {
            self.ibrk = true;
            self.mf = true;
        }
    }

    #[inline]
    fn set_szp_u8(&mut self, v: u8) {
        self.zf = v == 0;
        self.sf = (v & 0x80) != 0;
        self.pf = PARITY_TABLE[v as usize];
    }

    #[inline]
    fn set_szp_u16(&mut self, v: u16) {
        self.zf = v == 0;
        self.sf = (v & 0x8000) != 0;
        self.pf = PARITY_TABLE[(v & 0xFF) as usize];
    }

    // ---- Memory access (with V35 IDA/SFR intercept) ----

    #[inline]
    fn is_v35_internal(&self, addr: u32) -> bool {
        if self.variant != NecVariant::V35 {
            return false;
        }
        let a = addr & 0xF_FFFF;
        ((a & 0xFFE00) == self.idb && (self.ramen || (a & 0x100) != 0)) || a == 0xFFFFF
    }

    #[inline]
    fn read_mem_u8(&mut self, bus: &mut impl NecBus, addr: u32) -> u8 {
        let a = addr & 0xF_FFFF;
        if self.spin_inc_addr != u32::MAX {
            let end = self.spin_inc_addr + u32::from(self.spin_inc_is_word);
            if a >= self.spin_inc_addr && a <= end {
                self.spin_dirty = true;
            }
        }
        if self.is_v35_internal(a) {
            let off = (a & 0x1FF) as u16;
            if off >= 0x100 {
                self.spin_dirty = true;
            }
            self.read_v35_ida_u8(off)
        } else {
            self.spin_dirty |= bus.is_volatile_read(a);
            bus.read_byte(a)
        }
    }

    #[inline]
    fn write_mem_u8(&mut self, bus: &mut impl NecBus, addr: u32, val: u8) {
        self.spin_dirty = true;
        let a = addr & 0xF_FFFF;
        if self.is_v35_internal(a) {
            self.write_v35_ida_u8((a & 0x1FF) as u16, val);
        } else {
            bus.write_byte(a, val);
        }
    }

    #[inline]
    fn read_mem_u16(&mut self, bus: &mut impl NecBus, addr: u32) -> u16 {
        let a = addr & 0xF_FFFF;
        if self.spin_inc_addr != u32::MAX {
            let end = self.spin_inc_addr + u32::from(self.spin_inc_is_word);
            let a_hi = a.wrapping_add(1) & 0xF_FFFF;
            if (a >= self.spin_inc_addr && a <= end) || (a_hi >= self.spin_inc_addr && a_hi <= end) {
                self.spin_dirty = true;
            }
        }
        if self.variant == NecVariant::V35 {
            if (a & 1) == 0 && !self.is_v35_internal(a) && a != 0xFFFFE {
                self.spin_dirty |= bus.is_volatile_read(a);
                bus.read_word(a)
            } else {
                let lo = self.read_mem_u8(bus, a);
                let hi = self.read_mem_u8(bus, a.wrapping_add(1) & 0xF_FFFF);
                u16::from_le_bytes([lo, hi])
            }
        } else {
            self.spin_dirty |= bus.is_volatile_read(a);
            bus.read_word(a)
        }
    }

    #[inline]
    fn write_mem_u16(&mut self, bus: &mut impl NecBus, addr: u32, val: u16) {
        self.spin_dirty = true;
        let a = addr & 0xF_FFFF;
        if self.variant == NecVariant::V35 {
            if (a & 1) == 0 && !self.is_v35_internal(a) && a != 0xFFFFE {
                bus.write_word(a, val);
            } else {
                let [lo, hi] = val.to_le_bytes();
                self.write_mem_u8(bus, a, lo);
                self.write_mem_u8(bus, a.wrapping_add(1) & 0xF_FFFF, hi);
            }
        } else {
            bus.write_word(a, val);
        }
    }

    #[inline]
    fn seg_addr(&self, default_seg: u8, off: u16) -> u32 {
        let seg = self.seg_override.unwrap_or(default_seg);
        ((u32::from(self.sreg(seg)) << 4).wrapping_add(u32::from(off))) & 0xF_FFFF
    }

    #[inline]
    fn raw_seg_addr(&self, seg: u8, off: u16) -> u32 {
        ((u32::from(self.sreg(seg)) << 4).wrapping_add(u32::from(off))) & 0xF_FFFF
    }

    #[inline(always)]
    fn fetch_u8(&mut self, bus: &mut impl NecBus) -> u8 {
        let addr = ((u32::from(self.sreg(SEG_CS)) << 4).wrapping_add(u32::from(self.ip))) & 0xF_FFFF;
        self.ip = self.ip.wrapping_add(1);
        bus.read_byte(addr)
    }

    #[inline(always)]
    fn fetch_u16(&mut self, bus: &mut impl NecBus) -> u16 {
        let cs_base = u32::from(self.sreg(SEG_CS)) << 4;
        let ip = self.ip;
        self.ip = ip.wrapping_add(2);
        if ip != 0xFFFF {
            bus.read_word(cs_base.wrapping_add(u32::from(ip)) & 0xF_FFFF)
        } else {
            let lo = bus.read_byte(cs_base.wrapping_add(0xFFFF) & 0xF_FFFF);
            let hi = bus.read_byte(cs_base & 0xF_FFFF);
            u16::from_le_bytes([lo, hi])
        }
    }

    #[inline(always)]
    fn fetch_op(&mut self, bus: &mut impl NecBus) -> u8 {
        let raw = self.fetch_u8(bus);
        if !self.mf
            && let Some(ref table) = self.decryption_table
        {
            return table[raw as usize];
        }
        raw
    }

    #[inline]
    fn push(&mut self, bus: &mut impl NecBus, val: u16) {
        let sp = self.sp().wrapping_sub(2);
        self.set_sp(sp);
        let addr = self.raw_seg_addr(SEG_SS, sp);
        self.write_mem_u16(bus, addr, val);
    }

    #[inline]
    fn pop(&mut self, bus: &mut impl NecBus) -> u16 {
        let sp = self.sp();
        let addr = self.raw_seg_addr(SEG_SS, sp);
        let val = self.read_mem_u16(bus, addr);
        self.set_sp(sp.wrapping_add(2));
        val
    }

    // ---- V35 Internal Data Area (0x000..0x0FF RAM, 0x100..0x1FF SFR) ----

    fn read_irq_ctrl(&self, source: u32, prio: u8) -> u8 {
        (if (self.pending_irq & source) != 0 { 0x80 } else { 0 })
            | (if (self.unmasked_irq & source) == 0 { 0x40 } else { 0 })
            | (if (self.bankswitch_irq & source) != 0 { 0x10 } else { 0 })
            | (prio & 7)
    }

    fn write_irq_ctrl(&mut self, source: u32, d: u8) {
        if (d & 0x80) != 0 {
            self.pending_irq |= source;
        } else {
            self.pending_irq &= !source;
        }
        if (d & 0x40) != 0 {
            self.unmasked_irq &= !source;
        } else {
            self.unmasked_irq |= source;
        }
        if (d & 0x10) != 0 {
            self.bankswitch_irq |= source;
        } else {
            self.bankswitch_irq &= !source;
        }
    }

    fn read_v35_ida_u8(&self, off: u16) -> u8 {
        if off < 0x100 {
            return self.internal_ram[off as usize];
        }
        match off {
            0x100 => 0xFF, // P0
            0x108 => {
                // P1 combined with active-low interrupt lines
                0xF0
                    | if self.nmi_line { 0 } else { 0x01 }
                    | if self.intp_lines[0] { 0 } else { 0x02 }
                    | if self.intp_lines[1] { 0 } else { 0x04 }
                    | if self.intp_lines[2] { 0 } else { 0x08 }
            }
            0x110 | 0x138 => 0xFF, // P2, PT
            0x140 => self.intm,
            0x14C => self.read_irq_ctrl(IRQ_INTP0, self.priority_intp),
            0x14D => self.read_irq_ctrl(IRQ_INTP1, 7),
            0x14E => self.read_irq_ctrl(IRQ_INTP2, 7),
            0x180 => (self.tm0 & 0xFF) as u8,
            0x181 => (self.tm0 >> 8) as u8,
            0x182 => (self.md0 & 0xFF) as u8,
            0x183 => (self.md0 >> 8) as u8,
            0x188 => (self.live_tm1() & 0xFF) as u8,
            0x189 => (self.live_tm1() >> 8) as u8,
            0x18A => (self.md1 & 0xFF) as u8,
            0x18B => (self.md1 >> 8) as u8,
            0x190 => self.tmc0,
            0x191 => self.tmc1,
            0x19C => self.read_irq_ctrl(IRQ_INTTU0, self.priority_inttu),
            0x19D => self.read_irq_ctrl(IRQ_INTTU1, 7),
            0x19E => self.read_irq_ctrl(IRQ_INTTU2, 7),
            0x1AC => self.read_irq_ctrl(IRQ_INTD0, self.priority_intd),
            0x1AD => self.read_irq_ctrl(IRQ_INTD1, 7),
            0x1E1 => self.rfm,
            0x1E8 => (self.wtc & 0xFF) as u8,
            0x1E9 => (self.wtc >> 8) as u8,
            0x1EA => ((u8::from(self.f0)) << 3) | ((u8::from(self.f1)) << 5),
            0x1EB => {
                let mut ret = if self.ramen { 0x40 } else { 0 };
                ret |= match self.tb {
                    10 => 0x00,
                    13 => 0x04,
                    16 => 0x08,
                    _ => 0x0C,
                };
                ret |= match self.pck {
                    2 => 0x00,
                    4 => 0x01,
                    _ => 0x02,
                };
                ret
            }
            0x1EC => self.read_irq_ctrl(IRQ_INTTB, 7),
            0x1EF => self.irqs,
            0x1FC => self.ispr,
            0x1FF => ((self.idb >> 12) & 0xFF) as u8,
            _ => 0,
        }
    }

    fn live_tm1(&self) -> u16 {
        if (self.tmc1 & 0x80) != 0 && self.timer_active[2] {
            let step = i64::from(self.pck) * if (self.tmc1 & 0x40) != 0 { 128 } else { 6 };
            if step > 0 {
                let rem = (self.timer_clocks[2].max(0) / step) as u16;
                return rem.min(self.tm1);
            }
        }
        self.tm1
    }

    fn reload_tm1(&mut self, val: u16) {
        self.tm1 = val;
        if (self.tmc1 & 0x80) != 0 {
            let clocks = i64::from(self.pck)
                * (i64::from(val) + 1)
                * if (self.tmc1 & 0x40) != 0 { 128 } else { 6 };
            self.timer_clocks[2] = clocks;
            self.timer_reload[2] = clocks;
            self.timer_active[2] = true;
        }
    }

    fn write_v35_ida_u8(&mut self, off: u16, d: u8) {
        if off < 0x100 {
            self.internal_ram[off as usize] = d;
            return;
        }
        match off {
            0x140 => self.intm = d & 0x55,
            0x14C => {
                self.write_irq_ctrl(IRQ_INTP0, d);
                self.priority_intp = d & 7;
            }
            0x14D => self.write_irq_ctrl(IRQ_INTP1, d),
            0x14E => self.write_irq_ctrl(IRQ_INTP2, d),
            0x180 => self.tm0 = (self.tm0 & 0xFF00) | u16::from(d),
            0x181 => self.tm0 = (self.tm0 & 0x00FF) | (u16::from(d) << 8),
            0x182 => self.md0 = (self.md0 & 0xFF00) | u16::from(d),
            0x183 => self.md0 = (self.md0 & 0x00FF) | (u16::from(d) << 8),
            0x188 => {
                let v = (self.tm1 & 0xFF00) | u16::from(d);
                self.reload_tm1(v);
            }
            0x189 => {
                let v = (self.tm1 & 0x00FF) | (u16::from(d) << 8);
                self.reload_tm1(v);
            }
            0x18A => self.md1 = (self.md1 & 0xFF00) | u16::from(d),
            0x18B => self.md1 = (self.md1 & 0x00FF) | (u16::from(d) << 8),
            0x190 => {
                self.tmc0 = d;
                if (d & 0x01) != 0 {
                    // One-shot mode
                    if (d & 0x80) != 0 && self.tm0 != 0 {
                        let clocks = i64::from(self.pck)
                            * i64::from(self.tm0)
                            * if (d & 0x40) != 0 { 128 } else { 12 };
                        self.timer_clocks[0] = clocks;
                        self.timer_reload[0] = 0;
                        self.timer_active[0] = true;
                    } else {
                        self.timer_active[0] = false;
                    }
                    if (d & 0x20) != 0 && self.md0 != 0 {
                        let clocks = i64::from(self.pck)
                            * i64::from(self.md0)
                            * if (d & 0x10) != 0 { 128 } else { 12 };
                        self.timer_clocks[1] = clocks;
                        self.timer_reload[1] = 0;
                        self.timer_active[1] = true;
                    } else {
                        self.timer_active[1] = false;
                    }
                } else {
                    // Interval mode
                    if (d & 0x80) != 0 {
                        let clocks = i64::from(self.pck)
                            * (i64::from(self.md0) + 1)
                            * if (d & 0x40) != 0 { 128 } else { 6 };
                        self.timer_clocks[0] = clocks;
                        self.timer_reload[0] = clocks;
                        self.timer_active[0] = true;
                        self.timer_active[1] = false;
                        self.tm0 = self.md0;
                    } else {
                        self.timer_active[0] = false;
                        self.timer_active[1] = false;
                    }
                }
            }
            0x191 => {
                self.tm1 = self.live_tm1();
                self.tmc1 = d & 0xC0;
                if (d & 0x80) != 0 {
                    let md1 = self.md1;
                    self.reload_tm1(md1);
                } else {
                    self.timer_active[2] = false;
                }
            }
            0x19C => {
                self.write_irq_ctrl(IRQ_INTTU0, d);
                self.priority_inttu = d & 7;
            }
            0x19D => self.write_irq_ctrl(IRQ_INTTU1, d),
            0x19E => self.write_irq_ctrl(IRQ_INTTU2, d),
            0x1AC => {
                self.write_irq_ctrl(IRQ_INTD0, d);
                self.priority_intd = d & 7;
            }
            0x1AD => self.write_irq_ctrl(IRQ_INTD1, d),
            0x1E1 => self.rfm = d,
            0x1E8 => self.wtc = (self.wtc & 0xFF00) | u16::from(d),
            0x1E9 => self.wtc = (self.wtc & 0x00FF) | (u16::from(d) << 8),
            0x1EA => {
                self.f0 = (d & 0x08) != 0;
                self.f1 = (d & 0x20) != 0;
            }
            0x1EB => {
                const TIMEBASES: [u8; 4] = [10, 13, 16, 20];
                const CLOCKS: [u8; 4] = [2, 4, 8, 8];
                self.ramen = (d & 0x40) != 0;
                self.tb = TIMEBASES[((d >> 2) & 3) as usize];
                self.pck = CLOCKS[(d & 3) as usize];
                let period = i64::from(self.pck) << self.tb;
                self.timer_clocks[3] = period;
                self.timer_reload[3] = period;
                self.timer_active[3] = true;
            }
            0x1EC => self.write_irq_ctrl(IRQ_INTTB, d & 0xC0),
            0x1FF => self.idb = (u32::from(d) << 12) | 0xE00,
            _ => {}
        }
    }

    fn tick_v35_timers(&mut self, crystal_clocks: i64) {
        if self.variant != NecVariant::V35 {
            return;
        }
        for i in 0..4 {
            if !self.timer_active[i] {
                continue;
            }
            self.timer_clocks[i] -= crystal_clocks;
            if self.timer_clocks[i] <= 0 {
                match i {
                    0 => {
                        self.pending_irq |= IRQ_INTTU0;
                        if self.timer_reload[0] > 0 {
                            self.timer_clocks[0] += self.timer_reload[0];
                        } else {
                            self.timer_active[0] = false;
                        }
                    }
                    1 => {
                        self.pending_irq |= IRQ_INTTU1;
                        self.timer_active[1] = false;
                    }
                    2 => {
                        let mut irq = IRQ_INTTU2;
                        if (self.tmc0 & 0x01) == 0 {
                            irq |= IRQ_INTTU1;
                        }
                        self.pending_irq |= irq;
                        let md1 = self.md1;
                        self.reload_tm1(md1);
                    }
                    _ => {
                        self.pending_irq |= IRQ_INTTB;
                        if self.timer_reload[3] > 0 {
                            self.timer_clocks[3] += self.timer_reload[3];
                        }
                    }
                }
            }
        }
    }

    // ---- Interrupt handling ----

    fn take_interrupt(&mut self, bus: &mut impl NecBus, vector: u8, force_mf: Option<bool>) {
        self.reset_spin_state();
        let flags = self.compress_flags();
        self.push(bus, flags);
        self.tf = false;
        self.if_flag = false;
        self.mf = force_mf.unwrap_or(self.mode_state);

        let vec_addr = u32::from(vector) * 4;
        let dest_off = self.read_mem_u16(bus, vec_addr);
        let dest_seg = self.read_mem_u16(bus, vec_addr + 2);
        let cs = self.sreg(SEG_CS);
        let ip = self.ip;
        self.push(bus, cs);
        self.push(bus, ip);
        self.ip = dest_off;
        self.set_sreg(SEG_CS, dest_seg);
    }

    fn take_bankswitch(&mut self, bank_num: u8) {
        self.spin_dirty = true;
        self.spin_branch_pc = u32::MAX;
        let flags = self.compress_flags();
        self.tf = false;
        self.if_flag = false;
        self.mf = self.mode_state;
        self.rb = bank_num & 7;
        self.write_bank_u16(OFF_PSW_SAVE, flags);
        self.write_bank_u16(OFF_PC_SAVE, self.ip);
        self.ip = self.read_bank_u16(OFF_VECTOR_PC);
    }

    fn v35_pick_priority_irq(&self, pending: u32) -> Option<(u8, u32, u8)> {
        for i in 0..8u8 {
            if (self.ispr & (1 << i)) != 0 {
                break;
            }
            if self.priority_inttu == i {
                if (pending & IRQ_INTTU0) != 0 { return Some((i, IRQ_INTTU0, VEC_INTTU0)); }
                if (pending & IRQ_INTTU1) != 0 { return Some((i, IRQ_INTTU1, VEC_INTTU1)); }
                if (pending & IRQ_INTTU2) != 0 { return Some((i, IRQ_INTTU2, VEC_INTTU2)); }
            }
            if self.priority_intd == i {
                if (pending & IRQ_INTD0) != 0 { return Some((i, IRQ_INTD0, VEC_INTD0)); }
                if (pending & IRQ_INTD1) != 0 { return Some((i, IRQ_INTD1, VEC_INTD1)); }
            }
            if self.priority_intp == i {
                if (pending & IRQ_INTP0) != 0 { return Some((i, IRQ_INTP0, VEC_INTP0)); }
                if (pending & IRQ_INTP1) != 0 { return Some((i, IRQ_INTP1, VEC_INTP1)); }
                if (pending & IRQ_INTP2) != 0 { return Some((i, IRQ_INTP2, VEC_INTP2)); }
            }
            if i == 7 && (pending & IRQ_INTTB) != 0 {
                return Some((7, IRQ_INTTB, VEC_INTTB));
            }
        }
        None
    }

    fn check_interrupts(&mut self, bus: &mut impl NecBus) -> bool {
        let pending = self.pending_irq & self.unmasked_irq;
        if pending == 0 {
            return false;
        }
        if (pending & IRQ_NMI) != 0 {
            self.halted = false;
            self.pending_irq &= !IRQ_NMI;
            self.take_interrupt(bus, VEC_NMI, None);
            self.clk(18, 32);
            return true;
        }

        if self.variant == NecVariant::V35 && (pending & IRQ_V35_PRIORITY_MASK) != 0 {
            if let Some((prio, source, vector)) = self.v35_pick_priority_irq(pending) {
                self.halted = false;
                if self.if_flag {
                    self.pending_irq &= !source;
                    self.irqs = vector;
                    self.ispr |= 1 << prio;
                    if (self.bankswitch_irq & source) != 0 {
                        self.take_bankswitch(prio);
                    } else {
                        self.take_interrupt(bus, vector, None);
                    }
                    self.cycles_left -= 32;
                    return true;
                }
            }
        }

        if (pending & IRQ_INT) != 0 {
            self.halted = false;
            if self.if_flag {
                self.spin_dirty = true;
                self.spin_branch_pc = u32::MAX;
                let flags = self.compress_flags();
                self.push(bus, flags);
                self.tf = false;
                self.if_flag = false;
                self.mf = self.mode_state;
                let vec = bus.ack_irq();
                self.irq_line = false;
                self.pending_irq &= !IRQ_INT;
                let vec_addr = u32::from(vec) * 4;
                let dest_off = self.read_mem_u16(bus, vec_addr);
                let dest_seg = self.read_mem_u16(bus, vec_addr + 2);
                let cs = self.sreg(SEG_CS);
                let ip = self.ip;
                self.push(bus, cs);
                self.push(bus, ip);
                self.ip = dest_off;
                self.set_sreg(SEG_CS, dest_seg);
                self.clk(18, 32);
                return true;
            }
        }
        false
    }

    /// Deducts authentic per-variant instruction clocks (NEC V33 hardwired pipeline vs V35/V30).
    #[inline(always)]
    fn clk(&mut self, v33: i32, v35: i32) {
        self.cycles_left -= if self.variant == NecVariant::V33 { v33 } else { v35 };
    }

    /// Deducts authentic per-variant clocks for register vs memory ModRM operands.
    #[inline(always)]
    fn clk_rm(&mut self, modrm: u8, v33_reg: i32, v33_mem: i32, v35_reg: i32, v35_mem: i32) {
        let c = if self.variant == NecVariant::V33 {
            if modrm >= 0xC0 { v33_reg } else { v33_mem }
        } else if modrm >= 0xC0 {
            v35_reg
        } else {
            v35_mem
        };
        self.cycles_left -= c;
    }

    // ---- Effective Address decoding ----

    #[inline]
    fn decode_ea(&mut self, bus: &mut impl NecBus, modrm: u8) -> (u8, u16, u32) {
        let mode = modrm >> 6;
        let rm = modrm & 7;
        let (default_seg, off) = match (mode, rm) {
            (0, 0) => (SEG_DS, self.bx().wrapping_add(self.si())),
            (0, 1) => (SEG_DS, self.bx().wrapping_add(self.di())),
            (0, 2) => (SEG_SS, self.bp().wrapping_add(self.si())),
            (0, 3) => (SEG_SS, self.bp().wrapping_add(self.di())),
            (0, 4) => (SEG_DS, self.si()),
            (0, 5) => (SEG_DS, self.di()),
            (0, 6) => (SEG_DS, self.fetch_u16(bus)),
            (0, 7) => (SEG_DS, self.bx()),
            (1, _) => {
                let disp = (self.fetch_u8(bus) as i8) as i16 as u16;
                match rm {
                    0 => (SEG_DS, self.bx().wrapping_add(self.si()).wrapping_add(disp)),
                    1 => (SEG_DS, self.bx().wrapping_add(self.di()).wrapping_add(disp)),
                    2 => (SEG_SS, self.bp().wrapping_add(self.si()).wrapping_add(disp)),
                    3 => (SEG_SS, self.bp().wrapping_add(self.di()).wrapping_add(disp)),
                    4 => (SEG_DS, self.si().wrapping_add(disp)),
                    5 => (SEG_DS, self.di().wrapping_add(disp)),
                    6 => (SEG_SS, self.bp().wrapping_add(disp)),
                    _ => (SEG_DS, self.bx().wrapping_add(disp)),
                }
            }
            _ => {
                let disp = self.fetch_u16(bus);
                match rm {
                    0 => (SEG_DS, self.bx().wrapping_add(self.si()).wrapping_add(disp)),
                    1 => (SEG_DS, self.bx().wrapping_add(self.di()).wrapping_add(disp)),
                    2 => (SEG_SS, self.bp().wrapping_add(self.si()).wrapping_add(disp)),
                    3 => (SEG_SS, self.bp().wrapping_add(self.di()).wrapping_add(disp)),
                    4 => (SEG_DS, self.si().wrapping_add(disp)),
                    5 => (SEG_DS, self.di().wrapping_add(disp)),
                    6 => (SEG_SS, self.bp().wrapping_add(disp)),
                    _ => (SEG_DS, self.bx().wrapping_add(disp)),
                }
            }
        };
        let addr = self.seg_addr(default_seg, off);
        (default_seg, off, addr)
    }

    #[inline]
    fn get_rm_u8(&mut self, bus: &mut impl NecBus, modrm: u8) -> (u8, u32) {
        if modrm >= 0xC0 {
            (self.breg(modrm & 7), 0)
        } else {
            let (_, _, ea) = self.decode_ea(bus, modrm);
            (self.read_mem_u8(bus, ea), ea)
        }
    }

    #[inline]
    fn put_rm_u8(&mut self, bus: &mut impl NecBus, modrm: u8, ea: u32, val: u8) {
        if modrm >= 0xC0 {
            self.set_breg(modrm & 7, val);
        } else {
            self.write_mem_u8(bus, ea, val);
        }
    }

    #[inline]
    fn get_rm_u16(&mut self, bus: &mut impl NecBus, modrm: u8) -> (u16, u32) {
        if modrm >= 0xC0 {
            (self.wreg(modrm & 7), 0)
        } else {
            let (_, _, ea) = self.decode_ea(bus, modrm);
            (self.read_mem_u16(bus, ea), ea)
        }
    }

    #[inline]
    fn put_rm_u16(&mut self, bus: &mut impl NecBus, modrm: u8, ea: u32, val: u16) {
        if modrm >= 0xC0 {
            self.set_wreg(modrm & 7, val);
        } else {
            self.write_mem_u16(bus, ea, val);
        }
    }

    // ---- ALU helpers ----

    #[inline]
    fn alu_u8(&mut self, op: u8, dst: u8, src: u8) -> u8 {
        let alu = op & 7;
        if alu != 2 && alu != 3 {
            self.spin_inc_flags_live = false;
        }
        match alu {
            0 => {
                // ADD
                let res = u16::from(dst) + u16::from(src);
                let r = res as u8;
                self.cf = (res & 0x100) != 0;
                self.of = (((r ^ dst) & (r ^ src)) & 0x80) != 0;
                self.af = ((dst ^ src ^ r) & 0x10) != 0;
                self.set_szp_u8(r);
                r
            }
            1 => {
                // OR
                let r = dst | src;
                self.cf = false;
                self.of = false;
                self.af = false;
                self.set_szp_u8(r);
                r
            }
            2 => {
                // ADC
                let c = u16::from(self.cf);
                let res = u16::from(dst) + u16::from(src) + c;
                let r = res as u8;
                self.cf = (res & 0x100) != 0;
                self.of = (((r ^ dst) & (r ^ src)) & 0x80) != 0;
                self.af = ((dst ^ src ^ r) & 0x10) != 0;
                self.set_szp_u8(r);
                r
            }
            3 => {
                // SBB
                let c = u16::from(self.cf);
                let res = u16::from(dst).wrapping_sub(u16::from(src)).wrapping_sub(c);
                let r = res as u8;
                self.cf = (res & 0x100) != 0;
                self.of = (((dst ^ src) & (dst ^ r)) & 0x80) != 0;
                self.af = ((dst ^ src ^ r) & 0x10) != 0;
                self.set_szp_u8(r);
                r
            }
            4 => {
                // AND
                let r = dst & src;
                self.cf = false;
                self.of = false;
                self.af = false;
                self.set_szp_u8(r);
                r
            }
            5 | 7 => {
                // SUB / CMP
                let res = u16::from(dst).wrapping_sub(u16::from(src));
                let r = res as u8;
                self.cf = (res & 0x100) != 0;
                self.of = (((dst ^ src) & (dst ^ r)) & 0x80) != 0;
                self.af = ((dst ^ src ^ r) & 0x10) != 0;
                self.set_szp_u8(r);
                r
            }
            _ => {
                // XOR
                let r = dst ^ src;
                self.cf = false;
                self.of = false;
                self.af = false;
                self.set_szp_u8(r);
                r
            }
        }
    }

    #[inline]
    fn alu_u16(&mut self, op: u8, dst: u16, src: u16) -> u16 {
        let alu = op & 7;
        if alu != 2 && alu != 3 {
            self.spin_inc_flags_live = false;
        }
        match alu {
            0 => {
                let res = u32::from(dst) + u32::from(src);
                let r = res as u16;
                self.cf = (res & 0x1_0000) != 0;
                self.of = (((r ^ dst) & (r ^ src)) & 0x8000) != 0;
                self.af = ((dst ^ src ^ r) & 0x10) != 0;
                self.set_szp_u16(r);
                r
            }
            1 => {
                let r = dst | src;
                self.cf = false;
                self.of = false;
                self.af = false;
                self.set_szp_u16(r);
                r
            }
            2 => {
                let c = u32::from(self.cf);
                let res = u32::from(dst) + u32::from(src) + c;
                let r = res as u16;
                self.cf = (res & 0x1_0000) != 0;
                self.of = (((r ^ dst) & (r ^ src)) & 0x8000) != 0;
                self.af = ((dst ^ src ^ r) & 0x10) != 0;
                self.set_szp_u16(r);
                r
            }
            3 => {
                let c = u32::from(self.cf);
                let res = u32::from(dst).wrapping_sub(u32::from(src)).wrapping_sub(c);
                let r = res as u16;
                self.cf = (res & 0x1_0000) != 0;
                self.of = (((dst ^ src) & (dst ^ r)) & 0x8000) != 0;
                self.af = ((dst ^ src ^ r) & 0x10) != 0;
                self.set_szp_u16(r);
                r
            }
            4 => {
                let r = dst & src;
                self.cf = false;
                self.of = false;
                self.af = false;
                self.set_szp_u16(r);
                r
            }
            5 | 7 => {
                let res = u32::from(dst).wrapping_sub(u32::from(src));
                let r = res as u16;
                self.cf = (res & 0x1_0000) != 0;
                self.of = (((dst ^ src) & (dst ^ r)) & 0x8000) != 0;
                self.af = ((dst ^ src ^ r) & 0x10) != 0;
                self.set_szp_u16(r);
                r
            }
            _ => {
                let r = dst ^ src;
                self.cf = false;
                self.of = false;
                self.af = false;
                self.set_szp_u16(r);
                r
            }
        }
    }

    fn shift_rotate_u8(&mut self, op: u8, mut val: u8, count: u8, count_one: bool) -> u8 {
        if count == 0 {
            return val;
        }
        let op = op & 7;
        for _ in 0..count {
            let before = val;
            let carry = u8::from(self.cf);
            match op {
                0 => {
                    self.cf = (val & 0x80) != 0;
                    val = (val << 1) | u8::from(self.cf);
                }
                1 => {
                    self.cf = (val & 0x01) != 0;
                    val = (val >> 1) | (u8::from(self.cf) << 7);
                }
                2 => {
                    self.cf = (val & 0x80) != 0;
                    val = (val << 1) | carry;
                }
                3 => {
                    self.cf = (val & 0x01) != 0;
                    val = (val >> 1) | (carry << 7);
                }
                4 | 6 => {
                    self.cf = (val & 0x80) != 0;
                    val <<= 1;
                }
                5 => {
                    self.cf = (val & 0x01) != 0;
                    val >>= 1;
                }
                _ => {
                    self.cf = (val & 0x01) != 0;
                    val = ((val as i8) >> 1) as u8;
                }
            }
            if count_one {
                self.of = if op == 7 {
                    false
                } else {
                    ((before ^ val) & 0x80) != 0
                };
            }
        }
        if op >= 4 {
            self.set_szp_u8(val);
        }
        val
    }

    fn shift_rotate_u16(&mut self, op: u8, mut val: u16, count: u8, count_one: bool) -> u16 {
        if count == 0 {
            return val;
        }
        let op = op & 7;
        for _ in 0..count {
            let before = val;
            let carry = u16::from(self.cf);
            match op {
                0 => {
                    self.cf = (val & 0x8000) != 0;
                    val = (val << 1) | u16::from(self.cf);
                }
                1 => {
                    self.cf = (val & 0x0001) != 0;
                    val = (val >> 1) | (u16::from(self.cf) << 15);
                }
                2 => {
                    self.cf = (val & 0x8000) != 0;
                    val = (val << 1) | carry;
                }
                3 => {
                    self.cf = (val & 0x0001) != 0;
                    val = (val >> 1) | (carry << 15);
                }
                4 | 6 => {
                    self.cf = (val & 0x8000) != 0;
                    val <<= 1;
                }
                5 => {
                    self.cf = (val & 0x0001) != 0;
                    val >>= 1;
                }
                _ => {
                    self.cf = (val & 0x0001) != 0;
                    val = ((val as i16) >> 1) as u16;
                }
            }
            if count_one {
                self.of = if op == 7 {
                    false
                } else {
                    ((before ^ val) & 0x8000) != 0
                };
            }
        }
        if op >= 4 {
            self.set_szp_u16(val);
        }
        val
    }

    #[inline(always)]
    fn reset_spin_state(&mut self) {
        self.spin_dirty = true;
        self.spin_branch_pc = u32::MAX;
        self.spin_inc_addr = u32::MAX;
        self.spin_inc_is_word = false;
        self.spin_inc_count = 0;
        self.spin_inc_flags_live = false;
        self.spin_inc_confirmed = false;
    }

    /// Hardware-accurate idle spin-wait accelerator.
    ///
    /// Invoked on taken backward branches (`disp < 0`). Supports two provably exact
    /// interrupt-driven busy-wait classes:
    /// 1. Side-effect-free polling loops (zero memory writes, zero port I/O, zero volatile
    ///    MMIO/SFR reads, identical registers and flags).
    /// 2. Idle loops that additionally execute a single plain-RAM `INC [addr]` free-running
    ///    PRNG/counter (e.g. Irem M92 *Hook*: `INC WORD [0x10]; TEST WORD [0x12], 0xFFFF; JZ`),
    ///    provided `addr` is never read elsewhere in the loop, is outside the loop code range,
    ///    and its ALU flags are unconditionally overwritten before any flag consumer. In this
    ///    mode the RAM counter is fast-forwarded by the exact number of skipped iterations so
    ///    both cycle counts and memory state remain bit-for-bit identical to unaccelerated execution.
    #[inline]
    fn on_backward_branch(&mut self, bus: &mut impl NecBus, branch_end_ip: u16) {
        if !self.if_flag || self.no_interrupt || self.tf || (self.pending_irq & self.unmasked_irq) != 0 {
            self.reset_spin_state();
            return;
        }
        let cs = self.sreg(SEG_CS);
        let branch_pc = (u32::from(cs) << 16) | u32::from(branch_end_ip);
        let base = self.bank_base() + 8;
        let flags = self.compress_flags();
        if !self.spin_dirty
            && branch_pc == self.spin_branch_pc
            && flags == self.spin_flags
            && self.internal_ram[base..base + 24] == self.spin_regs
        {
            if self.spin_inc_addr == u32::MAX {
                if self.cycles_left > 0 {
                    let burn = self.compute_spin_burn(self.cycles_left);
                    if burn > 0 {
                        self.cycles_left -= burn;
                        self.spin_skipped_cycles = self.spin_skipped_cycles.wrapping_add(burn as u64);
                    }
                }
                return;
            }
            // Single plain-RAM INC [addr] idle loop verification.
            let loop_lo = ((u32::from(cs) << 4) + u32::from(self.ip)) & 0xF_FFFF;
            let loop_hi = ((u32::from(cs) << 4) + u32::from(branch_end_ip)) & 0xF_FFFF;
            let inc_end = self.spin_inc_addr + u32::from(self.spin_inc_is_word);
            let overlaps_code = if loop_lo <= loop_hi {
                self.spin_inc_addr <= loop_hi && inc_end >= loop_lo
            } else {
                true
            };
            if self.spin_inc_count == 1 && !self.spin_inc_flags_live && !overlaps_code {
                if !self.spin_inc_confirmed {
                    // Arm pass 2 so any reads BEFORE the INC are verified against `spin_inc_addr`.
                    self.spin_inc_confirmed = true;
                    self.spin_inc_count = 0;
                    self.spin_prev_cycles = self.cycles_left;
                    return;
                }
                let loop_cycles = self.spin_prev_cycles - self.cycles_left;
                if loop_cycles > 0 && self.cycles_left >= loop_cycles {
                    let burn = self.compute_spin_burn(self.cycles_left);
                    let iters = burn / loop_cycles;
                    if iters > 0 {
                        let actual_burn = iters * loop_cycles;
                        if self.spin_inc_is_word {
                            let cur = bus.read_word(self.spin_inc_addr);
                            bus.write_word(self.spin_inc_addr, cur.wrapping_add(iters as u16));
                        } else {
                            let cur = bus.read_byte(self.spin_inc_addr);
                            bus.write_byte(self.spin_inc_addr, cur.wrapping_add(iters as u8));
                        }
                        self.cycles_left -= actual_burn;
                        self.spin_skipped_cycles =
                            self.spin_skipped_cycles.wrapping_add(actual_burn as u64);
                    }
                }
                self.spin_inc_count = 0;
                self.spin_prev_cycles = self.cycles_left;
                return;
            }
        }
        self.spin_dirty = false;
        self.spin_branch_pc = branch_pc;
        self.spin_regs.copy_from_slice(&self.internal_ram[base..base + 24]);
        self.spin_flags = flags;
        self.spin_prev_cycles = self.cycles_left;
        self.spin_inc_addr = u32::MAX;
        self.spin_inc_is_word = false;
        self.spin_inc_count = 0;
        self.spin_inc_flags_live = false;
        self.spin_inc_confirmed = false;
    }

    #[inline]
    fn compute_spin_burn(&self, max_burn: i32) -> i32 {
        let mut burn = max_burn;
        if self.variant == NecVariant::V35 {
            let pck = i64::from(self.pck).max(1);
            let cur_used = i64::from(self.step_start_cycles - self.cycles_left).max(0) * pck;
            let mut min_cyc = i64::from(burn);
            for i in 0..4 {
                if self.timer_active[i] {
                    let rem = self.timer_clocks[i] - cur_used;
                    let c = if rem <= 0 {
                        0
                    } else {
                        (rem + pck - 1) / pck
                    };
                    if c < min_cyc {
                        min_cyc = c;
                    }
                }
            }
            burn = (min_cyc as i32).max(0);
        }
        burn
    }

    // ---- Main execution entry point ----

    /// Runs for at least `cycles` CPU cycles (not crystal clocks).
    /// Returns the actual CPU cycles consumed.
    pub fn run_cycles(&mut self, bus: &mut impl NecBus, cycles: i32) -> i32 {
        if self.in_reset || cycles <= 0 {
            return 0;
        }
        self.cycles_left += cycles;
        let start_left = self.cycles_left;
        self.reset_spin_state();

        while self.cycles_left > 0 {
            if self.halted {
                if !self.check_interrupts(bus) {
                    let burned = self.cycles_left;
                    self.cycles_left = 0;
                    if self.variant == NecVariant::V35 {
                        self.tick_v35_timers(i64::from(burned) * i64::from(self.pck));
                    }
                    break;
                }
            }

            if !self.no_interrupt && (self.pending_irq & self.unmasked_irq) != 0 {
                let _ = self.check_interrupts(bus);
            }

            let before_step = self.cycles_left;
            self.step_start_cycles = before_step;
            let was_no_int = self.no_interrupt;
            self.no_interrupt = false;

            self.step_instruction(bus);

            if self.variant == NecVariant::V35 {
                let used = (before_step - self.cycles_left).max(1);
                self.tick_v35_timers(i64::from(used) * i64::from(self.pck));
            }
            // Trap flag handling (single-step)
            if self.tf && !was_no_int && !self.no_interrupt {
                self.take_interrupt(bus, VEC_TRAP, None);
            }
        }

        let total = start_left - self.cycles_left;
        self.total_cycles = self.total_cycles.wrapping_add(total.max(0) as u64);
        total
    }

    fn step_instruction(&mut self, bus: &mut impl NecBus) {
        let start_ip = self.ip;
        self.seg_override = None;
        let mut rep = REP_NONE;

        let op = loop {
            let b = self.fetch_op(bus);
            match b {
                0x26 => { self.seg_override = Some(SEG_ES); self.clk(0, 2); }
                0x2E => { self.seg_override = Some(SEG_CS); self.clk(0, 2); }
                0x36 => { self.seg_override = Some(SEG_SS); self.clk(0, 2); }
                0x3E => { self.seg_override = Some(SEG_DS); self.clk(0, 2); }
                0xF0 => { self.no_interrupt = true; self.clk(1, 2); }
                0x64 => { rep = REP_NC; self.clk(1, 2); }
                0x65 => { rep = REP_C; self.clk(1, 2); }
                0xF2 => { rep = REP_NE; self.clk(1, 2); }
                0xF3 => { rep = REP_E; self.clk(1, 2); }
                _ => break b,
            }
        };

        if rep != REP_NONE && matches!(op, 0x6C..=0x6F | 0xA4..=0xA7 | 0xAA..=0xAF) {
            let mut c = self.cx();
            if c == 0 {
                self.seg_override = None;
                return;
            }
            let is_cmp = matches!(op, 0xA6 | 0xA7 | 0xAE | 0xAF);
            loop {
                self.exec_string_op(bus, op);
                c = c.wrapping_sub(1);
                let cont = match rep {
                    REP_NC => !self.cf,
                    REP_C => self.cf,
                    REP_NE => !is_cmp || !self.zf,
                    REP_E => !is_cmp || self.zf,
                    _ => false,
                };
                if c == 0 || !cont {
                    break;
                }
                if self.cycles_left <= 0 {
                    // Yield back to scheduler/IRQ mid-REP cleanly.
                    self.set_cx(c);
                    self.ip = start_ip;
                    self.seg_override = None;
                    return;
                }
            }
            self.set_cx(c);
            self.seg_override = None;
            return;
        }

        self.exec_op(bus, op);
        self.seg_override = None;
    }

    #[inline]
    fn exec_string_op(&mut self, bus: &mut impl NecBus, op: u8) {
        let delta_b: u16 = if self.df { 0xFFFF } else { 1 };
        let delta_w: u16 = if self.df { 0xFFFE } else { 2 };
        match op {
            0x6C => {
                // INSB
                self.spin_dirty = true;
                let v = bus.read_port_byte(self.dx());
                let dst = self.raw_seg_addr(SEG_ES, self.di());
                self.write_mem_u8(bus, dst, v);
                self.set_di(self.di().wrapping_add(delta_b));
                self.clk(5, 8);
            }
            0x6D => {
                // INSW
                self.spin_dirty = true;
                let v = bus.read_port_word(self.dx());
                let dst = self.raw_seg_addr(SEG_ES, self.di());
                self.write_mem_u16(bus, dst, v);
                self.set_di(self.di().wrapping_add(delta_w));
                self.clk(5, 8);
            }
            0x6E => {
                // OUTSB
                self.spin_dirty = true;
                let src = self.seg_addr(SEG_DS, self.si());
                let v = self.read_mem_u8(bus, src);
                bus.write_port_byte(self.dx(), v);
                self.set_si(self.si().wrapping_add(delta_b));
                self.clk(5, 8);
            }
            0x6F => {
                // OUTSW
                self.spin_dirty = true;
                let src = self.seg_addr(SEG_DS, self.si());
                let v = self.read_mem_u16(bus, src);
                bus.write_port_word(self.dx(), v);
                self.set_si(self.si().wrapping_add(delta_w));
                self.clk(5, 8);
            }
            0xA4 => {
                // MOVSB
                let src = self.seg_addr(SEG_DS, self.si());
                let dst = self.raw_seg_addr(SEG_ES, self.di());
                let v = self.read_mem_u8(bus, src);
                self.write_mem_u8(bus, dst, v);
                self.set_si(self.si().wrapping_add(delta_b));
                self.set_di(self.di().wrapping_add(delta_b));
                self.clk(4, 6);
            }
            0xA5 => {
                // MOVSW
                let src = self.seg_addr(SEG_DS, self.si());
                let dst = self.raw_seg_addr(SEG_ES, self.di());
                let v = self.read_mem_u16(bus, src);
                self.write_mem_u16(bus, dst, v);
                self.set_si(self.si().wrapping_add(delta_w));
                self.set_di(self.di().wrapping_add(delta_w));
                self.clk(4, 6);
            }
            0xA6 => {
                // CMPSB
                let src_a = self.seg_addr(SEG_DS, self.si());
                let dst_a = self.raw_seg_addr(SEG_ES, self.di());
                let lhs = self.read_mem_u8(bus, src_a);
                let rhs = self.read_mem_u8(bus, dst_a);
                let _ = self.alu_u8(7, lhs, rhs);
                self.set_si(self.si().wrapping_add(delta_b));
                self.set_di(self.di().wrapping_add(delta_b));
                self.clk(6, 12);
            }
            0xA7 => {
                // CMPSW
                let src_a = self.seg_addr(SEG_DS, self.si());
                let dst_a = self.raw_seg_addr(SEG_ES, self.di());
                let lhs = self.read_mem_u16(bus, src_a);
                let rhs = self.read_mem_u16(bus, dst_a);
                let _ = self.alu_u16(7, lhs, rhs);
                self.set_si(self.si().wrapping_add(delta_w));
                self.set_di(self.di().wrapping_add(delta_w));
                self.clk(6, 12);
            }
            0xAA => {
                // STOSB
                let dst = self.raw_seg_addr(SEG_ES, self.di());
                self.write_mem_u8(bus, dst, self.al());
                self.set_di(self.di().wrapping_add(delta_b));
                self.clk(3, 4);
            }
            0xAB => {
                // STOSW
                let dst = self.raw_seg_addr(SEG_ES, self.di());
                self.write_mem_u16(bus, dst, self.ax());
                self.set_di(self.di().wrapping_add(delta_w));
                self.clk(3, 4);
            }
            0xAC => {
                // LODSB
                let src = self.seg_addr(SEG_DS, self.si());
                let v = self.read_mem_u8(bus, src);
                self.set_al(v);
                self.set_si(self.si().wrapping_add(delta_b));
                self.clk(3, 4);
            }
            0xAD => {
                // LODSW
                let src = self.seg_addr(SEG_DS, self.si());
                let v = self.read_mem_u16(bus, src);
                self.set_ax(v);
                self.set_si(self.si().wrapping_add(delta_w));
                self.clk(3, 4);
            }
            0xAE => {
                // SCASB
                let dst = self.raw_seg_addr(SEG_ES, self.di());
                let rhs = self.read_mem_u8(bus, dst);
                let _ = self.alu_u8(7, self.al(), rhs);
                self.set_di(self.di().wrapping_add(delta_b));
                self.clk(4, 6);
            }
            0xAF => {
                // SCASW
                let dst = self.raw_seg_addr(SEG_ES, self.di());
                let rhs = self.read_mem_u16(bus, dst);
                let _ = self.alu_u16(7, self.ax(), rhs);
                self.set_di(self.di().wrapping_add(delta_w));
                self.clk(4, 6);
            }
            _ => {}
        }
    }

    fn exec_op(&mut self, bus: &mut impl NecBus, op: u8) {
        match op {
            // ALU r/m, reg / reg, r/m / AL, imm8 / AX, imm16
            0x00 | 0x08 | 0x10 | 0x18 | 0x20 | 0x28 | 0x30 | 0x38 => {
                let alu = op >> 3;
                let modrm = self.fetch_u8(bus);
                let (dst, ea) = self.get_rm_u8(bus, modrm);
                let src = self.breg((modrm >> 3) & 7);
                let res = self.alu_u8(alu, dst, src);
                if alu != 7 {
                    self.put_rm_u8(bus, modrm, ea, res);
                    self.clk_rm(modrm, 1, 6, 2, 7);
                } else {
                    self.clk_rm(modrm, 1, 5, 2, 7);
                }
            }
            0x01 | 0x09 | 0x11 | 0x19 | 0x21 | 0x29 | 0x31 | 0x39 => {
                let alu = op >> 3;
                let modrm = self.fetch_u8(bus);
                let (dst, ea) = self.get_rm_u16(bus, modrm);
                let src = self.wreg((modrm >> 3) & 7);
                let res = self.alu_u16(alu, dst, src);
                if alu != 7 {
                    self.put_rm_u16(bus, modrm, ea, res);
                    self.clk_rm(modrm, 1, 6, 2, 7);
                } else {
                    self.clk_rm(modrm, 1, 5, 2, 7);
                }
            }
            0x02 | 0x0A | 0x12 | 0x1A | 0x22 | 0x2A | 0x32 | 0x3A => {
                let alu = op >> 3;
                let modrm = self.fetch_u8(bus);
                let (src, _) = self.get_rm_u8(bus, modrm);
                let reg = (modrm >> 3) & 7;
                let dst = self.breg(reg);
                let res = self.alu_u8(alu, dst, src);
                if alu != 7 {
                    self.set_breg(reg, res);
                }
                self.clk_rm(modrm, 1, 5, 2, 6);
            }
            0x03 | 0x0B | 0x13 | 0x1B | 0x23 | 0x2B | 0x33 | 0x3B => {
                let alu = op >> 3;
                let modrm = self.fetch_u8(bus);
                let (src, _) = self.get_rm_u16(bus, modrm);
                let reg = (modrm >> 3) & 7;
                let dst = self.wreg(reg);
                let res = self.alu_u16(alu, dst, src);
                if alu != 7 {
                    self.set_wreg(reg, res);
                }
                self.clk_rm(modrm, 1, 5, 2, 6);
            }
            0x04 | 0x0C | 0x14 | 0x1C | 0x24 | 0x2C | 0x34 | 0x3C => {
                let alu = op >> 3;
                let src = self.fetch_u8(bus);
                let dst = self.al();
                let res = self.alu_u8(alu, dst, src);
                if alu != 7 {
                    self.set_al(res);
                }
                self.clk(2, 3);
            }
            0x05 | 0x0D | 0x15 | 0x1D | 0x25 | 0x2D | 0x35 | 0x3D => {
                let alu = op >> 3;
                let src = self.fetch_u16(bus);
                let dst = self.ax();
                let res = self.alu_u16(alu, dst, src);
                if alu != 7 {
                    self.set_ax(res);
                }
                self.clk(2, 3);
            }

            // Segment PUSH/POP
            0x06 => { let v = self.sreg(SEG_ES); self.push(bus, v); self.clk(3, 4); }
            0x07 => { let v = self.pop(bus); self.set_sreg(SEG_ES, v); self.clk(4, 5); }
            0x0E => { let v = self.sreg(SEG_CS); self.push(bus, v); self.clk(3, 4); }
            0x16 => { let v = self.sreg(SEG_SS); self.push(bus, v); self.clk(3, 4); }
            0x17 => {
                let v = self.pop(bus);
                self.set_sreg(SEG_SS, v);
                self.no_interrupt = true;
                self.clk(4, 5);
            }
            0x1E => { let v = self.sreg(SEG_DS); self.push(bus, v); self.clk(3, 4); }
            0x1F => { let v = self.pop(bus); self.set_sreg(SEG_DS, v); self.clk(4, 5); }

            // 0x0F NEC V33 / V35 extended opcodes
            0x0F => self.exec_0f_prefix(bus),

            // DAA / DAS / AAA / AAS
            0x27 => {
                if self.spin_inc_flags_live {
                    self.spin_dirty = true;
                }
                let mut al = self.al();
                if self.af || (al & 0x0F) > 9 {
                    let tmp = u16::from(al) + 6;
                    al = tmp as u8;
                    self.af = true;
                    if (tmp & 0x100) != 0 {
                        self.cf = true;
                    }
                }
                if self.cf || al > 0x9F {
                    al = al.wrapping_add(0x60);
                    self.cf = true;
                }
                self.set_al(al);
                self.set_szp_u8(al);
                self.cycles_left -= 3;
            }
            0x2F => {
                if self.spin_inc_flags_live {
                    self.spin_dirty = true;
                }
                let mut al = self.al();
                if self.af || (al & 0x0F) > 9 {
                    let tmp = u16::from(al).wrapping_sub(6);
                    al = tmp as u8;
                    self.af = true;
                    if (tmp & 0x100) != 0 {
                        self.cf = true;
                    }
                }
                if self.cf || al > 0x9F {
                    al = al.wrapping_sub(0x60);
                    self.cf = true;
                }
                self.set_al(al);
                self.set_szp_u8(al);
                self.cycles_left -= 3;
            }
            0x37 => {
                if self.spin_inc_flags_live {
                    self.spin_dirty = true;
                }
                let mut al = self.al();
                if self.af || (al & 0x0F) > 9 {
                    al = al.wrapping_add(6);
                    self.set_ah(self.ah().wrapping_add(1));
                    self.af = true;
                    self.cf = true;
                } else {
                    self.af = false;
                    self.cf = false;
                }
                self.set_al(al & 0x0F);
                self.cycles_left -= 4;
            }
            0x3F => {
                if self.spin_inc_flags_live {
                    self.spin_dirty = true;
                }
                let mut al = self.al();
                if self.af || (al & 0x0F) > 9 {
                    al = al.wrapping_sub(6);
                    self.set_ah(self.ah().wrapping_sub(1));
                    self.af = true;
                    self.cf = true;
                } else {
                    self.af = false;
                    self.cf = false;
                }
                self.set_al(al & 0x0F);
                self.cycles_left -= 4;
            }

            // INC / DEC r16
            0x40..=0x47 => {
                let r = op & 7;
                let v = self.wreg(r);
                let res = v.wrapping_add(1);
                self.of = v == 0x7FFF;
                self.af = ((v ^ 1 ^ res) & 0x10) != 0;
                self.set_szp_u16(res);
                self.set_wreg(r, res);
                self.clk(1, 2);
            }
            0x48..=0x4F => {
                let r = op & 7;
                let v = self.wreg(r);
                let res = v.wrapping_sub(1);
                self.of = v == 0x8000;
                self.af = ((v ^ 1 ^ res) & 0x10) != 0;
                self.set_szp_u16(res);
                self.set_wreg(r, res);
                self.clk(1, 2);
            }

            // PUSH / POP r16 (Note: PUSH SP pushes decremented SP on 8086/V30/V33/V35)
            0x50..=0x57 => {
                let r = op & 7;
                if r == 4 {
                    let sp = self.sp().wrapping_sub(2);
                    self.set_sp(sp);
                    let addr = self.raw_seg_addr(SEG_SS, sp);
                    self.write_mem_u16(bus, addr, sp);
                } else {
                    let v = self.wreg(r);
                    self.push(bus, v);
                }
                self.clk(3, 4);
            }
            0x58..=0x5F => {
                let v = self.pop(bus);
                self.set_wreg(op & 7, v);
                self.clk(4, 5);
            }

            // 80186 / NEC extensions 0x60..0x6F
            0x60 => {
                // PUSHA
                let sp = self.sp();
                let ax = self.ax();
                let cx = self.cx();
                let dx = self.dx();
                let bx = self.bx();
                let bp = self.bp();
                let si = self.si();
                let di = self.di();
                self.push(bus, ax);
                self.push(bus, cx);
                self.push(bus, dx);
                self.push(bus, bx);
                self.push(bus, sp);
                self.push(bus, bp);
                self.push(bus, si);
                self.push(bus, di);
                self.cycles_left -= 20;
            }
            0x61 => {
                // POPA
                let di = self.pop(bus); self.set_di(di);
                let si = self.pop(bus); self.set_si(si);
                let bp = self.pop(bus); self.set_bp(bp);
                let _sp = self.pop(bus);
                let bx = self.pop(bus); self.set_wreg(3, bx);
                let dx = self.pop(bus); self.set_dx(dx);
                let cx = self.pop(bus); self.set_cx(cx);
                let ax = self.pop(bus); self.set_ax(ax);
                self.cycles_left -= 22;
            }
            0x62 => {
                // BOUND / CHKIND
                let modrm = self.fetch_u8(bus);
                let (lo, ea) = self.get_rm_u16(bus, modrm);
                let hi = self.read_mem_u16(bus, ea.wrapping_add(2) & 0xF_FFFF);
                let val = self.wreg((modrm >> 3) & 7) as i16;
                if val < (lo as i16) || val > (hi as i16) {
                    self.take_interrupt(bus, VEC_CHKIND, None);
                }
                self.cycles_left -= 20;
            }
            0x63 => {
                // BRKN imm8 (V35 native mode interrupt)
                let vec = self.fetch_u8(bus);
                self.take_interrupt(bus, vec, Some(true));
                self.cycles_left -= 24;
            }
            0x68 => {
                let imm = self.fetch_u16(bus);
                self.push(bus, imm);
                self.clk(3, 5);
            }
            0x69 => {
                let modrm = self.fetch_u8(bus);
                let (src, _) = self.get_rm_u16(bus, modrm);
                let imm = self.fetch_u16(bus);
                let prod = i32::from(src as i16) * i32::from(imm as i16);
                let res = prod as u16;
                let ov = (prod >> 15) != 0 && (prod >> 15) != -1;
                self.cf = ov;
                self.of = ov;
                self.set_wreg((modrm >> 3) & 7, res);
                self.clk_rm(modrm, 12, 16, 14, 14);
            }
            0x6A => {
                let imm = (self.fetch_u8(bus) as i8) as i16 as u16;
                self.push(bus, imm);
                self.clk(3, 5);
            }
            0x6B => {
                let modrm = self.fetch_u8(bus);
                let (src, _) = self.get_rm_u16(bus, modrm);
                let imm = (self.fetch_u8(bus) as i8) as i16;
                let prod = i32::from(src as i16) * i32::from(imm);
                let res = prod as u16;
                let ov = (prod >> 15) != 0 && (prod >> 15) != -1;
                self.cf = ov;
                self.of = ov;
                self.set_wreg((modrm >> 3) & 7, res);
                self.clk_rm(modrm, 12, 16, 14, 14);
            }
            0x6C..=0x6F => self.exec_string_op(bus, op),

            // Conditional short jumps
            0x70..=0x7F => {
                if self.spin_inc_flags_live {
                    self.spin_dirty = true;
                }
                let disp_i8 = self.fetch_u8(bus) as i8;
                let branch_end_ip = self.ip;
                let take = match op & 0x0F {
                    0x0 => self.of,
                    0x1 => !self.of,
                    0x2 => self.cf,
                    0x3 => !self.cf,
                    0x4 => self.zf,
                    0x5 => !self.zf,
                    0x6 => self.cf || self.zf,
                    0x7 => !(self.cf || self.zf),
                    0x8 => self.sf,
                    0x9 => !self.sf,
                    0xA => self.pf,
                    0xB => !self.pf,
                    0xC => self.sf != self.of,
                    0xD => self.sf == self.of,
                    0xE => self.zf || (self.sf != self.of),
                    _ => !self.zf && (self.sf == self.of),
                };
                if take {
                    self.ip = self.ip.wrapping_add(disp_i8 as i16 as u16);
                    self.clk(3, 8);
                    if disp_i8 < 0 {
                        self.on_backward_branch(bus, branch_end_ip);
                    }
                } else {
                    self.clk(1, 3);
                }
            }

            // Immediate ALU group 0x80..0x83
            0x80 | 0x82 => {
                let modrm = self.fetch_u8(bus);
                let (dst, ea) = self.get_rm_u8(bus, modrm);
                let src = self.fetch_u8(bus);
                let alu = (modrm >> 3) & 7;
                let res = self.alu_u8(alu, dst, src);
                if alu != 7 {
                    self.put_rm_u8(bus, modrm, ea, res);
                    self.clk_rm(modrm, 2, 6, 3, 7);
                } else {
                    self.clk_rm(modrm, 2, 5, 3, 7);
                }
            }
            0x81 => {
                let modrm = self.fetch_u8(bus);
                let (dst, ea) = self.get_rm_u16(bus, modrm);
                let src = self.fetch_u16(bus);
                let alu = (modrm >> 3) & 7;
                let res = self.alu_u16(alu, dst, src);
                if alu != 7 {
                    self.put_rm_u16(bus, modrm, ea, res);
                    self.clk_rm(modrm, 2, 6, 3, 8);
                } else {
                    self.clk_rm(modrm, 2, 5, 3, 8);
                }
            }
            0x83 => {
                let modrm = self.fetch_u8(bus);
                let (dst, ea) = self.get_rm_u16(bus, modrm);
                let src = (self.fetch_u8(bus) as i8) as i16 as u16;
                let alu = (modrm >> 3) & 7;
                let res = self.alu_u16(alu, dst, src);
                if alu != 7 {
                    self.put_rm_u16(bus, modrm, ea, res);
                    self.clk_rm(modrm, 2, 6, 3, 8);
                } else {
                    self.clk_rm(modrm, 2, 5, 3, 8);
                }
            }

            // TEST / XCHG / MOV / LEA / POP r/m16
            0x84 => {
                let modrm = self.fetch_u8(bus);
                let (dst, _) = self.get_rm_u8(bus, modrm);
                let src = self.breg((modrm >> 3) & 7);
                let _ = self.alu_u8(4, dst, src);
                self.clk_rm(modrm, 1, 5, 2, 6);
            }
            0x85 => {
                let modrm = self.fetch_u8(bus);
                let (dst, _) = self.get_rm_u16(bus, modrm);
                let src = self.wreg((modrm >> 3) & 7);
                let _ = self.alu_u16(4, dst, src);
                self.clk_rm(modrm, 1, 5, 2, 6);
            }
            0x86 => {
                let modrm = self.fetch_u8(bus);
                let (dst, ea) = self.get_rm_u8(bus, modrm);
                let reg = (modrm >> 3) & 7;
                let src = self.breg(reg);
                self.set_breg(reg, dst);
                self.put_rm_u8(bus, modrm, ea, src);
                self.clk_rm(modrm, 2, 7, 3, 8);
            }
            0x87 => {
                let modrm = self.fetch_u8(bus);
                let (dst, ea) = self.get_rm_u16(bus, modrm);
                let reg = (modrm >> 3) & 7;
                let src = self.wreg(reg);
                self.set_wreg(reg, dst);
                self.put_rm_u16(bus, modrm, ea, src);
                self.clk_rm(modrm, 2, 7, 3, 8);
            }
            0x88 => {
                let modrm = self.fetch_u8(bus);
                let src = self.breg((modrm >> 3) & 7);
                if modrm >= 0xC0 {
                    self.set_breg(modrm & 7, src);
                    self.clk(1, 2);
                } else {
                    let (_, _, ea) = self.decode_ea(bus, modrm);
                    self.write_mem_u8(bus, ea, src);
                    self.clk(3, 4);
                }
            }
            0x89 => {
                let modrm = self.fetch_u8(bus);
                let src = self.wreg((modrm >> 3) & 7);
                if modrm >= 0xC0 {
                    self.set_wreg(modrm & 7, src);
                    self.clk(1, 2);
                } else {
                    let (_, _, ea) = self.decode_ea(bus, modrm);
                    self.write_mem_u16(bus, ea, src);
                    self.clk(3, 4);
                }
            }
            0x8A => {
                let modrm = self.fetch_u8(bus);
                let (src, _) = self.get_rm_u8(bus, modrm);
                self.set_breg((modrm >> 3) & 7, src);
                self.clk_rm(modrm, 1, 4, 2, 5);
            }
            0x8B => {
                let modrm = self.fetch_u8(bus);
                let (src, _) = self.get_rm_u16(bus, modrm);
                self.set_wreg((modrm >> 3) & 7, src);
                self.clk_rm(modrm, 1, 4, 2, 5);
            }
            0x8C => {
                let modrm = self.fetch_u8(bus);
                let val = self.sreg((modrm >> 3) & 3);
                if modrm >= 0xC0 {
                    self.set_wreg(modrm & 7, val);
                    self.clk(1, 2);
                } else {
                    let (_, _, ea) = self.decode_ea(bus, modrm);
                    self.write_mem_u16(bus, ea, val);
                    self.clk(3, 5);
                }
            }
            0x8D => {
                // LEA
                let modrm = self.fetch_u8(bus);
                if modrm < 0xC0 {
                    let (_, off, _) = self.decode_ea(bus, modrm);
                    self.set_wreg((modrm >> 3) & 7, off);
                }
                self.clk(2, 3);
            }
            0x8E => {
                let modrm = self.fetch_u8(bus);
                let (src, _) = self.get_rm_u16(bus, modrm);
                self.set_sreg((modrm >> 3) & 3, src);
                self.no_interrupt = true;
                self.clk_rm(modrm, 2, 4, 3, 6);
            }
            0x8F => {
                let modrm = self.fetch_u8(bus);
                let val = self.pop(bus);
                if modrm >= 0xC0 {
                    self.set_wreg(modrm & 7, val);
                } else {
                    let (_, _, ea) = self.decode_ea(bus, modrm);
                    self.write_mem_u16(bus, ea, val);
                }
                self.cycles_left -= 10;
            }

            // NOP & XCHG AX, r16
            0x90 => { self.clk(2, 3); }
            0x91..=0x97 => {
                let r = op & 7;
                let a = self.ax();
                let b = self.wreg(r);
                self.set_ax(b);
                self.set_wreg(r, a);
                self.clk(2, 3);
            }

            // CBW / CWD / CALL FAR / WAIT / PUSHF / POPF / SAHF / LAHF
            0x98 => {
                self.set_ah(if (self.al() & 0x80) != 0 { 0xFF } else { 0x00 });
                self.clk(1, 2);
            }
            0x99 => {
                self.set_dx(if (self.ah() & 0x80) != 0 { 0xFFFF } else { 0x0000 });
                self.clk(2, 4);
            }
            0x9A => {
                let off = self.fetch_u16(bus);
                let seg = self.fetch_u16(bus);
                let cs = self.sreg(SEG_CS);
                let ip = self.ip;
                self.push(bus, cs);
                self.push(bus, ip);
                self.ip = off;
                self.set_sreg(SEG_CS, seg);
                self.clk(9, 13);
            }
            0x9B => { self.clk(2, 5); }
            0x9C => {
                let f = self.compress_flags();
                self.push(bus, f);
                self.clk(3, 4);
            }
            0x9D => {
                let f = self.pop(bus);
                self.expand_flags(f);
                self.clk(4, 5);
            }
            0x9E => {
                let f = (self.compress_flags() & 0xFF00) | u16::from(self.ah() & 0xD5);
                self.expand_flags(f);
                self.clk(1, 2);
            }
            0x9F => {
                if self.spin_inc_flags_live {
                    self.spin_dirty = true;
                }
                let f = (self.compress_flags() & 0x00FF) as u8;
                self.set_ah(f);
                self.clk(1, 2);
            }

            // Direct memory MOV & string ops
            0xA0 => {
                let off = self.fetch_u16(bus);
                let addr = self.seg_addr(SEG_DS, off);
                let v = self.read_mem_u8(bus, addr);
                self.set_al(v);
                self.clk(4, 5);
            }
            0xA1 => {
                let off = self.fetch_u16(bus);
                let addr = self.seg_addr(SEG_DS, off);
                let v = self.read_mem_u16(bus, addr);
                self.set_ax(v);
                self.clk(4, 5);
            }
            0xA2 => {
                let off = self.fetch_u16(bus);
                let addr = self.seg_addr(SEG_DS, off);
                self.write_mem_u8(bus, addr, self.al());
                self.clk(3, 4);
            }
            0xA3 => {
                let off = self.fetch_u16(bus);
                let addr = self.seg_addr(SEG_DS, off);
                self.write_mem_u16(bus, addr, self.ax());
                self.clk(3, 4);
            }
            0xA4..=0xA7 | 0xAA..=0xAF => self.exec_string_op(bus, op),
            0xA8 => {
                let imm = self.fetch_u8(bus);
                let _ = self.alu_u8(4, self.al(), imm);
                self.clk(2, 3);
            }
            0xA9 => {
                let imm = self.fetch_u16(bus);
                let _ = self.alu_u16(4, self.ax(), imm);
                self.clk(2, 3);
            }

            // MOV r8/r16, imm
            0xB0..=0xB7 => {
                let v = self.fetch_u8(bus);
                self.set_breg(op & 7, v);
                self.clk(2, 2);
            }
            0xB8..=0xBF => {
                let v = self.fetch_u16(bus);
                self.set_wreg(op & 7, v);
                self.clk(2, 3);
            }

            // Shift/rotate imm8, RET, LES, LDS, MOV imm, ENTER, LEAVE, INT, IRET
            0xC0 => {
                let modrm = self.fetch_u8(bus);
                let (val, ea) = self.get_rm_u8(bus, modrm);
                let count = self.fetch_u8(bus) & 0x1F;
                let res = self.shift_rotate_u8((modrm >> 3) & 7, val, count, false);
                if count != 0 {
                    self.put_rm_u8(bus, modrm, ea, res);
                }
                let v35 = 6 + i32::from(count);
                self.clk_rm(modrm, 2, 6, v35, v35);
            }
            0xC1 => {
                let modrm = self.fetch_u8(bus);
                let (val, ea) = self.get_rm_u16(bus, modrm);
                let count = self.fetch_u8(bus) & 0x1F;
                let res = self.shift_rotate_u16((modrm >> 3) & 7, val, count, false);
                if count != 0 {
                    self.put_rm_u16(bus, modrm, ea, res);
                }
                let v35 = 6 + i32::from(count);
                self.clk_rm(modrm, 2, 6, v35, v35);
            }
            0xC2 => {
                let pop_n = self.fetch_u16(bus);
                self.ip = self.pop(bus);
                self.set_sp(self.sp().wrapping_add(pop_n));
                self.clk(6, 10);
            }
            0xC3 => {
                self.ip = self.pop(bus);
                self.clk(6, 10);
            }
            0xC4 => {
                // LES
                let modrm = self.fetch_u8(bus);
                let (off, ea) = self.get_rm_u16(bus, modrm);
                let seg = self.read_mem_u16(bus, ea.wrapping_add(2) & 0xF_FFFF);
                self.set_wreg((modrm >> 3) & 7, off);
                self.set_sreg(SEG_ES, seg);
                self.clk(8, 10);
            }
            0xC5 => {
                // LDS
                let modrm = self.fetch_u8(bus);
                let (off, ea) = self.get_rm_u16(bus, modrm);
                let seg = self.read_mem_u16(bus, ea.wrapping_add(2) & 0xF_FFFF);
                self.set_wreg((modrm >> 3) & 7, off);
                self.set_sreg(SEG_DS, seg);
                self.clk(8, 10);
            }
            0xC6 => {
                let modrm = self.fetch_u8(bus);
                if modrm >= 0xC0 {
                    let imm = self.fetch_u8(bus);
                    self.set_breg(modrm & 7, imm);
                    self.clk(2, 4);
                } else {
                    let (_, _, ea) = self.decode_ea(bus, modrm);
                    let imm = self.fetch_u8(bus);
                    self.write_mem_u8(bus, ea, imm);
                    self.clk(4, 8);
                }
            }
            0xC7 => {
                let modrm = self.fetch_u8(bus);
                if modrm >= 0xC0 {
                    let imm = self.fetch_u16(bus);
                    self.set_wreg(modrm & 7, imm);
                    self.clk(2, 4);
                } else {
                    let (_, _, ea) = self.decode_ea(bus, modrm);
                    let imm = self.fetch_u16(bus);
                    self.write_mem_u16(bus, ea, imm);
                    self.clk(4, 8);
                }
            }
            0xC8 => {
                // ENTER
                let nb = self.fetch_u16(bus);
                let level = self.fetch_u8(bus) & 0x1F;
                let bp = self.bp();
                self.push(bus, bp);
                let frame_temp = self.sp();
                if level > 0 {
                    for _ in 1..level {
                        let next_bp = self.bp().wrapping_sub(2);
                        self.set_bp(next_bp);
                        let addr = self.raw_seg_addr(SEG_SS, next_bp);
                        let v = self.read_mem_u16(bus, addr);
                        self.push(bus, v);
                    }
                    self.push(bus, frame_temp);
                }
                self.set_bp(frame_temp);
                self.set_sp(self.sp().wrapping_sub(nb));
                self.cycles_left -= 23;
            }
            0xC9 => {
                // LEAVE
                let bp = self.bp();
                self.set_sp(bp);
                let old_bp = self.pop(bus);
                self.set_bp(old_bp);
                self.cycles_left -= 8;
            }
            0xCA => {
                let pop_n = self.fetch_u16(bus);
                self.ip = self.pop(bus);
                let cs = self.pop(bus);
                self.set_sreg(SEG_CS, cs);
                self.set_sp(self.sp().wrapping_add(pop_n));
                self.clk(9, 16);
            }
            0xCB => {
                self.ip = self.pop(bus);
                let cs = self.pop(bus);
                self.set_sreg(SEG_CS, cs);
                self.clk(9, 16);
            }
            0xCC => {
                self.take_interrupt(bus, 3, None);
                self.clk(16, 24);
            }
            0xCD => {
                let vec = self.fetch_u8(bus);
                self.take_interrupt(bus, vec, None);
                self.clk(16, 24);
            }
            0xCE => {
                if self.spin_inc_flags_live {
                    self.spin_dirty = true;
                }
                if self.of {
                    self.take_interrupt(bus, VEC_BRKV, None);
                    self.clk(18, 26);
                } else {
                    self.clk(2, 3);
                }
            }
            0xCF => {
                // IRET
                self.ip = self.pop(bus);
                let cs = self.pop(bus);
                self.set_sreg(SEG_CS, cs);
                let f = self.pop(bus);
                self.expand_flags(f);
                self.clk(12, 19);
            }

            // Shift/rotate by 1 or CL, AAM/AAD/SALC/XLAT/FPO
            0xD0 => {
                let modrm = self.fetch_u8(bus);
                let (val, ea) = self.get_rm_u8(bus, modrm);
                let res = self.shift_rotate_u8((modrm >> 3) & 7, val, 1, true);
                self.put_rm_u8(bus, modrm, ea, res);
                self.clk_rm(modrm, 1, 6, 2, 7);
            }
            0xD1 => {
                let modrm = self.fetch_u8(bus);
                let (val, ea) = self.get_rm_u16(bus, modrm);
                let res = self.shift_rotate_u16((modrm >> 3) & 7, val, 1, true);
                self.put_rm_u16(bus, modrm, ea, res);
                self.clk_rm(modrm, 1, 6, 2, 7);
            }
            0xD2 => {
                let modrm = self.fetch_u8(bus);
                let (val, ea) = self.get_rm_u8(bus, modrm);
                let count = self.cl() & 0x1F;
                let res = self.shift_rotate_u8((modrm >> 3) & 7, val, count, false);
                if count != 0 {
                    self.put_rm_u8(bus, modrm, ea, res);
                }
                let v35 = 6 + i32::from(count);
                self.clk_rm(modrm, 2, 6, v35, v35);
            }
            0xD3 => {
                let modrm = self.fetch_u8(bus);
                let (val, ea) = self.get_rm_u16(bus, modrm);
                let count = self.cl() & 0x1F;
                let res = self.shift_rotate_u16((modrm >> 3) & 7, val, count, false);
                if count != 0 {
                    self.put_rm_u16(bus, modrm, ea, res);
                }
                let v35 = 6 + i32::from(count);
                self.clk_rm(modrm, 2, 6, v35, v35);
            }
            0xD4 => {
                // AAM
                let _base = self.fetch_u8(bus);
                let al = self.al();
                self.set_ah(al / 10);
                self.set_al(al % 10);
                let ax = self.ax();
                self.set_szp_u16(ax);
                self.cycles_left -= 12;
            }
            0xD5 => {
                // AAD
                let _base = self.fetch_u8(bus);
                let al = self.al().wrapping_add(self.ah().wrapping_mul(10));
                self.set_al(al);
                self.set_ah(0);
                self.set_szp_u8(al);
                self.cycles_left -= 8;
            }
            0xD6 => {
                // SALC / SETALC
                self.set_al(if self.cf { 0xFF } else { 0x00 });
                self.cycles_left -= 3;
            }
            0xD7 => {
                // XLAT
                let off = self.bx().wrapping_add(u16::from(self.al()));
                let addr = self.seg_addr(SEG_DS, off);
                let v = self.read_mem_u8(bus, addr);
                self.set_al(v);
                self.cycles_left -= 5;
            }
            0xD8..=0xDF => {
                let modrm = self.fetch_u8(bus);
                let _ = self.get_rm_u8(bus, modrm);
                self.cycles_left -= 2;
            }

            // LOOP / JCXZ / IN / OUT / CALL / JMP
            0xE0 => {
                let disp = (self.fetch_u8(bus) as i8) as i16 as u16;
                let cx = self.cx().wrapping_sub(1);
                self.set_cx(cx);
                if !self.zf && cx != 0 {
                    self.ip = self.ip.wrapping_add(disp);
                    self.clk(5, 8);
                } else {
                    self.clk(2, 4);
                }
            }
            0xE1 => {
                let disp = (self.fetch_u8(bus) as i8) as i16 as u16;
                let cx = self.cx().wrapping_sub(1);
                self.set_cx(cx);
                if self.zf && cx != 0 {
                    self.ip = self.ip.wrapping_add(disp);
                    self.clk(5, 8);
                } else {
                    self.clk(2, 4);
                }
            }
            0xE2 => {
                let disp = (self.fetch_u8(bus) as i8) as i16 as u16;
                let cx = self.cx().wrapping_sub(1);
                self.set_cx(cx);
                if cx != 0 {
                    self.ip = self.ip.wrapping_add(disp);
                    self.clk(5, 8);
                } else {
                    self.clk(2, 4);
                }
            }
            0xE3 => {
                let disp_i8 = self.fetch_u8(bus) as i8;
                let branch_end_ip = self.ip;
                if self.cx() == 0 {
                    self.ip = self.ip.wrapping_add(disp_i8 as i16 as u16);
                    self.clk(5, 8);
                    if disp_i8 < 0 {
                        self.on_backward_branch(bus, branch_end_ip);
                    }
                } else {
                    self.clk(2, 4);
                }
            }
            0xE4 => {
                self.spin_dirty = true;
                let port = u16::from(self.fetch_u8(bus));
                let v = bus.read_port_byte(port);
                self.set_al(v);
                self.clk(3, 5);
            }
            0xE5 => {
                self.spin_dirty = true;
                let port = u16::from(self.fetch_u8(bus));
                let v = bus.read_port_word(port);
                self.set_ax(v);
                self.clk(3, 5);
            }
            0xE6 => {
                self.spin_dirty = true;
                let port = u16::from(self.fetch_u8(bus));
                bus.write_port_byte(port, self.al());
                self.clk(3, 4);
            }
            0xE7 => {
                self.spin_dirty = true;
                let port = u16::from(self.fetch_u8(bus));
                bus.write_port_word(port, self.ax());
                self.clk(3, 4);
            }
            0xE8 => {
                let rel = self.fetch_u16(bus);
                let ret = self.ip;
                self.push(bus, ret);
                self.ip = self.ip.wrapping_add(rel);
                self.clk(6, 12);
            }
            0xE9 => {
                let rel = self.fetch_u16(bus);
                let branch_end_ip = self.ip;
                self.ip = self.ip.wrapping_add(rel);
                self.clk(4, 8);
                if (rel as i16) < 0 {
                    self.on_backward_branch(bus, branch_end_ip);
                }
            }
            0xEA => {
                let off = self.fetch_u16(bus);
                let seg = self.fetch_u16(bus);
                self.ip = off;
                self.set_sreg(SEG_CS, seg);
                self.clk(7, 12);
            }
            0xEB => {
                let rel_i8 = self.fetch_u8(bus) as i8;
                let branch_end_ip = self.ip;
                self.ip = self.ip.wrapping_add(rel_i8 as i16 as u16);
                self.clk(4, 6);
                if rel_i8 < 0 {
                    self.on_backward_branch(bus, branch_end_ip);
                }
            }
            0xEC => {
                self.spin_dirty = true;
                let v = bus.read_port_byte(self.dx());
                self.set_al(v);
                self.clk(3, 5);
            }
            0xED => {
                self.spin_dirty = true;
                let v = bus.read_port_word(self.dx());
                self.set_ax(v);
                self.clk(3, 5);
            }
            0xEE => {
                self.spin_dirty = true;
                bus.write_port_byte(self.dx(), self.al());
                self.clk(3, 4);
            }
            0xEF => {
                self.spin_dirty = true;
                bus.write_port_word(self.dx(), self.ax());
                self.clk(3, 4);
            }

            // BRKS / HLT / Flag ops / Group 3, 4, 5
            0xF1 => {
                // BRKS imm8 (V35 secure/encrypted mode interrupt)
                let vec = self.fetch_u8(bus);
                let force_mf = if self.decryption_table.is_some() { Some(false) } else { None };
                self.take_interrupt(bus, vec, force_mf);
                self.cycles_left -= 24;
            }
            0xF4 => {
                self.halted = true;
                self.cycles_left -= 2;
            }
            0xF5 => { self.cf = !self.cf; self.cycles_left -= 2; }
            0xF6 => self.exec_f6_group(bus),
            0xF7 => self.exec_f7_group(bus),
            0xF8 => { self.cf = false; self.cycles_left -= 2; }
            0xF9 => { self.cf = true; self.cycles_left -= 2; }
            0xFA => { self.if_flag = false; self.cycles_left -= 2; }
            0xFB => { self.if_flag = true; self.cycles_left -= 2; }
            0xFC => { self.df = false; self.cycles_left -= 2; }
            0xFD => { self.df = true; self.cycles_left -= 2; }
            0xFE => {
                let modrm = self.fetch_u8(bus);
                let op = (modrm >> 3) & 7;
                if op == 0 && modrm < 0xC0 {
                    let (_, _, ea) = self.decode_ea(bus, modrm);
                    let a = ea & 0xF_FFFF;
                    let plain_byte =
                        !self.spin_dirty && !self.is_v35_internal(a) && bus.is_plain_ram(a);
                    let tracked = plain_byte
                        && (self.spin_inc_addr == u32::MAX
                            || (self.spin_inc_addr == a
                                && !self.spin_inc_is_word
                                && self.spin_inc_count == 0));
                    let val = if tracked {
                        bus.read_byte(a)
                    } else {
                        self.read_mem_u8(bus, ea)
                    };
                    let res = val.wrapping_add(1);
                    self.of = val == 0x7F;
                    self.af = ((val ^ 1 ^ res) & 0x10) != 0;
                    self.set_szp_u8(res);
                    if tracked {
                        self.spin_inc_addr = a;
                        self.spin_inc_is_word = false;
                        self.spin_inc_count = 1;
                        self.spin_inc_flags_live = true;
                        bus.write_byte(a, res);
                    } else {
                        self.write_mem_u8(bus, ea, res);
                    }
                } else {
                    let (val, ea) = self.get_rm_u8(bus, modrm);
                    match op {
                        0 => {
                            let res = val.wrapping_add(1);
                            self.of = val == 0x7F;
                            self.af = ((val ^ 1 ^ res) & 0x10) != 0;
                            self.set_szp_u8(res);
                            self.set_breg(modrm & 7, res);
                        }
                        1 => {
                            let res = val.wrapping_sub(1);
                            self.of = val == 0x80;
                            self.af = ((val ^ 1 ^ res) & 0x10) != 0;
                            self.set_szp_u8(res);
                            self.put_rm_u8(bus, modrm, ea, res);
                        }
                        _ => {
                            self.unknown_opcodes = self.unknown_opcodes.saturating_add(1);
                        }
                    }
                }
                self.clk_rm(modrm, 1, 6, 2, 7);
            }
            0xFF => {
                let modrm = self.fetch_u8(bus);
                let op = (modrm >> 3) & 7;
                if op == 0 && modrm < 0xC0 {
                    let (_, _, ea) = self.decode_ea(bus, modrm);
                    let a = ea & 0xF_FFFF;
                    let plain_word = !self.spin_dirty
                        && !self.is_v35_internal(a)
                        && a < 0xF_FFFF
                        && bus.is_plain_ram(a)
                        && bus.is_plain_ram(a + 1);
                    let tracked = plain_word
                        && (self.spin_inc_addr == u32::MAX
                            || (self.spin_inc_addr == a
                                && self.spin_inc_is_word
                                && self.spin_inc_count == 0));
                    let val = if tracked {
                        bus.read_word(a)
                    } else {
                        self.read_mem_u16(bus, ea)
                    };
                    let res = val.wrapping_add(1);
                    self.of = val == 0x7FFF;
                    self.af = ((val ^ 1 ^ res) & 0x10) != 0;
                    self.set_szp_u16(res);
                    if tracked {
                        self.spin_inc_addr = a;
                        self.spin_inc_is_word = true;
                        self.spin_inc_count = 1;
                        self.spin_inc_flags_live = true;
                        bus.write_word(a, res);
                    } else {
                        self.write_mem_u16(bus, ea, res);
                    }
                    self.clk_rm(modrm, 1, 6, 2, 7);
                    return;
                }
                let (val, ea) = self.get_rm_u16(bus, modrm);
                match op {
                    0 => {
                        let res = val.wrapping_add(1);
                        self.of = val == 0x7FFF;
                        self.af = ((val ^ 1 ^ res) & 0x10) != 0;
                        self.set_szp_u16(res);
                        self.set_wreg(modrm & 7, res);
                        self.clk_rm(modrm, 1, 6, 2, 7);
                    }
                    1 => {
                        let res = val.wrapping_sub(1);
                        self.of = val == 0x8000;
                        self.af = ((val ^ 1 ^ res) & 0x10) != 0;
                        self.set_szp_u16(res);
                        self.put_rm_u16(bus, modrm, ea, res);
                        self.clk_rm(modrm, 1, 6, 2, 7);
                    }
                    2 => {
                        // CALL r/m16
                        let ret = self.ip;
                        self.push(bus, ret);
                        self.ip = val;
                        self.clk(7, 16);
                    }
                    3 => {
                        // CALL FAR m16:16
                        let seg = self.read_mem_u16(bus, ea.wrapping_add(2) & 0xF_FFFF);
                        let cs = self.sreg(SEG_CS);
                        let ret = self.ip;
                        self.push(bus, cs);
                        self.push(bus, ret);
                        self.ip = val;
                        self.set_sreg(SEG_CS, seg);
                        self.clk(12, 26);
                    }
                    4 => {
                        // JMP r/m16
                        self.ip = val;
                        self.clk(5, 13);
                    }
                    5 => {
                        // JMP FAR m16:16
                        let seg = self.read_mem_u16(bus, ea.wrapping_add(2) & 0xF_FFFF);
                        self.ip = val;
                        self.set_sreg(SEG_CS, seg);
                        self.clk(9, 15);
                    }
                    6 | 7 => {
                        // PUSH r/m16
                        if modrm >= 0xC0 && (modrm & 7) == 4 {
                            let sp = self.sp().wrapping_sub(2);
                            self.set_sp(sp);
                            let addr = self.raw_seg_addr(SEG_SS, sp);
                            self.write_mem_u16(bus, addr, sp);
                        } else {
                            self.push(bus, val);
                        }
                        self.clk(4, 4);
                    }
                    _ => {}
                }
            }
            _ => {
                self.unknown_opcodes = self.unknown_opcodes.saturating_add(1);
                self.cycles_left -= 4;
            }
        }
    }

    fn exec_f6_group(&mut self, bus: &mut impl NecBus) {
        let modrm = self.fetch_u8(bus);
        let (tmp, ea) = self.get_rm_u8(bus, modrm);
        match (modrm >> 3) & 7 {
            0 | 1 => {
                let imm = self.fetch_u8(bus);
                let _ = self.alu_u8(4, tmp, imm);
                self.clk_rm(modrm, 2, 6, 4, 11);
            }
            2 => {
                self.put_rm_u8(bus, modrm, ea, !tmp);
                self.clk_rm(modrm, 2, 6, 2, 14);
            }
            3 => {
                let res = self.alu_u8(5, 0, tmp);
                self.put_rm_u8(bus, modrm, ea, res);
                self.clk_rm(modrm, 2, 6, 2, 14);
            }
            4 => {
                // MUL r/m8
                let res = u16::from(self.al()) * u16::from(tmp);
                self.set_ax(res);
                let ov = (res >> 8) != 0;
                self.cf = ov;
                self.of = ov;
                self.clk_rm(modrm, 8, 12, 12, 12);
            }
            5 => {
                // IMUL r/m8
                let res = i16::from(self.al() as i8) * i16::from(tmp as i8);
                self.set_ax(res as u16);
                let ov = res != i16::from((res as u8) as i8);
                self.cf = ov;
                self.of = ov;
                self.clk_rm(modrm, 8, 12, 12, 12);
            }
            6 => {
                // DIV r/m8
                if tmp == 0 {
                    self.cf = false;
                    self.of = false;
                    self.take_interrupt(bus, VEC_DIVIDE, None);
                } else {
                    let num = u32::from(self.ax());
                    let den = u32::from(tmp);
                    let q = num / den;
                    let r = num % den;
                    let overflow = q > 0xFF;
                    if overflow {
                        self.take_interrupt(bus, VEC_DIVIDE, None);
                    }
                    if !overflow || self.variant == NecVariant::V33 {
                        self.set_al(q as u8);
                        self.set_ah(r as u8);
                    }
                }
                self.clk_rm(modrm, 11, 15, 15, 15);
            }
            _ => {
                // IDIV r/m8
                if tmp == 0 {
                    self.cf = false;
                    self.of = false;
                    self.take_interrupt(bus, VEC_DIVIDE, None);
                } else {
                    let num = i32::from(self.ax() as i16);
                    let den = i32::from(tmp as i8);
                    let q = num / den;
                    let r = num % den;
                    let overflow = q > 0x7F || q < -0x7F;
                    if overflow {
                        self.take_interrupt(bus, VEC_DIVIDE, None);
                    }
                    if !overflow || self.variant == NecVariant::V33 {
                        self.set_al(q as i8 as u8);
                        self.set_ah(r as i8 as u8);
                    }
                }
                self.clk_rm(modrm, 17, 20, 20, 20);
            }
        }
    }

    fn exec_f7_group(&mut self, bus: &mut impl NecBus) {
        let modrm = self.fetch_u8(bus);
        let (tmp, ea) = self.get_rm_u16(bus, modrm);
        match (modrm >> 3) & 7 {
            0 | 1 => {
                let imm = self.fetch_u16(bus);
                let _ = self.alu_u16(4, tmp, imm);
                self.clk_rm(modrm, 2, 6, 4, 11);
            }
            2 => {
                self.put_rm_u16(bus, modrm, ea, !tmp);
                self.clk_rm(modrm, 2, 6, 2, 16);
            }
            3 => {
                let res = self.alu_u16(5, 0, tmp);
                self.put_rm_u16(bus, modrm, ea, res);
                self.clk_rm(modrm, 2, 6, 2, 16);
            }
            4 => {
                // MUL r/m16
                let res = u32::from(self.ax()) * u32::from(tmp);
                self.set_ax(res as u16);
                let dx = (res >> 16) as u16;
                self.set_dx(dx);
                let ov = dx != 0;
                self.cf = ov;
                self.of = ov;
                self.clk_rm(modrm, 12, 16, 16, 16);
            }
            5 => {
                // IMUL r/m16
                let res = i32::from(self.ax() as i16) * i32::from(tmp as i16);
                self.set_ax(res as u16);
                self.set_dx((res as u32 >> 16) as u16);
                let ov = res != i32::from((res as u16) as i16);
                self.cf = ov;
                self.of = ov;
                self.clk_rm(modrm, 12, 16, 16, 16);
            }
            6 => {
                // DIV r/m16
                if tmp == 0 {
                    self.cf = false;
                    self.of = false;
                    self.take_interrupt(bus, VEC_DIVIDE, None);
                } else {
                    let num = (u32::from(self.dx()) << 16) | u32::from(self.ax());
                    let den = u32::from(tmp);
                    let q = num / den;
                    let r = num % den;
                    let overflow = q > 0xFFFF;
                    if overflow {
                        self.take_interrupt(bus, VEC_DIVIDE, None);
                    }
                    if !overflow || self.variant == NecVariant::V33 {
                        self.set_ax(q as u16);
                        self.set_dx(r as u16);
                    }
                }
                self.clk_rm(modrm, 19, 23, 23, 23);
            }
            _ => {
                // IDIV r/m16
                if tmp == 0 {
                    self.cf = false;
                    self.of = false;
                    self.take_interrupt(bus, VEC_DIVIDE, None);
                } else {
                    let num = i64::from(((u32::from(self.dx()) << 16) | u32::from(self.ax())) as i32);
                    let den = i64::from(tmp as i16);
                    let q = num / den;
                    let r = num % den;
                    let overflow = q > 0x7FFF || q < -0x7FFF;
                    if overflow {
                        self.take_interrupt(bus, VEC_DIVIDE, None);
                    }
                    if !overflow || self.variant == NecVariant::V33 {
                        self.set_ax(q as i16 as u16);
                        self.set_dx(r as i16 as u16);
                    }
                }
                self.clk_rm(modrm, 24, 28, 28, 28);
            }
        }
    }

    fn exec_0f_prefix(&mut self, bus: &mut impl NecBus) {
        let sub = self.fetch_u8(bus);
        match sub {
            // Bit test / clear / set / toggle with CL
            0x10 => {
                let modrm = self.fetch_u8(bus);
                let (v, _) = self.get_rm_u8(bus, modrm);
                let bit = self.cl() & 7;
                self.zf = (v & (1 << bit)) == 0;
                self.cf = false;
                self.of = false;
                self.cycles_left -= 5;
            }
            0x11 => {
                let modrm = self.fetch_u8(bus);
                let (v, _) = self.get_rm_u16(bus, modrm);
                let bit = self.cl() & 15;
                self.zf = (v & (1 << bit)) == 0;
                self.cf = false;
                self.of = false;
                self.cycles_left -= 5;
            }
            0x12 => {
                let modrm = self.fetch_u8(bus);
                let (v, ea) = self.get_rm_u8(bus, modrm);
                let bit = self.cl() & 7;
                self.put_rm_u8(bus, modrm, ea, v & !(1 << bit));
                self.cycles_left -= 6;
            }
            0x13 => {
                let modrm = self.fetch_u8(bus);
                let (v, ea) = self.get_rm_u16(bus, modrm);
                let bit = self.cl() & 15;
                self.put_rm_u16(bus, modrm, ea, v & !(1 << bit));
                self.cycles_left -= 6;
            }
            0x14 => {
                let modrm = self.fetch_u8(bus);
                let (v, ea) = self.get_rm_u8(bus, modrm);
                let bit = self.cl() & 7;
                self.put_rm_u8(bus, modrm, ea, v | (1 << bit));
                self.cycles_left -= 6;
            }
            0x15 => {
                let modrm = self.fetch_u8(bus);
                let (v, ea) = self.get_rm_u16(bus, modrm);
                let bit = self.cl() & 15;
                self.put_rm_u16(bus, modrm, ea, v | (1 << bit));
                self.cycles_left -= 6;
            }
            0x16 => {
                let modrm = self.fetch_u8(bus);
                let (v, ea) = self.get_rm_u8(bus, modrm);
                let bit = self.cl() & 7;
                self.put_rm_u8(bus, modrm, ea, v ^ (1 << bit));
                self.cycles_left -= 6;
            }
            0x17 => {
                let modrm = self.fetch_u8(bus);
                let (v, ea) = self.get_rm_u16(bus, modrm);
                let bit = self.cl() & 15;
                self.put_rm_u16(bus, modrm, ea, v ^ (1 << bit));
                self.cycles_left -= 6;
            }

            // Bit test / clear / set / toggle with imm8
            0x18 => {
                let modrm = self.fetch_u8(bus);
                let (v, _) = self.get_rm_u8(bus, modrm);
                let bit = self.fetch_u8(bus) & 7;
                self.zf = (v & (1 << bit)) == 0;
                self.cf = false;
                self.of = false;
                self.cycles_left -= 5;
            }
            0x19 => {
                let modrm = self.fetch_u8(bus);
                let (v, _) = self.get_rm_u16(bus, modrm);
                let bit = self.fetch_u8(bus) & 15;
                self.zf = (v & (1 << bit)) == 0;
                self.cf = false;
                self.of = false;
                self.cycles_left -= 5;
            }
            0x1A => {
                let modrm = self.fetch_u8(bus);
                let (v, ea) = self.get_rm_u8(bus, modrm);
                let bit = self.fetch_u8(bus) & 7;
                self.put_rm_u8(bus, modrm, ea, v & !(1 << bit));
                self.cycles_left -= 6;
            }
            0x1B => {
                let modrm = self.fetch_u8(bus);
                let (v, ea) = self.get_rm_u16(bus, modrm);
                let bit = self.fetch_u8(bus) & 15;
                self.put_rm_u16(bus, modrm, ea, v & !(1 << bit));
                self.cycles_left -= 6;
            }
            0x1C => {
                let modrm = self.fetch_u8(bus);
                let (v, ea) = self.get_rm_u8(bus, modrm);
                let bit = self.fetch_u8(bus) & 7;
                self.put_rm_u8(bus, modrm, ea, v | (1 << bit));
                self.cycles_left -= 6;
            }
            0x1D => {
                let modrm = self.fetch_u8(bus);
                let (v, ea) = self.get_rm_u16(bus, modrm);
                let bit = self.fetch_u8(bus) & 15;
                self.put_rm_u16(bus, modrm, ea, v | (1 << bit));
                self.cycles_left -= 6;
            }
            0x1E => {
                let modrm = self.fetch_u8(bus);
                let (v, ea) = self.get_rm_u8(bus, modrm);
                let bit = self.fetch_u8(bus) & 7;
                self.put_rm_u8(bus, modrm, ea, v ^ (1 << bit));
                self.cycles_left -= 6;
            }
            0x1F => {
                let modrm = self.fetch_u8(bus);
                let (v, ea) = self.get_rm_u16(bus, modrm);
                let bit = self.fetch_u8(bus) & 15;
                self.put_rm_u16(bus, modrm, ea, v ^ (1 << bit));
                self.cycles_left -= 6;
            }

            // Packed BCD string ops: ADD4S / SUB4S / CMP4S
            0x20 | 0x22 | 0x26 => {
                let subtract = sub != 0x20;
                let store = sub != 0x26;
                let count = (usize::from(self.cl()) + 1) / 2;
                let mut si = self.si();
                let mut di = self.di();
                let mut carry = false;
                let mut nonzero = false;
                for _ in 0..count {
                    let sa = self.seg_addr(SEG_DS, si);
                    let da = self.raw_seg_addr(SEG_ES, di);
                    let s = self.read_mem_u8(bus, sa);
                    let d = self.read_mem_u8(bus, da);
                    let v_s = i32::from(s >> 4) * 10 + i32::from(s & 0x0F);
                    let v_d = i32::from(d >> 4) * 10 + i32::from(d & 0x0F);
                    let c = i32::from(carry);
                    let mut res = if subtract { v_d - v_s - c } else { v_d + v_s + c };
                    carry = if subtract { res < 0 } else { res > 99 };
                    if subtract && carry {
                        res += 100;
                    }
                    res = res.rem_euclid(100);
                    let bcd = (((res / 10) as u8) << 4) | ((res % 10) as u8);
                    if store {
                        self.write_mem_u8(bus, da, bcd);
                    }
                    if bcd != 0 {
                        nonzero = true;
                    }
                    si = si.wrapping_add(1);
                    di = di.wrapping_add(1);
                    self.cycles_left -= 19;
                }
                self.zf = !nonzero;
                self.cf = carry;
                self.cycles_left -= 7;
            }

            // MOVSPA (V35)
            0x25 => {
                let prev_bank = ((self.read_bank_u16(OFF_PSW_SAVE) >> 12) & 7) as usize;
                let base = prev_bank << 5;
                let ss = u16::from_le_bytes([self.internal_ram[base + OFF_SS], self.internal_ram[base + OFF_SS + 1]]);
                let sp = u16::from_le_bytes([self.internal_ram[base + OFF_SP], self.internal_ram[base + OFF_SP + 1]]);
                self.set_sreg(SEG_SS, ss);
                self.set_sp(sp);
                self.cycles_left -= 16;
            }

            // ROL4 / ROR4
            0x28 => {
                let modrm = self.fetch_u8(bus);
                let (v, ea) = self.get_rm_u8(bus, modrm);
                let al = self.al();
                let tmp = (u16::from(v) << 4) | u16::from(al & 0x0F);
                self.set_al((al & 0xF0) | ((tmp >> 8) as u8 & 0x0F));
                self.put_rm_u8(bus, modrm, ea, (tmp & 0xFF) as u8);
                self.cycles_left -= 15;
            }
            0x2A => {
                let modrm = self.fetch_u8(bus);
                let (v, ea) = self.get_rm_u8(bus, modrm);
                let al = self.al();
                let out = ((al & 0x0F) << 4) | (v >> 4);
                self.set_al((al & 0xF0) | (v & 0x0F));
                self.put_rm_u8(bus, modrm, ea, out);
                self.cycles_left -= 19;
            }

            // BRKCS r16 (V35)
            0x2D => {
                let modrm = self.fetch_u8(bus);
                let bank = if modrm >= 0xC0 {
                    (self.wreg(modrm & 7) & 7) as u8
                } else {
                    0
                };
                self.take_bankswitch(bank);
                self.cycles_left -= 15;
            }

            // INS / EXT bitfields (0x31, 0x33, 0x39, 0x3B)
            0x31 | 0x39 => {
                let modrm = self.fetch_u8(bus);
                let pos = self.breg(modrm & 7) & 0x0F;
                let len = if sub == 0x31 {
                    (self.breg((modrm >> 3) & 7) & 0x0F) + 1
                } else {
                    (self.fetch_u8(bus) & 0x0F) + 1
                };
                let mask = ((1u32 << len) - 1) as u32;
                let di_addr = self.raw_seg_addr(SEG_ES, self.di());
                let cur = u32::from(self.read_mem_u16(bus, di_addr));
                let aw = u32::from(self.ax());
                let low_out = (cur & !(mask << pos)) | ((aw & mask) << pos);
                self.write_mem_u16(bus, di_addr, low_out as u16);
                if pos + len > 15 {
                    let next_di = self.di().wrapping_add(2);
                    self.set_di(next_di);
                    let rem = (pos + len) - 16;
                    if rem > 0 {
                        let hi_addr = self.raw_seg_addr(SEG_ES, next_di);
                        let cur2 = u32::from(self.read_mem_u16(bus, hi_addr));
                        let m2 = (1u32 << rem) - 1;
                        let hi_out = (cur2 & !m2) | ((aw >> (16 - pos)) & m2);
                        self.write_mem_u16(bus, hi_addr, hi_out as u16);
                    }
                }
                self.set_breg(modrm & 7, (pos + len) & 0x0F);
                self.cycles_left -= 64;
            }
            0x33 | 0x3B => {
                let modrm = self.fetch_u8(bus);
                let pos = self.breg(modrm & 7) & 0x0F;
                let len = if sub == 0x33 {
                    (self.breg((modrm >> 3) & 7) & 0x0F) + 1
                } else {
                    (self.fetch_u8(bus) & 0x0F) + 1
                };
                let si_addr = self.seg_addr(SEG_DS, self.si());
                let mut val = u32::from(self.read_mem_u16(bus, si_addr)) >> pos;
                if pos + len > 15 {
                    let next_si = self.si().wrapping_add(2);
                    self.set_si(next_si);
                    let hi_addr = self.seg_addr(SEG_DS, next_si);
                    val |= u32::from(self.read_mem_u16(bus, hi_addr)) << (16 - pos);
                }
                let mask = (1u32 << len) - 1;
                self.set_ax((val & mask) as u16);
                self.set_breg(modrm & 7, (pos + len) & 0x0F);
                self.cycles_left -= 55;
            }

            // RETRBI (V35)
            0x91 => {
                let psw_save = self.read_bank_u16(OFF_PSW_SAVE);
                let pc_save = self.read_bank_u16(OFF_PC_SAVE);
                self.ip = pc_save;
                self.expand_flags(psw_save);
                self.rb = ((psw_save >> 12) & 7) as u8;
                self.cycles_left -= 12;
            }
            // FINT (V35 end of interrupt)
            0x92 => {
                for bit in 0..8u8 {
                    let m = 1u8 << bit;
                    if (self.ispr & m) != 0 {
                        self.ispr &= !m;
                        break;
                    }
                }
                self.no_interrupt = true;
                self.cycles_left -= 2;
            }
            // TSKSW (V35)
            0x94 => {
                let modrm = self.fetch_u8(bus);
                let bank = if modrm >= 0xC0 {
                    (self.wreg(modrm & 7) & 7) as u8
                } else {
                    0
                };
                let f = self.compress_flags();
                self.write_bank_u16(OFF_PSW_SAVE, f);
                self.write_bank_u16(OFF_PC_SAVE, self.ip);
                self.rb = bank;
                self.ip = self.read_bank_u16(OFF_PC_SAVE);
                let new_f = self.read_bank_u16(OFF_PSW_SAVE);
                self.expand_flags(new_f);
                self.cycles_left -= 20;
            }
            // MOVSPB (V35)
            0x95 => {
                let modrm = self.fetch_u8(bus);
                let bank = if modrm >= 0xC0 {
                    (self.wreg(modrm & 7) & 7) as usize
                } else {
                    0
                };
                let ss = self.sreg(SEG_SS).to_le_bytes();
                let sp = self.sp().to_le_bytes();
                let base = bank << 5;
                self.internal_ram[base + OFF_SS] = ss[0];
                self.internal_ram[base + OFF_SS + 1] = ss[1];
                self.internal_ram[base + OFF_SP] = sp[0];
                self.internal_ram[base + OFF_SP + 1] = sp[1];
                self.cycles_left -= 11;
            }
            // BTCLR sfr, imm3, rel8 (V35)
            0x9C => {
                let sfr = 0x100 | u16::from(self.fetch_u8(bus));
                let mask = 1u8 << (self.fetch_u8(bus) & 7);
                let disp = (self.fetch_u8(bus) as i8) as i16 as u16;
                let val = self.read_v35_ida_u8(sfr);
                if (val & mask) != 0 {
                    self.write_v35_ida_u8(sfr, val & !mask);
                    self.ip = self.ip.wrapping_add(disp);
                    self.cycles_left -= 29;
                } else {
                    self.cycles_left -= 21;
                }
            }
            // STOP (V35)
            0x9E => {
                self.halted = true;
                self.cycles_left = 0;
            }
            _ => {
                self.unknown_opcodes = self.unknown_opcodes.saturating_add(1);
                self.cycles_left -= 6;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct FlatBus {
        mem: Vec<u8>,
        ports: [u8; 256],
        irq_vec: u8,
    }

    impl FlatBus {
        fn new() -> Self {
            Self {
                mem: vec![0u8; 0x10_0000],
                ports: [0u8; 256],
                irq_vec: 0x20,
            }
        }
    }

    impl NecBus for FlatBus {
        fn read_byte(&mut self, addr: u32) -> u8 {
            self.mem[(addr & 0xF_FFFF) as usize]
        }
        fn write_byte(&mut self, addr: u32, val: u8) {
            self.mem[(addr & 0xF_FFFF) as usize] = val;
        }
        fn read_port_byte(&mut self, port: u16) -> u8 {
            self.ports[(port & 0xFF) as usize]
        }
        fn write_port_byte(&mut self, port: u16, val: u8) {
            self.ports[(port & 0xFF) as usize] = val;
        }
        fn ack_irq(&mut self) -> u8 {
            self.irq_vec
        }
        fn is_plain_ram(&self, addr: u32) -> bool {
            (addr & 0xF_FFFF) >= 0x0200 && (addr & 0xF_FFFF) < 0x1000
        }
    }

    #[test]
    fn v33_executes_arithmetic_rep_and_irq() {
        let mut bus = FlatBus::new();
        // Reset vector at FFFF:0000 -> JMP FAR 0000:0100
        bus.mem[0xFFFF0..0xFFFF5].copy_from_slice(&[0xEA, 0x00, 0x01, 0x00, 0x00]);
        // Program at 0000:0100:
        //   MOV AX, 0x1234
        //   MOV CX, 4
        //   MOV DI, 0x0200
        //   REP STOSW
        //   OUT 0x10, AL
        //   HLT
        let prog = [
            0xB8, 0x34, 0x12, // MOV AX, 1234h
            0xB9, 0x04, 0x00, // MOV CX, 4
            0xBF, 0x00, 0x02, // MOV DI, 0200h
            0xF3, 0xAB,       // REP STOSW
            0xE6, 0x10,       // OUT 10h, AL
            0xF4,             // HLT
        ];
        bus.mem[0x0100..0x0100 + prog.len()].copy_from_slice(&prog);

        let mut cpu = NecCpu::new(NecVariant::V33, None);
        cpu.run_cycles(&mut bus, 200);
        assert!(cpu.halted);
        assert_eq!(bus.ports[0x10], 0x34);
        for i in 0..4 {
            assert_eq!(bus.mem[0x0200 + i * 2], 0x34);
            assert_eq!(bus.mem[0x0201 + i * 2], 0x12);
        }
    }

    #[test]
    fn v35_decryption_and_intp_fint() {
        // Simple XOR-0x55 test decryption table
        static TABLE: [u8; 256] = {
            let mut t = [0u8; 256];
            let mut i = 0usize;
            while i < 256 {
                t[i] = (i as u8) ^ 0x55;
                i += 1;
            }
            t
        };
        let mut bus = FlatBus::new();
        // Reset vector: encrypted JMP FAR (0xEA ^ 0x55 = 0xBF) 0000:0100
        bus.mem[0xFFFF0..0xFFFF5].copy_from_slice(&[0xEA ^ 0x55, 0x00, 0x01, 0x00, 0x00]);
        // Vector 25 (INTP1) -> 0000:0200
        bus.mem[25 * 4..25 * 4 + 4].copy_from_slice(&[0x00, 0x02, 0x00, 0x00]);
        // Main at 0100:
        //   MOV SP, 0x1000
        //   MOV AX, 0xFFE0 -> MOV ES, AX
        //   MOV BYTE PTR ES:[0x14C], 0x41 (priority 1 for INTP, mask INTP0)
        //   MOV BYTE PTR ES:[0x14D], 0x00 (unmask INTP1)
        //   EI
        //   HLT
        let prog = [
            0xBC ^ 0x55, 0x00, 0x10,
            0xB8 ^ 0x55, 0xE0, 0xFF,
            0x8E ^ 0x55, 0xC0, // MOV ES, AX
            0x26 ^ 0x55, 0xC6 ^ 0x55, 0x06, 0x4C, 0x01, 0x41,
            0x26 ^ 0x55, 0xC6 ^ 0x55, 0x06, 0x4D, 0x01, 0x00,
            0xFB ^ 0x55, // EI
            0xF4 ^ 0x55, // HLT
        ];
        bus.mem[0x0100..0x0100 + prog.len()].copy_from_slice(&prog);
        // ISR at 0200: MOV AL, 0x77; FINT (0F 92); IRET
        let isr = [
            0xB0 ^ 0x55, 0x77,
            0x0F ^ 0x55, 0x92,
            0xCF ^ 0x55,
        ];
        bus.mem[0x0200..0x0200 + isr.len()].copy_from_slice(&isr);

        let mut cpu = NecCpu::new(NecVariant::V35, Some(&TABLE));
        cpu.run_cycles(&mut bus, 200);
        assert!(cpu.halted);
        cpu.set_intp_line(1, true);
        cpu.run_cycles(&mut bus, 200);
        assert_eq!(cpu.al(), 0x77);
        assert_eq!(cpu.ispr, 0);
    }

    #[test]
    fn spin_wait_skips_pure_ram_wait_and_preserves_delay_and_mmio_polls() {
        let mut bus = FlatBus::new();
        bus.mem[0xFFFF0..0xFFFF5].copy_from_slice(&[0xEA, 0x00, 0x01, 0x00, 0x00]);
        // Vector 0x20 -> 0000:0200 (ISR sets [0x0300] = 1 and returns)
        bus.mem[0x20 * 4..0x20 * 4 + 4].copy_from_slice(&[0x00, 0x02, 0x00, 0x00]);
        // 0100:
        //   MOV SP, 0x1000
        //   STI
        //   MOV CX, 10        ; delay loop (mutates CX -> MUST NOT spin-skip!)
        // delay:
        //   DEC CX
        //   JNZ delay
        // wait_flag:
        //   TEST BYTE PTR [0x0300], 1 ; pure RAM read spin -> SHOULD spin-skip!
        //   JZ wait_flag
        //   MOV AL, 0x99
        //   HLT
        let prog = [
            0xBC, 0x00, 0x10,             // MOV SP, 0x1000
            0xFB,                         // STI
            0xB9, 0x0A, 0x00,             // MOV CX, 10
            0x49,                         // DEC CX
            0x75, 0xFD,                   // JNZ -3 (delay)
            0xF6, 0x06, 0x00, 0x03, 0x01, // TEST BYTE PTR [0x0300], 1
            0x74, 0xF9,                   // JZ -7 (wait_flag)
            0xB0, 0x99,                   // MOV AL, 0x99
            0xF4,                         // HLT
        ];
        bus.mem[0x0100..0x0100 + prog.len()].copy_from_slice(&prog);
        let isr = [
            0xC6, 0x06, 0x00, 0x03, 0x01, // MOV BYTE PTR [0x0300], 1
            0xCF,                         // IRET
        ];
        bus.mem[0x0200..0x0200 + isr.len()].copy_from_slice(&isr);

        let mut cpu = NecCpu::new(NecVariant::V33, None);
        cpu.run_cycles(&mut bus, 1000);
        // Delay loop must have completed (CX == 0), and spin-wait must have fast-forwarded!
        assert_eq!(cpu.cx(), 0);
        assert!(!cpu.halted);
        assert!(cpu.spin_skipped_cycles > 800, "expected spin-skip, got {}", cpu.spin_skipped_cycles);

        // Now trigger IRQ -> ISR sets flag -> CPU exits spin-wait and reaches HLT with AL = 0x99!
        cpu.set_irq_line(true);
        cpu.run_cycles(&mut bus, 200);
        assert!(cpu.halted);
        assert_eq!(cpu.al(), 0x99);
    }

    #[test]
    fn spin_wait_does_not_skip_port_poll() {
        let mut bus = FlatBus::new();
        bus.mem[0xFFFF0..0xFFFF5].copy_from_slice(&[0xEA, 0x00, 0x01, 0x00, 0x00]);
        let prog = [
            0xFB,       // STI
            0xE4, 0x02, // IN AL, 0x02
            0xA8, 0x80, // TEST AL, 0x80
            0x74, 0xFA, // JZ -6
        ];
        bus.mem[0x0100..0x0100 + prog.len()].copy_from_slice(&prog);

        let mut cpu = NecCpu::new(NecVariant::V33, None);
        cpu.run_cycles(&mut bus, 500);
        assert_eq!(cpu.spin_skipped_cycles, 0, "port polling must never be spin-skipped");
    }

    #[test]
    fn spin_wait_accelerates_ram_counter_idle_loop_bit_exact() {
        // Mirrors Irem M92 Hook's VBlank idle loop at 0x055b2:
        //   wait_vbl:
        //     INC WORD PTR [0x0310]
        //     TEST WORD PTR [0x0312], 0xFFFF
        //     JZ wait_vbl
        // Verify fast-forward preserves exact RAM counter value and cycle count,
        // and never mis-skips flag-dependent or counter-compared loops.
        let mut bus_fast = FlatBus::new();
        let mut bus_ref = FlatBus::new();
        for bus in [&mut bus_fast, &mut bus_ref] {
            bus.mem[0xFFFF0..0xFFFF5].copy_from_slice(&[0xEA, 0x00, 0x01, 0x00, 0x00]);
            bus.mem[0x20 * 4..0x20 * 4 + 4].copy_from_slice(&[0x00, 0x02, 0x00, 0x00]);
            let prog = [
                0xBC, 0x00, 0x10,                         // MOV SP, 0x1000
                0xFB,                                     // STI
                0xFF, 0x06, 0x10, 0x03,                   // INC WORD PTR [0x0310]
                0xF7, 0x06, 0x12, 0x03, 0xFF, 0xFF,       // TEST WORD PTR [0x0312], 0xFFFF
                0x74, 0xF4,                               // JZ -12 (wait_vbl)
                0xB0, 0x5A,                               // MOV AL, 0x5A
                0xF4,                                     // HLT
            ];
            bus.mem[0x0100..0x0100 + prog.len()].copy_from_slice(&prog);
            let isr = [
                0xC7, 0x06, 0x12, 0x03, 0x01, 0x00,       // MOV WORD PTR [0x0312], 1
                0xCF,                                     // IRET
            ];
            bus.mem[0x0200..0x0200 + isr.len()].copy_from_slice(&isr);
        }

        let mut cpu_fast = NecCpu::new(NecVariant::V33, None);
        let used_fast = cpu_fast.run_cycles(&mut bus_fast, 2000);
        assert!(
            cpu_fast.spin_skipped_cycles > 1500,
            "expected RAM-counter spin-skip, got {}",
            cpu_fast.spin_skipped_cycles
        );

        // Run a reference CPU with plain-RAM disabled by stepping 1 cycle at a time.
        let mut cpu_ref = NecCpu::new(NecVariant::V33, None);
        let mut used_ref = 0i32;
        while used_ref < 2000 {
            used_ref += cpu_ref.run_cycles(&mut bus_ref, 1);
        }
        assert_eq!(cpu_ref.spin_skipped_cycles, 0);
        assert_eq!(used_fast, used_ref, "exact cycle budget must match");
        assert_eq!(
            u16::from_le_bytes([bus_fast.mem[0x0310], bus_fast.mem[0x0311]]),
            u16::from_le_bytes([bus_ref.mem[0x0310], bus_ref.mem[0x0311]]),
            "RAM PRNG counter must match bit-for-bit"
        );
        assert_eq!(cpu_fast.pc(), cpu_ref.pc());

        // Trigger IRQ -> both wake up and reach HLT with AL == 0x5A.
        cpu_fast.set_irq_line(true);
        cpu_fast.run_cycles(&mut bus_fast, 200);
        assert!(cpu_fast.halted);
        assert_eq!(cpu_fast.al(), 0x5A);
    }

    #[test]
    fn spin_wait_does_not_skip_flag_or_counter_dependent_ram_inc() {
        // Case 1: INC WORD [0x0310]; JZ exit; TEST [0x0312], 0xFFFF; JZ loop
        // Must NEVER skip because JZ exit observes INC's ZF!
        let mut bus1 = FlatBus::new();
        bus1.mem[0xFFFF0..0xFFFF5].copy_from_slice(&[0xEA, 0x00, 0x01, 0x00, 0x00]);
        bus1.mem[0x0310..0x0312].copy_from_slice(&0xFFF0u16.to_le_bytes());
        let prog1 = [
            0xFB,                                     // STI
            0xFF, 0x06, 0x10, 0x03,                   // INC WORD PTR [0x0310]
            0x74, 0x08,                               // JZ exit (+8)
            0xF7, 0x06, 0x12, 0x03, 0xFF, 0xFF,       // TEST WORD PTR [0x0312], 0xFFFF
            0x74, 0xF2,                               // JZ loop (-14)
            0xF4,                                     // exit: HLT
        ];
        bus1.mem[0x0100..0x0100 + prog1.len()].copy_from_slice(&prog1);
        let mut cpu1 = NecCpu::new(NecVariant::V33, None);
        cpu1.run_cycles(&mut bus1, 2000);
        assert_eq!(cpu1.spin_skipped_cycles, 0);
        assert!(cpu1.halted, "must exit on counter wraparound");
        assert_eq!(u16::from_le_bytes([bus1.mem[0x0310], bus1.mem[0x0311]]), 0);

        // Case 2: INC WORD [0x0310]; CMP WORD [0x0310], 20; JNZ loop
        // Must NEVER skip because CMP reads the incremented RAM address!
        let mut bus2 = FlatBus::new();
        bus2.mem[0xFFFF0..0xFFFF5].copy_from_slice(&[0xEA, 0x00, 0x01, 0x00, 0x00]);
        let prog2 = [
            0xFB,                                     // STI
            0xFF, 0x06, 0x10, 0x03,                   // INC WORD PTR [0x0310]
            0x83, 0x3E, 0x10, 0x03, 0x14,             // CMP WORD PTR [0x0310], 20
            0x75, 0xF5,                               // JNZ loop (-11)
            0xF4,                                     // HLT
        ];
        bus2.mem[0x0100..0x0100 + prog2.len()].copy_from_slice(&prog2);
        let mut cpu2 = NecCpu::new(NecVariant::V33, None);
        cpu2.run_cycles(&mut bus2, 2000);
        assert_eq!(cpu2.spin_skipped_cycles, 0);
        assert!(cpu2.halted);
        assert_eq!(u16::from_le_bytes([bus2.mem[0x0310], bus2.mem[0x0311]]), 20);
    }
}
