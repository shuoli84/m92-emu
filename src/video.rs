//! Irem M92 Video Hardware (Nanao GA21 / GA22 / GA23).
//!
//! - Visible resolution: `320 × 240` (`x = 80..400`, `y = 8..248` within `424 × 262` raster)
//! - 3 scrolling playfields (`PF1` top, `PF2` middle, `PF3` bottom), `512 × 512` or `1024 × 512`,
//!   8×8 4bpp tiles, optional per-line rowscroll (`0xDF400` / `0xDF800` / `0xDFC00`)
//! - 3-group per-tile priority splitting (back half vs front half over sprites)
//! - 16×16 multi-column/multi-row sprites with hardware layer-sorting DMA
//! - 8,192-entry xBGR555 double-buffered palette (512 × 16-color palettes)
//! - Per-scanline rendering so mid-frame Raster IRQs take effect immediately on the next line

use std::sync::Arc;

pub const SCREEN_W: usize = 320;
pub const SCREEN_H: usize = 240;
pub const VIS_MIN_X: usize = 80;
pub const VIS_MIN_Y: usize = 8;
pub const VIS_MAX_Y: usize = 247;
pub const TOTAL_LINES: usize = 262;

#[inline]
fn rgb555_to_rgba(val: u16) -> [u8; 4] {
    let r5 = (val & 0x1F) as u8;
    let g5 = ((val >> 5) & 0x1F) as u8;
    let b5 = ((val >> 10) & 0x1F) as u8;
    [
        (r5 << 3) | (r5 >> 2),
        (g5 << 3) | (g5 >> 2),
        (b5 << 3) | (b5 >> 2),
        0xFF,
    ]
}

pub struct M92Video {
    /// Decoded 8×8 playfield tiles, packed 2 pixels per byte (low nibble = even x, high nibble = odd x).
    /// Each 8×8 tile occupies 32 bytes (4 bytes per row × 8 rows).
    pub tiles_4bpp: Arc<[u8]>,
    pub num_tiles: usize,

    /// Decoded 16×16 sprite tiles, packed 2 pixels per byte (low nibble = even x, high nibble = odd x).
    /// Each 16×16 tile occupies 128 bytes (8 bytes per row × 16 rows).
    pub sprites_4bpp: Arc<[u8]>,
    pub num_sprites: usize,

    /// 64 KB Video RAM (32,768 words, mapped at 0xD0000..0xDFFFF or 0x80000..0x8FFFF).
    pub vram: Vec<u16>,
    /// 4 KB Sprite RAM (2,048 words, two 1,024-word banks).
    pub spriteram: Vec<u16>,
    /// 2 KB buffered Sprite RAM (1,024 words, DMA target rendered by GA23).
    pub spriteram_buffer: Vec<u16>,
    /// 8 KB CPU-side Palette RAM (4,096 words, four 1,024-word banks).
    pub paletteram: Vec<u16>,
    /// 16 KB active hardware Palette (8,192 words, xBGR555).
    pub palette: Vec<u16>,
    /// Precomputed RGBA8 colors for `palette`.
    pub palette_rgba: Vec<[u8; 4]>,

    pub dmacontrol: [u16; 8],
    pub videocontrol: u16,
    pub pf_control: [[u16; 4]; 3],
    pub pf_master_control: [u16; 4],
    pub raster_irq_position: i32,
    /// `true` (1) = DMA idle/ready; `false` (0) = DMA in progress (matches MAME `m_dma_busy`).
    pub dma_idle: bool,

    /// Final RGBA8 framebuffer (`320 × 240 × 4`).
    pub framebuffer: Vec<u8>,
    /// Per-scanline scratch priority buffer.
    line_prio: [u8; SCREEN_W],
}

impl M92Video {
    pub fn new(tiles_4bpp: Arc<[u8]>, sprites_4bpp: Arc<[u8]>) -> Self {
        let num_tiles = (tiles_4bpp.len() / 32).max(1);
        let num_sprites = (sprites_4bpp.len() / 128).max(1);
        Self {
            tiles_4bpp,
            num_tiles,
            sprites_4bpp,
            num_sprites,
            vram: vec![0u16; 0x8000],
            spriteram: vec![0u16; 0x800],
            spriteram_buffer: vec![0u16; 0x400],
            paletteram: vec![0u16; 0x1000],
            palette: vec![0u16; 0x2000],
            palette_rgba: vec![[0, 0, 0, 0xFF]; 0x2000],
            dmacontrol: [0; 8],
            videocontrol: 0,
            pf_control: [[0; 4]; 3],
            pf_master_control: [0; 4],
            raster_irq_position: -1,
            dma_idle: true,
            framebuffer: vec![0u8; SCREEN_W * SCREEN_H * 4],
            line_prio: [0u8; SCREEN_W],
        }
    }

    pub fn reset(&mut self) {
        self.vram.fill(0);
        self.spriteram.fill(0);
        self.spriteram_buffer.fill(0);
        self.paletteram.fill(0);
        self.palette.fill(0);
        self.palette_rgba.fill([0, 0, 0, 0xFF]);
        self.dmacontrol = [0; 8];
        self.videocontrol = 0;
        self.pf_control = [[0; 4]; 3];
        self.pf_master_control = [0; 4];
        self.raster_irq_position = -1;
        self.dma_idle = true;
        self.framebuffer.fill(0);
    }

    #[inline]
    fn write_active_palette(&mut self, idx: usize, val: u16) {
        let i = idx & 0x1FFF;
        self.palette[i] = val;
        self.palette_rgba[i] = rgb555_to_rgba(val);
    }

    // ---- Memory-mapped register & RAM accessors (byte-addressed offsets) ----

    #[inline]
    pub fn vram_read_u8(&self, byte_off: usize) -> u8 {
        let w = self.vram[(byte_off >> 1) & 0x7FFF];
        if (byte_off & 1) == 0 { (w & 0xFF) as u8 } else { (w >> 8) as u8 }
    }

    #[inline]
    pub fn vram_write_u8(&mut self, byte_off: usize, val: u8) {
        let idx = (byte_off >> 1) & 0x7FFF;
        if (byte_off & 1) == 0 {
            self.vram[idx] = (self.vram[idx] & 0xFF00) | u16::from(val);
        } else {
            self.vram[idx] = (self.vram[idx] & 0x00FF) | (u16::from(val) << 8);
        }
    }

    #[inline]
    pub fn vram_read_u16(&self, byte_off: usize) -> u16 {
        if (byte_off & 1) == 0 {
            self.vram[(byte_off >> 1) & 0x7FFF]
        } else {
            u16::from_le_bytes([
                self.vram_read_u8(byte_off),
                self.vram_read_u8(byte_off + 1),
            ])
        }
    }

    #[inline]
    pub fn vram_write_u16(&mut self, byte_off: usize, val: u16) {
        if (byte_off & 1) == 0 {
            self.vram[(byte_off >> 1) & 0x7FFF] = val;
        } else {
            let [lo, hi] = val.to_le_bytes();
            self.vram_write_u8(byte_off, lo);
            self.vram_write_u8(byte_off + 1, hi);
        }
    }

    #[inline]
    pub fn spriteram_read_word(&self, word_off: usize) -> u16 {
        let off = word_off & 0x3FF;
        if (self.dmacontrol[1] & 1) != 0 {
            self.spriteram_buffer[off]
        } else {
            let bank = ((self.videocontrol as usize) << 10) & 0x400;
            self.spriteram[off | bank]
        }
    }

    #[inline]
    pub fn spriteram_write_word(&mut self, word_off: usize, val: u16, mask: u16) {
        let off = word_off & 0x3FF;
        if (self.dmacontrol[1] & 1) != 0 {
            self.spriteram_buffer[off] = (self.spriteram_buffer[off] & !mask) | (val & mask);
        } else {
            let bank = ((self.videocontrol as usize) << 10) & 0x400;
            let slot = &mut self.spriteram[off | bank];
            *slot = (*slot & !mask) | (val & mask);
        }
    }

    #[inline]
    pub fn paletteram_read_word(&self, word_off: usize) -> u16 {
        let off = word_off & 0x3FF;
        if (self.dmacontrol[1] & 2) != 0 {
            let bank = ((self.videocontrol as usize) << 2) & 0x1C00;
            self.palette[off | bank]
        } else {
            let bank = ((self.videocontrol as usize) << 9) & 0xC00;
            self.paletteram[off | bank]
        }
    }

    #[inline]
    pub fn paletteram_write_word(&mut self, word_off: usize, val: u16, mask: u16) {
        let off = word_off & 0x3FF;
        if (self.dmacontrol[1] & 2) != 0 {
            let bank = ((self.videocontrol as usize) << 2) & 0x1C00;
            let idx = off | bank;
            let merged = (self.palette[idx] & !mask) | (val & mask);
            self.write_active_palette(idx, merged);
        } else {
            let bank = ((self.videocontrol as usize) << 9) & 0xC00;
            let slot = &mut self.paletteram[off | bank];
            *slot = (*slot & !mask) | (val & mask);
        }
    }

    pub fn videocontrol_write(&mut self, val: u16, mask: u16) {
        self.videocontrol = (self.videocontrol & !mask) | (val & mask);
    }

    pub fn pf_control_write(&mut self, layer: usize, word_off: usize, val: u16, mask: u16) {
        let slot = &mut self.pf_control[layer & 3][word_off & 3];
        *slot = (*slot & !mask) | (val & mask);
    }

    /// Writes to master control registers (I/O ports `0x98..0x9F`).
    /// Returns `true` if `word_off == 3` (raster IRQ acknowledge / IR2 clear).
    pub fn master_control_write(&mut self, word_off: usize, val: u16, mask: u16) -> bool {
        let off = word_off & 3;
        self.pf_master_control[off] = (self.pf_master_control[off] & !mask) | (val & mask);
        if off == 3 {
            self.raster_irq_position = i32::from(self.pf_master_control[3] & 0x1FF) - 128;
            true
        } else {
            false
        }
    }

    /// Writes to DMA control registers (`0xF9000..0xF900F`).
    /// When `word_off == 4`, triggers Palette + Sprite DMA and returns `Some(dma_v33_cycles)`.
    pub fn dmacontrol_write(&mut self, word_off: usize, val: u16, mask: u16) -> Option<i32> {
        let off = word_off & 7;
        self.dmacontrol[off] = (self.dmacontrol[off] & !mask) | (val & mask);
        if off != 4 {
            return None;
        }

        let mut clocks: i32 = 0x400;

        // 1. Palette DMA (1024 words)
        let src_palbank = ((self.videocontrol as usize) << 6) & 0xC00;
        let dest_palbank = ((self.dmacontrol[2] as usize) << 2) & 0x1C00;
        for i in 0..0x400usize {
            let color = self.paletteram[i | src_palbank];
            self.write_active_palette(i | dest_palbank, color);
        }

        // 2. Sprite DMA
        self.spriteram_buffer.fill(0);
        let size_neg = (self.dmacontrol[0] & 0xFF) as usize;
        if size_neg != 0 {
            let amount = (0x100 - size_neg) * 4;
            clocks += amount as i32;
            self.sprite_dma(amount);
        }

        self.dma_idle = false;
        // 1 word per 2*pixel_clock -> (clocks / 2) pixel clocks @ 6.666 MHz -> ~ (clocks * 27) / 40 V33 cycles @ 9 MHz.
        Some(((clocks * 27) / 40).max(64))
    }

    fn sprite_dma(&mut self, amount: usize) {
        let src_objbank = ((self.videocontrol as usize) << 7) & 0x400;
        let sort = (self.dmacontrol[2] & 1) != 0;
        let skip_layer7 = (self.dmacontrol[2] & 8) == 0;
        let mut dest_offs = 0usize;

        for layer in 0..8usize {
            let mut offs = 0usize;
            while offs < 0x400 {
                let w0 = self.spriteram[src_objbank + offs];
                let curlayer = ((w0 >> 13) & 7) as usize;
                let numcols = 1usize << ((w0 >> 11) & 3);
                if (!sort || layer == curlayer) && !(curlayer == 7 && skip_layer7) {
                    if dest_offs + 4 <= 0x400 {
                        for i in 0..4 {
                            self.spriteram_buffer[dest_offs + i] =
                                self.spriteram[src_objbank + offs + i];
                        }
                    }
                    dest_offs += 4 * numcols;
                    if dest_offs >= amount || dest_offs >= 0x400 {
                        return;
                    }
                }
                offs += 4 * numcols;
            }
            if layer == 6 && skip_layer7 {
                return;
            }
            if !sort {
                return;
            }
        }
    }

    // ---- Per-scanline renderer ----

    /// Renders visible scanline `sy` (`VIS_MIN_Y..=VIS_MAX_Y`, i.e. `8..=247`)
    /// directly into `self.framebuffer`.
    pub fn render_scanline(&mut self, sy: usize, scanlines: bool) {
        if !(VIS_MIN_Y..=VIS_MAX_Y).contains(&sy) {
            return;
        }
        let py = sy - VIS_MIN_Y;
        let row_out = &mut self.framebuffer[py * SCREEN_W * 4..(py + 1) * SCREEN_W * 4];

        // Clear line with palette entry 0 and priority 0.
        let bg0 = self.palette_rgba[0];
        for px_chunk in row_out.chunks_exact_mut(4) {
            px_chunk.copy_from_slice(&bg0);
        }
        self.line_prio.fill(0);

        let pal_hi = (((self.videocontrol >> 7) & 0x180) as usize) << 4;

        // Draw playfields from bottom (PF3 = 2) to top (PF1 = 0).
        for laynum in [2usize, 1, 0] {
            let master = self.pf_master_control[laynum];
            if (master & 0x10) != 0 {
                continue; // layer disabled
            }
            let wide = (master & 0x04) != 0;
            let width_mask: usize = if wide { 1023 } else { 511 };
            let cols: usize = if wide { 128 } else { 64 };
            let vram_base: usize = ((master & 3) as usize) * 0x2000;
            let rowscroll_en = (master & 0x40) != 0;

            let scrolly = i32::from(self.pf_control[laynum][0]);
            let ty = ((sy as i32) + 128 + scrolly).rem_euclid(512) as usize;
            let scrollx = if rowscroll_en {
                let rs_base = (0xF400 + 0x400 * laynum) >> 1;
                i32::from(self.vram[(rs_base + ty) & 0x7FFF])
            } else {
                i32::from(self.pf_control[laynum][2])
            };
            let dx = 2 * (laynum as i32) - if wide { 256 } else { 0 };
            let tx_start = ((VIS_MIN_X as i32) - dx + scrollx).rem_euclid((width_mask + 1) as i32) as usize;

            let tile_row_base = (ty >> 3) * cols;
            let fine_y = ty & 7;
            let is_bottom = laynum == 2;

            // Walk tile runs across the 320px scanline to minimize per-pixel VRAM lookups.
            let mut px = 0usize;
            while px < SCREEN_W {
                let tx = (tx_start + px) & width_mask;
                let tile_col = tx >> 3;
                let fine_x0 = tx & 7;
                let run_len = (8 - fine_x0).min(SCREEN_W - px);

                let vram_idx = ((tile_row_base + tile_col) * 2 + vram_base) & 0x7FFE;
                let w0 = self.vram[vram_idx];
                let attrib = self.vram[vram_idx + 1];

                let code = (usize::from(w0) | ((usize::from(attrib) & 0x8000) << 1)) % self.num_tiles;
                let color_base = ((usize::from(attrib) & 0x7F) << 4) | pal_hi;
                let flipx = (attrib & 0x0200) != 0;
                let flipy = (attrib & 0x0400) != 0;
                let group = if (attrib & 0x100) != 0 {
                    2u8
                } else if (attrib & 0x80) != 0 {
                    1u8
                } else {
                    0u8
                };

                let src_y = if flipy { 7 - fine_y } else { fine_y };
                let tile_row_off = code * 32 + src_y * 4;

                for step in 0..run_len {
                    let fx = fine_x0 + step;
                    let src_x = if flipx { 7 - fx } else { fx };
                    let byte = self.tiles_4bpp[tile_row_off + (src_x >> 1)];
                    let pen = if (src_x & 1) == 0 { byte & 0x0F } else { byte >> 4 };

                    if pen == 0 && !is_bottom {
                        continue;
                    }
                    let dst_x = px + step;
                    let rgba = self.palette_rgba[(color_base + usize::from(pen)) & 0x1FFF];
                    let off4 = dst_x * 4;
                    row_out[off4..off4 + 4].copy_from_slice(&rgba);

                    // Front half (LAYER0) sets priority bit 0.
                    let front = match group {
                        2 => pen != 0,
                        1 => pen >= 8,
                        _ => false,
                    };
                    if front {
                        self.line_prio[dst_x] |= 1;
                    }
                }
                px += run_len;
            }
        }

        // Draw sprites if enabled (`videocontrol` bit 7 == 0).
        if (self.videocontrol & 0x80) == 0 {
            let pri_enabled = (self.videocontrol & 0x2000) != 0;
            let cmask: u16 = if pri_enabled { 0x7F } else { 0xFF };
            let chigh: u16 = if (self.videocontrol & 0x8000) != 0 { 0x100 } else { 0 };

            let mut offs = 0usize;
            while offs < 0x400 {
                let w0 = self.spriteram_buffer[offs];
                let code = self.spriteram_buffer[offs + 1];
                let w2 = self.spriteram_buffer[offs + 2];
                let w3 = self.spriteram_buffer[offs + 3];

                let numcols = 1usize << ((w0 >> 11) & 3);
                let numrows = 1usize << ((w0 >> 9) & 3);
                offs += 4 * numcols;

                let y_base = 384 - 16 - i32::from(w0 & 0x1FF);
                let min_sy = y_base - ((numrows as i32) - 1) * 16;
                let max_sy = y_base + 15;
                let sy_i = sy as i32;
                if sy_i < min_sy || sy_i > max_sy {
                    continue;
                }

                // Which row in 0..numrows does `sy` fall into?
                // Row `r` covers [y_base - r*16, y_base - r*16 + 15].
                let row = ((y_base + 15 - sy_i) / 16) as usize;
                if row >= numrows {
                    continue;
                }
                let tile_y = (sy_i - (y_base - (row as i32) * 16)) as usize;

                let color_base = usize::from((w2 & cmask) | chigh) << 4;
                let behind_front = !pri_enabled || ((w2 & 0x80) == 0);
                let flipx = (w2 & 0x0100) != 0;
                let flipy = (w2 & 0x0200) != 0;
                let src_y = if flipy { 15 - tile_y } else { tile_y };

                let mut x = (i32::from(w3 & 0x1FF) - 16) & 0x1FF;
                if flipx {
                    x += 16 * ((numcols as i32) - 1);
                }

                for col in 0..numcols {
                    let s_ptr = 8 * col + if flipy { row } else { numrows - 1 - row };
                    let sp_code = usize::from(code).wrapping_add(s_ptr) % self.num_sprites;
                    let row_off = sp_code * 128 + src_y * 8;

                    // Draw at both `x` and wrapped `x - 512` (MAME hardware X wrap).
                    for draw_sx in [x, x - 512] {
                        let px_start = draw_sx - (VIS_MIN_X as i32);
                        if px_start >= (SCREEN_W as i32) || px_start + 16 <= 0 {
                            continue;
                        }
                        let x0 = (-px_start).max(0) as usize;
                        let x1 = ((SCREEN_W as i32) - px_start).min(16) as usize;
                        for lx in x0..x1 {
                            let src_x = if flipx { 15 - lx } else { lx };
                            let byte = self.sprites_4bpp[row_off + (src_x >> 1)];
                            let pen = if (src_x & 1) == 0 { byte & 0x0F } else { byte >> 4 };
                            if pen == 0 {
                                continue;
                            }
                            let dst_x = (px_start + lx as i32) as usize;
                            let prio = self.line_prio[dst_x];
                            // MAME `prio_transpen`: bit 31 (`prio == 31`) always masks later sprites,
                            // and `behind_front` masks against front tile pixels (`prio & 1 != 0`).
                            if prio != 31 && !(behind_front && (prio & 1) != 0) {
                                let rgba =
                                    self.palette_rgba[(color_base + usize::from(pen)) & 0x1FFF];
                                let off4 = dst_x * 4;
                                row_out[off4..off4 + 4].copy_from_slice(&rgba);
                            }
                            self.line_prio[dst_x] = 31;
                        }
                    }

                    if flipx {
                        x -= 16;
                    } else {
                        x += 16;
                    }
                }
            }
        }

        // Optional CRT scanline darkening on odd visible lines.
        if scanlines && (py & 1) == 1 {
            for px_chunk in row_out.chunks_exact_mut(4) {
                px_chunk[0] = ((u16::from(px_chunk[0]) * 212) >> 8) as u8;
                px_chunk[1] = ((u16::from(px_chunk[1]) * 212) >> 8) as u8;
                px_chunk[2] = ((u16::from(px_chunk[2]) * 212) >> 8) as u8;
            }
        }
    }
}
