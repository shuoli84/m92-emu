//! Irem M92 ROM recognition, declarative manifest loader (`m92-manifest/v1`),
//! complete built-in 40-set M92 catalog, heuristic fallback, 4-plane GFX decoder,
//! `M92C1` prepared cartridge cache codec, and open-source standalone demo board.
//!
//! Loading priority inside [`prepare_from_reader_with_manifest`]:
//! 1. Direct self-describing `M92C1` binary cartridge (`.m92` or inside `.zip`).
//! 2. External manifest JSON (host-supplied) or embedded `m92-manifest.json` / `manifest.json`.
//! 3. Built-in 40-set Irem M92 catalog (CRC match first, then filename fallback for hacks/translations).
//! 4. Filename + V35 decryption heuristic fallback for unlisted M92 `.zip` archives.

use crate::decrypt::SoundDecryptKind;
#[cfg(feature = "rom-loader")]
use crate::manifest::{M92Manifest, ManifestRegion, sanitize_id_stem};
use crate::M92Core;
#[cfg(feature = "rom-loader")]
use std::collections::HashMap;
#[cfg(feature = "rom-loader")]
use std::io::{Read, Seek, SeekFrom};
use std::sync::Arc;

const CACHE_MAGIC: &[u8; 8] = b"M92C1\0\0\0";
const CACHE_VERSION_V1: u32 = 1;
const CACHE_VERSION_V2: u32 = 2;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct M92BoardConfig {
    pub banked: bool,
    pub vram_at_80000: bool,
    pub sprite_layout2: bool,
    pub sound_decrypt: SoundDecryptKind,
    pub default_dsw: u16,
}

impl Default for M92BoardConfig {
    fn default() -> Self {
        Self {
            banked: true,
            vram_at_80000: false,
            sprite_layout2: false,
            sound_decrypt: SoundDecryptKind::None,
            default_dsw: 0xFF9F,
        }
    }
}

/// Data-driven title-screen thumbnail capture schedule (used by host frontends at mount time).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PreviewHint {
    /// Optional post-test frame at which to pulse `SYS_COIN1` for 8 frames (skips long intro
    /// cutscenes on games like *Hook* straight to the title logo).
    pub coin_post_test_frame: Option<u32>,
    /// Post-test frame at which to begin richness sampling.
    pub sample_from_post_test: u32,
    /// Post-test frame after which sampling may stop early if richness >= 48_000 (`0` = disabled).
    pub early_stop_post_test: u32,
    /// Maximum total preview frames to execute.
    pub max_frames: u32,
    /// Sampling interval in frames.
    pub sample_step: u32,
}

impl PreviewHint {
    pub const DEFAULT: Self = Self {
        coin_post_test_frame: None,
        sample_from_post_test: 540,
        early_stop_post_test: 780,
        max_frames: 1320,
        sample_step: 30,
    };
}

impl Default for PreviewHint {
    fn default() -> Self {
        Self::DEFAULT
    }
}

#[derive(Clone)]
pub struct PreparedM92Cartridge {
    pub config: M92BoardConfig,
    /// Optional custom 256-byte V35 sound CPU opcode decryption table (overrides `config.sound_decrypt`).
    pub custom_sound_decrypt: Option<Arc<[u8; 256]>>,
    /// Data-driven preview capture schedule carried from catalog or `manifest.json`.
    pub preview_hint: PreviewHint,
    pub rom_hash: u64,
    pub default_id: String,
    pub default_name: String,
    pub default_label: String,
    pub default_desc: String,
    pub main_rom: Arc<[u8]>,
    pub sound_rom: Arc<[u8]>,
    pub tiles_4bpp: Arc<[u8]>,
    pub sprites_4bpp: Arc<[u8]>,
    pub samples_rom: Arc<[u8]>,
}

impl PreparedM92Cartridge {
    pub fn into_core(self) -> M92Core {
        M92Core::new(self)
    }

    /// Decodes a binary `M92C1` prepared cartridge (supports both v1 and v2 formats).
    pub fn decode(data: &[u8]) -> Result<Self, String> {
        let mut cur = 0usize;
        let read_exact = |cur: &mut usize, n: usize| -> Result<&[u8], String> {
            if *cur + n > data.len() {
                return Err("M92C1 缓存数据截断".into());
            }
            let slice = &data[*cur..*cur + n];
            *cur += n;
            Ok(slice)
        };

        let magic = read_exact(&mut cur, 8)?;
        if magic != CACHE_MAGIC {
            return Err("无效的 M92C1 缓存头".into());
        }
        let ver = u32::from_le_bytes(read_exact(&mut cur, 4)?.try_into().unwrap());
        if ver != CACHE_VERSION_V1 && ver != CACHE_VERSION_V2 {
            return Err(format!("不支持的 M92C1 版本: {ver}"));
        }
        let flags = read_exact(&mut cur, 1)?[0];
        let decrypt = SoundDecryptKind::from_u8(read_exact(&mut cur, 1)?[0]);
        let default_dsw = u16::from_le_bytes(read_exact(&mut cur, 2)?.try_into().unwrap());
        let rom_hash = u64::from_le_bytes(read_exact(&mut cur, 8)?.try_into().unwrap());

        let read_str = |cur: &mut usize| -> Result<String, String> {
            let len = u32::from_le_bytes(read_exact(cur, 4)?.try_into().unwrap()) as usize;
            let bytes = read_exact(cur, len)?;
            Ok(String::from_utf8_lossy(bytes).into_owned())
        };
        let default_id = read_str(&mut cur)?;
        let default_name = read_str(&mut cur)?;
        let default_label = read_str(&mut cur)?;
        let default_desc = read_str(&mut cur)?;

        let read_sec = |cur: &mut usize| -> Result<Arc<[u8]>, String> {
            let len = u32::from_le_bytes(read_exact(cur, 4)?.try_into().unwrap()) as usize;
            let bytes = read_exact(cur, len)?;
            Ok(Arc::from(bytes))
        };
        let main_rom = read_sec(&mut cur)?;
        let sound_rom = read_sec(&mut cur)?;
        let tiles_4bpp = read_sec(&mut cur)?;
        let sprites_4bpp = read_sec(&mut cur)?;
        let samples_rom = read_sec(&mut cur)?;

        let mut custom_sound_decrypt = None;
        let mut preview_hint = PreviewHint::DEFAULT;
        if ver >= CACHE_VERSION_V2 && cur < data.len() {
            let has_custom = read_exact(&mut cur, 1)?[0] != 0;
            if has_custom {
                let tbl_bytes = read_exact(&mut cur, 256)?;
                let mut arr = [0u8; 256];
                arr.copy_from_slice(tbl_bytes);
                custom_sound_decrypt = Some(Arc::new(arr));
            }
            if cur + 20 <= data.len() {
                let coin_raw = u32::from_le_bytes(read_exact(&mut cur, 4)?.try_into().unwrap());
                let sample_from = u32::from_le_bytes(read_exact(&mut cur, 4)?.try_into().unwrap());
                let early_stop = u32::from_le_bytes(read_exact(&mut cur, 4)?.try_into().unwrap());
                let max_frames = u32::from_le_bytes(read_exact(&mut cur, 4)?.try_into().unwrap());
                let sample_step = u32::from_le_bytes(read_exact(&mut cur, 4)?.try_into().unwrap());
                preview_hint = PreviewHint {
                    coin_post_test_frame: (coin_raw != u32::MAX).then_some(coin_raw),
                    sample_from_post_test: sample_from,
                    early_stop_post_test: early_stop,
                    max_frames: max_frames.max(60),
                    sample_step: sample_step.max(1),
                };
            }
        }

        Ok(Self {
            config: M92BoardConfig {
                banked: (flags & 1) != 0,
                vram_at_80000: (flags & 2) != 0,
                sprite_layout2: (flags & 4) != 0,
                sound_decrypt: decrypt,
                default_dsw,
            },
            custom_sound_decrypt,
            preview_hint,
            rom_hash,
            default_id,
            default_name,
            default_label,
            default_desc,
            main_rom,
            sound_rom,
            tiles_4bpp,
            sprites_4bpp,
            samples_rom,
        })
    }

    pub fn config_flags_byte(&self) -> u8 {
        u8::from(self.config.banked)
            | (u8::from(self.config.vram_at_80000) << 1)
            | (u8::from(self.config.sprite_layout2) << 2)
    }

    /// Writes the trailing v2 metadata block (custom V35 decrypt table + preview hint).
    pub fn encode_v2_trailer(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(280);
        if let Some(ref tbl) = self.custom_sound_decrypt {
            out.push(1);
            out.extend_from_slice(tbl.as_ref());
        } else {
            out.push(0);
        }
        let coin_raw = self.preview_hint.coin_post_test_frame.unwrap_or(u32::MAX);
        out.extend_from_slice(&coin_raw.to_le_bytes());
        out.extend_from_slice(&self.preview_hint.sample_from_post_test.to_le_bytes());
        out.extend_from_slice(&self.preview_hint.early_stop_post_test.to_le_bytes());
        out.extend_from_slice(&self.preview_hint.max_frames.to_le_bytes());
        out.extend_from_slice(&self.preview_hint.sample_step.to_le_bytes());
        out
    }

    /// Serializes this cartridge into the self-describing binary `M92C1` v2 format (`.m92`).
    pub fn encode(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(
            512 + self.main_rom.len()
                + self.sound_rom.len()
                + self.tiles_4bpp.len()
                + self.sprites_4bpp.len()
                + self.samples_rom.len(),
        );
        out.extend_from_slice(CACHE_MAGIC);
        out.extend_from_slice(&CACHE_VERSION_V2.to_le_bytes());
        out.push(self.config_flags_byte());
        out.push(self.config.sound_decrypt as u8);
        out.extend_from_slice(&self.config.default_dsw.to_le_bytes());
        out.extend_from_slice(&self.rom_hash.to_le_bytes());
        for s in [
            self.default_id.as_str(),
            self.default_name.as_str(),
            self.default_label.as_str(),
            self.default_desc.as_str(),
        ] {
            out.extend_from_slice(&(s.len() as u32).to_le_bytes());
            out.extend_from_slice(s.as_bytes());
        }
        for sec in [
            &*self.main_rom,
            &*self.sound_rom,
            &*self.tiles_4bpp,
            &*self.sprites_4bpp,
            &*self.samples_rom,
        ] {
            out.extend_from_slice(&(sec.len() as u32).to_le_bytes());
            out.extend_from_slice(sec);
        }
        out.extend_from_slice(&self.encode_v2_trailer());
        out
    }
}

#[cfg(feature = "rom-loader")]
pub(crate) struct RomChunkSpec {
    pub crc: u32,
    pub names: &'static [&'static str],
    pub offset: usize,
    pub interleave_odd: Option<bool>, // None = flat, Some(false) = even bytes, Some(true) = odd bytes
}

#[cfg(feature = "rom-loader")]
pub(crate) struct M92GameSpec {
    #[allow(dead_code)]
    pub short_name: &'static str,
    pub theme_id: &'static str,
    pub display_name: &'static str,
    pub label: &'static str,
    pub description: &'static str,
    pub config: M92BoardConfig,
    pub preview_hint: PreviewHint,
    pub main_size: usize,
    pub sound_size: usize,
    pub gfx1_size: usize,
    pub gfx2_size: usize,
    pub samples_size: usize,
    pub main_chunks: &'static [RomChunkSpec],
    pub sound_chunks: &'static [RomChunkSpec],
    pub gfx1_chunks: &'static [RomChunkSpec],
    pub gfx2_chunks: &'static [RomChunkSpec],
    pub sample_chunks: &'static [RomChunkSpec],
}

#[cfg(feature = "rom-loader")]
fn load_region(
    by_crc: &HashMap<u32, Vec<u8>>,
    by_name: &HashMap<String, Vec<u8>>,
    total_size: usize,
    specs: &[RomChunkSpec],
    region_label: &str,
) -> Result<Vec<u8>, String> {
    let mut buf = vec![0u8; total_size];
    for spec in specs {
        let found = by_crc
            .get(&spec.crc)
            .or_else(|| spec.names.iter().find_map(|&n| by_name.get(n)));
        let Some(bytes) = found else {
            return Err(format!(
                "缺少 M92 {region_label} ROM 分片 (CRC {:08x} / {})",
                spec.crc,
                spec.names.first().copied().unwrap_or("unknown")
            ));
        };
        copy_chunk_into(&mut buf, bytes, spec.offset, spec.interleave_odd, 0, None);
    }
    Ok(buf)
}

#[cfg(feature = "rom-loader")]
fn load_manifest_region(
    by_crc: &HashMap<u32, Vec<u8>>,
    by_name: &HashMap<String, Vec<u8>>,
    region: &ManifestRegion,
    region_label: &str,
) -> Result<Vec<u8>, String> {
    let mut buf = vec![0u8; region.size];
    for chunk in &region.chunks {
        let found = chunk
            .crc
            .and_then(|c| by_crc.get(&c))
            .or_else(|| chunk.names.iter().find_map(|n| by_name.get(n)));
        let Some(bytes) = found else {
            return Err(format!(
                "manifest 缺少 M92 {region_label} ROM 分片 ({})",
                chunk
                    .names
                    .first()
                    .map(String::as_str)
                    .unwrap_or("crc-only")
            ));
        };
        copy_chunk_into(
            &mut buf,
            bytes,
            chunk.offset,
            chunk.interleave_odd,
            chunk.src_offset,
            chunk.length,
        );
    }
    Ok(buf)
}

#[cfg(feature = "rom-loader")]
fn copy_chunk_into(
    buf: &mut [u8],
    bytes: &[u8],
    offset: usize,
    interleave_odd: Option<bool>,
    src_offset: usize,
    length: Option<usize>,
) {
    if src_offset >= bytes.len() {
        return;
    }
    let slice = match length {
        Some(len) => &bytes[src_offset..(src_offset + len).min(bytes.len())],
        None => &bytes[src_offset..],
    };
    match interleave_odd {
        None => {
            if offset < buf.len() {
                let end = (offset + slice.len()).min(buf.len());
                buf[offset..end].copy_from_slice(&slice[..end - offset]);
            }
        }
        Some(is_odd) => {
            // Accept both even base (0x00000) and MAME-style odd base (0x00001) with interleave=odd.
            let base = (offset & !1) + usize::from(is_odd);
            for (i, &b) in slice.iter().enumerate() {
                let pos = base + i * 2;
                if pos < buf.len() {
                    buf[pos] = b;
                }
            }
        }
    }
}

/// Lookup table expanding an 8-bit bitplane byte into 8 packed 4-bit nibbles (u32 LE),
/// where pixel `0` (MSB bit 7) sits in nibble 0 (byte 0 low nibble), pixel `1` (bit 6) in
/// byte 0 high nibble, ..., pixel `7` (LSB bit 0) in byte 3 high nibble.
const fn build_plane_expand_table() -> [u32; 256] {
    let mut table = [0u32; 256];
    let mut b = 0usize;
    while b < 256 {
        let mut packed = 0u32;
        let mut px = 0usize;
        while px < 8 {
            let bit = ((b >> (7 - px)) & 1) as u32;
            packed |= bit << (px * 4);
            px += 1;
        }
        table[b] = packed;
        b += 1;
    }
    table
}

static PLANE_EXPAND: [u32; 256] = build_plane_expand_table();

/// Decodes 4-plane 8×8 M92 tile ROM (`RGN_FRAC(3,4), RGN_FRAC(2,4), RGN_FRAC(1,4), RGN_FRAC(0,4)`)
/// into packed linear 4bpp (2 pixels per byte: low nibble = even x, high nibble = odd x).
pub fn decode_tiles_4bpp(raw: &[u8]) -> Vec<u8> {
    let plane_size = raw.len() / 4;
    let num_tiles = plane_size / 8;
    let p0 = &raw[0..plane_size];
    let p1 = &raw[plane_size..plane_size * 2];
    let p2 = &raw[plane_size * 2..plane_size * 3];
    let p3 = &raw[plane_size * 3..plane_size * 4];

    let mut out = vec![0u8; num_tiles * 32];
    for t in 0..num_tiles {
        let src_base = t * 8;
        let dst_base = t * 32;
        for y in 0..8usize {
            let off = src_base + y;
            let packed = PLANE_EXPAND[p0[off] as usize]
                | (PLANE_EXPAND[p1[off] as usize] << 1)
                | (PLANE_EXPAND[p2[off] as usize] << 2)
                | (PLANE_EXPAND[p3[off] as usize] << 3);
            let row_off = dst_base + y * 4;
            out[row_off..row_off + 4].copy_from_slice(&packed.to_le_bytes());
        }
    }
    out
}

/// Decodes 4-plane 16×16 M92 sprite ROM into packed linear 4bpp (128 bytes per sprite).
pub fn decode_sprites_4bpp(raw: &[u8], layout2: bool) -> Vec<u8> {
    let plane_size = raw.len() / 4;
    let num_sprites = plane_size / 32;
    let p0 = &raw[0..plane_size];
    let p1 = &raw[plane_size..plane_size * 2];
    let p2 = &raw[plane_size * 2..plane_size * 3];
    let p3 = &raw[plane_size * 3..plane_size * 4];

    let mut out = vec![0u8; num_sprites * 128];
    for s in 0..num_sprites {
        let src_base = s * 32;
        let dst_base = s * 128;
        for y in 0..16usize {
            let (off_l, off_r) = if layout2 {
                (src_base + y * 2, src_base + y * 2 + 1)
            } else {
                (src_base + y, src_base + 16 + y)
            };
            let row_off = dst_base + y * 8;
            let packed_l = PLANE_EXPAND[p0[off_l] as usize]
                | (PLANE_EXPAND[p1[off_l] as usize] << 1)
                | (PLANE_EXPAND[p2[off_l] as usize] << 2)
                | (PLANE_EXPAND[p3[off_l] as usize] << 3);
            out[row_off..row_off + 4].copy_from_slice(&packed_l.to_le_bytes());

            let packed_r = PLANE_EXPAND[p0[off_r] as usize]
                | (PLANE_EXPAND[p1[off_r] as usize] << 1)
                | (PLANE_EXPAND[p2[off_r] as usize] << 2)
                | (PLANE_EXPAND[p3[off_r] as usize] << 3);
            out[row_off + 4..row_off + 8].copy_from_slice(&packed_r.to_le_bytes());
        }
    }
    out
}

#[cfg(feature = "rom-loader")]
fn fnv1a_64(slices: &[&[u8]]) -> u64 {
    let mut h = 0xCBF2_9CE4_8422_2325u64;
    for s in slices {
        for &b in s.iter().step_by(16) {
            h ^= u64::from(b);
            h = h.wrapping_mul(0x0100_0000_01B3);
        }
    }
    h
}

/// Reads an Irem M92 `.zip` ROM or self-describing `.m92` (`M92C1`) cartridge from any `Read + Seek` stream.
#[cfg(feature = "rom-loader")]
pub fn prepare_from_reader<R: Read + Seek>(
    reader: R,
    filename: &str,
) -> Result<PreparedM92Cartridge, String> {
    prepare_from_reader_with_manifest(reader, filename, None)
}

/// Reads an Irem M92 `.zip` or `.m92` cartridge with an optional host-supplied `m92-manifest/v1` JSON string.
///
/// Allows dynamic distribution of new games, regional sets, translations, or hacks without
/// recompiling the emulator binary.
#[cfg(feature = "rom-loader")]
pub fn prepare_from_reader_with_manifest<R: Read + Seek>(
    mut reader: R,
    filename: &str,
    external_manifest_json: Option<&str>,
) -> Result<PreparedM92Cartridge, String> {
    // Layer 1: Direct self-describing `M92C1` binary cartridge (`.m92`).
    let mut magic = [0u8; 8];
    let head_ok = reader.read_exact(&mut magic).is_ok();
    reader
        .seek(SeekFrom::Start(0))
        .map_err(|e| format!("无法重置文件流位置: {e}"))?;
    if head_ok && &magic == CACHE_MAGIC {
        let mut all = Vec::new();
        reader
            .read_to_end(&mut all)
            .map_err(|e| format!("读取 M92C1 卡带文件失败: {e}"))?;
        return PreparedM92Cartridge::decode(&all);
    }

    let mut archive =
        zip::ZipArchive::new(reader).map_err(|e| format!("无法解析 ZIP / M92C1 归档: {e}"))?;
    let mut by_crc: HashMap<u32, Vec<u8>> = HashMap::new();
    let mut by_name: HashMap<String, Vec<u8>> = HashMap::new();
    let mut embedded_manifest: Option<String> = None;
    let mut embedded_m92c1: Option<Vec<u8>> = None;

    for idx in 0..archive.len() {
        let mut entry = archive
            .by_index(idx)
            .map_err(|e| format!("读取 ZIP 条目失败: {e}"))?;
        if entry.is_dir() || entry.size() > 24 * 1024 * 1024 {
            continue;
        }
        let base_name = entry
            .name()
            .rsplit('/')
            .next()
            .unwrap_or(entry.name())
            .to_ascii_lowercase();
        let mut buf = Vec::with_capacity(entry.size() as usize);
        entry
            .read_to_end(&mut buf)
            .map_err(|e| format!("解压 ZIP 条目失败: {e}"))?;

        if (base_name.ends_with(".m92") || base_name.ends_with(".m92c1"))
            && buf.starts_with(CACHE_MAGIC)
        {
            embedded_m92c1 = Some(buf);
            continue;
        }
        if matches!(base_name.as_str(), "m92-manifest.json" | "manifest.json") {
            if let Ok(text) = String::from_utf8(buf) {
                embedded_manifest = Some(text);
                continue;
            }
            continue;
        }

        let crc = crc32fast::hash(&buf);
        by_crc.entry(crc).or_insert_with(|| buf.clone());
        by_name.insert(base_name, buf);
    }

    // Layer 1b: Embedded `.m92` (`M92C1`) inside ZIP.
    if let Some(raw_m92) = embedded_m92c1 {
        return PreparedM92Cartridge::decode(&raw_m92);
    }

    // Layer 2: External or embedded declarative `m92-manifest/v1` JSON.
    if let Some(json) = external_manifest_json.or(embedded_manifest.as_deref()) {
        let manifest = M92Manifest::parse(json, filename)?;
        return assemble_from_manifest(&manifest, &by_crc, &by_name);
    }

    // Layer 3: Built-in 40-set Irem M92 catalog (CRC match first, then filename fallback for hacks/translations).
    if let Some(spec) = match_builtin_catalog(&by_crc, &by_name) {
        let main_rom = load_region(&by_crc, &by_name, spec.main_size, spec.main_chunks, "maincpu")?;
        let sound_rom = load_region(&by_crc, &by_name, spec.sound_size, spec.sound_chunks, "soundcpu")?;
        let gfx1_raw = load_region(&by_crc, &by_name, spec.gfx1_size, spec.gfx1_chunks, "gfx1")?;
        let gfx2_raw = load_region(&by_crc, &by_name, spec.gfx2_size, spec.gfx2_chunks, "gfx2")?;
        let samples_rom = if spec.sample_chunks.is_empty() {
            vec![0u8; spec.samples_size]
        } else {
            load_region(&by_crc, &by_name, spec.samples_size, spec.sample_chunks, "irem")?
        };
        let tiles_4bpp = decode_tiles_4bpp(&gfx1_raw);
        let sprites_4bpp = decode_sprites_4bpp(&gfx2_raw, spec.config.sprite_layout2);
        let rom_hash = fnv1a_64(&[&main_rom, &sound_rom, &samples_rom]);

        return Ok(PreparedM92Cartridge {
            config: spec.config,
            custom_sound_decrypt: None,
            preview_hint: spec.preview_hint,
            rom_hash,
            default_id: spec.theme_id.to_owned(),
            default_name: spec.display_name.to_owned(),
            default_label: spec.label.to_owned(),
            default_desc: spec.description.to_owned(),
            main_rom: Arc::from(main_rom),
            sound_rom: Arc::from(sound_rom),
            tiles_4bpp: Arc::from(tiles_4bpp),
            sprites_4bpp: Arc::from(sprites_4bpp),
            samples_rom: Arc::from(samples_rom),
        });
    }

    // Layer 4: Heuristic filename + V35 decryption auto-loader for unlisted M92 `.zip` ROMs.
    if let Some(cart) = try_heuristic_m92_zip(&by_name, filename) {
        return Ok(cart);
    }

    Err(
        "未能识别为 Irem M92 街机 ROM：内置 40 套原版表与启发式规则均未匹配；可在 ZIP 中附带 m92-manifest.json 或直接挂载 .m92 卡带文件"
            .into(),
    )
}

#[cfg(feature = "rom-loader")]
fn assemble_from_manifest(
    manifest: &M92Manifest,
    by_crc: &HashMap<u32, Vec<u8>>,
    by_name: &HashMap<String, Vec<u8>>,
) -> Result<PreparedM92Cartridge, String> {
    let main_rom = load_manifest_region(by_crc, by_name, &manifest.main, "main")?;
    let sound_rom = load_manifest_region(by_crc, by_name, &manifest.sound, "sound")?;
    let gfx1_raw = load_manifest_region(by_crc, by_name, &manifest.tiles, "tiles")?;
    let gfx2_raw = load_manifest_region(by_crc, by_name, &manifest.sprites, "sprites")?;
    let samples_rom = if manifest.samples.chunks.is_empty() {
        vec![0u8; manifest.samples.size]
    } else {
        load_manifest_region(by_crc, by_name, &manifest.samples, "samples")?
    };

    let mut config = manifest.config;
    if manifest.sound_decrypt_auto && manifest.custom_sound_decrypt.is_none() {
        config.sound_decrypt = SoundDecryptKind::guess_for_rom(&sound_rom);
    }

    let tiles_4bpp = decode_tiles_4bpp(&gfx1_raw);
    let sprites_4bpp = decode_sprites_4bpp(&gfx2_raw, config.sprite_layout2);
    let rom_hash = fnv1a_64(&[&main_rom, &sound_rom, &samples_rom]);

    Ok(PreparedM92Cartridge {
        config,
        custom_sound_decrypt: manifest.custom_sound_decrypt.clone(),
        preview_hint: manifest.preview_hint,
        rom_hash,
        default_id: manifest.id.clone(),
        default_name: manifest.name.clone(),
        default_label: manifest.label.clone(),
        default_desc: manifest.description.clone(),
        main_rom: Arc::from(main_rom),
        sound_rom: Arc::from(sound_rom),
        tiles_4bpp: Arc::from(tiles_4bpp),
        sprites_4bpp: Arc::from(sprites_4bpp),
        samples_rom: Arc::from(samples_rom),
    })
}

#[cfg(feature = "rom-loader")]
fn match_builtin_catalog(
    by_crc: &HashMap<u32, Vec<u8>>,
    by_name: &HashMap<String, Vec<u8>>,
) -> Option<&'static M92GameSpec> {
    // Pass 1: CRC match (exact hardware dump).
    let mut best_spec: Option<&'static M92GameSpec> = None;
    let mut best_hits = 0usize;
    for spec in crate::catalog::M92_GAMES {
        let hits = spec
            .main_chunks
            .iter()
            .chain(spec.sound_chunks)
            .chain(spec.gfx1_chunks)
            .chain(spec.gfx2_chunks)
            .filter(|c| by_crc.contains_key(&c.crc))
            .count();
        if hits > best_hits {
            best_hits = hits;
            best_spec = Some(spec);
        }
    }
    if best_hits >= 4 {
        return best_spec;
    }

    // Pass 2: Filename fallback (supports translated/hacked ROMs that preserve MAME chip names).
    let mut best_name_spec: Option<&'static M92GameSpec> = None;
    let mut best_name_hits = 0usize;
    for spec in crate::catalog::M92_GAMES {
        let hits = spec
            .main_chunks
            .iter()
            .chain(spec.sound_chunks)
            .chain(spec.gfx1_chunks)
            .chain(spec.gfx2_chunks)
            .filter(|c| c.names.iter().any(|&n| by_name.contains_key(n)))
            .count();
        if hits > best_name_hits {
            best_name_hits = hits;
            best_name_spec = Some(spec);
        }
    }
    if best_name_hits >= 6 {
        return best_name_spec;
    }
    None
}

/// Heuristic fallback for completely unlisted M92 ROM zips following standard Irem chip naming:
/// `*-h0*`/`*-l0*`/`*-h1*`/`*-l1*` (main), `*-sh0*`/`*-sl0*` (sound), `*-c0..c3*` (tiles),
/// `*-000..030*` (sprites), `*-da*` (GA20 samples).
#[cfg(feature = "rom-loader")]
fn try_heuristic_m92_zip(
    by_name: &HashMap<String, Vec<u8>>,
    filename: &str,
) -> Option<PreparedM92Cartridge> {
    let find_token = |tokens: &[&str], exclude: &[&str]| -> Option<&Vec<u8>> {
        by_name.iter().find_map(|(name, data)| {
            let ok = tokens.iter().any(|t| name.contains(t));
            let bad = exclude.iter().any(|e| name.contains(e));
            (ok && !bad).then_some(data)
        })
    };

    let h0 = find_token(&["-h0", "_h0"], &["sh0"])?;
    let l0 = find_token(&["-l0", "_l0"], &["sl0"])?;
    let sh0 = find_token(&["-sh0", "_sh0", "sh0."], &[])?;
    let sl0 = find_token(&["-sl0", "_sl0", "sl0."], &[])?;

    let c0 = find_token(&["-c0", "_c0"], &[])?;
    let c1 = find_token(&["-c1", "_c1"], &[])?;
    let c2 = find_token(&["-c2", "_c2"], &[])?;
    let c3 = find_token(&["-c3", "_c3"], &[])?;

    let s0 = find_token(&["-000", "_000"], &[])?;
    let s1 = find_token(&["-010", "_010"], &[])?;
    let s2 = find_token(&["-020", "_020"], &[])?;
    let s3 = find_token(&["-030", "_030"], &[])?;

    let h1 = find_token(&["-h1", "_h1"], &["sh1"]);
    let l1 = find_token(&["-l1", "_l1"], &["sl1"]);
    let da = find_token(&["-da", "_da"], &[]);

    let mut main_rom = vec![0u8; 0x10_0000];
    copy_chunk_into(&mut main_rom, h0, 0x00_0000, Some(true), 0, None);
    copy_chunk_into(&mut main_rom, l0, 0x00_0000, Some(false), 0, None);
    let second_base = if h0.len() <= 0x2_0000 { 0x4_0000 } else { 0x8_0000 };
    if let (Some(h1), Some(l1)) = (h1, l1) {
        copy_chunk_into(&mut main_rom, h1, second_base, Some(true), 0, None);
        copy_chunk_into(&mut main_rom, l1, second_base, Some(false), 0, None);
    }

    let mut sound_rom = vec![0u8; 0x2_0000];
    copy_chunk_into(&mut sound_rom, sh0, 0, Some(true), 0, None);
    copy_chunk_into(&mut sound_rom, sl0, 0, Some(false), 0, None);

    let tile_plane = c0.len().max(c1.len()).max(c2.len()).max(c3.len());
    let mut gfx1_raw = vec![0u8; tile_plane * 4];
    for (i, p) in [c0, c1, c2, c3].iter().enumerate() {
        copy_chunk_into(&mut gfx1_raw, p, i * tile_plane, None, 0, None);
    }

    let spr_plane = s0.len().max(s1.len()).max(s2.len()).max(s3.len());
    let mut gfx2_raw = vec![0u8; spr_plane * 4];
    for (i, p) in [s0, s1, s2, s3].iter().enumerate() {
        copy_chunk_into(&mut gfx2_raw, p, i * spr_plane, None, 0, None);
    }

    let samples_rom = da.cloned().unwrap_or_else(|| vec![0u8; 0x2_0000]);
    let banked = h1.is_some_and(|b| b.len() >= 0x4_0000) && second_base == 0x8_0000;
    let sound_decrypt = SoundDecryptKind::guess_for_rom(&sound_rom);

    let tiles_4bpp = decode_tiles_4bpp(&gfx1_raw);
    let sprites_4bpp = decode_sprites_4bpp(&gfx2_raw, false);
    let rom_hash = fnv1a_64(&[&main_rom, &sound_rom, &samples_rom]);
    let stem = sanitize_id_stem(filename);

    Some(PreparedM92Cartridge {
        config: M92BoardConfig {
            banked,
            vram_at_80000: false,
            sprite_layout2: false,
            sound_decrypt,
            default_dsw: 0xFFFF,
        },
        custom_sound_decrypt: None,
        preview_hint: PreviewHint::DEFAULT,
        rom_hash,
        default_id: format!("m92-{stem}"),
        default_name: format!("街机 · {stem}"),
        default_label: stem.to_ascii_uppercase(),
        default_desc: format!("Irem M92 街机游戏（{stem}，由启发式识别自动加载）"),
        main_rom: Arc::from(main_rom),
        sound_rom: Arc::from(sound_rom),
        tiles_4bpp: Arc::from(tiles_4bpp),
        sprites_4bpp: Arc::from(sprites_4bpp),
        samples_rom: Arc::from(samples_rom),
    })
}

/// Builds a tiny 100% open-source standalone demo board for `m92-arcade`
/// when launched directly without a mounted commercial ROM.
pub fn build_demo_cartridge() -> PreparedM92Cartridge {
    let mut main_rom = vec![0x90u8; 0x8_0000];
    // Reset vector at 0x7FFF0 -> JMP FAR 0000:0100
    main_rom[0x7FFF0..0x7FFF5].copy_from_slice(&[0xEA, 0x00, 0x01, 0x00, 0x00]);

    let mut code: Vec<u8> = Vec::new();
    // CLI; MOV SP, 0x1000; MOV AX, 0xE000; MOV SS, AX
    code.extend_from_slice(&[0xFA, 0xBC, 0x00, 0x10, 0xB8, 0x00, 0xE0, 0x8E, 0xD0]);
    // Enable direct palette access: ES = 0xF900, MOV WORD ES:[0x02], 0x0003
    code.extend_from_slice(&[0xB8, 0x00, 0xF9, 0x8E, 0xC0, 0x26, 0xC7, 0x06, 0x02, 0x00, 0x03, 0x00]);
    // Write 16 vivid RGB555 colors to palette RAM at ES = 0xF880
    code.extend_from_slice(&[0xB8, 0x80, 0xF8, 0x8E, 0xC0]);
    let demo_pal: [u16; 16] = [
        0x1422, 0x2084, 0x3508, 0x4E10, 0x6739, 0x03FF, 0x02DF, 0x015F,
        0x7E08, 0x7EC0, 0x03E0, 0x03EE, 0x7C1F, 0x4210, 0x6B5A, 0x7FFF,
    ];
    for (i, &c) in demo_pal.iter().enumerate() {
        let [lo, hi] = c.to_le_bytes();
        code.extend_from_slice(&[0x26, 0xC7, 0x06, (i * 2) as u8, 0x00, lo, hi]);
    }
    // Fill VRAM (ES = 0xD000, 4096 tiles = 64x64) with alternating tiles 1 and 2
    code.extend_from_slice(&[
        0xB8, 0x00, 0xD0, // MOV AX, 0xD000
        0x8E, 0xC0,       // MOV ES, AX
        0x31, 0xFF,       // XOR DI, DI
        0xB9, 0x00, 0x10, // MOV CX, 4096
    ]);
    let fill_loop = code.len();
    code.extend_from_slice(&[
        0x89, 0xC8,       // MOV AX, CX
        0x25, 0x01, 0x00, // AND AX, 1
        0x40,             // INC AX (tile 1 or 2)
        0xAB,             // STOSW (tile code)
        0x31, 0xC0,       // XOR AX, AX
        0xAB,             // STOSW (attrib = pal 0)
    ]);
    let rel = (fill_loop as isize - (code.len() as isize + 2)) as i8;
    code.extend_from_slice(&[0xE2, rel as u8]); // LOOP fill_loop

    // Master control: PF1 off (0x10), PF2 off (0x10), PF3 on at base 0 (0x00)
    code.extend_from_slice(&[
        0xB8, 0x10, 0x00, 0xE7, 0x98, // OUT 0x98, AX (PF1 off)
        0xE7, 0x9A,                   // OUT 0x9A, AX (PF2 off)
        0x31, 0xC0, 0xE7, 0x9C,       // OUT 0x9C, AX (PF3 on, base 0)
        0x31, 0xDB,                   // XOR BX, BX (scroll counter)
    ]);
    let main_loop = code.len();
    code.extend_from_slice(&[
        0x89, 0xD8,       // MOV AX, BX
        0xE7, 0x94,       // OUT 0x94, AX (PF3 scroll X)
        0xD1, 0xE8,       // SHR AX, 1
        0xE7, 0x90,       // OUT 0x90, AX (PF3 scroll Y)
        0x43,             // INC BX
        0xB9, 0x00, 0x60, // MOV CX, 0x6000 (delay)
        0xE2, 0xFE,       // LOOP $
    ]);
    let back = (main_loop as isize - (code.len() as isize + 2)) as i8;
    code.extend_from_slice(&[0xEB, back as u8]); // JMP main_loop

    main_rom[0x0100..0x0100 + code.len()].copy_from_slice(&code);

    // 4 simple geometric 8x8 tiles (packed 4bpp)
    let mut tiles_4bpp = vec![0u8; 4 * 32];
    for t in 1..4usize {
        for y in 0..8usize {
            for pair in 0..4usize {
                let p_e = ((y + pair * 2 + t * 3) & 0x0F) as u8;
                let p_o = ((y + pair * 2 + 1 + t * 3) & 0x0F) as u8;
                tiles_4bpp[t * 32 + y * 4 + pair] = p_e | (p_o << 4);
            }
        }
    }
    let sprites_4bpp = vec![0u8; 128];
    let sound_rom = vec![0xF4u8; 0x2_0000];
    let samples_rom = vec![0u8; 0x100];

    PreparedM92Cartridge {
        config: M92BoardConfig {
            banked: false,
            vram_at_80000: false,
            sprite_layout2: false,
            sound_decrypt: SoundDecryptKind::None,
            default_dsw: 0xFF9F,
        },
        custom_sound_decrypt: None,
        preview_hint: PreviewHint::DEFAULT,
        rom_hash: 0x4D39_3244_454D_4F01,
        default_id: "m92-arcade".into(),
        default_name: "街机 · Irem M92 模拟器".into(),
        default_label: "IREM M92".into(),
        default_desc: "Irem M92 纯 Rust 通用街机模拟器引擎（支持挂载 .zip / .m92 ROM 为独立主题，自带开源演示板）".into(),
        main_rom: Arc::from(main_rom),
        sound_rom: Arc::from(sound_rom),
        tiles_4bpp: Arc::from(tiles_4bpp),
        sprites_4bpp: Arc::from(sprites_4bpp),
        samples_rom: Arc::from(samples_rom),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn m92c1_v2_roundtrips_custom_decrypt_and_preview_hint() {
        let mut cart = build_demo_cartridge();
        let mut custom = [0x90u8; 256];
        custom[0x12] = 0xEA;
        cart.custom_sound_decrypt = Some(Arc::new(custom));
        cart.preview_hint = PreviewHint {
            coin_post_test_frame: Some(45),
            sample_from_post_test: 150,
            early_stop_post_test: 0,
            max_frames: 600,
            sample_step: 15,
        };
        let encoded = cart.encode();
        let decoded = PreparedM92Cartridge::decode(&encoded).unwrap();
        assert_eq!(decoded.custom_sound_decrypt.as_ref().unwrap()[0x12], 0xEA);
        assert_eq!(decoded.preview_hint, cart.preview_hint);
        assert_eq!(decoded.default_id, cart.default_id);
        assert_eq!(decoded.main_rom, cart.main_rom);
    }

    #[cfg(feature = "rom-loader")]
    #[test]
    fn prepares_direct_m92c1_and_embedded_manifest_zip_without_catalog() {
        use std::io::{Cursor, Write};

        // 1. Direct `.m92` (M92C1) loading without ZIP container.
        let mut demo = build_demo_cartridge();
        demo.default_id = "m92-direct-pkg".into();
        let m92_bytes = demo.encode();
        let loaded_direct =
            prepare_from_reader(Cursor::new(m92_bytes), "custom.m92").unwrap();
        assert_eq!(loaded_direct.default_id, "m92-direct-pkg");

        // 2. Unlisted `.zip` with embedded `m92-manifest.json` (no built-in catalog match).
        let mut zip_buf = Cursor::new(Vec::new());
        {
            let mut zw = zip::ZipWriter::new(&mut zip_buf);
            let opts = zip::write::SimpleFileOptions::default()
                .compression_method(zip::CompressionMethod::Stored);
            let manifest = r#"{
              "schema": "m92-manifest/v1",
              "id": "m92-homebrew",
              "name": "街机 · 开源自制卡带",
              "label": "HOMEBREW",
              "board": { "banked": false, "sound_decrypt": "none", "default_dsw": "0xFFFF" },
              "preview": { "coin_post_test_frame": 25, "sample_from_post_test": 80, "early_stop_post_test": 0, "max_frames": 300, "sample_step": 10 },
              "regions": {
                "main": { "size": "0x80000", "chunks": [
                  { "file": "prog_l.bin", "offset": "0x00000", "interleave": "even" },
                  { "file": "prog_h.bin", "offset": "0x00001", "interleave": "odd" }
                ]},
                "sound": { "size": "0x20000", "chunks": [{ "file": "snd.bin", "offset": 0 }] },
                "tiles": { "size": "0x1000", "chunks": [{ "file": "gfx1.bin", "offset": 0 }] },
                "sprites": { "size": "0x1000", "chunks": [{ "file": "gfx2.bin", "offset": 0 }] },
                "samples": { "size": "0x100", "chunks": [{ "file": "pcm.bin", "offset": 0 }] }
              }
            }"#;
            zw.start_file("m92-manifest.json", opts).unwrap();
            zw.write_all(manifest.as_bytes()).unwrap();
            // Split demo main_rom into even/odd halves.
            let even: Vec<u8> = demo.main_rom.iter().step_by(2).copied().collect();
            let odd: Vec<u8> = demo.main_rom.iter().skip(1).step_by(2).copied().collect();
            zw.start_file("prog_l.bin", opts).unwrap();
            zw.write_all(&even).unwrap();
            zw.start_file("prog_h.bin", opts).unwrap();
            zw.write_all(&odd).unwrap();
            zw.start_file("snd.bin", opts).unwrap();
            zw.write_all(&vec![0xF4u8; 0x20000]).unwrap();
            zw.start_file("gfx1.bin", opts).unwrap();
            zw.write_all(&vec![0xAAu8; 0x1000]).unwrap();
            zw.start_file("gfx2.bin", opts).unwrap();
            zw.write_all(&vec![0x55u8; 0x1000]).unwrap();
            zw.start_file("pcm.bin", opts).unwrap();
            zw.write_all(&vec![0x00u8; 0x100]).unwrap();
            zw.finish().unwrap();
        }
        zip_buf.set_position(0);
        let cart = prepare_from_reader(zip_buf, "homebrew.zip").unwrap();
        assert_eq!(cart.default_id, "m92-homebrew");
        assert_eq!(cart.default_name, "街机 · 开源自制卡带");
        assert_eq!(cart.preview_hint.coin_post_test_frame, Some(25));
        assert_eq!(cart.main_rom, demo.main_rom);
        // Boot the dynamically manifested cartridge on M92Core to confirm it runs cleanly!
        let mut core = cart.into_core();
        core.step_frame(false);
        assert_eq!(core.debug_snapshot().unknown_main_ops, 0);
    }

    #[cfg(feature = "rom-loader")]
    #[test]
    fn heuristic_loader_guesses_v35_sound_decrypt_table() {
        // Synthesize an encrypted Hook-table sound ROM with JMP FAR 0040:0405 at 0x1FFF0 and CLI at 0x805.
        let tbl = SoundDecryptKind::Hook.table().unwrap();
        let enc = |plain: u8| -> u8 { tbl.iter().position(|&v| v == plain).unwrap() as u8 };
        let mut snd = vec![0xFFu8; 0x2_0000];
        snd[0x1FFF0] = enc(0xEA);
        snd[0x1FFF1] = 0x05;
        snd[0x1FFF2] = 0x04;
        snd[0x1FFF3] = 0x40;
        snd[0x1FFF4] = 0x00;
        let startup = [0xFA, 0xBC, 0x00, 0x10, 0xB8, 0x00, 0xE0, 0x8E, 0xC0, 0x26, 0xC6, 0x06];
        for (i, &op) in startup.iter().enumerate() {
            // Encrypt opcode bytes (approximate startup density).
            if matches!(op, 0xFA | 0xBC | 0xB8 | 0x8E | 0x26 | 0xC6) {
                snd[0x0805 + i] = enc(op);
            } else {
                snd[0x0805 + i] = op;
            }
        }
        assert_eq!(SoundDecryptKind::guess_for_rom(&snd), SoundDecryptKind::Hook);
    }
}
