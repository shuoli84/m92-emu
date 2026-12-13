//! Irem M92 ROM recognition, streaming ZIP loader, 4-plane GFX decoder,
//! `M92C1` prepared cartridge cache codec, and open-source standalone demo board.

use crate::decrypt::SoundDecryptKind;
use crate::M92Core;
#[cfg(feature = "rom-loader")]
use std::collections::HashMap;
#[cfg(feature = "rom-loader")]
use std::io::{Read, Seek};
use std::sync::Arc;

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

#[derive(Clone)]
pub struct PreparedM92Cartridge {
    pub config: M92BoardConfig,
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
        if magic != b"M92C1\0\0\0" {
            return Err("无效的 M92C1 缓存头".into());
        }
        let ver = u32::from_le_bytes(read_exact(&mut cur, 4)?.try_into().unwrap());
        if ver != 1 {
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

        Ok(Self {
            config: M92BoardConfig {
                banked: (flags & 1) != 0,
                vram_at_80000: (flags & 2) != 0,
                sprite_layout2: (flags & 4) != 0,
                sound_decrypt: decrypt,
                default_dsw,
            },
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

    /// Serializes this cartridge into the binary `M92C1` prepared cache format.
    pub fn encode(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(
            256 + self.main_rom.len()
                + self.sound_rom.len()
                + self.tiles_4bpp.len()
                + self.sprites_4bpp.len()
                + self.samples_rom.len(),
        );
        out.extend_from_slice(b"M92C1\0\0\0");
        out.extend_from_slice(&1u32.to_le_bytes());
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
        out
    }
}

#[cfg(feature = "rom-loader")]
struct RomChunkSpec {
    crc: u32,
    names: &'static [&'static str],
    offset: usize,
    interleave_odd: Option<bool>, // None = flat, Some(false) = even bytes, Some(true) = odd bytes
}

#[cfg(feature = "rom-loader")]
struct M92GameSpec {
    #[allow(dead_code)]
    short_name: &'static str,
    theme_id: &'static str,
    display_name: &'static str,
    label: &'static str,
    description: &'static str,
    config: M92BoardConfig,
    main_size: usize,
    sound_size: usize,
    gfx1_size: usize,
    gfx2_size: usize,
    samples_size: usize,
    main_chunks: &'static [RomChunkSpec],
    sound_chunks: &'static [RomChunkSpec],
    gfx1_chunks: &'static [RomChunkSpec],
    gfx2_chunks: &'static [RomChunkSpec],
    sample_chunks: &'static [RomChunkSpec],
}

#[cfg(feature = "rom-loader")]
static M92_GAMES: &[M92GameSpec] = &[
    // Ninja Baseball Bat Man (World)
    M92GameSpec {
        short_name: "nbbatman",
        theme_id: "m92-nbbatman",
        display_name: "街机 · 忍者棒球",
        label: "忍者棒球",
        description: "Irem M92 街机卡带主题：《忍者棒球》（Ninja Baseball Bat Man，纯 Rust NEC V33 + 加密 V35 + YM2151 FM 音乐 + GA20 采样语音 + 光栅卷轴与局域网双打，WASD/方向移动，J 攻击，K 跳跃，L 必杀(J+K)，I 连发攻击，5/Tab 投币，1/Enter 开始）",
        config: M92BoardConfig {
            banked: true,
            vram_at_80000: false,
            sprite_layout2: false,
            sound_decrypt: SoundDecryptKind::Leagueman,
            default_dsw: 0xFF9F,
        },
        main_size: 0x10_0000,
        sound_size: 0x2_0000,
        gfx1_size: 0x20_0000,
        gfx2_size: 0x40_0000,
        samples_size: 0x8_0000,
        main_chunks: &[
            RomChunkSpec { crc: 0x3D6D_70AE, names: &["a1_-l0-c.ic31", "3_l0.31"], offset: 0x00000, interleave_odd: Some(false) },
            RomChunkSpec { crc: 0x5C4A_1E3F, names: &["a1_-h0-c.ic34", "6_h0.34"], offset: 0x00000, interleave_odd: Some(true) },
            RomChunkSpec { crc: 0x116D_9BCC, names: &["a1_-l1-.ic32", "a1-l1-.32"], offset: 0x80000, interleave_odd: Some(false) },
            RomChunkSpec { crc: 0x3CE2_AAB5, names: &["a1_-h1-.ic33", "a1-h1-.33"], offset: 0x80000, interleave_odd: Some(true) },
        ],
        sound_chunks: &[
            RomChunkSpec { crc: 0xB26D_54FC, names: &["a1_-sl0-.ic17", "a1-sl0-.17"], offset: 0x00000, interleave_odd: Some(false) },
            RomChunkSpec { crc: 0xB7FA_E3E6, names: &["a1_-sh0-.ic14", "a1-sh0-.14"], offset: 0x00000, interleave_odd: Some(true) },
        ],
        gfx1_chunks: &[
            RomChunkSpec { crc: 0x314A_0C6D, names: &["lh534k0c.ic9", "lh534k0c.9"], offset: 0x00_0000, interleave_odd: None },
            RomChunkSpec { crc: 0xDC31_675B, names: &["lh534k0e.ic10", "lh534k0e.10"], offset: 0x08_0000, interleave_odd: None },
            RomChunkSpec { crc: 0xE15D_8BFB, names: &["lh534k0f.ic11", "lh534k0f.11"], offset: 0x10_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x888D_71A3, names: &["lh534k0g.ic12", "lh534k0g.12"], offset: 0x18_0000, interleave_odd: None },
        ],
        gfx2_chunks: &[
            RomChunkSpec { crc: 0x26CD_D224, names: &["lh538393.ic42", "lh538393.42"], offset: 0x00_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x4BBE_94FA, names: &["lh538394.ic43", "lh538394.43"], offset: 0x10_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x2A53_3B5E, names: &["lh538395.ic44", "lh538395.44"], offset: 0x20_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x863A_66FA, names: &["lh538396.ic45", "lh538396.45"], offset: 0x30_0000, interleave_odd: None },
        ],
        sample_chunks: &[
            RomChunkSpec { crc: 0x735E_6380, names: &["lh534k0k.ic8", "lh534k0k.8"], offset: 0x00_0000, interleave_odd: None },
        ],
    },
    // Ninja Baseball Bat Man (US)
    M92GameSpec {
        short_name: "nbbatmanu",
        theme_id: "m92-nbbatman",
        display_name: "街机 · 忍者棒球 (美版)",
        label: "忍者棒球",
        description: "Irem M92 街机卡带主题：《忍者棒球》（美版，纯 Rust NEC V33 + 加密 V35 + YM2151 FM + GA20 采样，WASD/方向移动，J 攻击，K 跳跃，L 必杀，5/Tab 投币，1/Enter 开始）",
        config: M92BoardConfig {
            banked: true,
            vram_at_80000: false,
            sprite_layout2: false,
            sound_decrypt: SoundDecryptKind::Leagueman,
            default_dsw: 0xFF9F,
        },
        main_size: 0x10_0000,
        sound_size: 0x2_0000,
        gfx1_size: 0x20_0000,
        gfx2_size: 0x40_0000,
        samples_size: 0x8_0000,
        main_chunks: &[
            RomChunkSpec { crc: 0x846D_7716, names: &["a1_-l0-a.ic31"], offset: 0x00000, interleave_odd: Some(false) },
            RomChunkSpec { crc: 0x24A9_B794, names: &["a1_-h0-a.ic34"], offset: 0x00000, interleave_odd: Some(true) },
            RomChunkSpec { crc: 0x116D_9BCC, names: &["a1_-l1-.ic32", "a1-l1-.32"], offset: 0x80000, interleave_odd: Some(false) },
            RomChunkSpec { crc: 0x3CE2_AAB5, names: &["a1_-h1-.ic33", "a1-h1-.33"], offset: 0x80000, interleave_odd: Some(true) },
        ],
        sound_chunks: &[
            RomChunkSpec { crc: 0xB26D_54FC, names: &["a1_-sl0-.ic17", "a1-sl0-.17"], offset: 0x00000, interleave_odd: Some(false) },
            RomChunkSpec { crc: 0xB7FA_E3E6, names: &["a1_-sh0-.ic14", "a1-sh0-.14"], offset: 0x00000, interleave_odd: Some(true) },
        ],
        gfx1_chunks: &[
            RomChunkSpec { crc: 0x314A_0C6D, names: &["lh534k0c.ic9", "lh534k0c.9"], offset: 0x00_0000, interleave_odd: None },
            RomChunkSpec { crc: 0xDC31_675B, names: &["lh534k0e.ic10", "lh534k0e.10"], offset: 0x08_0000, interleave_odd: None },
            RomChunkSpec { crc: 0xE15D_8BFB, names: &["lh534k0f.ic11", "lh534k0f.11"], offset: 0x10_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x888D_71A3, names: &["lh534k0g.ic12", "lh534k0g.12"], offset: 0x18_0000, interleave_odd: None },
        ],
        gfx2_chunks: &[
            RomChunkSpec { crc: 0x26CD_D224, names: &["lh538393.ic42", "lh538393.42"], offset: 0x00_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x4BBE_94FA, names: &["lh538394.ic43", "lh538394.43"], offset: 0x10_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x2A53_3B5E, names: &["lh538395.ic44", "lh538395.44"], offset: 0x20_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x863A_66FA, names: &["lh538396.ic45", "lh538396.45"], offset: 0x30_0000, interleave_odd: None },
        ],
        sample_chunks: &[
            RomChunkSpec { crc: 0x735E_6380, names: &["lh534k0k.ic8", "lh534k0k.8"], offset: 0x00_0000, interleave_odd: None },
        ],
    },
    // Yakyuu Kakutou League-Man (Japan)
    M92GameSpec {
        short_name: "leaguemn",
        theme_id: "m92-leaguemn",
        display_name: "街机 · 忍者棒球 (日版)",
        label: "忍者棒球",
        description: "Irem M92 街机卡带主题：《棒球格斗联盟》（忍者棒球日版，纯 Rust NEC V33 + 加密 V35 + YM2151 FM + GA20 采样，WASD/方向移动，J 攻击，K 跳跃，L 必杀，5/Tab 投币，1/Enter 开始）",
        config: M92BoardConfig {
            banked: true,
            vram_at_80000: false,
            sprite_layout2: false,
            sound_decrypt: SoundDecryptKind::Leagueman,
            default_dsw: 0xFF9F,
        },
        main_size: 0x10_0000,
        sound_size: 0x2_0000,
        gfx1_size: 0x20_0000,
        gfx2_size: 0x40_0000,
        samples_size: 0x8_0000,
        main_chunks: &[
            RomChunkSpec { crc: 0x1D06_2C82, names: &["a1_-l0-.ic31"], offset: 0x00000, interleave_odd: Some(false) },
            RomChunkSpec { crc: 0x47C5_4204, names: &["a1_-h0-.ic34"], offset: 0x00000, interleave_odd: Some(true) },
            RomChunkSpec { crc: 0x116D_9BCC, names: &["a1_-l1-.ic32", "a1-l1-.32"], offset: 0x80000, interleave_odd: Some(false) },
            RomChunkSpec { crc: 0x3CE2_AAB5, names: &["a1_-h1-.ic33", "a1-h1-.33"], offset: 0x80000, interleave_odd: Some(true) },
        ],
        sound_chunks: &[
            RomChunkSpec { crc: 0xE9EC_BED2, names: &["a1_-sl0-a.ic17"], offset: 0x00000, interleave_odd: Some(false) },
            RomChunkSpec { crc: 0xC4AE_F83A, names: &["a1_-sh0-a.ic14"], offset: 0x00000, interleave_odd: Some(true) },
        ],
        gfx1_chunks: &[
            RomChunkSpec { crc: 0x314A_0C6D, names: &["lh534k0c.ic9", "lh534k0c.9"], offset: 0x00_0000, interleave_odd: None },
            RomChunkSpec { crc: 0xDC31_675B, names: &["lh534k0e.ic10", "lh534k0e.10"], offset: 0x08_0000, interleave_odd: None },
            RomChunkSpec { crc: 0xE15D_8BFB, names: &["lh534k0f.ic11", "lh534k0f.11"], offset: 0x10_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x888D_71A3, names: &["lh534k0g.ic12", "lh534k0g.12"], offset: 0x18_0000, interleave_odd: None },
        ],
        gfx2_chunks: &[
            RomChunkSpec { crc: 0x26CD_D224, names: &["lh538393.ic42", "lh538393.42"], offset: 0x00_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x4BBE_94FA, names: &["lh538394.ic43", "lh538394.43"], offset: 0x10_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x2A53_3B5E, names: &["lh538395.ic44", "lh538395.44"], offset: 0x20_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x863A_66FA, names: &["lh538396.ic45", "lh538396.45"], offset: 0x30_0000, interleave_odd: None },
        ],
        sample_chunks: &[
            RomChunkSpec { crc: 0x735E_6380, names: &["lh534k0k.ic8", "lh534k0k.8"], offset: 0x00_0000, interleave_odd: None },
        ],
    },
    // Hook (World)
    M92GameSpec {
        short_name: "hook",
        theme_id: "m92-hook",
        display_name: "街机 · 铁钩船长",
        label: "铁钩船长",
        description: "Irem M92 街机卡带主题：《铁钩船长》（Hook World，纯 Rust NEC V33 + 加密 V35 + YM2151 FM 音乐 + GA20 采样语音 + 局域网双打，WASD/方向移动，J 攻击，K 跳跃，L 必杀(J+K)，I 连发攻击，5/Tab 投币，1/Enter 开始）",
        config: M92BoardConfig {
            banked: false,
            vram_at_80000: false,
            sprite_layout2: false,
            sound_decrypt: SoundDecryptKind::Hook,
            default_dsw: 0xFFBF,
        },
        main_size: 0x10_0000,
        sound_size: 0x2_0000,
        gfx1_size: 0x10_0000,
        gfx2_size: 0x40_0000,
        samples_size: 0x8_0000,
        main_chunks: &[
            RomChunkSpec { crc: 0x1456_7690, names: &["hook_-l0-d.ic38", "h-l0-d.3h"], offset: 0x00000, interleave_odd: Some(false) },
            RomChunkSpec { crc: 0x4018_9FF6, names: &["hook_-h0-d.ic25", "h-h0-d.3h"], offset: 0x00000, interleave_odd: Some(true) },
            RomChunkSpec { crc: 0xF991_3731, names: &["hook_-l1-.ic37", "h-l1.rom"], offset: 0x80000, interleave_odd: Some(false) },
            RomChunkSpec { crc: 0x264B_A1F0, names: &["hook_-h1-.ic24", "h-h1.rom"], offset: 0x80000, interleave_odd: Some(true) },
        ],
        sound_chunks: &[
            RomChunkSpec { crc: 0x10FD_9676, names: &["hook_-sl0-.ic28", "h-sl0.rom"], offset: 0x00000, interleave_odd: Some(false) },
            RomChunkSpec { crc: 0x86A4_E56E, names: &["hook_-sh0-.ic27", "h-sh0.rom"], offset: 0x00000, interleave_odd: Some(true) },
        ],
        gfx1_chunks: &[
            RomChunkSpec { crc: 0xDEC6_3DCF, names: &["hook_-c0-.ic4", "hook-c0.rom"], offset: 0x00_0000, interleave_odd: None },
            RomChunkSpec { crc: 0xE4EB_0B92, names: &["hook_-c1-.ic3", "hook-c1.rom"], offset: 0x04_0000, interleave_odd: None },
            RomChunkSpec { crc: 0xA52B_320B, names: &["hook_-c2-.ic2", "hook-c2.rom"], offset: 0x08_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x7EF6_7731, names: &["hook_-c3-.ic1", "hook-c3.rom"], offset: 0x0C_0000, interleave_odd: None },
        ],
        gfx2_chunks: &[
            RomChunkSpec { crc: 0xCCCE_AC30, names: &["hook_-000-.ic33", "hook-000.rom"], offset: 0x00_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x8AC8_DA67, names: &["hook_-010-.ic34", "hook-010.rom"], offset: 0x10_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x8847_AF9A, names: &["hook_-020-.ic35", "hook-020.rom"], offset: 0x20_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x239E_877E, names: &["hook_-030-.ic36", "hook-030.rom"], offset: 0x30_0000, interleave_odd: None },
        ],
        sample_chunks: &[
            RomChunkSpec { crc: 0x88CD_0212, names: &["hook_-da-.ic11", "hook-da.rom"], offset: 0x00_0000, interleave_odd: None },
        ],
    },
    // Hook (US)
    M92GameSpec {
        short_name: "hooku",
        theme_id: "m92-hook",
        display_name: "街机 · 铁钩船长 (美版)",
        label: "铁钩船长",
        description: "Irem M92 街机卡带主题：《铁钩船长》（Hook US，纯 Rust NEC V33 + 加密 V35 + YM2151 FM 音乐 + GA20 采样语音 + 局域网双打，WASD/方向移动，J 攻击，K 跳跃，L 必杀，5/Tab 投币，1/Enter 开始）",
        config: M92BoardConfig {
            banked: false,
            vram_at_80000: false,
            sprite_layout2: false,
            sound_decrypt: SoundDecryptKind::Hook,
            default_dsw: 0xFFBF,
        },
        main_size: 0x10_0000,
        sound_size: 0x2_0000,
        gfx1_size: 0x10_0000,
        gfx2_size: 0x40_0000,
        samples_size: 0x8_0000,
        main_chunks: &[
            RomChunkSpec { crc: 0x45E1_94FE, names: &["hook_-l0-c.ic38"], offset: 0x00000, interleave_odd: Some(false) },
            RomChunkSpec { crc: 0x84CC_239E, names: &["hook_-h0-c.ic25"], offset: 0x00000, interleave_odd: Some(true) },
            RomChunkSpec { crc: 0xF991_3731, names: &["hook_-l1-.ic37", "h-l1.rom"], offset: 0x80000, interleave_odd: Some(false) },
            RomChunkSpec { crc: 0x264B_A1F0, names: &["hook_-h1-.ic24", "h-h1.rom"], offset: 0x80000, interleave_odd: Some(true) },
        ],
        sound_chunks: &[
            RomChunkSpec { crc: 0x10FD_9676, names: &["hook_-sl0-.ic28", "h-sl0.rom"], offset: 0x00000, interleave_odd: Some(false) },
            RomChunkSpec { crc: 0x86A4_E56E, names: &["hook_-sh0-.ic27", "h-sh0.rom"], offset: 0x00000, interleave_odd: Some(true) },
        ],
        gfx1_chunks: &[
            RomChunkSpec { crc: 0xDEC6_3DCF, names: &["hook_-c0-.ic4", "hook-c0.rom"], offset: 0x00_0000, interleave_odd: None },
            RomChunkSpec { crc: 0xE4EB_0B92, names: &["hook_-c1-.ic3", "hook-c1.rom"], offset: 0x04_0000, interleave_odd: None },
            RomChunkSpec { crc: 0xA52B_320B, names: &["hook_-c2-.ic2", "hook-c2.rom"], offset: 0x08_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x7EF6_7731, names: &["hook_-c3-.ic1", "hook-c3.rom"], offset: 0x0C_0000, interleave_odd: None },
        ],
        gfx2_chunks: &[
            RomChunkSpec { crc: 0xCCCE_AC30, names: &["hook_-000-.ic33", "hook-000.rom"], offset: 0x00_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x8AC8_DA67, names: &["hook_-010-.ic34", "hook-010.rom"], offset: 0x10_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x8847_AF9A, names: &["hook_-020-.ic35", "hook-020.rom"], offset: 0x20_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x239E_877E, names: &["hook_-030-.ic36", "hook-030.rom"], offset: 0x30_0000, interleave_odd: None },
        ],
        sample_chunks: &[
            RomChunkSpec { crc: 0x88CD_0212, names: &["hook_-da-.ic11", "hook-da.rom"], offset: 0x00_0000, interleave_odd: None },
        ],
    },
    // Hook (Japan)
    M92GameSpec {
        short_name: "hookj",
        theme_id: "m92-hook",
        display_name: "街机 · 铁钩船长 (日版)",
        label: "铁钩船长",
        description: "Irem M92 街机卡带主题：《铁钩船长》（Hook Japan，纯 Rust NEC V33 + 加密 V35 + YM2151 FM 音乐 + GA20 采样语音 + 局域网双打，WASD/方向移动，J 攻击，K 跳跃，L 必杀，5/Tab 投币，1/Enter 开始）",
        config: M92BoardConfig {
            banked: false,
            vram_at_80000: false,
            sprite_layout2: false,
            sound_decrypt: SoundDecryptKind::Hook,
            default_dsw: 0xFFBF,
        },
        main_size: 0x10_0000,
        sound_size: 0x2_0000,
        gfx1_size: 0x10_0000,
        gfx2_size: 0x40_0000,
        samples_size: 0x8_0000,
        main_chunks: &[
            RomChunkSpec { crc: 0x7F74_33F2, names: &["hook_-l0-g.ic38"], offset: 0x00000, interleave_odd: Some(false) },
            RomChunkSpec { crc: 0x5964_C886, names: &["hook_-h0-g.ic25"], offset: 0x00000, interleave_odd: Some(true) },
            RomChunkSpec { crc: 0xF991_3731, names: &["hook_-l1-.ic37", "h-l1.rom"], offset: 0x80000, interleave_odd: Some(false) },
            RomChunkSpec { crc: 0x264B_A1F0, names: &["hook_-h1-.ic24", "h-h1.rom"], offset: 0x80000, interleave_odd: Some(true) },
        ],
        sound_chunks: &[
            RomChunkSpec { crc: 0x7637_1DEF, names: &["hook_-sl0-a.ic28"], offset: 0x00000, interleave_odd: Some(false) },
            RomChunkSpec { crc: 0xBD3D_1F61, names: &["hook_-sh0-a.ic27"], offset: 0x00000, interleave_odd: Some(true) },
        ],
        gfx1_chunks: &[
            RomChunkSpec { crc: 0xDEC6_3DCF, names: &["hook_-c0-.ic4", "hook-c0.rom"], offset: 0x00_0000, interleave_odd: None },
            RomChunkSpec { crc: 0xE4EB_0B92, names: &["hook_-c1-.ic3", "hook-c1.rom"], offset: 0x04_0000, interleave_odd: None },
            RomChunkSpec { crc: 0xA52B_320B, names: &["hook_-c2-.ic2", "hook-c2.rom"], offset: 0x08_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x7EF6_7731, names: &["hook_-c3-.ic1", "hook-c3.rom"], offset: 0x0C_0000, interleave_odd: None },
        ],
        gfx2_chunks: &[
            RomChunkSpec { crc: 0xCCCE_AC30, names: &["hook_-000-.ic33", "hook-000.rom"], offset: 0x00_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x8AC8_DA67, names: &["hook_-010-.ic34", "hook-010.rom"], offset: 0x10_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x8847_AF9A, names: &["hook_-020-.ic35", "hook-020.rom"], offset: 0x20_0000, interleave_odd: None },
            RomChunkSpec { crc: 0x239E_877E, names: &["hook_-030-.ic36", "hook-030.rom"], offset: 0x30_0000, interleave_odd: None },
        ],
        sample_chunks: &[
            RomChunkSpec { crc: 0x88CD_0212, names: &["hook_-da-.ic11", "hook-da.rom"], offset: 0x00_0000, interleave_odd: None },
        ],
    },
];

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
        let found = by_crc.get(&spec.crc).or_else(|| {
            spec.names.iter().find_map(|&n| by_name.get(n))
        });
        let Some(bytes) = found else {
            return Err(format!(
                "缺少 M92 {region_label} ROM 分片 (CRC {:08x} / {})",
                spec.crc,
                spec.names.first().copied().unwrap_or("unknown")
            ));
        };
        match spec.interleave_odd {
            None => {
                let end = (spec.offset + bytes.len()).min(buf.len());
                buf[spec.offset..end].copy_from_slice(&bytes[..end - spec.offset]);
            }
            Some(is_odd) => {
                let base = spec.offset + usize::from(is_odd);
                for (i, &b) in bytes.iter().enumerate() {
                    let pos = base + i * 2;
                    if pos < buf.len() {
                        buf[pos] = b;
                    }
                }
            }
        }
    }
    Ok(buf)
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

/// Reads an Irem M92 `.zip` ROM from any `Read + Seek` stream (requires `rom-loader` feature).
#[cfg(feature = "rom-loader")]
pub fn prepare_from_reader<R: Read + Seek>(
    reader: R,
    _filename: &str,
) -> Result<PreparedM92Cartridge, String> {
    let mut archive = zip::ZipArchive::new(reader).map_err(|e| format!("无法解析 ZIP 归档: {e}"))?;
    let mut by_crc: HashMap<u32, Vec<u8>> = HashMap::new();
    let mut by_name: HashMap<String, Vec<u8>> = HashMap::new();

    for idx in 0..archive.len() {
        let mut entry = archive.by_index(idx).map_err(|e| format!("读取 ZIP 条目失败: {e}"))?;
        if entry.is_dir() {
            continue;
        }
        if entry.size() > 8 * 1024 * 1024 {
            continue;
        }
        let mut buf = Vec::with_capacity(entry.size() as usize);
        entry.read_to_end(&mut buf).map_err(|e| format!("解压 ZIP 条目失败: {e}"))?;
        let crc = crc32fast::hash(&buf);
        let base_name = entry
            .name()
            .rsplit('/')
            .next()
            .unwrap_or(entry.name())
            .to_ascii_lowercase();
        by_crc.entry(crc).or_insert_with(|| buf.clone());
        by_name.insert(base_name, buf);
    }

    // Match against known M92 specs by counting CRC matches across main + gfx chunks.
    let mut best_spec: Option<&M92GameSpec> = None;
    let mut best_hits = 0usize;
    for spec in M92_GAMES {
        let mut hits = 0usize;
        for c in spec.main_chunks.iter().chain(spec.sound_chunks).chain(spec.gfx1_chunks) {
            if by_crc.contains_key(&c.crc) {
                hits += 1;
            }
        }
        if hits > best_hits {
            best_hits = hits;
            best_spec = Some(spec);
        }
    }

    let Some(spec) = best_spec.filter(|_| best_hits >= 4) else {
        return Err("未能识别为受支持的 Irem M92 街机 ROM（支持 nbbatman / nbbatmanu / leaguemn）".into());
    };

    let main_rom = load_region(&by_crc, &by_name, spec.main_size, spec.main_chunks, "maincpu")?;
    let sound_rom = load_region(&by_crc, &by_name, spec.sound_size, spec.sound_chunks, "soundcpu")?;
    let gfx1_raw = load_region(&by_crc, &by_name, spec.gfx1_size, spec.gfx1_chunks, "gfx1")?;
    let gfx2_raw = load_region(&by_crc, &by_name, spec.gfx2_size, spec.gfx2_chunks, "gfx2")?;
    let samples_rom = load_region(&by_crc, &by_name, spec.samples_size, spec.sample_chunks, "irem")?;

    let tiles_4bpp = decode_tiles_4bpp(&gfx1_raw);
    let sprites_4bpp = decode_sprites_4bpp(&gfx2_raw, spec.config.sprite_layout2);
    let rom_hash = fnv1a_64(&[&main_rom, &sound_rom, &samples_rom]);

    Ok(PreparedM92Cartridge {
        config: spec.config,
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
    })
}

/// Builds a tiny 100% open-source standalone demo board for `m92-arcade`
/// when launched directly without a mounted commercial ROM.
pub fn build_demo_cartridge() -> PreparedM92Cartridge {
    let mut main_rom = vec![0x90u8; 0x8_0000];
    // Reset vector at 0x7FFF0 -> JMP FAR 0000:0100
    main_rom[0x7FFF0..0x7FFF5].copy_from_slice(&[0xEA, 0x00, 0x01, 0x00, 0x00]);

    // Tiny NEC V33 demo program at 0x00100:
    // - Sets up 16-color palette at 0xF8800 (direct palette mode: dmacontrol[1] = 0x0003)
    // - Fills VRAM PF3 (base 0) with a colorful checkered arcade test pattern
    // - Enables PF3, disables PF1/PF2, scrolls smoothly every frame using a busy loop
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
        rom_hash: 0x4D39_3244_454D_4F01,
        default_id: "m92-arcade".into(),
        default_name: "街机 · Irem M92 模拟器".into(),
        default_label: "IREM M92".into(),
        default_desc: "Irem M92 纯 Rust 通用街机模拟器引擎（支持挂载 .zip ROM 为独立主题，自带开源演示板）".into(),
        main_rom: Arc::from(main_rom),
        sound_rom: Arc::from(sound_rom),
        tiles_4bpp: Arc::from(tiles_4bpp),
        sprites_4bpp: Arc::from(sprites_4bpp),
        samples_rom: Arc::from(samples_rom),
    }
}
