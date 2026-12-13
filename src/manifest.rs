//! Zero-dependency declarative JSON manifest loader (`m92-manifest/v1`).
//!
//! Allows shipping new Irem M92 games, regional variants, translations, and ROM hacks
//! purely as data (`m92-manifest.json` / `manifest.json` inside the `.zip` archive or
//! passed externally by the host) without recompiling or modifying the emulator binary.

use crate::decrypt::SoundDecryptKind;
use crate::rom::{M92BoardConfig, PreviewHint};
use std::collections::HashMap;
use std::sync::Arc;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ManifestChunk {
    pub names: Vec<String>,
    pub crc: Option<u32>,
    pub offset: usize,
    /// `None` = flat byte copy; `Some(false)` = even bytes (`ROM_LOAD16_BYTE` low); `Some(true)` = odd bytes (high).
    pub interleave_odd: Option<bool>,
    pub src_offset: usize,
    pub length: Option<usize>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ManifestRegion {
    pub size: usize,
    pub chunks: Vec<ManifestChunk>,
}

#[derive(Clone, Debug)]
pub struct M92Manifest {
    pub id: String,
    pub name: String,
    pub label: String,
    pub description: String,
    pub config: M92BoardConfig,
    pub sound_decrypt_auto: bool,
    pub custom_sound_decrypt: Option<Arc<[u8; 256]>>,
    pub preview_hint: PreviewHint,
    pub main: ManifestRegion,
    pub sound: ManifestRegion,
    pub tiles: ManifestRegion,
    pub sprites: ManifestRegion,
    pub samples: ManifestRegion,
}

impl M92Manifest {
    /// Parses a `m92-manifest/v1` JSON document.
    pub fn parse(json: &str, fallback_stem: &str) -> Result<Self, String> {
        let root = JsonParser::new(json).parse_value()?;
        let obj = root
            .as_object()
            .ok_or_else(|| "m92-manifest 根节点必须是 JSON 对象".to_owned())?;

        if let Some(schema) = obj.get("schema").and_then(JsonValue::as_str)
            && !schema.eq_ignore_ascii_case("m92-manifest/v1")
        {
            return Err(format!("不支持的 manifest schema: {schema}"));
        }

        let clean_stem = sanitize_id_stem(fallback_stem);
        let id = obj
            .get("id")
            .and_then(JsonValue::as_str)
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| format!("m92-{clean_stem}"));
        let label = obj
            .get("label")
            .and_then(JsonValue::as_str)
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| clean_stem.clone());
        let name = obj
            .get("name")
            .and_then(JsonValue::as_str)
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| format!("街机 · {label}"));
        let description = obj
            .get("description")
            .and_then(JsonValue::as_str)
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| format!("Irem M92 街机游戏（{label}，由外置 manifest.json 动态加载）"));

        let mut config = M92BoardConfig::default();
        let mut sound_decrypt_auto = false;
        let mut custom_sound_decrypt: Option<Arc<[u8; 256]>> = None;

        if let Some(board_val) = obj.get("board") {
            let board = board_val
                .as_object()
                .ok_or_else(|| "`board` 字段必须是对象".to_owned())?;
            if let Some(v) = board.get("banked").and_then(JsonValue::as_bool) {
                config.banked = v;
            }
            if let Some(v) = board.get("vram_at_80000").and_then(JsonValue::as_bool) {
                config.vram_at_80000 = v;
            }
            if let Some(v) = board.get("sprite_layout2").and_then(JsonValue::as_bool) {
                config.sprite_layout2 = v;
            }
            if let Some(v) = board.get("default_dsw") {
                let dsw = parse_u64_flexible(v, "board.default_dsw")?;
                config.default_dsw = (dsw & 0xFFFF) as u16;
            }
            if let Some(v) = board.get("sound_decrypt")
                && !v.is_null()
            {
                let name = v
                    .as_str()
                    .ok_or_else(|| "`board.sound_decrypt` 必须是字符串".to_owned())?;
                if name.trim().eq_ignore_ascii_case("auto") {
                    sound_decrypt_auto = true;
                } else {
                    config.sound_decrypt = SoundDecryptKind::from_name(name)
                        .ok_or_else(|| format!("未知的 V35 音效解密表名称: {name}"))?;
                }
            }
            if let Some(v) = board.get("sound_decrypt_table_hex")
                && !v.is_null()
            {
                let hex = v
                    .as_str()
                    .ok_or_else(|| "`board.sound_decrypt_table_hex` 必须是十六进制字符串".to_owned())?;
                let table = parse_hex_256(hex)?;
                custom_sound_decrypt = Some(Arc::new(table));
            }
        }

        let mut preview_hint = PreviewHint::default();
        if let Some(prev_val) = obj.get("preview")
            && !prev_val.is_null()
        {
            let prev = prev_val
                .as_object()
                .ok_or_else(|| "`preview` 字段必须是对象".to_owned())?;
            if let Some(v) = prev.get("coin_post_test_frame") {
                if v.is_null() {
                    preview_hint.coin_post_test_frame = None;
                } else {
                    preview_hint.coin_post_test_frame =
                        Some(parse_u64_flexible(v, "preview.coin_post_test_frame")? as u32);
                }
            }
            if let Some(v) = prev.get("sample_from_post_test") {
                preview_hint.sample_from_post_test =
                    parse_u64_flexible(v, "preview.sample_from_post_test")? as u32;
            }
            if let Some(v) = prev.get("early_stop_post_test") {
                preview_hint.early_stop_post_test =
                    parse_u64_flexible(v, "preview.early_stop_post_test")? as u32;
            }
            if let Some(v) = prev.get("max_frames") {
                preview_hint.max_frames =
                    (parse_u64_flexible(v, "preview.max_frames")? as u32).clamp(60, 2400);
            }
            if let Some(v) = prev.get("sample_step") {
                preview_hint.sample_step =
                    (parse_u64_flexible(v, "preview.sample_step")? as u32).max(1);
            }
        }

        let regions = obj
            .get("regions")
            .and_then(JsonValue::as_object)
            .ok_or_else(|| "m92-manifest 缺少 `regions` 对象".to_owned())?;

        let main = parse_region(regions, &["main", "maincpu"], true, 0x10_0000)?;
        let sound = parse_region(regions, &["sound", "soundcpu"], true, 0x2_0000)?;
        let tiles = parse_region(regions, &["tiles", "gfx1"], true, 0x10_0000)?;
        let sprites = parse_region(regions, &["sprites", "gfx2"], true, 0x20_0000)?;
        let samples = parse_region(regions, &["samples", "irem"], false, 0x2_0000)?;

        Ok(Self {
            id,
            name,
            label,
            description,
            config,
            sound_decrypt_auto,
            custom_sound_decrypt,
            preview_hint,
            main,
            sound,
            tiles,
            sprites,
            samples,
        })
    }
}

fn parse_region(
    regions: &HashMap<String, JsonValue>,
    keys: &[&str],
    required: bool,
    default_size: usize,
) -> Result<ManifestRegion, String> {
    let found = keys.iter().find_map(|k| regions.get(*k));
    let Some(val) = found else {
        if required {
            return Err(format!("regions 缺少必填分区 `{}`", keys[0]));
        }
        return Ok(ManifestRegion {
            size: default_size,
            chunks: Vec::new(),
        });
    };
    let obj = val
        .as_object()
        .ok_or_else(|| format!("regions.{} 必须是对象", keys[0]))?;
    let size = match obj.get("size") {
        Some(v) => parse_u64_flexible(v, &format!("regions.{}.size", keys[0]))? as usize,
        None => default_size,
    };
    if size == 0 || size > 32 * 1024 * 1024 {
        return Err(format!("regions.{}.size 越界: {size:#x}", keys[0]));
    }
    let chunks_arr = obj
        .get("chunks")
        .and_then(JsonValue::as_array)
        .ok_or_else(|| format!("regions.{} 缺少 `chunks` 数组", keys[0]))?;
    let mut chunks = Vec::with_capacity(chunks_arr.len());
    for (idx, item) in chunks_arr.iter().enumerate() {
        let c = item
            .as_object()
            .ok_or_else(|| format!("regions.{}.chunks[{idx}] 必须是对象", keys[0]))?;
        let mut names = Vec::new();
        if let Some(f) = c.get("file").and_then(JsonValue::as_str)
            && !f.trim().is_empty()
        {
            names.push(f.trim().to_ascii_lowercase());
        }
        if let Some(arr) = c.get("names").and_then(JsonValue::as_array) {
            for n in arr {
                if let Some(s) = n.as_str()
                    && !s.trim().is_empty()
                {
                    let lower = s.trim().to_ascii_lowercase();
                    if !names.contains(&lower) {
                        names.push(lower);
                    }
                }
            }
        }
        let crc = match c.get("crc") {
            Some(v) if !v.is_null() => Some(parse_u64_flexible(
                v,
                &format!("regions.{}.chunks[{idx}].crc", keys[0]),
            )? as u32),
            _ => None,
        };
        if names.is_empty() && crc.is_none() {
            return Err(format!(
                "regions.{}.chunks[{idx}] 至少需要提供 `file`/`names` 或 `crc`",
                keys[0]
            ));
        }
        let offset = match c.get("offset") {
            Some(v) => parse_u64_flexible(
                v,
                &format!("regions.{}.chunks[{idx}].offset", keys[0]),
            )? as usize,
            None => 0,
        };
        let interleave_odd = match c.get("interleave").and_then(JsonValue::as_str) {
            None | Some("flat") | Some("none") | Some("") => None,
            Some("even") | Some("low") => Some(false),
            Some("odd") | Some("high") => Some(true),
            Some(other) => {
                return Err(format!(
                    "regions.{}.chunks[{idx}].interleave 不支持的值: {other}（仅支持 flat/even/odd）",
                    keys[0]
                ));
            }
        };
        let src_offset = match c.get("src_offset") {
            Some(v) => parse_u64_flexible(
                v,
                &format!("regions.{}.chunks[{idx}].src_offset", keys[0]),
            )? as usize,
            None => 0,
        };
        let length = match c.get("length") {
            Some(v) if !v.is_null() => Some(parse_u64_flexible(
                v,
                &format!("regions.{}.chunks[{idx}].length", keys[0]),
            )? as usize),
            _ => None,
        };
        chunks.push(ManifestChunk {
            names,
            crc,
            offset,
            interleave_odd,
            src_offset,
            length,
        });
    }
    Ok(ManifestRegion { size, chunks })
}

pub(crate) fn sanitize_id_stem(filename: &str) -> String {
    let base = filename.rsplit(['/', '\\']).next().unwrap_or(filename);
    let stem = base.split('.').next().unwrap_or(base);
    let mut out = String::new();
    for ch in stem.chars() {
        if ch.is_ascii_alphanumeric() || ch == '-' || ch == '_' {
            out.push(ch.to_ascii_lowercase());
        } else if !out.ends_with('-') && !out.is_empty() {
            out.push('-');
        }
    }
    let trimmed = out.trim_matches('-').to_owned();
    if trimmed.is_empty() {
        "custom".to_owned()
    } else {
        trimmed
    }
}

fn parse_u64_flexible(v: &JsonValue, field: &str) -> Result<u64, String> {
    match v {
        JsonValue::Number(n) if *n >= 0.0 => Ok(*n as u64),
        JsonValue::String(s) => {
            let t = s.trim();
            if let Some(hex) = t.strip_prefix("0x").or_else(|| t.strip_prefix("0X")) {
                u64::from_str_radix(hex, 16)
                    .map_err(|_| format!("字段 `{field}` 十六进制格式非法: {s}"))
            } else {
                t.parse::<u64>()
                    .map_err(|_| format!("字段 `{field}` 数字格式非法: {s}"))
            }
        }
        _ => Err(format!("字段 `{field}` 必须是整数或十六进制字符串")),
    }
}

fn parse_hex_256(hex: &str) -> Result<[u8; 256], String> {
    let clean: String = hex
        .chars()
        .filter(|c| !c.is_ascii_whitespace() && *c != ',' && *c != '_')
        .collect();
    let clean = clean
        .strip_prefix("0x")
        .or_else(|| clean.strip_prefix("0X"))
        .unwrap_or(&clean);
    if clean.len() != 512 {
        return Err(format!(
            "`sound_decrypt_table_hex` 需要正好 512 个十六进制字符（256 字节），当前为 {}",
            clean.len()
        ));
    }
    let mut out = [0u8; 256];
    for i in 0..256 {
        out[i] = u8::from_str_radix(&clean[i * 2..i * 2 + 2], 16)
            .map_err(|_| format!("`sound_decrypt_table_hex` 第 {i} 字节十六进制非法"))?;
    }
    Ok(out)
}

// ---- Minimal zero-dependency RFC-8259 JSON parser ----

#[derive(Clone, Debug, PartialEq)]
enum JsonValue {
    Null,
    Bool(bool),
    Number(f64),
    String(String),
    Array(Vec<JsonValue>),
    Object(HashMap<String, JsonValue>),
}

impl JsonValue {
    fn is_null(&self) -> bool {
        matches!(self, Self::Null)
    }
    fn as_bool(&self) -> Option<bool> {
        match self {
            Self::Bool(b) => Some(*b),
            _ => None,
        }
    }
    fn as_str(&self) -> Option<&str> {
        match self {
            Self::String(s) => Some(s.as_str()),
            _ => None,
        }
    }
    fn as_array(&self) -> Option<&[JsonValue]> {
        match self {
            Self::Array(a) => Some(a.as_slice()),
            _ => None,
        }
    }
    fn as_object(&self) -> Option<&HashMap<String, JsonValue>> {
        match self {
            Self::Object(o) => Some(o),
            _ => None,
        }
    }
}

struct JsonParser<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> JsonParser<'a> {
    fn new(s: &'a str) -> Self {
        let bytes = s.as_bytes();
        // Strip UTF-8 BOM if present.
        let pos = if bytes.starts_with(&[0xEF, 0xBB, 0xBF]) { 3 } else { 0 };
        Self { bytes, pos }
    }

    fn skip_ws(&mut self) {
        while self.pos < self.bytes.len()
            && matches!(self.bytes[self.pos], b' ' | b'\t' | b'\r' | b'\n')
        {
            self.pos += 1;
        }
    }

    fn peek(&self) -> Option<u8> {
        self.bytes.get(self.pos).copied()
    }

    fn parse_value(&mut self) -> Result<JsonValue, String> {
        self.skip_ws();
        let b = self
            .peek()
            .ok_or_else(|| "JSON 意外结束".to_owned())?;
        match b {
            b'{' => self.parse_object(),
            b'[' => self.parse_array(),
            b'"' => self.parse_string().map(JsonValue::String),
            b't' => self.expect_lit(b"true", JsonValue::Bool(true)),
            b'f' => self.expect_lit(b"false", JsonValue::Bool(false)),
            b'n' => self.expect_lit(b"null", JsonValue::Null),
            b'-' | b'0'..=b'9' => self.parse_number(),
            _ => Err(format!("JSON 偏移 {} 处存在非法字符 '{}'", self.pos, b as char)),
        }
    }

    fn expect_lit(&mut self, lit: &[u8], val: JsonValue) -> Result<JsonValue, String> {
        if self.bytes[self.pos..].starts_with(lit) {
            self.pos += lit.len();
            Ok(val)
        } else {
            Err(format!("JSON 偏移 {} 处字面量语法错误", self.pos))
        }
    }

    fn parse_object(&mut self) -> Result<JsonValue, String> {
        self.pos += 1; // '{'
        let mut map = HashMap::new();
        self.skip_ws();
        if self.peek() == Some(b'}') {
            self.pos += 1;
            return Ok(JsonValue::Object(map));
        }
        loop {
            self.skip_ws();
            if self.peek() != Some(b'"') {
                return Err(format!("JSON 对象偏移 {} 处期望字符串键", self.pos));
            }
            let key = self.parse_string()?;
            self.skip_ws();
            if self.peek() != Some(b':') {
                return Err(format!("JSON 对象偏移 {} 处期望 ':'", self.pos));
            }
            self.pos += 1;
            let val = self.parse_value()?;
            map.insert(key, val);
            self.skip_ws();
            match self.peek() {
                Some(b',') => self.pos += 1,
                Some(b'}') => {
                    self.pos += 1;
                    return Ok(JsonValue::Object(map));
                }
                _ => return Err(format!("JSON 对象偏移 {} 处期望 ',' 或 '}}'", self.pos)),
            }
        }
    }

    fn parse_array(&mut self) -> Result<JsonValue, String> {
        self.pos += 1; // '['
        let mut items = Vec::new();
        self.skip_ws();
        if self.peek() == Some(b']') {
            self.pos += 1;
            return Ok(JsonValue::Array(items));
        }
        loop {
            let val = self.parse_value()?;
            items.push(val);
            self.skip_ws();
            match self.peek() {
                Some(b',') => self.pos += 1,
                Some(b']') => {
                    self.pos += 1;
                    return Ok(JsonValue::Array(items));
                }
                _ => return Err(format!("JSON 数组偏移 {} 处期望 ',' 或 ']'", self.pos)),
            }
        }
    }

    fn parse_string(&mut self) -> Result<String, String> {
        self.pos += 1; // '"'
        let mut out = String::new();
        while self.pos < self.bytes.len() {
            let b = self.bytes[self.pos];
            if b == b'"' {
                self.pos += 1;
                return Ok(out);
            }
            if b == b'\\' {
                self.pos += 1;
                let esc = self
                    .peek()
                    .ok_or_else(|| "JSON 字符串转义截断".to_owned())?;
                self.pos += 1;
                match esc {
                    b'"' => out.push('"'),
                    b'\\' => out.push('\\'),
                    b'/' => out.push('/'),
                    b'b' => out.push('\u{0008}'),
                    b'f' => out.push('\u{000C}'),
                    b'n' => out.push('\n'),
                    b'r' => out.push('\r'),
                    b't' => out.push('\t'),
                    b'u' => {
                        let u1 = self.parse_hex4()?;
                        if (0xD800..=0xDBFF).contains(&u1) {
                            if !self.bytes[self.pos..].starts_with(b"\\u") {
                                return Err("JSON 字符串 UTF-16 代理对不完整".to_owned());
                            }
                            self.pos += 2;
                            let u2 = self.parse_hex4()?;
                            let cp = 0x10000
                                + (((u1 as u32 - 0xD800) << 10) | (u2 as u32 - 0xDC00));
                            let ch = char::from_u32(cp)
                                .ok_or_else(|| "JSON 无效 Unicode 码点".to_owned())?;
                            out.push(ch);
                        } else {
                            let ch = char::from_u32(u1 as u32)
                                .ok_or_else(|| "JSON 无效 Unicode 码点".to_owned())?;
                            out.push(ch);
                        }
                    }
                    _ => return Err(format!("JSON 未知转义字符 '\\{}'", esc as char)),
                }
            } else {
                // Read valid UTF-8 chunk directly up to next quote or backslash.
                let start = self.pos;
                while self.pos < self.bytes.len()
                    && self.bytes[self.pos] != b'"'
                    && self.bytes[self.pos] != b'\\'
                {
                    self.pos += 1;
                }
                let s = std::str::from_utf8(&self.bytes[start..self.pos])
                    .map_err(|_| "JSON 字符串包含非法 UTF-8".to_owned())?;
                out.push_str(s);
            }
        }
        Err("JSON 字符串未闭合".to_owned())
    }

    fn parse_hex4(&mut self) -> Result<u16, String> {
        if self.pos + 4 > self.bytes.len() {
            return Err("JSON \\u 转义长度不足".to_owned());
        }
        let s = std::str::from_utf8(&self.bytes[self.pos..self.pos + 4])
            .map_err(|_| "JSON \\u 转义非 ASCII".to_owned())?;
        self.pos += 4;
        u16::from_str_radix(s, 16).map_err(|_| format!("JSON \\u 转义非法: {s}"))
    }

    fn parse_number(&mut self) -> Result<JsonValue, String> {
        let start = self.pos;
        if self.peek() == Some(b'-') {
            self.pos += 1;
        }
        while self.pos < self.bytes.len()
            && matches!(
                self.bytes[self.pos],
                b'0'..=b'9' | b'.' | b'e' | b'E' | b'+' | b'-'
            )
        {
            self.pos += 1;
        }
        let s = std::str::from_utf8(&self.bytes[start..self.pos])
            .map_err(|_| "JSON 数字非 UTF-8".to_owned())?;
        let n = s
            .parse::<f64>()
            .map_err(|_| format!("JSON 数字解析失败: {s}"))?;
        Ok(JsonValue::Number(n))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_m92_manifest_with_hex_custom_decrypt_and_preview() {
        let mut tbl_hex = String::with_capacity(512);
        for i in 0..=255u8 {
            tbl_hex.push_str(&format!("{:02x}", i ^ 0x5A));
        }
        let json = format!(
            r#"{{
              "schema": "m92-manifest/v1",
              "id": "m92-custom-test",
              "name": "街机 · 自定义测试",
              "label": "自定义测试",
              "board": {{
                "banked": false,
                "vram_at_80000": true,
                "sprite_layout2": true,
                "sound_decrypt": "hook",
                "sound_decrypt_table_hex": "{tbl_hex}",
                "default_dsw": "0xFFBF"
              }},
              "preview": {{
                "coin_post_test_frame": 30,
                "sample_from_post_test": 120,
                "early_stop_post_test": 0,
                "max_frames": 560,
                "sample_step": 20
              }},
              "regions": {{
                "main": {{
                  "size": "0x100000",
                  "chunks": [
                    {{ "file": "prog_h0.bin", "crc": "0x12345678", "offset": "0x00001", "interleave": "odd" }},
                    {{ "names": ["prog_l0.bin", "alt_l0.bin"], "offset": 0, "interleave": "even" }}
                  ]
                }},
                "sound": {{ "size": "0x20000", "chunks": [ {{ "file": "snd.bin", "offset": 0 }} ] }},
                "tiles": {{ "size": "0x100000", "chunks": [ {{ "file": "tiles.bin", "offset": 0 }} ] }},
                "sprites": {{ "size": "0x200000", "chunks": [ {{ "file": "spr.bin", "offset": 0 }} ] }},
                "samples": {{ "size": "0x40000", "chunks": [ {{ "file": "pcm.bin", "offset": 0 }} ] }}
              }}
            }}"#
        );

        let m = M92Manifest::parse(&json, "fallback.zip").unwrap();
        assert_eq!(m.id, "m92-custom-test");
        assert_eq!(m.name, "街机 · 自定义测试");
        assert!(!m.config.banked);
        assert!(m.config.vram_at_80000);
        assert!(m.config.sprite_layout2);
        assert_eq!(m.config.sound_decrypt, SoundDecryptKind::Hook);
        assert_eq!(m.config.default_dsw, 0xFFBF);
        assert_eq!(m.custom_sound_decrypt.as_ref().unwrap()[0], 0x5A);
        assert_eq!(m.preview_hint.coin_post_test_frame, Some(30));
        assert_eq!(m.preview_hint.max_frames, 560);
        assert_eq!(m.main.chunks.len(), 2);
        assert_eq!(m.main.chunks[0].interleave_odd, Some(true));
        assert_eq!(m.main.chunks[0].crc, Some(0x12345678));
        assert_eq!(m.main.chunks[1].names, vec!["prog_l0.bin", "alt_l0.bin"]);
    }
}
