# m92-emu

纯 Rust 零 C/FFI 编写的 **Irem M92** 街机模拟器核心库，完整支持原生桌面目标与 `wasm32-unknown-unknown`。默认特性下**零外部依赖**，仅依赖 Rust 标准库即可编译运行。

> 本仓库仅包含开源硬件仿真代码与极简 NEC V33 开源演示板，**不包含任何受版权保护的商业街机 ROM 文件**。

## 硬件架构支持

- **主 CPU**：纯 Rust **NEC V33**（9.0 MHz，16 位总线，支持 `0x20` 端口 128 KB Bank 切换、`0xE0000..0xEFFFF` 64 KB 主内存及完整 8086/80186/V30/V33 指令集）
- **音频 CPU**：纯 Rust **NEC V35**（14.318181 MHz，内置 12 套 Irem M92 256 字节指令解密表、8 组内部寄存器库、IDA/SFR 映射、内部定时器 `TM0/MD0/TM1/MD1/INTTB`、优先级中断控制器与 `FINT`/`RETRBI`/`BRKCS`/`TSKSW`/`BTCLR` 等专有指令）
- **中断控制器**：NEC **uPD71059C**（Intel 8259A 兼容，`IR0` VBLANK、`IR1` DMA 完成、`IR2` 光栅中断、`IR3` 音频 CPU 回传）
- **视频子系统**：Nanao **GA21 / GA22 / GA23**（`320 × 240` @ ~60.01 Hz、3 层 8×8 4bpp 卷轴背景、`512×512` / `1024×512` 宽图、行卷轴 `0xDF400`/`0xDF800`/`0xDFC00`、3 组前/后景像素优先级切分、多列多行 16×16 精灵硬件分层 DMA 与前向遮挡平面、8192 色 xBGR555 双缓冲调色板、逐行光栅渲染）
- **音频子系统**：Yamaha **YM2151 (OPM)** 8 声道 4 算子 FM 合成器 + Nanao **GA20** 4 声道 8-bit PCM 采样芯片，混音输出 `44,100 Hz` 立体声 `i16` PCM
- **缓存与联机**：支持二进制 `M92C1` 预处理缓存编解码（`PreparedM92Cartridge::encode` / `decode`），并提供确定性 `ram_crc16()` 用于帧同步（Lockstep）双打联机校验

## Cargo Features

| Feature | 外部依赖 | 说明 |
| --- | --- | --- |
| `default`（空） | **0 个** | 仅包含完整模拟器核心、`m92-manifest/v1` 零依赖 JSON 解析器、`M92C1` v1/v2 二进制缓存编解码与开源演示板 |
| `rom-loader` | `crc32fast`, `zip` | 启用 4 层免改引擎动态加载器：直接 `.m92` 卡带、外置/内嵌 `m92-manifest.json`、内置全量 40 套 M92 原版表（CRC + 文件名兜底）、启发式自动识别与 V35 解密表猜测 |

## 动态加载架构（新增/改版游戏无需修改模拟器）

`rom::prepare_from_reader` 与 `rom::prepare_from_reader_with_manifest` 按以下优先级加载游戏，**后续发布新游戏、区域版、汉化版或改版均无需重新编译模拟器**：

1. **自描述二进制卡带 `.m92`（`M92C1` v2）**：直接包含板卡配置、自定义 256 字节 V35 解密表、预览抓取参数与预解码 ROM 数据段，可直接挂载或放入 `.zip` 内。
2. **声明式清单 `m92-manifest.json` / `manifest.json`（`m92-manifest/v1`）**：可随 ROM 打包进 `.zip`，或由宿主通过 `prepare_from_reader_with_manifest` 外部注入，支持自定义 `board`（含可选 512 字符十六进制 `sound_decrypt_table_hex` 或 `"auto"` 自动识别）、`preview` 参数与 `regions`（`flat`/`even`/`odd` 分片映射）。
3. **内置全量 40 套 Irem M92 原版映射表**（`src/catalog.rs`，零商业数据）：覆盖 *Ninja Baseball Bat Man*（《忍者棒球》）、*Hook*（《铁钩船长》）、*In The Hunt*（《海底大战争》）、*Undercover Cops*（《暴力刑警》）、*R-Type Leo*（《异形战机 Leo》）、*Gunforce / Gun Force II*（《武装警察 1/2》）、*Blade Master*（《刃之大师》）、*Lethal Thunder*（《雷霆战机》）、*Mystic Riders*（《魔法警备队》）、*Major Title 2 / Skins Game*、*Superior / Perfect Soldiers*、*Dream Soccer '94* 等全部标准 M92 商业版，先按 CRC 精确匹配，未命中时自动降级按文件名匹配（直接兼容改版/汉化版）。
4. **未知 M92 `.zip` 启发式兜底**：自动按 Irem 芯片命名约定拼装各分区，并对 V35 复位向量与中断向量表打分自动匹配音效解密表。

### `m92-manifest.json` 示例

```json
{
  "schema": "m92-manifest/v1",
  "id": "m92-mygame",
  "name": "街机 · 自定义游戏",
  "label": "MYGAME",
  "board": {
    "banked": false,
    "vram_at_80000": false,
    "sprite_layout2": false,
    "sound_decrypt": "auto",
    "default_dsw": "0xFFBF"
  },
  "preview": {
    "coin_post_test_frame": 30,
    "sample_from_post_test": 120,
    "early_stop_post_test": 0,
    "max_frames": 560,
    "sample_step": 20
  },
  "regions": {
    "main":    { "size": "0x100000", "chunks": [ { "file": "h0.rom", "offset": "0x00001", "interleave": "odd" }, { "file": "l0.rom", "offset": "0x00000", "interleave": "even" } ] },
    "sound":   { "size": "0x20000",  "chunks": [ { "file": "sh0.rom", "offset": "0x00001", "interleave": "odd" }, { "file": "sl0.rom", "offset": "0x00000", "interleave": "even" } ] },
    "tiles":   { "size": "0x100000", "chunks": [ { "file": "c0.rom", "offset": "0x00000" }, { "file": "c1.rom", "offset": "0x40000" }, { "file": "c2.rom", "offset": "0x80000" }, { "file": "c3.rom", "offset": "0xC0000" } ] },
    "sprites": { "size": "0x400000", "chunks": [ { "file": "000.rom", "offset": "0x000000" }, { "file": "010.rom", "offset": "0x100000" }, { "file": "020.rom", "offset": "0x200000" }, { "file": "030.rom", "offset": "0x300000" } ] },
    "samples": { "size": "0x80000",  "chunks": [ { "file": "da.rom", "offset": "0x00000" } ] }
  }
}
```

## 快速上手

```rust
use m92_emu::{ArcadeInput, M92Core, SCREEN_H, SCREEN_W, rom};

// 运行内置开源演示板（或使用 `rom::prepare_from_reader` 加载 `.zip` ROM）
let cart = rom::build_demo_cartridge();
let mut core = M92Core::new(cart);

core.set_input(ArcadeInput::default());
core.step_frame(false);

let rgba: &[u8] = core.framebuffer_rgba(); // 320 * 240 * 4 (RGBA8)
let pcm: &[i16] = core.audio_samples();    // 44,100 Hz 立体声交错采样
core.clear_audio();
```

## 构建与测试

```bash
# 1. 默认（零依赖）单元测试与开源演示板集成测试
cargo test

# 2. 启用 rom-loader 特性测试
cargo test --features rom-loader

# 3. 校验 wasm32-unknown-unknown 交叉编译
cargo check --target wasm32-unknown-unknown
cargo check --target wasm32-unknown-unknown --features rom-loader

# 4. 可选：使用本地合法 ROM 进行端到端启动、选角、实战与音频回归测试
M92_TEST_ROM=/path/to/nbbatman.zip cargo test --release --features rom-loader --test rom_verify -- --ignored --nocapture
```

## 开源许可与致谢

本项目采用 **MIT OR Apache-2.0** 双许可协议开源（详见 [LICENSE-MIT](LICENSE-MIT) 与 [LICENSE-APACHE](LICENSE-APACHE)）。

硬件寄存器地址映射、V35 解密表及 GA20 / GA21-23 / uPD71059C 行为规格参考开源 [MAME](https://github.com/mamedev/mame) 项目（BSD-3-Clause）公开硬件资料独立实现。
