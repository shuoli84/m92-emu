//! Native ROM regression verification harness (ignored by default; requires `rom-loader` + `M92_TEST_ROM`).
//!
//! Run with:
//! `M92_TEST_ROM=/path/to/nbbatman.zip cargo test --release --features rom-loader --test rom_verify -- --ignored --nocapture`

#![cfg(feature = "rom-loader")]

use m92_emu::{inp, rom, ArcadeInput, M92Core};
use std::fs::File;
use std::time::Instant;

#[test]
#[ignore]
fn verify_rom_boot_gameplay_and_audio() {
    let rom_path = std::env::var("M92_TEST_ROM")
        .expect("请设置 M92_TEST_ROM 指向本地合法的 Irem M92 ROM ZIP 路径");

    let t0 = Instant::now();
    let file = File::open(&rom_path).expect("无法打开 ROM ZIP");
    let cart = rom::prepare_from_reader(file, "nbbatman.zip").expect("解析 M92 ROM 失败");
    println!(
        "Loaded ROM in {:?}: id={}, hash={:#018x}, main={}KB, snd={}KB, tiles={}KB, spr={}KB, pcm={}KB",
        t0.elapsed(),
        cart.default_id,
        cart.rom_hash,
        cart.main_rom.len() / 1024,
        cart.sound_rom.len() / 1024,
        cart.tiles_4bpp.len() / 1024,
        cart.sprites_4bpp.len() / 1024,
        cart.samples_rom.len() / 1024,
    );

    let encoded = cart.encode();
    let decoded = rom::PreparedM92Cartridge::decode(&encoded).expect("M92C1 解码失败");
    assert_eq!(decoded.rom_hash, cart.rom_hash);

    let mut core = M92Core::new(decoded);

    let t_run = Instant::now();
    for _ in 1..=1700 {
        core.set_input(ArcadeInput::default());
        core.step_frame(false);
        core.clear_audio();
    }
    println!(
        "1700 attract frames in {:?} ({:.1} fps)",
        t_run.elapsed(),
        1700.0 / t_run.elapsed().as_secs_f64(),
    );

    let mut game_audio_peak = 0i32;
    let mut game_audio_active = 0usize;
    for f in 1701..=2600 {
        let mut input = ArcadeInput::default();
        if (1710..1718).contains(&f) || (1728..1736).contains(&f) {
            input.system |= inp::SYS_COIN1;
        }
        if (1755..1765).contains(&f) {
            input.system |= inp::SYS_START1;
        }
        if (1830..1838).contains(&f) {
            input.p1 |= inp::RIGHT;
        }
        if (1860..1870).contains(&f) || (1920..1930).contains(&f) {
            input.p1 |= inp::BTN1;
        }
        if (2100..2580).contains(&f) {
            input.p1 |= inp::RIGHT;
            if (f / 14) % 2 == 0 {
                input.p1 |= inp::BTN1;
            }
        }
        core.set_input(input);
        core.step_frame(false);
        let peak = core
            .audio_samples()
            .iter()
            .map(|&s| i32::from(s).abs())
            .max()
            .unwrap_or(0);
        if peak > 32 {
            game_audio_active += 1;
        }
        if peak > game_audio_peak {
            game_audio_peak = peak;
        }
        core.clear_audio();
    }

    let dbg = core.debug_snapshot();
    println!(
        "Gameplay audio: peak={}, active_frames={}/900, unk=({},{}), vc={:#06x}",
        game_audio_peak,
        game_audio_active,
        dbg.unknown_main_ops,
        dbg.unknown_sound_ops,
        dbg.videocontrol,
    );
    assert_eq!(dbg.unknown_main_ops, 0);
    assert_eq!(dbg.unknown_sound_ops, 0);
    assert!(game_audio_peak > 1000, "游戏期应输出有效 FM/PCM 音频");
    assert!(game_audio_active > 500, "游戏期应持续输出音频");
}
