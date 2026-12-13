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
        "Gameplay audio: peak={}, active_frames={}/900, unk=({},{}), vc={:#06x} | snd={}",
        game_audio_peak,
        game_audio_active,
        dbg.unknown_main_ops,
        dbg.unknown_sound_ops,
        dbg.videocontrol,
        core.sound_debug_info(),
    );
    assert_eq!(dbg.unknown_main_ops, 0);
    assert_eq!(dbg.unknown_sound_ops, 0);
    assert!(game_audio_peak > 1000, "游戏期应输出有效 FM/PCM 音频");
    assert!(game_audio_active > 500, "游戏期应持续输出音频");
}

#[test]
#[ignore]
fn profile_stage1_combat_natural_vs_high() {
    use m92_emu::CpuMode;
    let rom_path = std::env::var("M92_TEST_ROM").expect("M92_TEST_ROM");
    let file = File::open(&rom_path).unwrap();
    let cart = rom::prepare_from_reader(file, "nbbatman.zip").unwrap();

    for mode in [CpuMode::Natural, CpuMode::HighPerformance] {
        let mut core = M92Core::new(cart.clone());
        core.set_cpu_mode(mode);
        // Boot to title (~1100 frames with calibrated V33), then coin, start, select, walk right into enemies!
        for f in 1..=2600 {
            let mut input = ArcadeInput::default();
            if (1110..1118).contains(&f) || (1130..1138).contains(&f) {
                input.system |= inp::SYS_COIN1;
            }
            if (1155..1165).contains(&f) {
                input.system |= inp::SYS_START1;
            }
            if (1230..1240).contains(&f) || (1290..1300).contains(&f) {
                input.p1 |= inp::BTN1;
            }
            if f >= 1500 {
                if (f / 40) % 3 != 2 {
                    input.p1 |= inp::RIGHT;
                }
                if (f / 8) % 2 == 0 {
                    input.p1 |= inp::BTN1;
                }
                if (f % 90) < 6 {
                    input.p1 |= inp::BTN2;
                }
            }
            core.set_input(input);
            let t0 = Instant::now();
            let dma_before = core.dma_triggers();
            core.step_frame(true);
            core.clear_audio();
            let us = t0.elapsed().as_micros();
            if f == 1500 {
                // reset window
            }
            if f >= 1800 && f % 120 == 0 {
                // print snapshot
                let _ = (dma_before, us);
            }
        }
        // Now measure 600 frames of active Stage 1 combat (2601..3200)
        let dma0 = core.dma_triggers();
        let (mt0, ms0, st0, ss0) = core.cpu_cycle_stats();
        let t_combat = Instant::now();
        let mut max_us = 0u128;
        let mut dma_per_window = Vec::new();
        let mut win_dma0 = dma0;
        let mut sum_vid = 0u64;
        let mut sum_main = 0u64;
        let mut sum_snd = 0u64;
        let mut sum_ym = 0u64;
        let mut sum_ga = 0u64;
        for f in 2601..=3200 {
            let mut input = ArcadeInput::default();
            if (f / 30) % 2 == 0 {
                input.p1 |= inp::RIGHT;
            } else {
                input.p1 |= inp::LEFT;
            }
            if (f / 6) % 2 == 0 {
                input.p1 |= inp::BTN1;
            }
            if (f % 45) < 5 {
                input.p1 |= inp::BTN1 | inp::BTN2;
            }
            core.set_input(input);
            let tf = Instant::now();
            let p = core.step_frame_profiled(true);
            core.clear_audio();
            let us = tf.elapsed().as_micros();
            sum_vid += p.video_ns;
            sum_main += p.main_cpu_ns;
            sum_snd += p.sound_cpu_ns;
            sum_ym += p.ym2151_ns;
            sum_ga += p.ga20_ns;
            if us > max_us {
                max_us = us;
            }
            if f % 60 == 0 {
                let d = core.dma_triggers() - win_dma0;
                win_dma0 = core.dma_triggers();
                dma_per_window.push(d);
            }
            if mode == CpuMode::Natural && f == 2900 {
                if let Ok(out_path) = std::env::var("M92_DUMP_PPM") {
                    let fb = core.framebuffer_rgba();
                    let mut ppm = Vec::with_capacity(320 * 240 * 3 + 32);
                    ppm.extend_from_slice(b"P6\n320 240\n255\n");
                    for px in fb.chunks_exact(4) {
                        ppm.push(px[0]);
                        ppm.push(px[1]);
                        ppm.push(px[2]);
                    }
                    let _ = std::fs::write(&out_path, ppm);
                }
            }
        }
        let elapsed = t_combat.elapsed();
        let total_dma = core.dma_triggers() - dma0;
        let (mt1, ms1, st1, ss1) = core.cpu_cycle_stats();
        let m_skip_pct = 100.0 * (ms1 - ms0) as f64 / (mt1 - mt0).max(1) as f64;
        let s_skip_pct = 100.0 * (ss1 - ss0) as f64 / (st1 - st0).max(1) as f64;

        // Also measure 300 unprofiled frames (`step_frame(true)`) without `Instant::now()` overhead!
        let t_unprof = Instant::now();
        let mut unprof_max = 0u128;
        for f in 3201..=3500 {
            let mut input = ArcadeInput::default();
            if (f / 30) % 2 == 0 {
                input.p1 |= inp::RIGHT;
            } else {
                input.p1 |= inp::LEFT;
            }
            if (f / 6) % 2 == 0 {
                input.p1 |= inp::BTN1;
            }
            core.set_input(input);
            let tf = Instant::now();
            core.step_frame(true);
            core.clear_audio();
            let us = tf.elapsed().as_micros();
            if us > unprof_max {
                unprof_max = us;
            }
        }
        let unprof_avg = t_unprof.elapsed().as_micros() as f64 / 300.0;

        println!(
            "[{mode:?}] unprof avg={:.0}us max={}us | prof avg={:.0}us max={}us (vid={:.0} main={:.0} snd={:.0} ym={:.0} ga20={:.0}) | spin_skip main={:.1}% snd={:.1}% | DMA={}/600 {:?}",
            unprof_avg,
            unprof_max,
            elapsed.as_micros() as f64 / 600.0,
            max_us,
            sum_vid as f64 / 600_000.0,
            sum_main as f64 / 600_000.0,
            sum_snd as f64 / 600_000.0,
            sum_ym as f64 / 600_000.0,
            sum_ga as f64 / 600_000.0,
            m_skip_pct,
            s_skip_pct,
            total_dma,
            dma_per_window
        );
    }
}
