use m92_emu::{rom, ArcadeInput, M92Core, SCREEN_H, SCREEN_W};

#[test]
fn demo_board_boots_renders_and_roundtrips_cache() {
    let cart = rom::build_demo_cartridge();
    let encoded = cart.encode();
    let decoded = rom::PreparedM92Cartridge::decode(&encoded).expect("M92C1 缓存解码失败");
    assert_eq!(decoded.default_id, cart.default_id);
    assert_eq!(decoded.rom_hash, cart.rom_hash);
    assert_eq!(decoded.main_rom.len(), cart.main_rom.len());
    assert_eq!(decoded.tiles_4bpp.len(), cart.tiles_4bpp.len());

    let mut core = M92Core::new(decoded);
    for _ in 0..30 {
        core.set_input(ArcadeInput::default());
        core.step_frame(false);
        core.clear_audio();
    }

    let dbg = core.debug_snapshot();
    assert_eq!(dbg.unknown_main_ops, 0, "演示板主 CPU 不应出现未知指令");
    assert_eq!(dbg.unknown_sound_ops, 0, "演示板音频 CPU 不应出现未知指令");

    let fb = core.framebuffer_rgba();
    assert_eq!(fb.len(), SCREEN_W * SCREEN_H * 4);
    let unique_colors = {
        let mut seen = std::collections::HashSet::new();
        for px in fb.chunks_exact(4).step_by(17) {
            seen.insert((px[0], px[1], px[2]));
        }
        seen.len()
    };
    assert!(
        unique_colors >= 4,
        "演示板应渲染出多色像素图案，实际颜色数: {unique_colors}"
    );
}
