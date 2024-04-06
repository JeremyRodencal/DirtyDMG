#![no_std]
use core::mem;
use core::slice;
use dirtydmg_core::dmg::Dmg;
use dirtydmg_core::input::Button;

#[no_mangle]
pub extern "C" fn dmg_size() -> u32
{
    mem::size_of::<Dmg>() as u32
}

#[no_mangle]
pub extern "C" fn dmg_new(dmg_buffer:*mut Dmg, cart_rom: *const u8, cart_rom_size: u32, cart_ram: *mut u8, cart_ram_size: u32) -> i32{
    unsafe {
        *dmg_buffer = Dmg::new(
            slice::from_raw_parts_mut(cart_ram, cart_ram_size as usize), 
            slice::from_raw_parts(cart_rom, cart_rom_size as usize));
        match (*dmg_buffer).load_rom(
            slice::from_raw_parts(cart_rom, cart_rom_size as usize),
            slice::from_raw_parts_mut(cart_ram, cart_ram_size as usize)
        )
        {
            Ok(_) => {0},
            Err(x) => {x as i32}
        }
    }
}

#[no_mangle]
pub extern "C" fn dmg_update_button(dmg: *mut Dmg, btn: u32, pressed: bool) {
    unsafe{
        let button = match btn {
            0 => Button::A,
            1 => Button::B,
            2 => Button::Select,
            3 => Button::Start,
            4 => Button::Up,
            5 => Button::Down,
            6 => Button::Left,
            7 => Button::Right,
            _ => Button::Select,
        };
        (*dmg).input(button, pressed);
    }
}

#[no_mangle]
pub extern "C" fn dmg_run_to_frame(p_dmg: *mut Dmg, frame_data_ptr: *mut u8) -> bool{
    let mut have_frame = false; 
    let mut cycle_counter = 0;
    let cycle_limit = 69905 * 2u32;
    let line_data_size = unsafe {p_dmg.as_mut().unwrap().ppu.get_mut().line_buffer.pixeldata.len()};
    let frame_data = unsafe {slice::from_raw_parts_mut(frame_data_ptr, line_data_size * 144)};

    // loop until we render a frame, or we hit the cycle limit.
    while cycle_counter < cycle_limit {
        let dmg = unsafe { p_dmg.as_mut().unwrap() };
        dmg.update();
        cycle_counter += 4;
        let ppu = dmg.ppu.get_mut();

        // If a scanline has been rendered, shuffle it off to the c code.
        if ppu.line_pending
        {
            let y = ppu.line_y - 1;
            ppu.line_pending = false;
            let line_data_size = ppu.line_buffer.pixeldata.len();
            let start = line_data_size * (y as usize);
            let end = start + line_data_size;
            frame_data[start..end].copy_from_slice(&ppu.line_buffer.pixeldata[..]);

            // We have completed a frame, return.
            if y == 143 { 
                have_frame = true;
                break; 
            }
        }
    }
    have_frame
}
