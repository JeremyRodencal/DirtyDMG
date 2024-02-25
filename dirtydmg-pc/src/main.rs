#![allow(
    clippy::bool_comparison,
)]

use std::io::{ErrorKind, Write};
use std::io::Read;
use std::fs;
use std::time::{Instant, Duration};

extern crate sdl2;

use sdl2::pixels::{Color, PixelFormatEnum};
use sdl2::event::Event;
use sdl2::rect::{Rect};
use sdl2::surface::Surface;
use sdl2::keyboard::Keycode;
use sdl2::audio::{AudioSpecDesired, AudioQueue};
use sdl2::joystick::*;

use dirtydmg_core::dmg::Dmg;
use dirtydmg_core::input::Button;
use dirtydmg_core::interface::ScanlineBuffer;
use dirtydmg_core::sound::AudioChannel;

use crate::input::HatSwitchHandler;

mod input;

fn load_file(filepath: &str) -> Result<Vec<u8>, std::io::Error>
{
    let mut rom_file = fs::File::open(filepath)?;
    let meta = rom_file.metadata()?;
    
    // If the file is too larger
    if meta.len() > (8 * 1024 * 1024) {
        return Err(std::io::Error::new(ErrorKind::Other, "ROM file is too large."));
    }
    else if meta.len() < 32 * 1024 {
        return Err(std::io::Error::new(ErrorKind::Other, "ROM file is too small."));
    }

    let mut rom_data: Vec<u8> = Vec::new();
    rom_file.read_to_end(&mut rom_data).unwrap();

    Ok(rom_data)
}

fn load_sram(filepath: &str) -> Result<Vec<u8>, std::io::Error>{
    let mut ram_file = fs::File::open(filepath)?;
    let meta = ram_file.metadata()?;

    if meta.len() >  (1024 * 1024) {
        return Err(std::io::Error::new(ErrorKind::Other, "ram file is too large."));
    }

    let mut ram_data: Vec<u8> = Vec::new();
    let size = ram_file.read_to_end(&mut ram_data).unwrap_or(0);

    if size == meta.len() as usize{
        Ok(ram_data)
    }
    else {
        Err(std::io::Error::new(ErrorKind::Other, "Failed to load sram data."))
    }
}

fn save_sram(filepath: &str, data: &[u8]){
    let sram_file = fs::OpenOptions::new()
        .write(true)
        .truncate(true)
        .create(true)
        .open(filepath);
    if let Ok(mut sram_file) = sram_file{
        sram_file.write_all(data).unwrap_or_default();
    }
}

fn save_state_to_disk(filepath: &str, data: &[u8])
{
    let save_file = fs::OpenOptions::new()
        .write(true)
        .truncate(true)
        .create(true)
        .open(filepath);
    if let Ok(mut save_file) = save_file{
        save_file.write_all(data).unwrap_or_default();
    }
}

fn load_state_from_disk(filepath: &str) -> Result<Vec<u8>, std::io::Error>
{
    let mut state_file = fs::File::open(filepath)?;
    let mut state_data: Vec<u8> = Vec::new();
    state_file.read_to_end(&mut state_data).unwrap_or(0);
    Ok(state_data)
}

struct DmgSurfaceRenderer {
    surface: Surface<'static>,
    colors: [Color;4]
}

impl DmgSurfaceRenderer{
    fn new(format:PixelFormatEnum) -> DmgSurfaceRenderer{
        let surface = Surface::new(160, 144, format).unwrap();
        let colors: [Color;4] = [
            Color{r: 255, g:255, b:255, a: 0},
            Color{r: 170, g:170, b:170, a: 0},
            Color{r: 85,  g:85,  b: 85, a: 0},
            Color{r: 0,   g:0,   b: 0,  a: 0},
        ];
        DmgSurfaceRenderer{
            surface,
            colors
        }
    }

    fn draw_line(&mut self, buffer: &ScanlineBuffer, y: i32) { 
        let mut x = 0;
        for pixelpack in buffer.pixeldata{
            for sub_pixel in 0..4{
                self.surface.fill_rect(
                    Rect::new(x, y, 1, 1),
                    self.colors[((pixelpack >> (2 * sub_pixel))&0b11) as usize]
                ).unwrap();
                x += 1
            }
        }
    }
}

fn terrible_input_proc(dmg: &mut Dmg, key:Keycode, pressed:bool){
    // Emulator button processing
    let btn = match key {
        Keycode::Z => {Some(Button::B)}
        Keycode::X => {Some(Button::A)}
        Keycode::Return | Keycode::Return2 => {Some(Button::Start)}
        Keycode::C => {Some(Button::Select)}
        Keycode::Up => {Some(Button::Up)}
        Keycode::Down => {Some(Button::Down)}
        Keycode::Left => {Some(Button::Left)}
        Keycode::Right => {Some(Button::Right)}
        _ => None
    };
    if let Some(b) = btn {
        dmg.input(b, pressed);
    }

    if pressed == true{
        // UI processing
        let channel_toggle = match key {
            Keycode::Num1 => {Some(AudioChannel::Channel1)}
            Keycode::Num2 => {Some(AudioChannel::Channel2)}
            Keycode::Num3 => {Some(AudioChannel::Channel3)}
            Keycode::Num4 => {Some(AudioChannel::Channel4)}
            _ => None
        };
        // TODO CHANNEL TOGGLE DISABLED.
        // if let Some(x) = channel_toggle{
        //     dmg.apu.as_ref().borrow_mut().user_set_channel_enable_toggle(x);
        // }
    }
}

fn terrible_joypad_btn_proc(dmg: &mut Dmg, _which:u32, btn_idx:u8, down:bool){
    println!("btn {}", btn_idx);
    let btn = match btn_idx {
        0 => {Some(Button::A)},
        2 => {Some(Button::B)},
        9 => {Some(Button::Start)},
        8 => {Some(Button::Select)},
        11 => {Some(Button::Up)}
        12 => {Some(Button::Down)}
        13 => {Some(Button::Left)}
        14 => {Some(Button::Right)}
        _ => None
    };
    if let Some(b) = btn {
        dmg.input(b, down);
    }
}

fn terrible_hat_change_proc(dmg: &mut Dmg, hat_handler: &input::HatSwitchHandler)
{
    if let Some(pressed) = hat_handler.up_changed(){
        dmg.input(Button::Up, pressed);
    }
    if let Some(pressed) = hat_handler .down_changed(){
        dmg.input(Button::Down, pressed);
    }
    if let Some(pressed) = hat_handler .left_changed(){
        dmg.input(Button::Left, pressed);
    }
    if let Some(pressed) = hat_handler .right_changed(){
        dmg.input(Button::Right, pressed);
    }
}

fn main() {

    println!("DMG Size is: {}", std::mem::size_of::<Dmg>());

    let args:Vec<String> = std::env::args().collect();
    if args.len() < 2 {
        println!("At least one command line argument must be provided.");
        return;
    }
    let path = &args[1];
    println!("ROM PATH: {}", path);

    // Load the rom into the DMG.
    let rom_data = load_file(path).unwrap_or(vec!());
    if rom_data.len() == 0
    {
        println!("Error loading rom file: {}", path);
        return;
    }

    let ram_filepath = path.to_owned() + ".sram";
    let max_ram_size:usize = 1024 * 32;
    let mut ram_data = load_sram(&ram_filepath).unwrap_or(vec!(0u8; max_ram_size));
    // let state_filepath = path.to_owned() + "_1.state";

    let mut fake_ram = [0u8];
    let fake_rom = [0u8];
    let mut dmg = Dmg::new(&mut fake_ram, &fake_rom);
    dmg.load_rom(&rom_data, &mut ram_data).unwrap();

    let scale = 4;

    // SDL stuff
    let context = sdl2::init().unwrap();
    let video = context.video().unwrap();
    let audio = context.audio().unwrap();
    let joystick = context.joystick().unwrap();
    let mut hat_tracker = HatSwitchHandler::new();

    let mut _joy:Option<Joystick> = None;
    if let Ok(x) = joystick.num_joysticks(){
        println!("Found {} joysticks", x);
        if x > 0 {
            if let Ok(j) = joystick.open(0){
                println!("Openned joystick {}", j.guid());
                _joy = Some(j);
            }
        }
    }
    // if let Some(joystick) = joy {
    //     println!("Joystick GUID: {}", joystick.guid());
    // }

    let desired_spec = AudioSpecDesired {
        freq: Some(44100),
        channels: Some(2),  // stereo
        samples: Some(512)       // default sample size
    };
    let audio_queue:AudioQueue<i8> = audio.open_queue(
        None,
        &desired_spec).unwrap();
    println!("Frequency = {}", audio_queue.spec().freq);
    println!("Buffer size = {}", audio_queue.spec().samples);
    audio_queue.resume();

    let window = video.window("Dirty DMG", 160 * scale, 144 * scale)
        .position_centered()
        .build()
        .unwrap();
    let mut event_pump = context.event_pump().unwrap();
    let mut canvas = window.into_canvas()
        .accelerated()
        .build()
        .unwrap();
    canvas.clear();
    canvas.present();

    let mut surface_buffer = DmgSurfaceRenderer::new(canvas.default_pixel_format());
    let tc = canvas.texture_creator();
    let mut framecount = 0;
    let mut timer = Instant::now();
    let mut quit = false;
    let mut buf = Vec::<i8>::new();
    let mut save_state = [0u8; 1024*32];
    loop {
        while audio_queue.size() > 512 {
           std::thread::sleep(Duration::from_millis(1));
        }
        dmg.update();

        if let Some((left, right)) = dmg.apu.get_mut().get_sample() {
            buf.push(left);
            buf.push(right);
            if buf.len() >= 512 {
                audio_queue.queue_audio(&buf).unwrap();
                buf.clear();
            }
        }

        // if there is a pending line to draw
        if dmg.ppu.get_mut().line_pending {
            let mut ppu = dmg.ppu.get_mut();
            let y = ppu.line_y - 1;
            ppu.line_pending = false;
            surface_buffer.draw_line(&ppu.line_buffer, y as i32);
            drop(ppu);
            if y == 143 {
                let tex = tc.create_texture_from_surface(&surface_buffer.surface).unwrap();
                canvas.copy(&tex, None, None).unwrap();
                canvas.present();
                framecount += 1;
                if framecount == 100 {
                    println!("100 frames in {} seconds for {} fps", timer.elapsed().as_secs_f32(), 100f64/timer.elapsed().as_secs_f64());
                    timer = Instant::now();
                    framecount = 0;
                }
                for event in event_pump.poll_iter() {
                    match event {
                        Event::Quit {..} |
                        Event::KeyDown { keycode: Some(Keycode::Escape), .. } => { 
                            quit = true;
                        },
                        Event::KeyUp {keycode: Some(Keycode::F5), ..} => {
                            // let mut writer = &mut save_state[..];
                            // dmg.serialize(&mut writer);
                            // save_state_to_disk(&state_filepath, &save_state);
                        }
                        Event::KeyUp {keycode: Some(Keycode::F8), ..} => {
                            // if let Ok(data) = load_state_from_disk(&state_filepath){
                            //     let mut reader = &data[..];
                            //     dmg.deserialize(&mut reader);
                            // }
                        }
                        Event::KeyUp   { keycode: Some(key), .. } => { 
                            terrible_input_proc(&mut dmg, key, false);
                        },
                        Event::KeyDown   { keycode: Some(key), .. } => { 
                            terrible_input_proc(&mut dmg, key, true);
                        },
                        Event::JoyButtonDown{timestamp:_, which, button_idx} => {
                            terrible_joypad_btn_proc(&mut dmg, which, button_idx, true);
                        },
                        Event::JoyButtonUp{timestamp:_, which, button_idx} => {
                            terrible_joypad_btn_proc(&mut dmg, which, button_idx, false);
                        },
                        Event::JoyHatMotion { state, .. } => {
                            hat_tracker.update(state);
                            terrible_hat_change_proc(&mut dmg, &hat_tracker);
                        }
                        _ => {}
                    }
                }
            }
        }
        
        if quit {
            let mut sram = Vec::new();
            dmg.get_sram(&mut sram);

            // Save sram if there was any.
            if sram.is_empty() == false {
                save_sram(&ram_filepath, &sram);
            }
            return;
        }
    }
}