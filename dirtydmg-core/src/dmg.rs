use crate::cpu::{Cpu};
use crate::ram::Ram;
use crate::bus::BusRW;
use crate::interrupt::{InterruptStatus, InterruptStatusState, InterruptStatusInterface};
use crate::cartrige::{Cartrige};
use crate::ppu::{PPU};
use crate::serial::{SerialUnit, SerialUnitState, SerialReg, SerialUnitInterface};
use crate::timer::{TimerUnit, TimerUnitState, TimerReg, TimerUnitUpdate};
use crate::input::{Gamepad, Button};
use crate::sound::Apu;

//DEBUG! should not stay!
// use std::io::stdout;
// use core::io::{Write, Read};
use core::cell::UnsafeCell;

pub struct Dmg<'a>{
    pub cpu: UnsafeCell<Cpu>,
    zero_page: UnsafeCell<Ram<127>>,
    ram: UnsafeCell<Ram<0x2000>>,
    isr: UnsafeCell<InterruptStatus>,
    cart: UnsafeCell<Cartrige<'a>>,
    pub ppu: UnsafeCell<PPU>,
    stu: SerialUnit,
    tu: TimerUnit,
    gamepad: UnsafeCell<Gamepad>,
    pub apu: UnsafeCell<Apu>,
}

impl <'a> BusRW for Dmg<'a>
{
    fn bus_write8(&mut self, addr:usize, value:u8) {
        unsafe{
            match addr {
                0x0000..=0x7FFF => {(*self.cart.get()).bus_write8(addr, value)}
                0x8000..=0x9FFF => {(*self.ppu.get()).bus_write8(addr, value)}
                0xA000..=0xBFFF => {(*self.cart.get()).bus_write8(addr, value)}
                0xC000..=0xDFFF => {(*self.ram.get()).bus_write8(addr, value)}
                0xFE00..=0xFE9F => {(*self.ppu.get()).bus_write8(addr, value)}
                0xFF00..=0xFF00 => {(*self.gamepad.get()).bus_write8(addr, value)}
                //bus.add_item(BusItem::new(0xFF01, 0xFF02, stu.clone()));
                0xFF04..=0xFF07 => {self.tu.bus_write8(addr, value)}
                0xFF0F..=0xFF0F => {(*self.isr.get()).bus_write8(addr, value)}
                0xFF10..=0xFF3F => {(*self.apu.get()).bus_write8(addr, value)}
                0xFF40..=0xFF4B => {(*self.ppu.get()).bus_write8(addr, value)}
                0xFF80..=0xFFFE => {(*self.zero_page.get()).bus_write8(addr, value)}
                0xFFFF..=0xFFFF => {(*self.isr.get()).bus_write8(addr, value)}
                _ => {}
            }
        }
    }

    fn bus_read8(&mut self, addr:usize) -> u8 {
        unsafe{
            match addr {
                0x0000..=0x7FFF => {(*self.cart.get()).bus_read8(addr)}
                0x8000..=0x9FFF => {(*self.ppu.get()).bus_read8(addr)}
                0xA000..=0xBFFF => {(*self.cart.get()).bus_read8(addr)}
                0xC000..=0xDFFF => {(*self.ram.get()).bus_read8(addr)}
                0xFE00..=0xFE9F => {(*self.ppu.get()).bus_read8(addr)}
                0xFF00..=0xFF00 => {(*self.gamepad.get()).bus_read8(addr)}
                //bus.add_item(BusItem::new(0xFF01, 0xFF02, stu.clone()));
                0xFF04..=0xFF07 => {self.tu.bus_read8(addr)}
                0xFF0F..=0xFF0F => {(*self.isr.get()).bus_read8(addr)}
                0xFF10..=0xFF3F => {(*self.apu.get()).bus_read8(addr)}
                0xFF40..=0xFF4B => {(*self.ppu.get()).bus_read8(addr)}
                0xFF80..=0xFFFE => {(*self.zero_page.get()).bus_read8(addr)}
                0xFFFF..=0xFFFF => {(*self.isr.get()).bus_read8(addr)}
                _ => {0xFF}
            }
        }
    }
}

impl <'a> InterruptStatusState for Dmg<'a> 
{

    #[inline(always)]
    fn read_reg(&self, reg:crate::interrupt::IsrReg) -> u8 {
        // TODO temporary unsafe while the system is converted over to the new trait setup.
        unsafe{
            (*self.isr.get()).read_reg(reg)
        }
    }

    #[inline(always)]
    fn write_reg(&mut self, reg:crate::interrupt::IsrReg, value: u8) {
        // TODO temporary unsafe while the system is converted over to the new trait setup.
        unsafe {
            (*self.isr.get()).write_reg(reg, value);
        }
    }
}

impl <'a> TimerUnitState for Dmg<'a>
{
    #[inline(always)]
    fn write_reg(&mut self, reg: TimerReg, value: u8) {
        self.tu.write_reg(reg, value);
    }

    #[inline(always)]
    fn read_reg(&self, reg: TimerReg) -> u8 {
        self.tu.read_reg(reg)
    }

    #[inline(always)]
    fn read_ticks_per_inc(&self) -> u16 {
        self.tu.read_ticks_per_inc()
    }

    #[inline(always)]
    fn write_ticks_per_inc(&mut self, value:u16) {
        self.tu.write_ticks_per_inc(value)
    }

    #[inline(always)]
    fn read_enabled(&self) -> bool {
        self.tu.read_enabled()
    }

    #[inline(always)]
    fn write_enabled(&mut self, value:bool) {
        self.tu.write_enabled(value);
    }

    #[inline(always)]
    fn read_tima_inc_counter(&self) -> u16 {
        self.tu.read_tima_inc_counter()
    }

    #[inline(always)]
    fn write_tima_inc_counter(&mut self, value:u16) {
        self.tu.write_tima_inc_counter(value);
    }

    #[inline(always)]
    fn read_div_inc_counter(&self) -> u16 {
        self.tu.read_div_inc_counter()
    }

    #[inline(always)]
    fn write_div_inc_counter(&mut self, value:u16) {
        self.tu.write_div_inc_counter(value);
    }
}

impl <'a> SerialUnitState for Dmg<'a> {
    #[inline(always)]
    fn read_reg(&self, reg:SerialReg) -> u8 {
        self.stu.read_reg(reg)
    }

    #[inline(always)]
    fn write_reg(&mut self, reg:SerialReg, value:u8) {
        self.stu.write_reg(reg, value);
    }

    #[inline(always)]
    fn read_output(&self) -> Option<u8> {
        self.stu.read_output()
    }

    #[inline(always)]
    fn write_output(&mut self, value:Option<u8>) {
        self.stu.write_output(value);
    }

    #[inline(always)]
    fn read_cycle_count(&self) -> u32 {
        self.stu.read_cycle_count()
    }

    #[inline(always)]
    fn write_cycle_count(&mut self, value:u32) {
        self.stu.write_cycle_count(value);
    }
}


impl <'a> Dmg<'a> {

    pub fn new(cart_ram: &'a mut [u8], cart_rom: &'a [u8]) -> Dmg<'a>{
        // components that will live on the bus
        let ram = UnsafeCell::new(Ram::<0x2000>::new(0xC000));
        let zero_page = UnsafeCell::new(Ram::<127>::new(0xFF80));
        let isr = UnsafeCell::new(InterruptStatus::new());
        let cart = UnsafeCell::new(Cartrige::new(cart_ram, cart_rom));
        let ppu = UnsafeCell::new(PPU::new());
        let gamepad =  UnsafeCell::new(Gamepad::new());
        let apu = UnsafeCell::new(Apu::new());

        let mut cpu = Cpu::new();
        cpu.reg.a = 0x01;
        cpu.reg.f = 0xB0;
        cpu.reg.b = 0;
        cpu.reg.c = 0x13;
        cpu.reg.e = 0xD8;
        cpu.reg.h = 0x01;
        cpu.reg.l = 0x4D;
        cpu.reg.sp = 0xFFFE;
        Dmg{
            cpu:UnsafeCell::new(cpu),
            zero_page,
            ram,
            isr,
            cart,
            ppu,
            stu: SerialUnit::new(),
            tu: TimerUnit::new(),
            gamepad,
            apu,
        }
    }

    // Attempts to load the specified rom file into the system.
    pub fn load_rom(&mut self, data: &'a [u8], ram: &'a mut[u8]) -> Result<(), u32>{
        self.cpu.get_mut().reg.pc = 0x100;
        self.cart.get_mut().load_rom(ram, data)
    }

    pub fn load_sram(&mut self, data: &[u8]){
        self.cart.get_mut().load_ram(data);
    }

    pub fn get_sram(&self, buffer: &mut [u8]){
        unsafe{
            (*self.cart.get()).get_ram(buffer);
        }
    }

    pub fn update(&mut self) {

        unsafe {
            let cpu = &mut *self.cpu.get();
            let isr = self.isr.get();
            let cycles = cpu.update(self);
            cpu.handle_interrupts(self, &mut *isr);
            (*self.ppu.get()).execute_ticks(cycles as u16 * 4, self, &mut *isr);
            <Self as SerialUnitInterface>::update(self, cycles as u32);
            // todo commented for nostd
            // if let Some(x) = stu.get_output() {
            //     print!("{} ", x as char);
            //     stdout().flush().unwrap();
            // };
            // Update the timer unit with cpu ticks (not machine cycles)
            <Self as TimerUnitUpdate<Dmg<'a>>>::update(self, cycles as u16 * 4);
            self.apu.get_mut().tick(cycles as u16 * 4);
        }
    }

    pub fn input(&mut self, btn:Button, pressed:bool) {
        if pressed {
            self.isr.get_mut().request_joypad();
            self.gamepad.get_mut().press_btn(btn);
        } else {
            self.gamepad.get_mut().release_btn(btn);
        }
    }

    // pub fn serialize<T>(&self, writer: &mut T)
    //     where T: Write
    // {
    //     // Serialize ram items into the writer.
    //     self.zero_page.as_ref().borrow().serialize(writer);
    //     self.ram.as_ref().borrow().serialize(writer);
    //     self.cpu.serialize(writer);
    //     self.isr.as_ref().borrow().serialize(writer);
    //     self.cart.as_ref().borrow().serialize(writer);
    //     self.ppu.as_ref().borrow().serialize(writer);
    //     self.tu.as_ref().borrow().serialize(writer);
    //     self.apu.as_ref().borrow().serialize(writer);
    // }

    // pub fn deserialize<T>(&mut self, reader: &mut T)
    //     where T: Read 
    // {
    //     // Serialize ram items into the writer.
    //     self.zero_page.as_ref().borrow_mut().deserialize(reader);
    //     self.ram.as_ref().borrow_mut().deserialize(reader);
    //     self.cpu.deserialize(reader);
    //     self.isr.as_ref().borrow_mut().deserialize(reader);
    //     self.cart.as_ref().borrow_mut().deserialize(reader);
    //     self.ppu.as_ref().borrow_mut().deserialize(reader);
    //     self.tu.as_ref().borrow_mut().deserialze(reader);
    //     self.apu.as_ref().borrow_mut().deserialize(reader);
    // }
}

// impl Default for Dmg {
//     fn default() -> Self {
//         Self::new()
//     }
// }
