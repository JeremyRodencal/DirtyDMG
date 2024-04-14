use crate::cpu::{Cpu, CpuInterface, CpuMode, CpuState, Register, RegsState};
use crate::ram::Ram;
use crate::bus::BusRW;
use crate::interrupt::{InterruptStatus, InterruptStatusState, InterruptStatusInterface};
use crate::cartrige::{Cartrige};
use crate::ppu::{OamDma, OamDmaInterface, OamDmaState, OamWrite, OAM_DMA_REGISTER_ADDRESS, PPU};
use crate::serial::{SerialUnit, SerialUnitState, SerialReg, SerialUnitInterface};
use crate::timer::{TimerUnit, TimerUnitState, TimerReg, TimerUnitUpdate};
use crate::input::{Gamepad, Button};
use crate::sound::Apu;

//DEBUG! should not stay!
// use std::io::stdout;
// use core::io::{Write, Read};
use core::cell::UnsafeCell;

pub struct Dmg<'a>{
    pub cpu: Cpu,
    zero_page: Ram<127>,
    ram: Ram<0x2000>,
    isr: UnsafeCell<InterruptStatus>,
    cart: UnsafeCell<Cartrige<'a>>,
    pub ppu: PPU,
    stu: SerialUnit,
    tu: TimerUnit,
    gamepad: Gamepad,
    pub apu: Apu,
    dma: OamDma
}

impl <'a> OamWrite for Dmg<'a>
{
    #[inline(always)]
    fn write_oam(&mut self, index: u8, value: u8) {
        self.ppu.write_oam(index, value);
    }
}

impl <'a> OamDmaState for Dmg<'a>
{
    #[inline(always)]
    fn read_ticks(&self) -> u8 {
        self.dma.read_ticks()
    }

    #[inline(always)]
    fn write_ticks(&mut self, value:u8) {
        self.dma.write_ticks(value);
    }

    #[inline(always)]
    fn read_src(&self) -> u16 {
        self.dma.read_src()
    }

    #[inline(always)]
    fn write_src(&mut self, value:u16) {
        self.dma.write_src(value);
    }

    #[inline(always)]
    fn is_dma_active(&self) -> bool {
        self.dma.is_dma_active()
    }
}

impl <'a> RegsState for Dmg<'a> {
    #[inline(always)]
    fn read8(&self, reg: Register) -> u8 {
        self.cpu.reg.read8(reg)
    }

    #[inline(always)]
    fn write8(&mut self, reg: Register, value: u8) {
        self.cpu.reg.write8(reg, value);
    }

    #[inline(always)]
    fn read16(&self, reg: Register) -> u16 {
        self.cpu.reg.read16(reg)
    }

    #[inline(always)]
    fn write16(&mut self, reg: Register, value: u16) {
        self.cpu.reg.write16(reg, value)
    }
}

impl <'a> CpuState for Dmg<'a> {

    #[inline(always)]
    fn read_busy_cycles(&self) -> u32 {
        self.cpu.read_busy_cycles()
    }

    #[inline(always)]
    fn write_busy_cycles(&mut self, value: u32) {
        self.cpu.write_busy_cycles(value);
    }

    #[inline(always)]
    fn read_isr_en(&self) -> bool {
        self.cpu.read_isr_en()
    }

    #[inline(always)]
    fn write_isr_en(&mut self, value:bool) {
        self.cpu.write_isr_en(value)
    }

    #[inline(always)]
    fn read_isr_pending(&self) -> bool {
        self.cpu.read_isr_pending()
    }

    #[inline(always)]
    fn write_isr_pending(&mut self, value: bool) {
        self.cpu.write_isr_pending(value)
    }

    #[inline(always)]
    fn read_mode(&self) -> CpuMode {
        self.cpu.read_mode()
    }

    #[inline(always)]
    fn write_mode(&mut self, value:CpuMode) {
        self.cpu.write_mode(value)
    }
}

impl <'a> BusRW for Dmg<'a>
{
    fn bus_write8(&mut self, addr:usize, value:u8) {
        unsafe{
            match addr {
                0x0000..=0x7FFF => {(*self.cart.get()).bus_write8(addr, value)}
                0x8000..=0x9FFF => {self.ppu.bus_write8(addr, value)}
                0xA000..=0xBFFF => {(*self.cart.get()).bus_write8(addr, value)}
                0xC000..=0xDFFF => {self.ram.bus_write8(addr, value)}
                0xFE00..=0xFE9F => {self.ppu.bus_write8(addr, value)}
                0xFF00..=0xFF00 => {self.gamepad.bus_write8(addr, value)}
                //bus.add_item(BusItem::new(0xFF01, 0xFF02, stu.clone()));
                0xFF04..=0xFF07 => {self.tu.bus_write8(addr, value)}
                0xFF0F..=0xFF0F => {(*self.isr.get()).bus_write8(addr, value)}
                0xFF10..=0xFF3F => {self.apu.bus_write8(addr, value)}
                0xFF40..=0xFF45 => {self.ppu.bus_write8(addr, value)}
                OAM_DMA_REGISTER_ADDRESS => {self.dma_start(value)}
                0xFF47..=0xFF4B => {self.ppu.bus_write8(addr, value)}
                0xFF80..=0xFFFE => {self.zero_page.bus_write8(addr, value)}
                0xFFFF..=0xFFFF => {(*self.isr.get()).bus_write8(addr, value)}
                _ => {}
            }
        }
    }

    fn bus_read8(&mut self, addr:usize) -> u8 {
        unsafe{
            match addr {
                0x0000..=0x7FFF => {(*self.cart.get()).bus_read8(addr)}
                0x8000..=0x9FFF => {self.ppu.bus_read8(addr)}
                0xA000..=0xBFFF => {(*self.cart.get()).bus_read8(addr)}
                0xC000..=0xDFFF => {self.ram.bus_read8(addr)}
                0xFE00..=0xFE9F => {self.ppu.bus_read8(addr)}
                0xFF00..=0xFF00 => {self.gamepad.bus_read8(addr)}
                //bus.add_item(BusItem::new(0xFF01, 0xFF02, stu.clone()));
                0xFF04..=0xFF07 => {self.tu.bus_read8(addr)}
                0xFF0F..=0xFF0F => {(*self.isr.get()).bus_read8(addr)}
                0xFF10..=0xFF3F => {self.apu.bus_read8(addr)}
                0xFF40..=0xFF45 => {self.ppu.bus_read8(addr)}
                OAM_DMA_REGISTER_ADDRESS => {(self.dma.read_src()>>8) as u8}
                0xFF47..=0xFF4B => {self.ppu.bus_read8(addr)}
                0xFF80..=0xFFFE => {self.zero_page.bus_read8(addr)}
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
        let isr = UnsafeCell::new(InterruptStatus::new());
        let cart = UnsafeCell::new(Cartrige::new(cart_ram, cart_rom));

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
            cpu,
            zero_page: Ram::<127>::new(0xFF80),
            ram: Ram::<0x2000>::new(0xC000),
            isr,
            cart,
            ppu: PPU::new(),
            stu: SerialUnit::new(),
            tu: TimerUnit::new(),
            gamepad: Gamepad::new(),
            apu: Apu::new(),
            dma: OamDma::new()
        }
    }

    // Attempts to load the specified rom file into the system.
    pub fn load_rom(&mut self, data: &'a [u8], ram: &'a mut[u8]) -> Result<(), u32>{
        self.cpu.reg.pc = 0x100;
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
            // let cpu = &mut *self.cpu.get();
            let isr = self.isr.get();

            let cycles = <Self as CpuInterface>::update(self);
            self.handle_interrupts();

            self.oam_dma_update(cycles as u16 * 4);
            self.ppu.execute_ticks(cycles as u16 * 4, &mut *isr, &self.dma);
            <Self as SerialUnitInterface>::update(self, cycles as u32);
            // todo commented for nostd
            // if let Some(x) = stu.get_output() {
            //     print!("{} ", x as char);
            //     stdout().flush().unwrap();
            // };
            // Update the timer unit with cpu ticks (not machine cycles)
            <Self as TimerUnitUpdate<Dmg<'a>>>::update(self, cycles as u16 * 4);
            self.apu.tick(cycles as u16 * 4);
        }
    }

    pub fn input(&mut self, btn:Button, pressed:bool) {
        if pressed {
            self.isr.get_mut().request_joypad();
            self.gamepad.press_btn(btn);
        } else {
            self.gamepad.release_btn(btn);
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
