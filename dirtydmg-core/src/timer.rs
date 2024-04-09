use std::prelude::v1::*;
use crate::bus::BusRW;
use crate::interrupt::{InterruptStatusInterface};
// use std::io::{Write, Read};
use byteorder::LittleEndian;

const DIV_REG_ADDR:usize  = 0xFF04;
const TIMA_REG_ADDR:usize = 0xFF05;
const TMA_REG_ADDR:usize  = 0xFF06;
const TAC_REG_ADDR:usize  = 0xFF07;

/// Enumeration of timer registers to read or write.
pub enum TimerReg
{
    Div,
    Tima,
    Tma,
    Tac,
}

pub trait TimerUnitState
{
    fn write_reg(&mut self, reg: TimerReg, value: u8);
    fn read_reg(&self, reg: TimerReg) -> u8;

    fn read_ticks_per_inc(&self) -> u16;
    fn write_ticks_per_inc(&mut self, value:u16);
    fn read_enabled(&self) -> bool;
    fn write_enabled(&mut self, value:bool);

    fn read_tima_inc_counter(&self) -> u16;
    fn write_tima_inc_counter(&mut self, value:u16);
    fn read_div_inc_counter(&self) -> u16;
    fn write_div_inc_counter(&mut self, value:u16);
}

#[derive(Debug, PartialEq, Eq)]
pub struct TimerUnit {
    // Raw registers
    div:u8,
    tima:u8,
    tma:u8,
    tac:u8,

    // Derived from tac
    ticks_per_inc: u16,
    enabled: bool,

    // Timing functions.
    tima_inc_counter: u16,
    div_inc_counter: u16,
}

pub trait TimerUnitUpdate<T> {
    fn update(&mut self, cpu_ticks:u16);
}

impl <T> TimerUnitUpdate<T> for T where 
    T:TimerUnitState + InterruptStatusInterface{
    fn update(&mut self, cpu_ticks:u16) {
        // Update div counter 
        // TODO account for stop instruction.
        let mut div_inc_counter = self.read_reg(TimerReg::Div) as u16;
        div_inc_counter += cpu_ticks;
        if div_inc_counter >= TimerUnit::TICKS_PER_DIV {
            let ticks = div_inc_counter / TimerUnit::TICKS_PER_DIV;
            self.write_reg(TimerReg::Div,
                self.read_reg(TimerReg::Div).wrapping_add(ticks as u8));
            div_inc_counter %= TimerUnit::TICKS_PER_DIV;
        }
        self.write_div_inc_counter(div_inc_counter);

        if self.read_enabled(){
            // Update the tima counter
            // TODO account for stop instruction.
            let mut tima_inc_counter = self.read_tima_inc_counter();
            tima_inc_counter += cpu_ticks;
            let ticks_per_inc = self.read_ticks_per_inc();
            if tima_inc_counter >= ticks_per_inc {
                let ticks = tima_inc_counter / ticks_per_inc;
                tima_inc_counter %= ticks_per_inc;

                // If we are wrapping
                let mut tima = self.read_reg(TimerReg::Tima) as u16;
                tima += ticks;
                if tima >= 256 {
                    tima = tima - 256 + self.read_reg(TimerReg::Tma) as u16;
                    self.request_timer();
                }
                self.write_reg(TimerReg::Tima, tima as u8);
            }
            self.write_tima_inc_counter(tima_inc_counter);
        }
    }
}

impl TimerUnitState for TimerUnit
{
    #[inline(always)]
    fn write_reg(&mut self, reg: TimerReg, value: u8)
    {
        match reg {
            TimerReg::Div => self.div = value,
            TimerReg::Tima => self.tima = value,
            TimerReg::Tma => self.tma = value,
            TimerReg::Tac => self.tac = value
        }
    }

    #[inline(always)]
    fn read_reg(&self, reg: TimerReg) -> u8
    {
        match reg {
            TimerReg::Div => self.div,
            TimerReg::Tima => self.tima,
            TimerReg::Tma => self.tma,
            TimerReg::Tac => self.tac
        }
    }

    #[inline(always)]
    fn read_ticks_per_inc(&self) -> u16
    {
        self.ticks_per_inc
    }

    #[inline(always)]
    fn write_ticks_per_inc(&mut self, value:u16)
    {
        self.ticks_per_inc = value
    }

    #[inline(always)]
    fn read_enabled(&self) -> bool
    {
        self.enabled
    }

    #[inline(always)]
    fn write_enabled(&mut self, value:bool)
    {
        self.enabled = value
    }

    #[inline(always)]
    fn read_tima_inc_counter(&self) -> u16
    {
        self.tima_inc_counter
    }

    #[inline(always)]
    fn write_tima_inc_counter(&mut self, value:u16)
    {
        self.tima_inc_counter = value
    }

    #[inline(always)]
    fn read_div_inc_counter(&self) -> u16
    {
        self.div_inc_counter
    }

    #[inline(always)]
    fn write_div_inc_counter(&mut self, value:u16)
    {
        self.div_inc_counter = value
    }

}

impl TimerUnit {
    const TICKS_PER_DIV:u16 = 256;

    pub fn new() -> TimerUnit {
        TimerUnit {
            div: 0,
            tima: 0,
            tma: 0,
            tac: 0,
            ticks_per_inc: 1024,
            enabled: false,
            tima_inc_counter: 0,
            div_inc_counter: 0
        }
    }

    pub fn tac_write(&mut self, value: u8) {
        self.tac = value;
        self.ticks_per_inc = 
            match value & 0b11 {
                0 => 1024,
                1 => 16,
                2 => 64,
                3 => 256,
                _ => {0}
            };
        self.enabled = value & 0b100 != 0;

        // println!("Timer enabled: {}", self.enabled);
        // println!("Timer rate: {}", self.ticks_per_inc);
    }

    // pub fn serialize<T>(&self, writer: &mut T)
    //     where T : Write + ?Sized
    // {
    //     // Raw registers
    //     writer.write_u8(self.div).unwrap();
    //     writer.write_u8(self.tima).unwrap();
    //     writer.write_u8(self.tma).unwrap();
    //     writer.write_u8(self.tac).unwrap();

    //     // Timing functions.
    //     writer.write_u16::<LittleEndian>(self.tima_inc_counter).unwrap();
    //     writer.write_u16::<LittleEndian>(self.div_inc_counter).unwrap();
    // }

    // pub fn deserialze<T>(&mut self, reader: &mut T) 
    //     where T : Read + ?Sized
    // {
    //     self.div = reader.read_u8().unwrap();
    //     self.tima = reader.read_u8().unwrap(); 
    //     self.tma  = reader.read_u8().unwrap();
    //     self.tac_write(reader.read_u8().unwrap());

    //     // Timing functions.
    //     self.tima_inc_counter = reader.read_u16::<LittleEndian>().unwrap();
    //     self.div_inc_counter  = reader.read_u16::<LittleEndian>().unwrap();
    // }
}

impl BusRW for TimerUnit {

    fn bus_write8(&mut self, addr: usize, value:u8){
       match addr {
            DIV_REG_ADDR => {
                self.div = 0;
            }
            TIMA_REG_ADDR => {
                println!("TIMA write: {}", value);
                self.tima = value;
            }
            TMA_REG_ADDR => {
                self.tma = value;
            }
            TAC_REG_ADDR => {
                self.tac_write(value);
            }
            _ => {panic!("TimerUnit: Unknown read at address {:#X}", addr);}
       } 
    }

    fn bus_read8(&mut self, addr: usize) -> u8 {
        match addr {
            DIV_REG_ADDR => {
                self.div
            }
            TIMA_REG_ADDR => {
                println!("tima read: {}", self.tima);
                self.tima
            }
            TMA_REG_ADDR => {
                self.tma
            }
            TAC_REG_ADDR => {
                self.tac
            }
            _ => {panic!("TimerUnit: Unknown read at address {:#X}", addr);}
        }
    }
}

#[cfg(test)]
mod test{
    use super::*;
    use crate::interrupt::{InterruptStatus, InterruptStatusState};
    use crate::timer::TimerUnitUpdate;

    struct TestPack {
        tu: TimerUnit,
        is: InterruptStatus
    }
    impl InterruptStatusState for TestPack
    {
        fn read_reg(&self, reg:crate::interrupt::IsrReg) -> u8 {
            self.is.read_reg(reg)
        }
    
        fn write_reg(&mut self, reg:crate::interrupt::IsrReg, value: u8) {
            self.is.write_reg(reg, value);
        }
    }
    impl TimerUnitState for TestPack {
        fn write_reg(&mut self, reg: TimerReg, value: u8) {
            self.tu.write_reg(reg, value)
        }
    
        fn read_reg(&self, reg: TimerReg) -> u8 {
            self.tu.read_reg(reg)
        }
    
        fn read_ticks_per_inc(&self) -> u16 {
            self.tu.read_ticks_per_inc()
        }
    
        fn write_ticks_per_inc(&mut self, value:u16) {
            self.tu.write_ticks_per_inc(value)
        }
    
        fn read_enabled(&self) -> bool {
            self.tu.read_enabled()
        }
    
        fn write_enabled(&mut self, value:bool) {
            self.tu.write_enabled(value)
        }
    
        fn read_tima_inc_counter(&self) -> u16 {
            self.tu.read_tima_inc_counter()
        }
    
        fn write_tima_inc_counter(&mut self, value:u16) {
            self.tu.write_tima_inc_counter(value)
        }
    
        fn read_div_inc_counter(&self) -> u16 {
            self.tu.read_div_inc_counter()
        }
    
        fn write_div_inc_counter(&mut self, value:u16) {
            self.tu.write_div_inc_counter(value);
        }
    }

    fn get_test_pack() -> TestPack{
        let mut tp = TestPack{
            tu: TimerUnit::new(),
            is: InterruptStatus::new()
        };
        tp.is.isrmask = 0xFF;
        tp
    }

    #[test]
    fn timer_no_tick_until_enabled() {
        let mut tp = get_test_pack();

        tp.tu.bus_write8(super::TAC_REG_ADDR, 0x03);
        tp.update(4);
        assert_eq!(tp.tu.tima_inc_counter, 0);

        tp.tu.bus_write8(super::TAC_REG_ADDR, 0x5);
        tp.update(4);
        assert_eq!(tp.tu.tima_inc_counter, 4);
    }

    #[test]
    fn timer_tick_at_correct_freq() {
        let mut tp = get_test_pack();
        tp.tu.bus_write8(super::TAC_REG_ADDR, 0b101);

        tp.update(15,);
        assert_eq!(tp.tu.tima, 0);
        tp.update(1,);
        assert_eq!(tp.tu.tima, 1);
    }

    #[test]
    fn timer_reset_to_tma(){
        let mut tp = get_test_pack();
        tp.tu.bus_write8(super::TAC_REG_ADDR, 0b100);
        let tma = 0x23;
        tp.tu.bus_write8(super::TMA_REG_ADDR, tma);

        for _ in 0..255{
            tp.update(1024);
        }
        assert_eq!(tp.tu.bus_read8(super::TIMA_REG_ADDR), 255);

        // Enough here to tick twice, should wrap tick into tma.
        tp.update(2049);
        assert_eq!(tp.tu.tima, tma+1);

        // Partial tick of 1023 should cause update due to one extra tick.
        tp.update(1023);
        assert_eq!(tp.tu.tima, tma+2);
    }
}

impl Default for TimerUnit{
    fn default() -> Self {
        Self::new()
    }
}