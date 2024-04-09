use crate::bus::BusRW;
use crate::interrupt::{InterruptStatus, InterruptStatusInterface};

const SB_REG_ADDR:usize = 0xFF01;
const SC_REG_ADDR:usize = 0xFF02;

const CYCLES_PER_TICK:u32 = 128; // 128 m-cycles per bit tick.
const CYCLES_PER_OPERATION:u32 = CYCLES_PER_TICK * 8;

const SC_ACTIVE_MASK:u8 = 0b1000_0000;
const SC_SPEED_MASK:u8 = 0b0000_0010;
const SC_MASTER_MASK:u8 = 0b0000_0010;

pub enum SerialReg
{
    sb,
    sc,
    input
}

pub struct SerialUnit{
    sb: u8,
    sc: u8,
    input: u8,
    output: Option<u8>,
    cycle_count: u32
}

pub trait SerialUnitState {
    fn read_reg(&self, reg:SerialReg) -> u8;
    fn write_reg(&mut self, reg:SerialReg, value:u8);
    fn read_output(&self) -> Option<u8>;
    fn write_output(&mut self, value:Option<u8>);
    fn read_cycle_count(&self) -> u32;
    fn write_cycle_count(&mut self, value:u32);
}

impl SerialUnitState for SerialUnit
{
    #[inline(always)]
    fn read_reg(&self, reg:SerialReg) -> u8
    {
        match reg {
            SerialReg::sb => self.sb,
            SerialReg::sc => self.sc,
            SerialReg::input => self.input
        }
    }

    #[inline(always)]
    fn write_reg(&mut self, reg:SerialReg, value:u8)
    {
        match reg {
            SerialReg::sb => self.sb = value,
            SerialReg::sc => self.sc = value,
            SerialReg::input => self.input = value
        }
    }

    #[inline(always)]
    fn read_output(&self) -> Option<u8>
    {
        self.output
    }

    #[inline(always)]
    fn write_output(&mut self, value:Option<u8>)
    {
        self.output = value;
    }

    #[inline(always)]
    fn read_cycle_count(&self) -> u32
    {
        self.cycle_count
    }

    #[inline(always)]
    fn write_cycle_count(&mut self, value:u32)
    {
        self.cycle_count = value
    }
}

pub trait SerialUnitInterface {
    /// # Read but do not clear the last output byte.
    fn peak_output(&self) -> Option<u8>;

    /// # Read and clear the last output byte.
    fn get_output(&mut self) -> Option<u8>;

    fn update(&mut self, cycles: u32);
}

trait SerialUnitPrivateInterface {
    fn is_transfer_active(&self) -> bool;
    fn is_highspeed(&self) -> bool;
    fn is_master(&self) -> bool;
}

impl <T> SerialUnitPrivateInterface for T 
    where T: SerialUnitState
{
    #[inline(always)]
    fn is_transfer_active(&self) -> bool {
        (self.read_reg(SerialReg::sc) & SC_ACTIVE_MASK) != 0
    }

    #[inline(always)]
    fn is_highspeed(&self) -> bool {
        (self.read_reg(SerialReg::sc) & SC_SPEED_MASK) != 0
    }

    #[inline(always)]
    fn is_master(&self) -> bool {
        (self.read_reg(SerialReg::sc) & SC_MASTER_MASK) != 0
    }
}

impl <T> SerialUnitInterface for T 
    where T: SerialUnitState + InterruptStatusInterface
{
    /// # Read but do not clear the last output byte.
    fn peak_output(&self) -> Option<u8>{
        self.read_output()
    }

    /// # Read and clear the last output byte.
    fn get_output(&mut self) -> Option<u8>{
        let ret = self.read_output();
        self.write_output(None);
        ret
    }

    fn update(&mut self, cycles: u32) {
        // If transfer is active
        if self.is_transfer_active() {
            // Add ticks to cycle_count.
            let mut cycle_count = self.read_cycle_count();
            cycle_count += cycles;
            // If enough ticks have elapsed
            if cycle_count >= CYCLES_PER_OPERATION{
                // Trigger a serial interrupt.
                self.request_serial();
                self.write_output(
                    Some(self.read_reg(SerialReg::sb)));
                // Clear the sb byte
                self.write_reg(SerialReg::sb, 0);
                // Clear the transfer active flag
                self.write_reg(SerialReg::sc, 
                self.read_reg(SerialReg::sc) ^ SC_ACTIVE_MASK);
                // Clear the cycle count
                cycle_count = 0;
            }
            self.write_cycle_count(cycle_count);
        }
    }
}

impl SerialUnit {
    pub fn new() -> SerialUnit{
        SerialUnit{
            sb: 0,
            sc: 0,
            input: 0,
            output: None,
            cycle_count: 0,
        }
    }
}

impl BusRW for SerialUnit {
    fn bus_write8(&mut self, addr:usize, value:u8) {
        match addr {
            SB_REG_ADDR => {
                self.sb = value;
            }
            SC_REG_ADDR => {
                self.sc = value;
            }
            _ => {
                panic!("SerialUnit unexpected write at address: {}", addr);
            }
        }
    }

    fn bus_read8(&mut self, addr:usize) -> u8 {
        match addr {
            SB_REG_ADDR => {
                self.sb
            }
            SC_REG_ADDR => {
                self.sc
            }
            _ => {
                panic!("SerialUnit unexpected read at address: {}", addr);
            }
        }
    }
}

impl Default for SerialUnit {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod test{
    use super::*;
    use crate::interrupt::{InterruptStatusState, InterruptStatusInterface};

    struct TestPack{
        unit: SerialUnit,
        is: InterruptStatus
    }
    impl SerialUnitState for TestPack
    {
        fn read_reg(&self, reg:SerialReg) -> u8 {
            self.unit.read_reg(reg)
        }
    
        fn write_reg(&mut self, reg:SerialReg, value:u8) {
            self.unit.write_reg(reg, value)
        }
    
        fn read_output(&self) -> Option<u8> {
            self.unit.read_output()
        }
    
        fn write_output(&mut self, value:Option<u8>) {
            self.unit.write_output(value)
        }
    
        fn read_cycle_count(&self) -> u32 {
            self.unit.read_cycle_count()
        }
    
        fn write_cycle_count(&mut self, value:u32) {
            self.unit.write_cycle_count(value)
        }
    }

    impl InterruptStatusState for TestPack {
        fn read_reg(&self, reg:crate::interrupt::IsrReg) -> u8 {
            self.is.read_reg(reg)
        }
    
        fn write_reg(&mut self, reg:crate::interrupt::IsrReg, value: u8) {
            self.is.write_reg(reg, value)
        }
    }

    fn get_test_pack() -> TestPack{
        let mut unit = SerialUnit::new();
        let mut is = InterruptStatus::new();
        is.isrmask = 0xFF;
        TestPack{
            unit,
            is
        }
    }

    fn send_data(stu:&mut SerialUnit, data:u8) {
        stu.bus_write8(0xFF01, data);
        stu.bus_write8(0xFF02, 0x81);
    }

    #[test]
    fn interrupt_on_send_complete(){
        let mut tp = get_test_pack();
        send_data(&mut tp.unit, 0xA5);

        // No isr yet
        tp.update(CYCLES_PER_OPERATION-1);
        assert_eq!(tp.is.is_serial_active(), false);

        // Now isr should trigger
        tp.update(1);
        assert_eq!(tp.is.is_serial_active(), true);
    }

    #[test]
    fn output_on_send_complete(){
        let mut tp = get_test_pack();
        send_data(&mut tp.unit, 0xA5);

        assert_eq!(tp.get_output(), None);
        tp.update(CYCLES_PER_OPERATION);

        assert_eq!(tp.get_output(), Some(0xA5));
        assert_eq!(tp.get_output(), None);
    }

}
