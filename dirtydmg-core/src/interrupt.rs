use crate::bus::BusRW;
// use byteorder::{WriteBytesExt, ReadBytesExt};
// use std::io::{Read, Write};

#[derive(PartialEq, Eq, Debug)]
pub struct InterruptStatus {
    /// Interrupt status request byte. Use the assorted XXX_MASK constants to check for requests.
    pub isrreq: u8,

    /// Interrupt enable/disable mask.
    pub isrmask: u8,
}

pub enum IsrReg {
    Isrreq,
    Isrmask
}

pub trait InterruptStatusInterface
{
    fn request_vblank(&mut self);

    /// Requests an lcdstat interrupt.
    fn request_lcdstat(&mut self);

    /// Requests a timer interrupt.
    fn request_timer(&mut self);

    /// Requests a serial interrupt.
    fn request_serial(&mut self);

    /// Requests a joypad interrupt.
    fn request_joypad(&mut self);

    /// Clears the vblank interrupt status.
    fn clear_vblank(&mut self);

    /// Clears the LCD status interrupt status.
    fn clear_lcdstat(&mut self);

    /// Clears the timer interrupt status.
    fn clear_timer(&mut self);

    /// Clears the interrupt status.
    fn clear_serial(&mut self);

    /// Clears the joypad status.
    fn clear_joypad(&mut self);

    /// Checks if the vblank interrupt is active
    fn is_vblank_active(&self) -> bool;

    /// Checks if the lcdstat interrupt is active
    fn is_lcdstat_active(&self) -> bool;

    /// Checks if the timer interrupt is active
    fn is_timer_active(&self) -> bool;

    /// Checks if the serial interrupt is active
    fn is_serial_active(&self) -> bool;

    /// Checks if the joypad interrupt is active
    fn is_joypad_active(&self) -> bool;

    /// Check if any ISR is pending
    fn is_isr_pending(&self) -> bool;
}

impl <T> InterruptStatusInterface for T where T:InterruptStatusState
{
    /// Requests a vblank interrupt.
    #[inline(always)]
    fn request_vblank(&mut self){
        self.write_reg(IsrReg::Isrreq, 
            self.read_reg(IsrReg::Isrreq) | InterruptStatus::VBLANK_MASK);
    }

    /// Requests an lcdstat interrupt.
    #[inline(always)]
    fn request_lcdstat(&mut self){
        self.write_reg(IsrReg::Isrreq, 
            self.read_reg(IsrReg::Isrreq) | InterruptStatus::LCDSTAT_MASK);
    }

    /// Requests a timer interrupt.
    #[inline(always)]
    fn request_timer(&mut self){
        self.write_reg(IsrReg::Isrreq, 
            self.read_reg(IsrReg::Isrreq) | InterruptStatus::TIMER_MASK);
    }

    /// Requests a serial interrupt.
    #[inline(always)]
    fn request_serial(&mut self){
        self.write_reg(IsrReg::Isrreq, 
            self.read_reg(IsrReg::Isrreq) | InterruptStatus::SERIAL_MASK);
    }

    /// Requests a joypad interrupt.
    #[inline(always)]
    fn request_joypad(&mut self){
        self.write_reg(IsrReg::Isrreq, 
            self.read_reg(IsrReg::Isrreq) | InterruptStatus::JOYPAD_MASK);
    }

    /// Clears the vblank interrupt status.
    #[inline(always)]
    fn clear_vblank(&mut self){
        self.write_reg(IsrReg::Isrreq,
        self.read_reg(IsrReg::Isrreq) & !InterruptStatus::VBLANK_MASK);
    }

    /// Clears the LCD status interrupt status.
    #[inline(always)]
    fn clear_lcdstat(&mut self){
        self.write_reg(IsrReg::Isrreq,
        self.read_reg(IsrReg::Isrreq) & !InterruptStatus::LCDSTAT_MASK);
    }

    /// Clears the timer interrupt status.
    #[inline(always)]
    fn clear_timer(&mut self){
        self.write_reg(IsrReg::Isrreq,
        self.read_reg(IsrReg::Isrreq) & !InterruptStatus::TIMER_MASK);
    }

    /// Clears the interrupt status.
    #[inline(always)]
    fn clear_serial(&mut self){
        self.write_reg(IsrReg::Isrreq,
        self.read_reg(IsrReg::Isrreq) & !InterruptStatus::SERIAL_MASK);
    }

    /// Clears the joypad status.
    #[inline(always)]
    fn clear_joypad(&mut self) {
        self.write_reg(IsrReg::Isrreq,
        self.read_reg(IsrReg::Isrreq) & !InterruptStatus::JOYPAD_MASK);
    }

    /// Checks if the vblank interrupt is active
    #[inline(always)]
    fn is_vblank_active(&self) -> bool {
        self.read_reg(IsrReg::Isrreq) &
        self.read_reg(IsrReg::Isrmask) &
        InterruptStatus::VBLANK_MASK != 0
    }

    /// Checks if the lcdstat interrupt is active
    #[inline(always)]
    fn is_lcdstat_active(&self) -> bool {
        self.read_reg(IsrReg::Isrreq) &
        self.read_reg(IsrReg::Isrmask) &
        InterruptStatus::LCDSTAT_MASK != 0
    }

    /// Checks if the timer interrupt is active
    #[inline(always)]
    fn is_timer_active(&self) -> bool {
        self.read_reg(IsrReg::Isrreq) &
        self.read_reg(IsrReg::Isrmask) &
        InterruptStatus::TIMER_MASK != 0
    }

    /// Checks if the serial interrupt is active
    #[inline(always)]
    fn is_serial_active(&self) -> bool {
        self.read_reg(IsrReg::Isrreq) &
        self.read_reg(IsrReg::Isrmask) &
        InterruptStatus::SERIAL_MASK != 0
    }

    /// Checks if the joypad interrupt is active
    #[inline(always)]
    fn is_joypad_active(&self) -> bool {
        self.read_reg(IsrReg::Isrreq) &
        self.read_reg(IsrReg::Isrmask) &
        InterruptStatus::JOYPAD_MASK != 0
    }

    /// Checks if any isr is pending.
    #[inline(always)]
    fn is_isr_pending(&self) -> bool{
        self.read_reg(IsrReg::Isrreq) &
        self.read_reg(IsrReg::Isrmask) != 0
    }

}

pub trait InterruptStatusState {
    fn read_reg(&self, reg:IsrReg) -> u8;
    fn write_reg(&mut self, reg:IsrReg, value: u8);

}

impl InterruptStatusState for InterruptStatus
{
    #[inline(always)]
    fn read_reg(&self, reg:IsrReg) -> u8
    {
        match reg {
            IsrReg::Isrreq => self.isrreq,
            IsrReg::Isrmask  => self.isrmask
        }
    }

    #[inline(always)]
    fn write_reg(&mut self, reg:IsrReg, value: u8)
    {
        match reg {
            IsrReg::Isrreq => self.isrreq = value,
            IsrReg::Isrmask => self.isrmask = value
        }
    }
}

impl InterruptStatus {
    const VBLANK_MASK:u8 =  0b1;
    const LCDSTAT_MASK:u8 = 0b10;
    const TIMER_MASK:u8 =   0b100;
    const SERIAL_MASK:u8 =  0b1000;
    const JOYPAD_MASK:u8 =  0b10000;
    const ISR_EN_ADDR:usize = 0xFFFF;
    const ISR_FLAG_ADDR:usize = 0xFF0F;

    /// Constructs a new InterruptStatus object
    /// 
    /// All interrupts are clear and interrupts are disabled.
    /// 
    pub fn new() -> InterruptStatus{
        InterruptStatus{
            isrreq: 0,
            isrmask: 0,
        }
    }

    // pub fn serialize<T>(&self, writer: &mut T)
    //     where T : Write + ?Sized
    // {
    //     writer.write_u8(self.isrreq).unwrap();
    //     writer.write_u8(self.isrmask).unwrap();
    // }

    // pub fn deserialize<T>(&mut self, reader: &mut T)
    //     where T : Read + ?Sized
    // {
    //     self.isrreq = reader.read_u8().unwrap();
    //     self.isrmask = reader.read_u8().unwrap();
    // }

}

impl BusRW for InterruptStatus {

    fn bus_read8(&mut self, addr: usize) -> u8 {
        match addr {
            InterruptStatus::ISR_EN_ADDR => {
                self.isrmask
            },
            InterruptStatus::ISR_FLAG_ADDR => {
                self.isrreq
            }
            _ => {
                panic!("Interrupt status bus fault reading from {:04X}", addr);
            }
        }
    }

    fn bus_write8(&mut self, addr: usize, value: u8) {
        match addr {
            InterruptStatus::ISR_EN_ADDR => {
                self.isrmask = value;
            },
            InterruptStatus::ISR_FLAG_ADDR => {
                self.isrreq = value;
            },
            _ => {
                panic!("Interrupt status bus fault writing to {:04X}", addr);
            }
        }
    }
}

impl Default for InterruptStatus {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod test {
    use super::*;

    // Gets a new InterruptStatus object with all interrupts enabled.
    fn get_isr_all_enabled()-> InterruptStatus {
        let mut isr = InterruptStatus::new();
        isr.bus_write8(InterruptStatus::ISR_EN_ADDR, 0xFF);
        return isr;
    }

    // Gets a new InterruptStatus object with all interrupts active.
    fn get_isr_all_active()-> InterruptStatus {
        let mut isr = InterruptStatus::new();
        isr.bus_write8(InterruptStatus::ISR_FLAG_ADDR, 0xFF);
        return isr;
    }

    impl InterruptStatus{
        /// TEST function to read the ISR request flags from the bus.
        pub fn read_isr_flag(&mut self) -> u8{
            return self.bus_read8(InterruptStatus::ISR_FLAG_ADDR);
        }

        /// TEST function to read the ISR enable mask from the bus.
        pub fn read_isr_mask(&mut self) -> u8{
            return self.bus_read8(InterruptStatus::ISR_EN_ADDR);
        }

        /// TEST writes the isr mask.
        pub fn write_isr_mask(&mut self, value:u8){
            self.bus_write8(InterruptStatus::ISR_EN_ADDR, value);
        }
    }

    #[test]
    fn test_request_vblank_enabled() {
        let mut isr = get_isr_all_enabled();

        // when 
        isr.request_vblank();

        // then
        assert_eq!(isr.read_isr_flag(), InterruptStatus::VBLANK_MASK);
        assert_eq!(isr.is_vblank_active(), true);
    }

    #[test]
    fn test_request_lcdstat_enabled() {
        let mut isr = get_isr_all_enabled();

        // when
        isr.request_lcdstat();

        // then
        assert_eq!(isr.read_isr_flag(), InterruptStatus::LCDSTAT_MASK);
        assert_eq!(isr.is_lcdstat_active(), true);
    }

    #[test]
    fn test_request_timer_enabled() {
        let mut isr = get_isr_all_enabled();

        // when
        isr.request_timer();

        // then
        assert_eq!(isr.read_isr_flag(), InterruptStatus::TIMER_MASK);
        assert_eq!(isr.is_timer_active(), true);
    }

    #[test]
    fn test_request_serial_enabled() {
        let mut isr = get_isr_all_enabled();

        // when
        isr.request_serial();

        // then
        assert_eq!(isr.read_isr_flag(), InterruptStatus::SERIAL_MASK);
        assert_eq!(isr.is_serial_active(), true);
    }

    #[test]
    fn test_request_joypad_enabled() {
        let mut isr = get_isr_all_enabled();

        // when
        isr.request_joypad();

        // then
        assert_eq!(isr.read_isr_flag(), InterruptStatus::JOYPAD_MASK);
        assert_eq!(isr.is_joypad_active(), true);
    }

    #[test]
    fn test_request_vblank_disabled() {
        let mut isr = get_isr_all_enabled();
        isr.write_isr_mask(!InterruptStatus::VBLANK_MASK);

        // when 
        isr.request_vblank();

        // then
        assert_eq!(isr.read_isr_flag(), InterruptStatus::VBLANK_MASK);
        assert_eq!(isr.is_vblank_active(), false);
    }

    #[test]
    fn test_request_lcdstat_disabled() {
        let mut isr = get_isr_all_enabled();
        isr.write_isr_mask(!InterruptStatus::LCDSTAT_MASK);

        // when
        isr.request_lcdstat();

        // then
        assert_eq!(isr.read_isr_flag(), InterruptStatus::LCDSTAT_MASK);
        assert_eq!(isr.is_lcdstat_active(), false);
    }

    #[test]
    fn test_request_timer_disabled() {
        let mut isr = get_isr_all_enabled();
        isr.write_isr_mask(!InterruptStatus::TIMER_MASK);

        // when
        isr.request_timer();

        // then
        assert_eq!(isr.read_isr_flag(), InterruptStatus::TIMER_MASK);
        assert_eq!(isr.is_timer_active(), false);
    }

    #[test]
    fn test_request_serial_disabled() {
        let mut isr = get_isr_all_enabled();
        isr.write_isr_mask(!InterruptStatus::SERIAL_MASK);

        // when
        isr.request_serial();

        // then
        assert_eq!(isr.read_isr_flag(), InterruptStatus::SERIAL_MASK);
        assert_eq!(isr.is_timer_active(), false);
    }

    #[test]
    fn test_request_joypad_disabled() {
        let mut isr = get_isr_all_enabled();
        isr.write_isr_mask(!InterruptStatus::JOYPAD_MASK);

        // when
        isr.request_joypad();

        // then
        assert_eq!(isr.read_isr_flag(), InterruptStatus::JOYPAD_MASK);
        assert_eq!(isr.is_joypad_active(), false);
    }

    #[test]
    fn test_clear_vblank_interrupt() {
        let mut isr = get_isr_all_active();
        isr.clear_vblank();
        assert_eq!(isr.read_isr_flag(), !InterruptStatus::VBLANK_MASK);
    }
    
    #[test]
    fn test_clear_lcdstat_interrupt(){
        let mut isr = get_isr_all_active();
        isr.clear_vblank();
        assert_eq!(isr.read_isr_flag(), !InterruptStatus::VBLANK_MASK);
    }

    #[test]
    fn test_clear_timer_interrupt(){
        let mut isr = get_isr_all_active();
        isr.clear_timer();
        assert_eq!(isr.read_isr_flag(), !InterruptStatus::TIMER_MASK);
    }

    #[test]
    fn test_clear_serial_interrupt(){
        let mut isr = get_isr_all_active();
        isr.clear_serial();
        assert_eq!(isr.read_isr_flag(), !InterruptStatus::SERIAL_MASK);
    }

    #[test]
    fn test_clear_joypad_interrupt(){
        let mut isr = get_isr_all_active();
        isr.clear_joypad();
        assert_eq!(isr.read_isr_flag(), !InterruptStatus::JOYPAD_MASK);
    }

    // #[test]
    // fn test_serialize_deserilize(){
    //     // Populate
    //     let mut isr = InterruptStatus::new();
    //     isr.isrmask = 0xAA;
    //     isr.isrreq = 0x55;
    //     let mut buffer = [0u8; 2];
    //     let mut de_isr = InterruptStatus::new();

    //     {
    //         let mut writer = &mut buffer[..];
    //         isr.serialize(&mut writer);
    //     }
    //     {
    //         let mut reader = &buffer[..];
    //         de_isr.deserialize(&mut reader);
    //     }

    //     assert_eq!(isr, de_isr);
    // }
}
