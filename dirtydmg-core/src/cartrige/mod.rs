mod mbc1;
mod mbc2;
mod mbc3;
mod mbc5;
mod no_mapper;
use crate::bus::BusRW;
// use std::io::{Read, Write};

trait MapperRW{
    /// Reads a single byte from the mapper.
    fn read(&mut self, rom:&mut [u8], ram:&mut [u8], addr:u16) -> u8;

    /// Writes a single byte to the mapper.
    fn write(&mut self, rom:&mut [u8], ram:&mut [u8], addr:u16, value:u8);

    // /// Serializes the internal mapper state.
    // fn serialize(&self, _writer: &mut dyn Write);

    // /// Deserializes the internal mapper state.
    // fn deserialize(&mut self, _reader: &mut dyn Read);
}

#[derive(Clone, Copy)]
enum MapperType{
    Rom,
    Mbc1,
    Mbc2,
    Mmm01,
    Mbc3,
    Mbc5,
    Mbc6,
    Mbc7,
}

#[derive(Clone, Copy)]
struct CartInfo{
    /// The memory mapper used by the cart.
    mapper:MapperType,
    /// The rom size on the cart.
    rom_size: usize,
    /// The ram size on the cart (zero if none).
    ram_size: usize,
    /// True if a battery is present.
    battery: bool,
    /// True if a timer is present.
    timer: bool,
    /// True if rumble is present.
    rumble: bool,
}

impl CartInfo{
    /// Offset of the cart type byte in the ROM header
    pub const HEADER_TYPE_OFFSET: usize = 0x147;
    /// Offset of the ROM size byte in the ROM header
    pub const HEADER_ROM_SIZE_OFFSET: usize = 0x148;
    /// Offset of the RAM size byte in the ROM header.
    pub const HEADER_RAM_SIZE_OFFSET: usize = 0x149;
    pub const HEADER_LENGTH:usize = 0x150;

    fn from_header(header: &[u8]) -> Result<CartInfo, u32> {

        // error out early if the header data is too short.
        if header.len() < CartInfo::HEADER_LENGTH {
            return Err(1);
        }

        // Construct a mutable info object to populate.
        let mut info = CartInfo {
            mapper:MapperType::Rom,
            rom_size:0,
            ram_size:0,
            battery: false,
            timer: false,
            rumble: false,
        };

        // Obtain info from the cartrige type byte
        match header[CartInfo::HEADER_TYPE_OFFSET] {
            0x00 => { }
            0x01 => {info.mapper = MapperType::Mbc1;},
            0x02 => {info.mapper = MapperType::Mbc1;},
            0x03 => {info.mapper = MapperType::Mbc1;
                     info.battery = true},
            0x05 => {info.mapper = MapperType::Mbc2;},
            0x06 => {info.mapper = MapperType::Mbc2;
                     info.battery = true},
            0x13 => {info.mapper = MapperType::Mbc3;
                     info.battery = true},
            0x1B => {info.mapper = MapperType::Mbc5;
                     info.battery = true},
            // TODO Complete cartrige type parsing.
            _ => {
                return Err(2)
            }
        };

        // Get the cartrige rom size.
        match header[CartInfo::HEADER_ROM_SIZE_OFFSET]{
            0x00 => {info.rom_size = 32 * 0x400;}
            0x01 => {info.rom_size = 64 * 0x400;}
            0x02 => {info.rom_size = 128 * 0x400;}
            0x03 => {info.rom_size = 256 * 0x400;}
            0x04 => {info.rom_size = 512 * 0x400;}
            0x05 => {info.rom_size = 0x100000;}
            0x06 => {info.rom_size = 2 * 0x100000;}
            0x07 => {info.rom_size = 4 * 0x100000;}
            0x08 => {info.rom_size = 8 * 0x100000;}
            _ => {
                return Err(3)
            }
        };

        // Get the cartrige ram size.
        match header[CartInfo::HEADER_RAM_SIZE_OFFSET] {
            0x00 => {info.ram_size = 0;}
            0x01 => {info.ram_size = 2 * 0x400;}
            0x02 => {info.ram_size = 8 * 0x400;}
            0x03 => {info.ram_size = 32 * 0x400;}
            0x04 => {info.ram_size = 128 * 0x400;}
            0x05 => {info.ram_size = 64 * 0x400;}
            _ => {
                return Err(4);
            }
        };
        // Special case for MBC2 mapper with integrated RAM
        if let MapperType::Mbc2 = info.mapper{
            info.ram_size = 512;
        }

        Ok(info.clone())
    }
}

union MapperUnion{
    none: no_mapper::NoMapper,
    m1: mbc1::Mbc1Cart,
    m2: mbc2::Mbc2Cart,
    m3: mbc3::Mbc3Cart,
    m5: mbc5::Mbc5Cart
}

pub struct Cartrige
{
    rom: [u8; 1024 * 1024],
    rom_size: usize,
    ram: [u8; 1024 * 128],
    ram_size: usize,
    mapperType: MapperType,
    mapper: MapperUnion
}

impl Cartrige {
    pub fn new() -> Cartrige{
        Cartrige {
            ram: [0u8; 1024*128],
            ram_size: 0,
            rom: [0u8; 1024*1024],
            rom_size: 0,
            mapperType: MapperType::Rom,
            mapper: MapperUnion{none: no_mapper::NoMapper{}},
        }
    }

    pub fn from_data(rom_data: &[u8]) -> Result<Cartrige, u32>
    {
        if rom_data.len() > 0x8000{
            return Err(1);
        }

        let info = CartInfo::from_header(rom_data)?;
        let mut cart = Cartrige::new();
        cart.ram_size = info.ram_size;
        cart.rom_size = info.rom_size;
        for i in 0..rom_data.len()
        {
            cart.rom[i] = rom_data[i]
        }
        match info.mapper {
            MapperType::Rom => {},
            MapperType::Mbc1 => {
                cart.mapper.m1 = mbc1::Mbc1Cart::new()
            },
            MapperType::Mbc2 => {
                cart.mapper.m2 = mbc2::Mbc2Cart::new()
            },
            MapperType::Mbc3 => {
                cart.mapper.m3 = mbc3::Mbc3Cart::new()
            },
            MapperType::Mbc5 => {
                cart.mapper.m5 = mbc5::Mbc5Cart::new()
            }
            _ => panic!("Unsupported mapper type")
        };

        Ok(cart)
    }

    pub fn load_rom(&mut self, rom_data: &[u8]) -> Result<(), u32>
    {
        let info = CartInfo::from_header(rom_data)?;
        self.ram.fill(0);
        self.ram_size = info.ram_size;
        self.rom.fill(0);
        self.rom_size = info.rom_size;
        for i in 0..rom_data.len() { self.rom[i] = rom_data[i] }
        self.mapper = 
        match info.mapper {
            MapperType::Rom => {
                MapperUnion{none:no_mapper::NoMapper{}}
            },
            MapperType::Mbc1 => {
                MapperUnion{m1: mbc1::Mbc1Cart::new()}
            },
            MapperType::Mbc2 => {
                MapperUnion{m2: mbc2::Mbc2Cart::new()}
            },
            MapperType::Mbc3 => {
                MapperUnion{m3: mbc3::Mbc3Cart::new()}
            }
            MapperType::Mbc5 => {
                MapperUnion{m5: mbc5::Mbc5Cart::new()}
            },
            _ => panic!("Unsupported mapper type")
        };

        Ok(())
    }

    pub fn load_ram(&mut self, sram: &[u8]) {
        if sram.len() == self.ram.len(){
            self.ram.clone_from_slice(sram)
        }
    }

    pub fn get_ram(&self, buffer: &mut [u8]) -> usize{
        let size = core::cmp::min(buffer.len(), self.ram_size) as usize;
        (&mut buffer[0..size]).clone_from_slice(&self.rom[0..size]);
        size
    }

    // /// Serialize cartrige state.
    // pub fn serialize<T>(&self, writer:&mut T)
    //     where T: Write
    // {
    //     // Write the ram
    //     writer.write_all(&self.ram).unwrap();

    //     // ROM is skipped because it should be loaded separately with the cart.

    //     // Write the mapper state
    //     self.mapper.serialize(writer);
    // }

    // /// Deserialize cartrige state.
    // pub fn deserialize<T>(&mut self, reader: &mut T)
    //     where T: Read
    // {
    //     // Read the ram in from the stream.
    //     reader.read_exact(&mut self.ram).unwrap();

    //     self.mapper.deserialize(reader);
    // }

}

impl BusRW for Cartrige {
    fn bus_read8(&mut self, addr:usize) -> u8
    {
        unsafe {
            match self.mapperType {
                MapperType::Rom => self.mapper.none.read(&mut self.ram, &mut self.rom, addr as u16),
                MapperType::Mbc1 => self.mapper.m1.read(&mut self.ram, &mut self.rom, addr as u16),
                MapperType::Mbc2 => self.mapper.m2.read(&mut self.ram, &mut self.rom, addr as u16),
                MapperType::Mbc3 => self.mapper.m3.read(&mut self.ram, &mut self.rom, addr as u16),
                MapperType::Mbc5 => self.mapper.m5.read(&mut self.ram, &mut self.rom, addr as u16),
                _ => panic!("Unsupported mapper")
            }
        }
    }

    fn bus_write8(&mut self, addr:usize, value:u8)
    {
        unsafe {
            match self.mapperType {
                MapperType::Rom => self.mapper.none.write(&mut self.ram, &mut self.rom, addr as u16, value),
                MapperType::Mbc1 => self.mapper.m1.write(&mut self.ram, &mut self.rom, addr as u16, value),
                MapperType::Mbc2 => self.mapper.m2.write(&mut self.ram, &mut self.rom, addr as u16, value),
                MapperType::Mbc3 => self.mapper.m3.write(&mut self.ram, &mut self.rom, addr as u16, value),
                MapperType::Mbc5 => self.mapper.m5.write(&mut self.ram, &mut self.rom, addr as u16, value),
                _ => panic!("Unsupported mapper")
            }
        }
    }
}

impl Default for Cartrige {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod test {
    use super::{*};

    impl MapperRW for [u8;5]
    {
        fn read(&mut self, _rom:&mut [u8], _ram:&mut [u8], addr:u16) -> u8 {
            return self[addr as usize];
        }

        fn write(&mut self, _rom:&mut [u8], _ram:&mut [u8], addr:u16, value:u8) {
            self[addr as usize] = value;
        }

        // fn serialize(&self, writer: &mut dyn Write) {
        //     writer.write(self).unwrap();
        // }

        // fn deserialize(&mut self, reader: &mut dyn Read) {
        //     reader.read(self).unwrap();
        // }
    }

    // #[test]
    // fn serializes_and_deserializes()
    // {
    //     // Arrange
    //     let mut cart = Cartrige::new();
    //     cart.ram.resize(2, 3);
    //     cart.ram[0] = 3;
    //     cart.ram[1] = 3;
    //     cart.mapper = Box::new([1u8, 2, 3, 4, 5]);

    //     let mut buffer = [0u8;7];

    //     // Act
    //     {
    //         let mut writer = &mut buffer[..];
    //         cart.serialize(&mut writer);
    //     }

    //     cart.ram.resize(2, 0);
    //     cart.mapper = Box::new([0u8, 0, 0, 0, 0]);

    //     // Assert
    //     let expected_buffer = [3u8, 3, 1, 2, 3, 4, 5];
    //     assert_eq!(expected_buffer, buffer);

    //     // Act
    //     let cart = cart;
    //     let mut deserialized_cart = Cartrige::new();
    //     deserialized_cart.ram.resize(2, 0);
    //     deserialized_cart.mapper = Box::new([0u8, 0, 0, 0, 0]);
    //     {
    //         let mut reader = &buffer[..];
    //         deserialized_cart.deserialize(&mut reader);
    //     }

    //     // Assert
    //     assert_eq!(cart.ram, deserialized_cart.ram);
    //     assert_eq!(deserialized_cart.bus_read8(0), 1);
    //     assert_eq!(deserialized_cart.bus_read8(1), 2);
    //     assert_eq!(deserialized_cart.bus_read8(2), 3);
    //     assert_eq!(deserialized_cart.bus_read8(3), 4);
    //     assert_eq!(deserialized_cart.bus_read8(4), 5);
    // }
}