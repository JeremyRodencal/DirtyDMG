#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

uint32_t dmg_size(void);

int32_t dmg_new(Dmg *dmg_buffer,
                const uint8_t *cart_rom,
                uint32_t cart_rom_size,
                uint8_t *cart_ram,
                uint32_t cart_ram_size);

void dmg_update_button(Dmg *dmg, uint32_t btn, bool pressed);

bool dmg_run_to_frame(Dmg *p_dmg, uint8_t *frame_data_ptr);
