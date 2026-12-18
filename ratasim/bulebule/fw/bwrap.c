// What Bulebule's waiting loops poll (mmlib's move.c, speed.c, hmi.c), wrapped (the linker's --wrap): each call
// counts towards main()'s next yield to the simulator (bchip.c). The functions themselves are its own.
#include <stdbool.h>
#include <stdint.h>

void bsim_poll(void);

#define WRAP(type, name)                \
  type __real_##name(void);             \
  type __wrap_##name(void) {            \
    bsim_poll();                        \
    return __real_##name();             \
  }

WRAP(int32_t, get_encoder_average_micrometers)
WRAP(float, get_ideal_linear_speed)
WRAP(float, get_front_left_distance)
WRAP(float, get_front_right_distance)
WRAP(bool, button_read_user)

// Its flash page's address (FLASH_EEPROM_ADDRESS_MAZE, 0x0800FC00) as mmlib's solve.c passes it to eeprom.c:
// translated to where the page lives in this process (bchip.c); eeprom.c itself unchanged.
uint32_t bsim_flash_address(uint32_t fw);
uint32_t __real_eeprom_flash_page(uint32_t page_address, uint8_t *input_data, uint16_t num_bytes);
void __real_eeprom_read_data(uint32_t start_address, uint16_t num_bytes, uint8_t *output_data);
uint32_t __real_eeprom_erase_page(uint32_t page_address);
uint32_t __wrap_eeprom_flash_page(uint32_t page_address, uint8_t *input_data, uint16_t num_bytes) {
  return __real_eeprom_flash_page(bsim_flash_address(page_address), input_data, num_bytes);
}
void __wrap_eeprom_read_data(uint32_t start_address, uint16_t num_bytes, uint8_t *output_data) {
  __real_eeprom_read_data(bsim_flash_address(start_address), num_bytes, output_data);
}
uint32_t __wrap_eeprom_erase_page(uint32_t page_address) {
  return __real_eeprom_erase_page(bsim_flash_address(page_address));
}
