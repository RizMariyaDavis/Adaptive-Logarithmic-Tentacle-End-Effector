// Pack-owned board definition. PCBCupid Glyph 2040 overview and pinouts.
// Flash part is undocumented: use SDK generic serial-read boot2, not Pico QSPI assumptions.
#ifndef FIRMGEN_GLYPH_2040_H
#define FIRMGEN_GLYPH_2040_H
pico_board_cmake_set(PICO_PLATFORM, rp2040)
#define PICO_DEFAULT_LED_PIN 0
#define PICO_DEFAULT_UART 0
#define PICO_DEFAULT_UART_TX_PIN 12
#define PICO_DEFAULT_UART_RX_PIN 13
#define PICO_DEFAULT_I2C 0
#define PICO_DEFAULT_I2C_SDA_PIN 20
#define PICO_DEFAULT_I2C_SCL_PIN 21
#define PICO_DEFAULT_SPI 0
#define PICO_DEFAULT_SPI_RX_PIN 4
#define PICO_DEFAULT_SPI_CSN_PIN 5
#define PICO_DEFAULT_SPI_SCK_PIN 6
#define PICO_DEFAULT_SPI_TX_PIN 7
#define PICO_BOOT_STAGE2_CHOOSE_GENERIC_03H 1
#define PICO_FLASH_SPI_CLKDIV 4
pico_board_cmake_set_default(PICO_FLASH_SIZE_BYTES, (8 * 1024 * 1024))
#ifndef PICO_FLASH_SIZE_BYTES
#define PICO_FLASH_SIZE_BYTES (8 * 1024 * 1024)
#endif
#endif
