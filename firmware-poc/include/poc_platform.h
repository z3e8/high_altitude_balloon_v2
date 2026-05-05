#ifndef POC_PLATFORM_H
#define POC_PLATFORM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// initialize shared platform peripherals
void poc_platform_init(void);
// busy-wait microsecond delay
void poc_delay_us(uint32_t delay_us);
// busy-wait millisecond delay
void poc_delay_ms(uint32_t delay_ms);

// write one uart character
void poc_uart_write_char(char ch);
// write uart string
void poc_uart_write_string(const char *text);
// write uart line with newline
void poc_uart_write_line(const char *text);
// printf-style uart output
void poc_uart_printf(const char *format, ...);

// probe device presence on i2c bus
bool poc_i2c_probe(uint8_t address);
// write i2c register bytes
int8_t poc_i2c_write_registers(uint8_t dev_addr,
                               uint8_t reg_addr,
                               const uint8_t *data,
                               uint16_t length);
// read i2c register bytes
int8_t poc_i2c_read_registers(uint8_t dev_addr,
                              uint8_t reg_addr,
                              uint8_t *data,
                              uint16_t length);

// transfer bytes on shared spi bus
bool poc_spi_transfer(const uint8_t *tx_data, uint8_t *rx_data, size_t length);
// transfer one spi byte
uint8_t poc_spi_transfer_byte(uint8_t value);
// test spi peripheral internal loopback path
bool poc_spi_internal_loopback_test(uint8_t *failing_tx_out, uint8_t *failing_rx_out);

// control lora chip-select
void poc_lora_set_cs(bool active);
// control lora reset line
void poc_lora_set_reset(bool asserted);
// read lora dio0 state
bool poc_lora_read_dio0(void);
// read lora register by address
bool poc_lora_read_register(uint8_t reg_addr, uint8_t *value_out);
// run lora hardware reset sequence
void poc_lora_hardware_reset(void);

// control microsd chip-select
void poc_sd_set_cs(bool active);

#endif
