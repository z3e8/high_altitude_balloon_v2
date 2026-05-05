#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "poc_config.h"
#include "poc_platform.h"
#include "ti_msp_dl_config.h"

#if POC_ENABLE_LORA
#include "hab_lora_sx1276.h"
#endif

#if POC_ENABLE_SD
#include "hab_sd_fatfs.h"
#endif

#if POC_ENABLE_LORA
static hab_sx1276_t g_lora;
#endif

#if POC_ENABLE_SD
static hab_sd_fatfs_t g_sd;
#endif

#if POC_ENABLE_LORA
static bool g_lora_ready = false;
#endif

#if POC_ENABLE_SD
static bool g_sd_ready = false;
#endif

static uint32_t g_uptime_ms = 0u;

#if POC_ENABLE_LORA
static uint32_t g_lora_sequence = 0u;
#endif

#if POC_ENABLE_SD
static uint32_t g_sd_sequence = 0u;
static bool poc_log_sd_event(uint32_t sequence, const char *event, const char *message);
#endif

#if POC_ENABLE_LORA
// bridge lora driver spi callback to platform spi
static bool poc_lora_spi_transfer(void *context,
                                  const uint8_t *tx_data,
                                  uint8_t *rx_data,
                                  size_t length)
{
    (void)context;
    return poc_spi_transfer(tx_data, rx_data, length);
}

// bridge lora driver cs callback to platform gpio
static void poc_lora_cs(void *context, bool active)
{
    (void)context;
    poc_lora_set_cs(active);
}

// bridge lora driver reset callback to platform gpio
static void poc_lora_reset(void *context, bool asserted)
{
    (void)context;
    poc_lora_set_reset(asserted);
}

// bridge lora driver irq callback to platform gpio
static bool poc_lora_irq(void *context)
{
    (void)context;
    return poc_lora_read_dio0();
}

// bridge lora driver delay callback to platform delay
static void poc_lora_delay_ms(void *context, uint32_t delay_ms)
{
    (void)context;
    poc_delay_ms(delay_ms);
}

// print one lora register for debug
static void poc_print_lora_register(const char *name, uint8_t reg_addr)
{
    uint8_t value = 0u;

    if (poc_lora_read_register(reg_addr, &value)) {
        poc_uart_printf("LoRa reg %s(0x%02X)=0x%02X", name, reg_addr, value);
    } else {
        poc_uart_printf("LoRa reg %s(0x%02X) read failed", name, reg_addr);
    }
}

// verify one lora register equals expected value
static bool poc_lora_register_matches(const char *name, uint8_t reg_addr, uint8_t expected)
{
    uint8_t value = 0u;

    if (!poc_lora_read_register(reg_addr, &value)) {
        poc_uart_printf("LoRa verify %s(0x%02X) read failed", name, reg_addr);
        return false;
    }

    if (value != expected) {
        poc_uart_printf("LoRa verify %s(0x%02X) expected 0x%02X got 0x%02X",
            name, reg_addr, expected, value);
        return false;
    }

    return true;
}

// dump key lora config registers
static void poc_print_lora_debug_registers(void)
{
    poc_uart_printf("LoRa config target: freq=%lu Hz bw_enum=%u sf=%u cr=4/%u preamble=%u sync=0x12 invertIQ=0x27",
        (unsigned long)POC_LORA_FREQUENCY_HZ,
        (unsigned int)POC_LORA_BANDWIDTH_ENUM,
        (unsigned int)POC_LORA_SPREADING_FACTOR,
        (unsigned int)(POC_LORA_CODING_RATE + 4u),
        (unsigned int)POC_LORA_PREAMBLE_SYMBOLS);

    poc_print_lora_register("FRF_MSB", 0x06u);
    poc_print_lora_register("FRF_MID", 0x07u);
    poc_print_lora_register("FRF_LSB", 0x08u);
    poc_print_lora_register("PA_CONFIG", 0x09u);
    poc_print_lora_register("MODEM_CONFIG1", 0x1Du);
    poc_print_lora_register("MODEM_CONFIG2", 0x1Eu);
    poc_print_lora_register("MODEM_CONFIG3", 0x26u);
    poc_print_lora_register("DETECT_OPT", 0x31u);
    poc_print_lora_register("INVERT_IQ", 0x33u);
    poc_print_lora_register("DETECT_THRESH", 0x37u);
    poc_print_lora_register("SYNC_WORD", 0x39u);
    poc_print_lora_register("PA_DAC", 0x4Du);
}

// verify key lora config register values
static bool poc_verify_lora_debug_registers(void)
{
    bool registers_match = true;

    registers_match = poc_lora_register_matches("FRF_MSB", 0x06u, 0xE4u) &&
        registers_match;
    registers_match = poc_lora_register_matches("FRF_MID", 0x07u, 0xC0u) &&
        registers_match;
    registers_match = poc_lora_register_matches("FRF_LSB", 0x08u, 0x00u) &&
        registers_match;
    registers_match = poc_lora_register_matches("PA_CONFIG", 0x09u, 0x8Fu) &&
        registers_match;
    registers_match = poc_lora_register_matches("MODEM_CONFIG1", 0x1Du, 0x72u) &&
        registers_match;
    registers_match = poc_lora_register_matches("MODEM_CONFIG2", 0x1Eu, 0x74u) &&
        registers_match;
    registers_match = poc_lora_register_matches("MODEM_CONFIG3", 0x26u, 0x04u) &&
        registers_match;
    registers_match = poc_lora_register_matches("DETECT_OPT", 0x31u, 0xC3u) &&
        registers_match;
    registers_match = poc_lora_register_matches("INVERT_IQ", 0x33u, 0x27u) &&
        registers_match;
    registers_match = poc_lora_register_matches("DETECT_THRESH", 0x37u, 0x0Au) &&
        registers_match;
    registers_match = poc_lora_register_matches("SYNC_WORD", 0x39u, 0x12u) &&
        registers_match;
    registers_match = poc_lora_register_matches("PA_DAC", 0x4Du, 0x84u) &&
        registers_match;

    return registers_match;
}

// print expected launchpad-to-lora wiring
static void poc_print_lora_wiring_hint(void)
{
    poc_uart_write_line("LoRa wiring (LP-MSPM0G3507 -> SX1276 / RFM95W breakout):");
    poc_uart_write_line("  J1_7  PB9  SCLK -> LoRa SCK");
    poc_uart_write_line("  J2_15 PB8  PICO -> LoRa MOSI");
    poc_uart_write_line("  J2_14 PB7  POCI -> LoRa MISO");
    poc_uart_write_line("  J2_13 PB6       -> LoRa CS / NSS");
    poc_uart_write_line("  J2_12 PB0       -> LoRa RST");
    poc_uart_write_line("  J2_17 PB15      -> LoRa DIO0");
    poc_uart_write_line("  J1_1  3V3       -> LoRa VCC / 3V3");
    poc_uart_write_line("  J2_20 GND       -> LoRa GND");
}

// dump quick panel to classify spi wiring failures
static void poc_dump_lora_register_panel(void)
{
    // quick reads to classify stuck or floating miso
    static const struct {
        const char *name;
        uint8_t reg;
    } lora_debug_registers[] = {
        {"OP_MODE",   0x01u},
        {"PA_CONFIG", 0x09u},
        {"LNA",       0x0Cu},
        {"VERSION",   0x42u},
    };
    size_t register_index;
    uint8_t value = 0u;
    uint8_t mask_or = 0x00u;
    uint8_t mask_and = 0xFFu;

    for (register_index = 0u;
         register_index < (sizeof(lora_debug_registers) / sizeof(lora_debug_registers[0]));
         ++register_index) {
        if (poc_lora_read_register(lora_debug_registers[register_index].reg, &value)) {
            poc_uart_printf("LoRa SPI dump %s(0x%02X)=0x%02X",
                lora_debug_registers[register_index].name,
                lora_debug_registers[register_index].reg,
                value);
            mask_or |= value;
            mask_and &= value;
        } else {
            poc_uart_printf("LoRa SPI dump %s(0x%02X) read failed",
                lora_debug_registers[register_index].name,
                lora_debug_registers[register_index].reg);
        }
    }

    if (mask_and == 0xFFu) {
        poc_uart_write_line("All-0xFF reads => MISO is floating high.");
        poc_uart_write_line("Most common cause: LoRa MISO not wired to PB7 (J2_14).");
        poc_uart_write_line("Also check: SCK (PB9/J1_7), CS (PB6/J2_13), 3V3, GND.");
    } else if (mask_or == 0x00u) {
        poc_uart_write_line("All-0x00 reads => MISO is stuck low.");
        poc_uart_write_line("Most common cause: RST (PB0/J2_12) held low, or MISO short to GND.");
        poc_uart_write_line("Also: confirm the breakout has 3V3 and is not in shutdown.");
    } else {
        poc_uart_write_line("SPI is moving real bytes but the device is not an SX1276 (expected VERSION 0x12).");
    }
}

// initialize lora radio and verify register map
static void poc_init_lora(void)
{
    hab_sx1276_hal_t hal = {0};
    hab_sx1276_config_t config = {0};
    uint8_t version = 0u;
    uint8_t version_after = 0u;
    uint8_t lb_tx = 0u;
    uint8_t lb_rx = 0u;

    // verify mspm0 spi works before touching radio
    if (!poc_spi_internal_loopback_test(&lb_tx, &lb_rx)) {
        poc_uart_printf("SPI internal loopback FAILED (sent 0x%02X got 0x%02X)",
            lb_tx, lb_rx);
        poc_uart_write_line("MSPM0 SPI peripheral is not transferring bytes; LoRa init aborted.");
        poc_uart_write_line("Check SYSCFG_DL_SPI_SHARED_init: clock source, divider, enable.");
        return;
    }
    poc_uart_write_line("SPI internal loopback OK (MSPM0 SPI peripheral is healthy)");

    // reset radio before first version read
    poc_lora_hardware_reset();

    if (!poc_lora_read_register(0x42u, &version)) {
        poc_uart_write_line("LoRa version register read failed");
        return;
    }

    poc_uart_printf("LoRa version register = 0x%02X (expect 0x12 for SX1276/RFM95W)", version);

    if (version != 0x12u) {
        poc_uart_write_line("Step 1 (SPI peripheral) passed but step 2 (talk to SX1276) failed.");
        poc_uart_write_line("That means the bytes never make it between MSPM0 and the radio.");
        poc_dump_lora_register_panel();
        poc_print_lora_wiring_hint();
        return;
    }

    hal.context = NULL;
    hal.spi_transfer = poc_lora_spi_transfer;
    hal.set_cs = poc_lora_cs;
    hal.set_reset = poc_lora_reset;
    hal.read_irq = poc_lora_irq;
    hal.delay_ms = poc_lora_delay_ms;

    config.frequency_hz = POC_LORA_FREQUENCY_HZ;
    config.bandwidth = POC_LORA_BANDWIDTH_ENUM;
    config.spreading_factor = POC_LORA_SPREADING_FACTOR;
    config.coding_rate = POC_LORA_CODING_RATE;
    config.preamble_symbols = POC_LORA_PREAMBLE_SYMBOLS;
    config.tx_power_dbm = POC_LORA_TX_POWER_DBM;
    config.crc_enabled = true;

    if (!hab_sx1276_init(&g_lora, &hal, &config)) {
        poc_uart_write_line("LoRa init failed");
        return;
    }

    poc_uart_write_line("LoRa init OK");
    if (poc_lora_read_register(0x42u, &version_after)) {
        poc_uart_printf("LoRa version after init = 0x%02X", version_after);
    }
    poc_print_lora_debug_registers();

    if (!poc_verify_lora_debug_registers()) {
        poc_uart_write_line("LoRa verify failed: SPI readback is wrong; TX disabled");
        poc_uart_write_line("Check/remove microSD breakout, MISO contention, LoRa wiring, CS, power, and GND");
        return;
    }

    g_lora_ready = true;
    poc_uart_write_line("LoRa verify OK");
}

// build and send one periodic lora packet
static void poc_send_lora_packet(void)
{
    char payload_text[96];
    uint8_t radiohead_packet[4 + 96];
    size_t payload_text_length;
    uint32_t tx_sequence = g_lora_sequence;

    if (!g_lora_ready) {
        return;
    }

    (void)snprintf(payload_text, sizeof(payload_text), "POC,%lu,%lu",
        (unsigned long)tx_sequence,
        (unsigned long)(g_uptime_ms / 1000u));

    payload_text_length = strlen(payload_text);
    if ((payload_text_length + 4u) > sizeof(radiohead_packet)) {
        return;
    }

    // prepend 4-byte radiohead header
    radiohead_packet[0] = 0xFFu;
    radiohead_packet[1] = 0xFFu;
    radiohead_packet[2] = 0x00u;
    radiohead_packet[3] = 0x00u;
    (void)memcpy(radiohead_packet + 4, payload_text, payload_text_length);

    if (hab_sx1276_send(&g_lora,
            radiohead_packet,
            4u + payload_text_length,
            POC_LORA_TX_TIMEOUT_MS)) {
        poc_uart_printf("LoRa TX done (%u B air incl. RH hdr): %s",
            (unsigned int)(4u + (uint32_t)payload_text_length), payload_text);
        g_lora_sequence++;
    } else {
        poc_uart_write_line("LoRa TX failed");
    }
}
#endif

#if POC_ENABLE_SD
// ai assisted 
// initialize microsd logging path and header
static void poc_init_sd(void)
{
    if (!hab_sd_fatfs_init(&g_sd, "", POC_SD_LOG_PATH)) {
        poc_uart_write_line("microSD init failed");
        return;
    }

    g_sd_ready = true;
    poc_uart_printf("microSD mounted, log file %s", POC_SD_LOG_PATH);

    (void)hab_sd_fatfs_append_line(&g_sd, "seq,uptime_s,event,message");
    (void)hab_sd_fatfs_flush(&g_sd);

    if (poc_log_sd_event(0u, "boot", "micro_sd_demo_start")) {
        g_sd_sequence = 1u;
    }
}

// append one event record to microsd log
static bool poc_log_sd_event(uint32_t sequence, const char *event, const char *message)
{
    char line[160];

    if (!g_sd_ready) {
        return false;
    }

    (void)snprintf(line, sizeof(line), "%lu,%lu,%s,\"%s\"",
        (unsigned long)sequence,
        (unsigned long)(g_uptime_ms / 1000u),
        (event != NULL) ? event : "event",
        (message != NULL) ? message : "");

    if (hab_sd_fatfs_append_line(&g_sd, line) && hab_sd_fatfs_flush(&g_sd)) {
        poc_uart_printf("microSD wrote: %s", line);
        return true;
    }

    poc_uart_write_line("microSD write failed");
    return false;
}

// ai assisted 
// append periodic heartbeat record to microsd log
static void poc_log_sd_heartbeat(void)
{
    if (poc_log_sd_event(g_sd_sequence, "heartbeat", "launchpad_alive")) {
        g_sd_sequence++;
    }
}
#endif

// run selected poc demo loop
int main(void)
{
#if POC_ENABLE_LORA
    uint32_t lora_elapsed_ms = POC_LORA_PERIOD_MS;
#endif
#if POC_ENABLE_SD
    uint32_t sd_elapsed_ms = 0u;
#endif

    SYSCFG_DL_init();
    poc_platform_init();

    poc_uart_write_line("HAB LaunchPad firmware PoC");
    poc_uart_printf("Active demo mode: %s", POC_DEMO_MODE_NAME);

#if POC_ENABLE_LORA
    poc_uart_write_line("LoRa demo active");
    poc_init_lora();
#endif

#if POC_ENABLE_SD
    poc_uart_write_line("microSD demo active");
    poc_init_sd();
#endif

    while (1) {
        poc_delay_ms(POC_LOOP_PERIOD_MS);
        g_uptime_ms += POC_LOOP_PERIOD_MS;

#if POC_ENABLE_LORA
        lora_elapsed_ms += POC_LOOP_PERIOD_MS;
        if (lora_elapsed_ms >= POC_LORA_PERIOD_MS) {
            lora_elapsed_ms = 0u;
            poc_send_lora_packet();
        }
#endif

#if POC_ENABLE_SD
        sd_elapsed_ms += POC_LOOP_PERIOD_MS;
        if (sd_elapsed_ms >= POC_SD_PERIOD_MS) {
            sd_elapsed_ms = 0u;
            poc_log_sd_heartbeat();
        }
#endif
    }
}
