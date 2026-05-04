#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "hab_lora_sx1276.h"
#include "hab_sd_fatfs.h"
#include "hab_types.h"
#include "poc_config.h"
#include "poc_platform.h"
#include "ti_msp_dl_config.h"

#if POC_ENABLE_BME680
#include "hab_bme680.h"
#endif

#if POC_ENABLE_BME680
static hab_bme680_t g_bme680;
#endif
static hab_sx1276_t g_lora;
static hab_sd_fatfs_t g_sd;

#if POC_ENABLE_BME680
static bool g_bme680_ready = false;
#endif
static bool g_lora_ready = false;
static bool g_sd_ready = false;
#if POC_ENABLE_BME680
static uint8_t g_bme680_address = 0u;
#endif
static uint32_t g_uptime_ms = 0u;
static uint32_t g_lora_sequence = 0u;
static uint32_t g_sd_sequence = 0u;

static bool poc_log_sd_event(const char *event, uint32_t sequence, const char *message);

#if POC_ENABLE_BME680
static int8_t poc_bme_i2c_read(void *context,
                               uint8_t dev_addr,
                               uint8_t reg_addr,
                               uint8_t *data,
                               uint16_t length)
{
    (void)context;
    return poc_i2c_read_registers(dev_addr, reg_addr, data, length);
}

static int8_t poc_bme_i2c_write(void *context,
                                uint8_t dev_addr,
                                uint8_t reg_addr,
                                const uint8_t *data,
                                uint16_t length)
{
    (void)context;
    return poc_i2c_write_registers(dev_addr, reg_addr, data, length);
}

static void poc_bme_delay_us(void *context, uint32_t delay_us)
{
    (void)context;
    poc_delay_us(delay_us);
}
#endif

static bool poc_lora_spi_transfer(void *context,
                                  const uint8_t *tx_data,
                                  uint8_t *rx_data,
                                  size_t length)
{
    (void)context;
    return poc_spi_transfer(tx_data, rx_data, length);
}

static void poc_lora_cs(void *context, bool active)
{
    (void)context;
    poc_lora_set_cs(active);
}

static void poc_lora_reset(void *context, bool asserted)
{
    (void)context;
    poc_lora_set_reset(asserted);
}

static bool poc_lora_irq(void *context)
{
    (void)context;
    return poc_lora_read_dio0();
}

static void poc_lora_delay_ms(void *context, uint32_t delay_ms)
{
    (void)context;
    poc_delay_ms(delay_ms);
}

static void poc_print_lora_register(const char *name, uint8_t reg_addr)
{
    uint8_t value = 0u;

    if (poc_lora_read_register(reg_addr, &value)) {
        poc_uart_printf("LoRa reg %s(0x%02X)=0x%02X", name, reg_addr, value);
    } else {
        poc_uart_printf("LoRa reg %s(0x%02X) read failed", name, reg_addr);
    }
}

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

static bool poc_verify_lora_debug_registers(void)
{
    bool ok = true;

    ok = poc_lora_register_matches("FRF_MSB", 0x06u, 0xE4u) && ok;
    ok = poc_lora_register_matches("FRF_MID", 0x07u, 0xC0u) && ok;
    ok = poc_lora_register_matches("FRF_LSB", 0x08u, 0x00u) && ok;
    ok = poc_lora_register_matches("PA_CONFIG", 0x09u, 0x8Fu) && ok;
    ok = poc_lora_register_matches("MODEM_CONFIG1", 0x1Du, 0x72u) && ok;
    ok = poc_lora_register_matches("MODEM_CONFIG2", 0x1Eu, 0x74u) && ok;
    ok = poc_lora_register_matches("MODEM_CONFIG3", 0x26u, 0x04u) && ok;
    ok = poc_lora_register_matches("DETECT_OPT", 0x31u, 0xC3u) && ok;
    ok = poc_lora_register_matches("INVERT_IQ", 0x33u, 0x27u) && ok;
    ok = poc_lora_register_matches("DETECT_THRESH", 0x37u, 0x0Au) && ok;
    ok = poc_lora_register_matches("SYNC_WORD", 0x39u, 0x12u) && ok;
    ok = poc_lora_register_matches("PA_DAC", 0x4Du, 0x84u) && ok;

    return ok;
}


static void poc_run_i2c_scan(void)
{
    uint8_t address = 0u;
    bool found_any = false;

    poc_uart_write_line("I2C scan start");

    for (address = POC_I2C_SCAN_MIN_ADDRESS; address <= POC_I2C_SCAN_MAX_ADDRESS; ++address) {
        if (poc_i2c_probe(address)) {
            poc_uart_printf("I2C found address 0x%02X", address);
            found_any = true;

#if POC_ENABLE_BME680
            if (address == POC_BME680_ADDR_PRIMARY || address == POC_BME680_ADDR_SECONDARY) {
                g_bme680_address = address;
            }
#endif
        }
    }

    if (!found_any) {
        poc_uart_write_line("I2C scan found no ACKed addresses");
    } else {
        poc_uart_write_line("I2C scan complete");
    }
}

#if POC_ENABLE_BME680
static void poc_init_bme680(void)
{
    hab_bme680_bus_t bus = {0};

    if (g_bme680_address == 0u) {
        if (poc_i2c_probe(POC_BME680_ADDR_PRIMARY)) {
            g_bme680_address = POC_BME680_ADDR_PRIMARY;
        } else if (poc_i2c_probe(POC_BME680_ADDR_SECONDARY)) {
            g_bme680_address = POC_BME680_ADDR_SECONDARY;
        }
    }

    if (g_bme680_address == 0u) {
        poc_uart_write_line("BME680 init skipped: no device found at 0x76/0x77");
        return;
    }

    bus.context = NULL;
    bus.read = poc_bme_i2c_read;
    bus.write = poc_bme_i2c_write;
    bus.delay_us = poc_bme_delay_us;
    bus.i2c_address = g_bme680_address;

    if (!hab_bme680_init(&g_bme680, &bus)) {
        poc_uart_printf("BME680 init failed at 0x%02X", g_bme680_address);
        return;
    }

    g_bme680_ready = true;
    poc_uart_printf("BME680 init OK at 0x%02X", g_bme680_address);
}

static void poc_sample_bme680(void)
{
    hab_env_data_t env = {0};

    if (!g_bme680_ready) {
        return;
    }

    if (!hab_bme680_sample(&g_bme680, &env)) {
        poc_uart_write_line("BME680 sample failed");
        return;
    }

    poc_uart_printf("BME680 temp=%.2fC hum=%.2f%% pressure=%.1fPa",
        (double)env.temperature_c,
        (double)env.humidity_percent,
        (double)env.pressure_pa);
}
#endif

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

static void poc_dump_lora_register_panel(void)
{
    /* SX1276 power-on / post-reset defaults from the Semtech datasheet, useful
     * to spot whether MISO is floating high (all 0xFF) or stuck low (all 0x00)
     * versus the chip actually responding. */
    static const struct {
        const char *name;
        uint8_t reg;
    } regs[] = {
        {"OP_MODE",   0x01u},  /* expect ~0x01 (FSK STDBY) or 0x09 (LoRa SLEEP) */
        {"PA_CONFIG", 0x09u},  /* expect ~0x4F at POR */
        {"LNA",       0x0Cu},  /* expect ~0x20 at POR */
        {"VERSION",   0x42u},  /* expect 0x12 */
    };
    size_t i;
    uint8_t value = 0u;
    uint8_t mask_or = 0x00u;
    uint8_t mask_and = 0xFFu;

    for (i = 0u; i < (sizeof(regs) / sizeof(regs[0])); ++i) {
        if (poc_lora_read_register(regs[i].reg, &value)) {
            poc_uart_printf("LoRa SPI dump %s(0x%02X)=0x%02X",
                regs[i].name, regs[i].reg, value);
            mask_or |= value;
            mask_and &= value;
        } else {
            poc_uart_printf("LoRa SPI dump %s(0x%02X) read failed",
                regs[i].name, regs[i].reg);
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

static void poc_init_lora(void)
{
    hab_sx1276_hal_t hal = {0};
    hab_sx1276_config_t config = {0};
    uint8_t version = 0u;
    uint8_t version_after = 0u;
    uint8_t lb_tx = 0u;
    uint8_t lb_rx = 0u;

    /* Step 1: prove the MSPM0 SPI peripheral itself is healthy with internal
     * loopback. If this fails the radio's wiring is irrelevant. */
    if (!poc_spi_internal_loopback_test(&lb_tx, &lb_rx)) {
        poc_uart_printf("SPI internal loopback FAILED (sent 0x%02X got 0x%02X)",
            lb_tx, lb_rx);
        poc_uart_write_line("MSPM0 SPI peripheral is not transferring bytes; LoRa init aborted.");
        poc_uart_write_line("Check SYSCFG_DL_SPI_SHARED_init: clock source, divider, enable.");
        return;
    }
    poc_uart_write_line("SPI internal loopback OK (MSPM0 SPI peripheral is healthy)");

    /* Step 2: pulse the radio's RESET pin BEFORE the first SPI read so we are
     * not racing the breakout's POR or whatever state it was left in. */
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

static void poc_send_lora_packet(void)
{
    char text[96];
    uint8_t air[4 + 96];
    size_t text_len;
    uint32_t tx_sequence = g_lora_sequence;

    if (!g_lora_ready) {
        return;
    }

    (void)snprintf(text, sizeof(text), "POC,%lu,%lu",
        (unsigned long)tx_sequence,
        (unsigned long)(g_uptime_ms / 1000u));

    text_len = strlen(text);
    if ((text_len + 4u) > sizeof(air)) {
        return;
    }

    /*
     * RadioHead RH_RF95 treats the first 4 air bytes as To, From, Id, Flags and
     * only surfaces packets to recv() when To is broadcast (0xFF) or this node.
     * Raw ASCII "POC,..." fails that check, so the Feather sees nothing on Serial.
     */
    air[0] = 0xFFu;
    air[1] = 0xFFu;
    air[2] = 0x00u;
    air[3] = 0x00u;
    (void)memcpy(air + 4, text, text_len);

    if (hab_sx1276_send(&g_lora, air, 4u + text_len, POC_LORA_TX_TIMEOUT_MS)) {
        poc_uart_printf("LoRa TX done (%u B air incl. RH hdr): %s",
            (unsigned int)(4u + (uint32_t)text_len), text);
        (void)poc_log_sd_event("tx", tx_sequence, text);
        g_lora_sequence++;
    } else {
        poc_uart_write_line("LoRa TX failed");
        (void)poc_log_sd_event("tx_failed", tx_sequence, "lora_tx_failed");
    }
}

static void poc_init_sd(void)
{
    if (!hab_sd_fatfs_init(&g_sd, "", POC_SD_LOG_PATH)) {
        poc_uart_write_line("microSD init failed");
        return;
    }

    g_sd_ready = true;
    poc_uart_printf("microSD mount OK, log file %s", POC_SD_LOG_PATH);

    (void)hab_sd_fatfs_append_line(&g_sd, "event,seq,uptime_s,message");
    (void)hab_sd_fatfs_flush(&g_sd);
}

static bool poc_log_sd_event(const char *event, uint32_t sequence, const char *message)
{
    char line[160];

    if (!g_sd_ready) {
        return false;
    }

    (void)snprintf(line, sizeof(line), "%s,%lu,%lu,\"%s\"",
        (event != NULL) ? event : "event",
        (unsigned long)sequence,
        (unsigned long)(g_uptime_ms / 1000u),
        (message != NULL) ? message : "");

    if (hab_sd_fatfs_append_line(&g_sd, line) && hab_sd_fatfs_flush(&g_sd)) {
        poc_uart_printf("microSD wrote: %s", line);
        return true;
    }

    poc_uart_write_line("microSD write failed");
    return false;
}

static void poc_log_sd_heartbeat(void)
{
    if (poc_log_sd_event("heartbeat", g_sd_sequence, "launchpad_poc_ok")) {
        g_sd_sequence++;
    }
}

int main(void)
{
    uint32_t i2c_scan_elapsed_ms = POC_I2C_SCAN_PERIOD_MS;
    uint32_t lora_elapsed_ms = POC_LORA_PERIOD_MS;

    SYSCFG_DL_init();
    poc_platform_init();

    poc_uart_write_line("HAB LaunchPad firmware PoC");
    poc_uart_printf("Active test mode: %s", POC_TEST_MODE_NAME);

#if POC_ENABLE_I2C_SCAN
    poc_uart_write_line("I2C scan enabled");
    poc_run_i2c_scan();
#endif

#if POC_ENABLE_BME680
    poc_uart_write_line("BME680 test enabled");
    poc_init_bme680();
#endif

#if POC_ENABLE_LORA
    poc_uart_write_line("LoRa test enabled");
    poc_init_lora();
#endif

#if POC_ENABLE_SD
    poc_uart_write_line("microSD test enabled");
    poc_init_sd();
#endif

    while (1) {
        poc_delay_ms(POC_LOOP_PERIOD_MS);
        g_uptime_ms += POC_LOOP_PERIOD_MS;
        i2c_scan_elapsed_ms += POC_LOOP_PERIOD_MS;
        lora_elapsed_ms += POC_LOOP_PERIOD_MS;

#if POC_ENABLE_I2C_SCAN
        if (i2c_scan_elapsed_ms >= POC_I2C_SCAN_PERIOD_MS) {
            i2c_scan_elapsed_ms = 0u;
            poc_run_i2c_scan();
        }
#endif

#if POC_ENABLE_BME680
        poc_sample_bme680();
#endif

#if POC_ENABLE_SD
        poc_log_sd_heartbeat();
#endif

#if POC_ENABLE_LORA
        if (lora_elapsed_ms >= POC_LORA_PERIOD_MS) {
            lora_elapsed_ms = 0u;
            poc_send_lora_packet();
        }
#endif
    }
}
