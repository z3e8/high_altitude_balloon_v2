#ifndef POC_CONFIG_H
#define POC_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

// main loop and demo interval timing
#define POC_LOOP_PERIOD_MS         1000U
#define POC_LORA_PERIOD_MS         5000U
#define POC_SD_PERIOD_MS           10000U

// compile-time demo mode selector
#define POC_DEMO_MODE_LORA         1U
#define POC_DEMO_MODE_MICROSD      2U

#define POC_DEMO_MODE              POC_DEMO_MODE_MICROSD
// #define POC_DEMO_MODE              POC_DEMO_MODE_LORA


#if (POC_DEMO_MODE == POC_DEMO_MODE_LORA)
#define POC_ENABLE_LORA            1
#define POC_ENABLE_SD              0
#define POC_DEMO_MODE_NAME         "LORA"
#elif (POC_DEMO_MODE == POC_DEMO_MODE_MICROSD)
#define POC_ENABLE_LORA            0
#define POC_ENABLE_SD              1
#define POC_DEMO_MODE_NAME         "MICROSD"
#else
#error "Invalid POC_DEMO_MODE value"
#endif

// lora modem and tx defaults
#define POC_LORA_FREQUENCY_HZ      915000000UL
#define POC_LORA_BANDWIDTH_ENUM    7U
#define POC_LORA_SPREADING_FACTOR  7U
#define POC_LORA_CODING_RATE       1U
#define POC_LORA_PREAMBLE_SYMBOLS  8U
#define POC_LORA_TX_POWER_DBM      17
#define POC_LORA_TX_TIMEOUT_MS     1500U

// sd log file path on fatfs volume
#define POC_SD_LOG_PATH            "0:/POCLOG.CSV"

// i2c timeout loop count
#define POC_I2C_TIMEOUT_CYCLES     200000U

#endif
