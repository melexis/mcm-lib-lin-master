/**
 * @file
 * @brief LIN master module.
 * @internal
 *
 * @copyright (C) 2023-2025 Melexis N.V.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * @endinternal
 *
 * @ingroup lib_lin_master
 *
 * @details Implementations of the LIN master module.
 */
#include <string.h>
#include <stdbool.h>
#include <stdint.h>

#include "esp_attr.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "hal/uart_hal.h"
#include "driver/gpio.h"
#include "soc/gpio_struct.h"

#include "sdkconfig.h"

#include "lin_err.h"

#include "lin_master.h"

static const char *TAG = "lin";

#define BUF_SIZE (128)
#define LIN_MAX_FRAME_DATA 8
#define LIN_MAX_TX_FRAME_SIZE (2 + LIN_MAX_FRAME_DATA + 1)
#define LIN_MAX_RX_FRAME_SIZE (2 + 2 + LIN_MAX_FRAME_DATA + 1)

static lin_noise_mode_t g_noise_mode = LIN_NOISE_OFF;
static uint16_t g_noise_pulse_us = 0u;
static uint8_t g_noise_byte_idx = 1u;

/** Update a frame identifier with its parity bits
 *
 * @param[in]  frame_id  the frame id to be converted to protected fid.
 *
 * @return  the protected frame identifier.
 */
static uint8_t linmaster_fid_to_pid(uint8_t frame_id);

/** Calculate the checksum for a frame
 *
 * @param[in]  enhanced_crc  use enhanced checksum type.
 * @param[in]  pid  protected frame identifier.
 * @param[in]  frame_data  frame data bytes.
 * @param[in]  data_len  number of frame data bytes.
 * @return  calculated checksum.
 */
static uint8_t linmaster_calc_crc(bool enhanced_crc,
                                  uint8_t pid,
                                  const uint8_t* frame_data,
                                  size_t data_len);

/** Generate a break condition on the bus
 *
 * @param[in]  baudrate  baudrate of the frame to generate a break for.
 * @return  Error code representing the result of the action.
 */
static esp_err_t linmaster_generate_break(uint32_t baudrate);

/** Set the LIN transceiver in sleep mode */
static void linmaster_set_sleep_mode(void);

/** Set the LIN transceiver in normal mode */
static void linmaster_set_normal_mode(void);

/** Inject a precise dominant pulse in IRAM by inverting the GPIO output matrix */
static void IRAM_ATTR linmaster_inject_tx_pulse_iram(uint32_t pulse_us) {
    portMUX_TYPE spinlock = portMUX_INITIALIZER_UNLOCKED;
    portENTER_CRITICAL(&spinlock);
    GPIO.func_out_sel_cfg[CONFIG_LIN_MASTER_TXD].inv_sel = 1u;
    esp_rom_delay_us(pulse_us);
    GPIO.func_out_sel_cfg[CONFIG_LIN_MASTER_TXD].inv_sel = 0u;
    portEXIT_CRITICAL(&spinlock);
}


static uint8_t linmaster_fid_to_pid(uint8_t frame_id) {
    uint8_t retval;
    uint8_t par0 = 0u;
    uint8_t par1 = 0u;

    /* P0 = ID0 xor ID1 xor ID2 xor ID4 */
    if ((frame_id & (1u << 0)) != 0u) {
        par0 = ~par0;
    }

    if ((frame_id & (1u << 1)) != 0u) {
        par0 = ~par0;
    }

    if ((frame_id & (1u << 2)) != 0u) {
        par0 = ~par0;
    }

    if ((frame_id & (1u << 4)) != 0u) {
        par0 = ~par0;
    }

    /* P1 = ~(ID1 xor ID3 xor ID4 xor ID5) */
    if ((frame_id & (1u << 1)) != 0u) {
        par1 = ~par1;
    }

    if ((frame_id & (1u << 3)) != 0u) {
        par1 = ~par1;
    }

    if ((frame_id & (1u << 4)) != 0u) {
        par1 = ~par1;
    }

    if ((frame_id & (1u << 5)) != 0u) {
        par1 = ~par1;
    }

    par1 = ~par1;

    /* delete msbit's */
    retval = 0x3fu & frame_id;

    /* add parity bits */
    if (par0 != 0u) {
        retval |= (1u << 6);
    }

    if (par1 != 0u) {
        retval |= (1u << 7);
    }

    return retval;
}

static uint8_t linmaster_calc_crc(bool enhanced_crc,
                                  uint8_t pid,
                                  const uint8_t* frame_data,
                                  size_t data_len) {
    uint16_t checksum = enhanced_crc ? pid : 0u;

    for (size_t i = 0; i < data_len; i++) {
        checksum += frame_data[i];

        /* cfr LIN spec v2.2A section 2.3.1.5 Checksum
         * ....
         * Eight bit sum with carry is equivalent to sum all values and subtract 255
         * every time the sum is greater or equal to 256
         */
        if (checksum >= 256u) {
            checksum -= 255u;
        }
    }

    return (uint8_t)(~checksum & 0xFFu);
}

static esp_err_t linmaster_generate_break(uint32_t baudrate) {
    /* See https://esp32.com/viewtopic.php?p=98456#p98456
     * Temporarily change baudrate to slightly lower and send a 0 byte
     * to get the right baudrate, we want 9 bits (1 start + 8 data) to take the time of 13 bits (one break)
     */
    uint8_t dummy = 0u;
    uart_set_baudrate(CONFIG_LIN_MASTER_UART_PORT_NUM, (baudrate * 9u) / 13u);
    uart_write_bytes(CONFIG_LIN_MASTER_UART_PORT_NUM, (char *)&dummy, 1);
    uart_wait_tx_done(CONFIG_LIN_MASTER_UART_PORT_NUM, 2);
    uart_wait_tx_done(CONFIG_LIN_MASTER_UART_PORT_NUM, 2);
    uart_set_baudrate(CONFIG_LIN_MASTER_UART_PORT_NUM, baudrate);

    #if 0
    uart_hal_clr_intsts_mask(&(uart_context[uart_num].hal), UART_INTR_TX_BRK_DONE);
    UART_ENTER_CRITICAL_ISR(&(uart_context[uart_num].spinlock));
    uart_hal_tx_break(&(uart_context[uart_num].hal), p_uart->tx_brk_len);
    uart_hal_ena_intr_mask(&(uart_context[uart_num].hal), UART_INTR_TX_BRK_DONE);
    UART_EXIT_CRITICAL_ISR(&(uart_context[uart_num].spinlock));
    #endif
    return ESP_OK;
}

static void linmaster_set_sleep_mode(void) {
    gpio_set_level(CONFIG_LIN_MASTER_SLEEP, 0u);
}

static void linmaster_set_normal_mode(void) {
    gpio_set_level(CONFIG_LIN_MASTER_SLEEP, 1u);
}

void linmaster_init(void) {
    gpio_reset_pin(CONFIG_LIN_MASTER_SLEEP);
    gpio_set_direction(CONFIG_LIN_MASTER_SLEEP, GPIO_MODE_OUTPUT);

    linmaster_disable();

    /* Configure parameters of an UART driver, communication pins and install the driver */
    uart_config_t uart_config = {
        .baud_rate = 19200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1_5,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    int intr_alloc_flags = 0;

#if CONFIG_UART_ISR_IN_IRAM
    intr_alloc_flags = ESP_INTR_FLAG_IRAM;
#endif

    ESP_ERROR_CHECK(uart_driver_install(CONFIG_LIN_MASTER_UART_PORT_NUM,
                                        BUF_SIZE * 2,
                                        0,
                                        0,
                                        NULL,
                                        intr_alloc_flags));
    ESP_ERROR_CHECK(uart_param_config(CONFIG_LIN_MASTER_UART_PORT_NUM, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(CONFIG_LIN_MASTER_UART_PORT_NUM,
                                 CONFIG_LIN_MASTER_TXD,
                                 CONFIG_LIN_MASTER_RXD,
                                 UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));
}

lin_err_t linmaster_enable(void) {
    linmaster_set_normal_mode();
    return LIN_OK;
}

lin_err_t linmaster_disable(void) {
    linmaster_set_sleep_mode();
    return LIN_OK;
}

void linmaster_set_noise_mode(lin_noise_mode_t mode) {
    linmaster_set_noise_config(mode, 0u, 1u);
}

void linmaster_set_noise_config(lin_noise_mode_t mode, uint16_t pulse_us, uint8_t byte_idx) {
    g_noise_mode = mode;
    g_noise_pulse_us = pulse_us;
    g_noise_byte_idx = byte_idx;
    ESP_LOGI(TAG,
             "inter-byte noise mode set to %d, pulse_us=%u, byte_idx=%u",
             (int)mode,
             (unsigned)pulse_us,
             (unsigned)byte_idx);
}

lin_noise_mode_t linmaster_get_noise_mode(void) {
    return g_noise_mode;
}

uint16_t linmaster_get_noise_pulse_us(void) {
    return g_noise_pulse_us;
}

uint8_t linmaster_get_noise_byte_idx(void) {
    return g_noise_byte_idx;
}

lin_err_t linmaster_send_wakeup(uint32_t pulse_time) {
    uint8_t dummy = 0;
    uart_set_baudrate(CONFIG_LIN_MASTER_UART_PORT_NUM, 9000000u / pulse_time);
    uart_write_bytes(CONFIG_LIN_MASTER_UART_PORT_NUM, (char *)&dummy, 1);
    uart_wait_tx_done(CONFIG_LIN_MASTER_UART_PORT_NUM, 2);
    uart_wait_tx_done(CONFIG_LIN_MASTER_UART_PORT_NUM, 2);
    return LIN_OK;
}

lin_err_t linmaster_send_m2s(uint32_t baudrate,
                             bool enhanced_crc,
                             uint8_t frame_id,
                             const uint8_t* data,
                             size_t data_len) {
    lin_err_t retval = LIN_OK;
    size_t frame_len = 2 + data_len + 1;
    uint8_t frame[LIN_MAX_TX_FRAME_SIZE];
    frame[0] = 0x55u;
    frame[1] = linmaster_fid_to_pid(frame_id);
    memcpy(&frame[2], data, data_len);
    frame[frame_len - 1] = linmaster_calc_crc(enhanced_crc, frame[1], &frame[2], data_len);

    uart_flush_input(CONFIG_LIN_MASTER_UART_PORT_NUM);
    uart_set_baudrate(CONFIG_LIN_MASTER_UART_PORT_NUM, baudrate);
/*    (void)uart_write_bytes_with_break(CONFIG_LIN_MASTER_UART_PORT_NUM, NULL, 0, 19); */
    (void)linmaster_generate_break(baudrate);

    size_t expected_rx_len = frame_len + 1u;
    bool tx_ok = false;
    size_t prefix_len = 2u + (size_t)g_noise_byte_idx;

    if ((g_noise_mode != LIN_NOISE_OFF) && (data_len >= 1u) && (prefix_len < frame_len)) {
        /* 1. Send Sync + PID + data bytes up to the target inter-byte space */
        if (uart_write_bytes(CONFIG_LIN_MASTER_UART_PORT_NUM,
                             (const void *)frame,
                             prefix_len) == (int)prefix_len) {
            (void)uart_wait_tx_done(CONFIG_LIN_MASTER_UART_PORT_NUM, pdMS_TO_TICKS(15));

            uint32_t pulse_us = (g_noise_pulse_us > 0u) ? (uint32_t)g_noise_pulse_us : (1000000u / (baudrate * 6u));
            if (pulse_us == 0u) {
                pulse_us = 1u;
            }

            if (g_noise_mode == LIN_NOISE_INTERBYTE_GT_HALF) {
                /* 2a. Inject dominant pulse (> 0.5 Tbit before next start bit) using 0xFF at adjusted baudrate */
                uint8_t glitch = 0xFFu;
                uint32_t glitch_baud = 1000000u / pulse_us;
                uart_set_baudrate(CONFIG_LIN_MASTER_UART_PORT_NUM, glitch_baud);
                (void)uart_write_bytes(CONFIG_LIN_MASTER_UART_PORT_NUM, (const char *)&glitch, 1);
                (void)uart_wait_tx_done(CONFIG_LIN_MASTER_UART_PORT_NUM, pdMS_TO_TICKS(15));
                uart_set_baudrate(CONFIG_LIN_MASTER_UART_PORT_NUM, baudrate);
                expected_rx_len += 1u;
            } else {
                /* 2b. Inject dominant pulse (< 0.5 Tbit before next start bit) via GPIO matrix output inversion */
                uint32_t pre_delay_us = 1000000u / (baudrate * 2u);
                uint32_t post_delay_us = 1000000u / (baudrate * 4u);
                esp_rom_delay_us(pre_delay_us);
                linmaster_inject_tx_pulse_iram(pulse_us);
                esp_rom_delay_us(post_delay_us);
                expected_rx_len += 1u;
            }

            /* 3. Send remaining data bytes + checksum */
            size_t rem_len = frame_len - prefix_len;
            if (uart_write_bytes(CONFIG_LIN_MASTER_UART_PORT_NUM,
                                 (const void *)&frame[prefix_len],
                                 rem_len) == (int)rem_len) {
                tx_ok = true;
            }
        }
    } else {
        if (uart_write_bytes(CONFIG_LIN_MASTER_UART_PORT_NUM,
                             (const void *)frame,
                             frame_len) == (int)frame_len) {
            tx_ok = true;
        }
    }

    if (!tx_ok) {
        retval = LIN_FAIL_TX_BUS_DRV_ERROR;
    } else {
        /* calculate timeout */
        const uint32_t bits_per_frame = (10u * (data_len + 4u));
        const TickType_t timeout_ticks = pdMS_TO_TICKS((bits_per_frame * 1000u) / baudrate + 20u);

        /* use RX to read back our full frame and have a kind of uart_wait_tx_done() functionality */

        /* RX also sees the break as 0x00 so adding 1 more byte */
        uint8_t rx_frame[LIN_MAX_RX_FRAME_SIZE];
        int rx_len = uart_read_bytes(CONFIG_LIN_MASTER_UART_PORT_NUM,
                                     rx_frame,
                                     (uint32_t)expected_rx_len,
                                     timeout_ticks);
        (void)uart_wait_tx_done(CONFIG_LIN_MASTER_UART_PORT_NUM, timeout_ticks);

        ESP_LOG_BUFFER_HEX_LEVEL(TAG, rx_frame, rx_len, ESP_LOG_DEBUG);
    }

    return retval;
}

lin_err_t linmaster_send_s2m(uint32_t baudrate,
                             bool enhanced_crc,
                             uint8_t frame_id,
                             uint8_t* data,
                             size_t data_len) {
    lin_err_t retval = LIN_FAIL_UNKNOWN;
    size_t frame_len = 2 + data_len + 1;
    uint8_t frame[2];
    frame[0] = 0x55u;
    frame[1] = linmaster_fid_to_pid(frame_id);

    uart_flush_input(CONFIG_LIN_MASTER_UART_PORT_NUM);
    uart_set_baudrate(CONFIG_LIN_MASTER_UART_PORT_NUM, baudrate);
/*    (void)uart_write_bytes_with_break(CONFIG_LIN_MASTER_UART_PORT_NUM, NULL, 0, 19); */
    (void)linmaster_generate_break(baudrate);
    if (uart_write_bytes(CONFIG_LIN_MASTER_UART_PORT_NUM, (const void *)frame, 2) != 2) {
        retval = LIN_FAIL_TX_BUS_DRV_ERROR;
    } else {
        /* calculate timeout */
        const uint32_t bits_per_frame = (10u * (data_len + 4u));
        const TickType_t timeout_ticks = pdMS_TO_TICKS((bits_per_frame * 1000u) / baudrate + 20u);

        /* RX also sees the break as 0x00 so adding 1 more byte */
        uint8_t rx_frame[LIN_MAX_RX_FRAME_SIZE];
        int rx_len = uart_read_bytes(CONFIG_LIN_MASTER_UART_PORT_NUM,
                                     rx_frame,
                                     (uint32_t)(frame_len + 1),
                                     timeout_ticks);

        if (rx_len >= (int)(data_len + 4)) {
            uint8_t calc_crc = linmaster_calc_crc(enhanced_crc, rx_frame[2], &rx_frame[3], data_len);
            if (calc_crc == rx_frame[rx_len - 1]) {
                memcpy(data, &rx_frame[3], data_len);
                ESP_LOG_BUFFER_HEX_LEVEL(TAG, rx_frame, rx_len, ESP_LOG_DEBUG);
                retval = LIN_OK;
            } else {
                retval = LIN_FAIL_CHECKSUM;
            }
        } else {
            retval = LIN_FAIL_RX_TIMEOUT;
        }
    }

    return retval;
}
