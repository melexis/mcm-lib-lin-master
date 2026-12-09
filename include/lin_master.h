/**
 * @file
 * @brief LIN master definitions.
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
 * @addtogroup lib_lin_master LIN Master Library
 *
 * @details Definitions of the LIN master module.
 * @{
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#include "lin_err.h"

/** Inter-byte noise injection mode for conformance testing */
typedef enum lin_noise_mode_e {
    LIN_NOISE_OFF = 0,              /**< Normal operation (no noise injected) */
    LIN_NOISE_INTERBYTE_GT_HALF = 1,/**< Dominant pulse > 0.5 Tbit before next start bit (N*baudrate 0xFF) */
    LIN_NOISE_INTERBYTE_LT_HALF = 2 /**< Dominant pulse < 0.5 Tbit before next start bit (TX line invert) */
} lin_noise_mode_t;

/** Initialize the LIN master module */
void linmaster_init(void);

/** Set inter-byte dominant noise injection mode (defaults to 1/6 Tbit pulse width after data[0])
 *
 * @param[in]  mode  noise injection mode.
 */
void linmaster_set_noise_mode(lin_noise_mode_t mode);

/** Set inter-byte dominant noise injection mode, custom pulse width, and target inter-byte space
 *
 * @param[in]  mode  noise injection mode.
 * @param[in]  pulse_us  dominant pulse width in microseconds (0 = default 1/6 Tbit).
 * @param[in]  byte_idx  inter-byte space index:
 *                       0 = between PID and data[0],
 *                       1..N = after data[byte_idx - 1] (e.g. 1 = between data[0] and data[1],
 *                              data_len = between data[data_len - 1] and checksum).
 */
void linmaster_set_noise_config(lin_noise_mode_t mode, uint16_t pulse_us, uint8_t byte_idx);

/** Get current inter-byte dominant noise injection mode
 *
 * @return  current noise injection mode.
 */
lin_noise_mode_t linmaster_get_noise_mode(void);

/** Get current inter-byte dominant noise pulse width in microseconds
 *
 * @return  configured pulse width in microseconds (0 = default 1/6 Tbit).
 */
uint16_t linmaster_get_noise_pulse_us(void);

/** Get current inter-byte space index where noise is injected
 *
 * @return  configured inter-byte space index.
 */
uint8_t linmaster_get_noise_byte_idx(void);

/** Enable the LIN master module
 *
 * @return  Error code representing the result of the action.
 */
lin_err_t linmaster_enable(void);

/** Disable the LIN master module
 *
 * @return  Error code representing the result of the action.
 */
lin_err_t linmaster_disable(void);

/** Generate a LIN wake up pulse
 *
 * @param[in]  pulse_time  LIN dominant bus level time for the wake up pulse [us].
 * @return  Error code representing the result of the action.
 */
lin_err_t linmaster_send_wakeup(uint32_t pulse_time);

/** Handle a master2slave frame on the bus
 *
 * @param[in]  baudrate  baudrate of the frame [bps].
 * @param[in]  enhanced_crc  true for enhanced (per LIN 2.x), false for classic CRC.
 * @param[in]  frame_id  frame identifier.
 * @param[in]  data  data to be sent.
 * @param[in]  data_len  length of the data to send.
 * @return  Error code representing the result of the action.
 */
lin_err_t linmaster_send_m2s(uint32_t baudrate,
                             bool enhanced_crc,
                             uint8_t frame_id,
                             const uint8_t* data,
                             size_t data_len);

/** Handle a slave2master frame on the bus
 *
 * @param[in]  baudrate  baudrate of the frame [bps].
 * @param[in]  enhanced_crc  true for enhanced (per LIN 2.x), false for classic CRC.
 * @param[in]  frame_id  frame identifier.
 * @param[out]  data  data received.
 * @param[in]  data_len  length of the data to be received.
 * @return  Error code representing the result of the action.
 */
lin_err_t linmaster_send_s2m(uint32_t baudrate,
                             bool enhanced_crc,
                             uint8_t frame_id,
                             uint8_t* data,
                             size_t data_len);

/** @} */

#ifdef __cplusplus
}
#endif
