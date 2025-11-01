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

/** Initialize the LIN master module */
void linmaster_init(void);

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
