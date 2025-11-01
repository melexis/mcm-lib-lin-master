/**
 * @file
 * @brief LIN transport layer definitions.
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
 * @details Definitions of the LIN transport layer module.
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#include "lin_err.h"
#include "lin_master.h"

/** Send a master diagnostic request frame to a slave
 *
 * The call packs the information specified by data into one or multiple diagnostic
 * frames. The frames are transmitted to the slave node with the address NAD.
 *
 * The value of the service identifier (SID) shall be the first byte in the data area.
 * Length of data must be in the range of 1 to 4095 bytes. The length shall also include
 * the SID value, i.e. message length plus one.
 *
 * @param[in]  nad  slave node address (nad) to be used.
 * @param[in]  data  data to be transfered (1..4095 bytes).
 * @param[in]  data_length  number of bytes to sent.
 * @param[in]  baudrate  baudrate to be used for this communication [bps].
 * @param[in]  inter_frame  inter-frame time for this segmented messages [ms].
 * @return  an error code representing the result of the operation.
 */
lin_err_t ld_send_message(uint8_t nad,
                          const uint8_t* data,
                          size_t data_length,
                          uint32_t baudrate,
                          uint32_t inter_frame);

/** Receive a diagnostic slave response frame from the slave
 *
 * Receive a slave response frame from a slave node.
 * RSID will be the first byte in the data area.
 * Length will be in the range of 1 to 4095 bytes. RSID is included in the length.
 *
 * @param[in,out]  nad  expected nad, nad of responding device is returned in case input was 0x7F.
 * @param[out]  data  data read in this diagnostic session (to be freed by caller).
 * @param[out]  data_length  number of bytes read.
 * @param[in]   baudrate  baudrate to be used for this communication [bps].
 * @param[in]   inter_frame  inter-frame time for this segmented messages [ms].
 * @return  an error code representing the result of the operation.
 */
lin_err_t ld_receive_message(uint8_t* nad,
                             uint8_t** data,
                             size_t* data_length,
                             uint32_t baudrate,
                             uint32_t inter_frame);

#ifdef __cplusplus
}
#endif
