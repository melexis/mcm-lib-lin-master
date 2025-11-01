/**
 * @file
 * @brief LIN error code definitions.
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
 * @details Definitions of the LIN error codes.
 * @{
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/** frame error code enum */
typedef enum lin_err_e {
    LIN_OK = 0,                                /**< operation was successful */
    LIN_FAIL_UNKNOWN = -1,                     /**< unknown error */
    LIN_FAIL_INTERNAL = -2,                    /**< internal error */
    LIN_FAIL_TX_COLLISION = -16,               /**< collision was detected */
    LIN_FAIL_RX_STOPBIT = -17,                 /**< stopbit error was detected */
    LIN_FAIL_RX_TIMEOUT = -18,                 /**< timeout occurred during receiving */
    LIN_FAIL_CHECKSUM = -19,                   /**< checksum error was detected */
    LIN_FAIL_TX_BUS_DRV_ERROR = -20,           /**< bus did not change to low level */
    LIN_FAIL_INVALID_RESP_ID = -21,            /**< incorrect response frame id was received */
    LIN_FAIL_SERVER_ERR = -22,                 /**< internal server error occurred during handling */
    LIN_FAIL_TL_NOT_EXPECTED = -32,            /**< tl error: an unexpected response was received (cf in sf) */
    LIN_FAIL_TL_INV_NAD = -33,                 /**< tl error: an invalid nad was received */
    LIN_FAIL_TL_INV_PCI = -34,                 /**< tl error: an invalid pci was received */
    LIN_FAIL_TL_INV_FRAMECOUNTER = -35,        /**< tl error: an invalid frame counter was received */
    LIN_FAIL_TL_INV_DATALEN = -36,             /**< tl error: invalid data length */
    LIN_FAIL_MAX = -64                         /**< reserved: maximum range marker */
} lin_err_t;                                   /**< LIN error code type */

/** convert a LIN error code in a human readable message
 *
 * @param[in]  code  LIN error code to translate.
 * @returns  A constant string describing the error.
 *           Returns "Unknown error" if the code is unrecognized.
 */
const char *lin_err_to_string(lin_err_t code);

/** @} */

#ifdef __cplusplus
}
#endif
