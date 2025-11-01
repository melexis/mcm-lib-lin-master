/**
 * @file
 * @brief LIN error code module.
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
 * @details Implementations of the LIN error code module.
 */
#include <stddef.h>

#include "lin_err.h"

#define ARRAY_SIZE(arr) (sizeof(arr) / sizeof((arr)[0]))

static const struct {
    lin_err_t code;
    const char *name;
} lin_error_codes_dict[] = {
    {LIN_OK, "operation was successful"},
    {LIN_FAIL_UNKNOWN, "unknown error"},
    {LIN_FAIL_INTERNAL, "internal error"},
    {LIN_FAIL_TX_COLLISION, "collision was detected"},
    {LIN_FAIL_RX_STOPBIT, "stopbit error was detected"},
    {LIN_FAIL_RX_TIMEOUT, "timeout occurred during receiving"},
    {LIN_FAIL_CHECKSUM, "checksum error was detected"},
    {LIN_FAIL_TX_BUS_DRV_ERROR, "bus did not change to low level"},
    {LIN_FAIL_INVALID_RESP_ID, "incorrect response frame id was received"},
    {LIN_FAIL_SERVER_ERR, "internal server error occurred during handling"},
    {LIN_FAIL_TL_NOT_EXPECTED, "Transport Layer error: an unexpected response was received (cf in sf)"},
    {LIN_FAIL_TL_INV_NAD, "Transport Layer error: an invalid nad was received"},
    {LIN_FAIL_TL_INV_PCI, "Transport Layer error: an invalid pci was received"},
    {LIN_FAIL_TL_INV_FRAMECOUNTER, "Transport Layer error: an invalid frame counter was received"},
    {LIN_FAIL_TL_INV_DATALEN, "Transport Layer error: invalid data length"},
};

const char *lin_err_to_string(lin_err_t code) {
    for (size_t i = 0; i < ARRAY_SIZE(lin_error_codes_dict); ++i) {
        if (lin_error_codes_dict[i].code == code) {
            return lin_error_codes_dict[i].name;
        }
    }

    return "Unknown error";
}
