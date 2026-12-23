/**
 * @file
 * @brief LIN transport layer.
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
 * @details Implementations of the LIN transport layer.
 */
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "sdkconfig.h"

#include "lin_err.h"
#include "lin_master.h"

#include "lin_tl.h"

static const char *TAG = "lin-tl";

#define TL_FRAME_LEN 8
#define TL_MAX_DATA_LENGTH 4095

typedef enum {
    sf_nad = 0,
    sf_pci,
    sf_sid,
    sf_data_0,
    sf_data_1,
    sf_data_2,
    sf_data_3,
    sf_data_4,
    sf_max_len
} single_frame_bits;

typedef enum {
    ff_nad = 0,
    ff_pci,
    ff_len,
    ff_sid,
    ff_data_0,
    ff_data_1,
    ff_data_2,
    ff_data_3,
    ff_max_len
} first_frame_bits;

typedef enum {
    cf_nad = 0,
    cf_pci,
    cf_data_0,
    cf_data_1,
    cf_data_2,
    cf_data_3,
    cf_data_4,
    cf_data_5,
    cf_max_len
} cons_frame_bits;


/** Requests the transmission of 8 bytes of data in one single diagnostic request frame
 *
 * @param[in]  data  data to sent.
 * @param[in]  baudrate  baudrate to be used for this frame (in bps).
 * @return  an error code representing the result of the operation.
 */
static lin_err_t ld_put_raw(const uint8_t* data, uint32_t baudrate);

/** Reads a single diagnostic response frame data on the bus
 *
 * @param[out]  data  buffer to store received data.
 * @param[in]   baudrate  baudrate to be used for this frame (in bps).
 * @return  an error code representing the result of the operation.
 */
static lin_err_t ld_get_raw(uint8_t* data, uint32_t baudrate);


static lin_err_t ld_put_raw(const uint8_t* data, uint32_t baudrate) {
    return linmaster_send_m2s(baudrate, false, 0x3Cu, data, 8);
}

static lin_err_t ld_get_raw(uint8_t* data, uint32_t baudrate) {
    return linmaster_send_s2m(baudrate, false, 0x3Du, data, 8);
}

lin_err_t ld_send_message(uint8_t nad,
                          const uint8_t* data,
                          size_t data_length,
                          uint32_t baudrate,
                          uint32_t inter_frame) {
    lin_err_t retval;

    if ((baudrate == 0u) || (data == NULL)) {
        retval = LIN_FAIL_INTERNAL;
    } else if ((data_length >= 1) && (data_length <= TL_MAX_DATA_LENGTH)) {
        lin_err_t lin_stat;

        if (data_length > 6) {
            /* First Frame (FF) + Consecutive Frame (CF) */
            uint8_t pci = 0x10u | (uint8_t)((data_length >> 8) & 0x0Fu);
            uint8_t len_lsb = (uint8_t)(data_length & 0xFFu);

            /* Sent FF */
            uint8_t ff_data[TL_FRAME_LEN];
            ff_data[ff_nad] = nad;
            ff_data[ff_pci] = pci;
            ff_data[ff_len] = len_lsb;

            for (size_t i = 0; i < 5; i++) {
                ff_data[ff_sid + i] = data[i];
            }

            lin_stat = ld_put_raw(ff_data, baudrate);

            /* Rest of data is transmitted in cf frames */
            size_t remaining = data_length - 5;
            uint16_t max_cf = ((uint16_t)(remaining) + 5u) / 6u;
            size_t current_byte = 5;
            uint8_t cf_data[TL_FRAME_LEN];

            for (uint16_t cf_ctr = 0u; cf_ctr < max_cf; cf_ctr++) {
                if (lin_stat == LIN_OK) {
                    /* Prepare CF */
                    pci = 0x20u + ((cf_ctr + 1u) & 0xFu);

                    size_t nr_bytes = 6;
                    if ((current_byte + 6) > data_length) {
                        nr_bytes = data_length - current_byte;
                    }

                    cf_data[cf_nad] = nad;
                    cf_data[cf_pci] = pci;

                    for (size_t ctr = 0; ctr < 6; ctr++) {
                        if (ctr < nr_bytes) {
                            cf_data[cf_data_0 + ctr] = data[current_byte];
                            current_byte++;
                        } else {
                            cf_data[cf_data_0 + ctr] = 0xFFu;
                        }
                    }

                    if (inter_frame != 0u) {
                        vTaskDelay(pdMS_TO_TICKS(inter_frame));
                    }

                    /* Sent CF */
                    lin_stat = ld_put_raw(cf_data, baudrate);
                } else {
                    break;
                }
            }
        } else {
            /* Single Frame (SF) */
            uint8_t pci = (uint8_t)(data_length & 0x0Fu);

            uint8_t sf_data[TL_FRAME_LEN];
            sf_data[sf_nad] = nad;
            sf_data[sf_pci] = pci;

            for (size_t ctr = 0; ctr < 6; ctr++) {
                if (ctr < data_length) {
                    sf_data[sf_sid + ctr] = data[ctr];
                } else {
                    sf_data[sf_sid + ctr] = 0xFFu;
                }
            }

            lin_stat = ld_put_raw(sf_data, baudrate);
        }

        /* report eventual LIN frame transmission issues */
        retval = lin_stat;
    } else {
        retval = LIN_FAIL_TL_INV_DATALEN;
    }

    return retval;
}

lin_err_t ld_receive_message(uint8_t* nad,
                             uint8_t** data,
                             size_t* data_length,
                             uint32_t baudrate,
                             uint32_t inter_frame) {
    lin_err_t retval = LIN_FAIL_UNKNOWN;
    uint16_t cf_ctr = 0u;
    size_t byte_ctr = 0;

    if ((data != NULL) && (data_length != NULL) && (nad != NULL)) {
        *data = NULL;
        *data_length = 0;

        if (baudrate == 0u) {
            retval = LIN_FAIL_INTERNAL;
        }

        while (retval == LIN_FAIL_UNKNOWN) {
            uint8_t frame_data[TL_FRAME_LEN];

            lin_err_t status = ld_get_raw(frame_data, baudrate);

            if (status == LIN_OK) {
                if (*nad == 0x7Fu) {
                    *nad = frame_data[sf_nad];
                }

                if (frame_data[sf_nad] == *nad) {
                    uint8_t pci_r = frame_data[sf_pci];

                    switch (pci_r & 0xF0u) {
                        case 0x00u:
                            /* Single Frame (SF) */

                            /* frame_data[0] = nad
                             * frame_data[1] = pci (1..6)
                             * frame_data[2] = rsid = sid + 0x40
                             * frame_data[3] = data
                             * frame_data[4] = data
                             * frame_data[5] = data
                             * frame_data[6] = data
                             * frame_data[7] = data
                             */
                            if (*data == NULL) {
                                if ((pci_r == 0u) || (pci_r > (sf_max_len - sf_sid))) {
                                    retval = LIN_FAIL_TL_INV_DATALEN;
                                    ESP_LOGE(TAG, "Invalid SF data length: %u", (unsigned int)pci_r);
                                } else {
                                    uint8_t * payload = calloc(pci_r, sizeof(uint8_t));

                                    if (payload != NULL) {
                                        memcpy(&payload[0], &frame_data[sf_sid], pci_r);
                                        *data = payload;
                                        *data_length = (size_t)pci_r;

                                        retval = LIN_OK;
                                    } else {
                                        retval = LIN_FAIL_INTERNAL;
                                        ESP_LOGE(TAG, "SF mem allocation failed");
                                    }
                                }
                            } else {
                                /* we did not expect to get a SF */
                                retval = LIN_FAIL_TL_NOT_EXPECTED;
                                ESP_LOGE(TAG, "SF received while in multi frame mode");
                            }
                            break;

                        case 0x10u:
                            /* First Frame (FF) */

                            /* frame_data[0] = nad
                             * frame_data[1] = pci (0x10 + len/256)
                             * frame_data[2] = len
                             * frame_data[3] = rsid
                             * frame_data[4] = data
                             * frame_data[5] = data
                             * frame_data[6] = data
                             * frame_data[7] = data
                             */
                            if (*data == NULL) {
                                *data_length = (((size_t)(pci_r & 0x0Fu)) * 256) + (size_t)frame_data[2];
                                if ((*data_length <= (sf_max_len - sf_sid)) || (*data_length > TL_MAX_DATA_LENGTH)) {
                                    retval = LIN_FAIL_TL_INV_DATALEN;
                                    ESP_LOGE(TAG, "Invalid data length: %zu", *data_length);
                                } else {
                                    uint8_t * payload = calloc(*data_length, sizeof(uint8_t));

                                    if (payload != NULL) {
                                        memcpy(&payload[0], &frame_data[ff_sid], ff_max_len - ff_sid);
                                        byte_ctr = ff_max_len - ff_sid;
                                        *data = payload;
                                    } else {
                                        retval = LIN_FAIL_INTERNAL;
                                        ESP_LOGE(TAG, "FF mem allocation failed");
                                    }
                                }
                            } else {
                                /* we did not expect to get a FF */
                                retval = LIN_FAIL_TL_NOT_EXPECTED;
                                ESP_LOGE(TAG, "FF received while in multi frame mode");
                            }

                            break;

                        case 0x20u:
                            /* Consecutive Frame (CF) */

                            /* dev_resp[0] = nad
                             * dev_resp[1] = pci (0x20 + cf_frame_ctr)
                             * dev_resp[2] = data
                             * dev_resp[3] = data
                             * dev_resp[4] = data
                             * dev_resp[5] = data
                             * dev_resp[6] = data
                             * dev_resp[7] = data
                             */
                            if (*data != NULL) {
                                cf_ctr = (cf_ctr + 1u) & 0xFu;
                                if ((pci_r & 0xFu) == cf_ctr) {
                                    for (uint8_t ctr = cf_data_0; ctr < cf_max_len; ctr++) {
                                        if (byte_ctr < *data_length) {
                                            (*data)[byte_ctr++] = frame_data[ctr];
                                        }
                                    }

                                    if (byte_ctr >= *data_length) {
                                        retval = LIN_OK;
                                    }
                                } else {
                                    retval = LIN_FAIL_TL_INV_FRAMECOUNTER;
                                    ESP_LOGE(TAG, "Invalid frame counter received");
                                }
                            } else {
                                /* we did not expect to get a CF */
                                retval = LIN_FAIL_TL_NOT_EXPECTED;
                                ESP_LOGE(TAG, "CF received while not in multi frame mode");
                            }

                            break;

                        default:
                            /* invalid pci */
                            retval = LIN_FAIL_TL_INV_PCI;
                            ESP_LOGE(TAG, "Invalid pci received");
                            break;
                    }
                } else {
                    retval = LIN_FAIL_TL_INV_NAD;
                    ESP_LOGE(TAG, "Unexpected NAD in response");
                }

                if ((retval == LIN_FAIL_UNKNOWN) && (inter_frame != 0u)) {
                    vTaskDelay(pdMS_TO_TICKS(inter_frame));
                }
            } else {
                /* something went wrong during LIN frame transmission */
                retval = status;
                ESP_LOGE(TAG, "No slave response received (status=%d)", status);
            }
        }

        if (retval != LIN_OK) {
            if (*data != NULL) {
                free(*data);
                *data = NULL;
                *data_length = 0;
            }
        }
    } else {
        ESP_LOGE(TAG, "Invalid argument(s): data=%p data_length=%p nad=%p", data, data_length, nad);
    }

    return retval;
}
