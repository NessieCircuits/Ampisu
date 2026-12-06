/*
 * Copyright (c) 2024 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef SFUNC_H
#define SFUNC_H

#include <zephyr/kernel.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Maximum message size */
#define SFUNC_MAX_MSG_SIZE 512

/* Message structure for queue communication */
struct sfunc_msg {
  size_t len;
  uint8_t data[SFUNC_MAX_MSG_SIZE];
};

/**
 * @brief Send data to the USB host
 *
 * This function sends data to the USB host through the bulk IN endpoint.
 * If a transfer is already in progress, the data will be queued for later
 * transmission.
 *
 * @param data Pointer to data buffer to send
 * @param len Length of data to send (max SFUNC_MAX_MSG_SIZE bytes)
 * @param timeout Time to wait if the TX queue is full
 *
 * @retval 0 Success
 * @retval -EINVAL Invalid parameters
 * @retval -ENOTCONN USB not connected/enabled
 * @retval -ENOMEM TX queue is full
 */
int sfunc_send(const uint8_t *data, size_t len, k_timeout_t timeout);

/**
 * @brief Receive data from the USB host
 *
 * This function retrieves data received from the USB host through the
 * bulk OUT endpoint.
 *
 * @param data Pointer to buffer to store received data
 * @param max_len Maximum buffer size
 * @param timeout Time to wait if no data is available
 *
 * @return Number of bytes received on success (>= 0)
 * @retval -EINVAL Invalid parameters
 * @retval -EAGAIN No data available (timeout)
 * @retval -ENOMEM Buffer too small for received message
 */
int sfunc_recv(uint8_t *data, size_t max_len, k_timeout_t timeout);

/**
 * @brief Get the USB interface number of the WebUSB (vendor) function
 *
 * Only valid once the USB device has been initialized.
 */
uint8_t sfunc_get_interface_number(void);

#ifdef __cplusplus
}
#endif

#endif /* SFUNC_H */
