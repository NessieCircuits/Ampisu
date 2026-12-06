#include <stdio.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/usb/usbd.h>
#include <zephyr/usb/class/usbd_hid.h>
#include <zephyr/usb/msos_desc.h>
#include <zephyr/usb/msos_desc.h>

#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(usb, LOG_LEVEL_INF);

#include "webusb.h"
#include "msosv2.h"

/* Console/log UART. A second CDC-ACM instance (cdc_acm_uart1, owned by
 * scpi.c) exists for the SCPI control interface, so DEVICE_DT_GET_ONE
 * (which requires a single match) no longer applies here. */
const struct device* const uart_dev = DEVICE_DT_GET(DT_NODELABEL(cdc_acm_uart0));

K_SEM_DEFINE(dtr_sem, 0, 1);

struct usbd_context* sample_usbd_setup_device(usbd_msg_cb_t msg_cb);

static void sample_msg_cb(struct usbd_context* const ctx, const struct usbd_msg* msg) {
  LOG_INF("USBD message: %s", usbd_msg_type_string(msg->type));

  if (usbd_can_detect_vbus(ctx)) {
    if (msg->type == USBD_MSG_VBUS_READY) {
      if (usbd_enable(ctx)) {
        LOG_ERR("Failed to enable device support");
      }
    }

    if (msg->type == USBD_MSG_VBUS_REMOVED) {
      if (usbd_disable(ctx)) {
        LOG_ERR("Failed to disable device support");
      }
    }
  }

  if (msg->type == USBD_MSG_CDC_ACM_CONTROL_LINE_STATE) {
    uint32_t dtr = 0U;

    uart_line_ctrl_get(msg->dev, UART_LINE_CTRL_DTR, &dtr);
    if (dtr) {
      k_sem_give(&dtr_sem);
    }
  }
}

int usb_init() {
  struct usbd_context* sample_usbd;
  int ret;
  LOG_INF("USB device support enabled");

  if (!device_is_ready(uart_dev)) {
    LOG_ERR("CDC ACM device not ready");
    return 0;
  }

  sample_usbd = sample_usbd_setup_device(sample_msg_cb);
  if (sample_usbd == NULL) {
    LOG_ERR("Failed to setup USB device");
    return -ENODEV;
  }

  ret = usbd_add_descriptor(sample_usbd, &bos_vreq_msosv2);
  if (ret) {
    LOG_ERR("Failed to add MSOSv2 capability descriptor");
    return ret;
  }

  ret = usbd_add_descriptor(sample_usbd, &bos_vreq_webusb);
  if (ret) {
    LOG_ERR("Failed to add WebUSB capability descriptor");
    return ret;
  }

  ret = usbd_init(sample_usbd);
  if (ret) {
    LOG_ERR("Failed to initialize device support");
    return ret;
  }

  if (!usbd_can_detect_vbus(sample_usbd)) {
    ret = usbd_enable(sample_usbd);
    if (ret) {
      LOG_ERR("Failed to enable device support");
      return ret;
    }
  }

  LOG_INF("USB device support enabled");
  return 0;
}