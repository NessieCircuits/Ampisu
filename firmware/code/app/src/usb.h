/*
 * USB Device Initialization
 */

#ifndef USB_H
#define USB_H

/**
 * @brief Initialize USB device support
 *
 * This function initializes the USB CDC ACM device, enables USB device
 * support, and waits for DTR (Data Terminal Ready) signal.
 *
 * @return 0 on success, or error code on failure
 */
int usb_init(void);

#endif /* USB_H */
