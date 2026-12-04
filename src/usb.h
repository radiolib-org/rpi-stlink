/*
 * rpi-stlink — USB gadget front end (FunctionFS on the DWC2 UDC).
 *
 * Presents the Pi as an ST-Link V2 USB device (VID 0x0483 / PID 0x3748) so
 * OpenOCD's normal `adapter driver st-link` finds it. The gadget is built
 * entirely at runtime (configfs + FunctionFS); no /boot/config.txt change is
 * needed — the DWC2 controller is switched to peripheral mode on the fly.
 *
 * Endpoints (from the validated prototype):
 *   ep0  control
 *   0x81 bulk IN   (response data)
 *   0x02 bulk OUT  (commands)
 *   0x83 bulk IN   (trace/SWO — unused, kept for descriptor compatibility)
 *
 * Threading: a dedicated blocking-read thread services ep2 (commands);
 * responses are written to ep1 on demand. ep0 must stay open for the whole
 * gadget lifetime (closing any FunctionFS file disables the function).
 */
#ifndef RPI_STLINK_USB_H
#define RPI_STLINK_USB_H

/* Run the USB gadget front end (blocks until the gadget is disabled or an
 * error occurs). Returns 0 on clean shutdown. */
int usb_gadget_run(void);

#endif /* RPI_STLINK_USB_H */
