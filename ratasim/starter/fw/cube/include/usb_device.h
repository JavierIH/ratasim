// CubeMX's USB serial port (its USB_DEVICE/ and Middlewares/ are not built): what it sends is the robot's serial port.
#ifndef RATASIM_USB_DEVICE_H
#define RATASIM_USB_DEVICE_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#ifndef USBD_OK
#define USBD_OK 0U
#define USBD_BUSY 1U
#define USBD_FAIL 3U
#endif
void MX_USB_DEVICE_Init(void);
uint8_t CDC_Transmit_FS(uint8_t *data, uint16_t n);
#ifdef __cplusplus
}
#endif
#endif
