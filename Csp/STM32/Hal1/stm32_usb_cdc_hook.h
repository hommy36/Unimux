#ifndef UNIMUX_STM32_USB_CDC_HOOK_H
#define UNIMUX_STM32_USB_CDC_HOOK_H

#include "usbd_def.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 在 CubeMX 生成的 usbd_cdc_if.c 的 USER CODE 6 里调用:
 *   ThmlibUsbCdc_Receive(&hUsbDeviceFS, Buf, *Len);
 * USER CODE 段在重新生成时会被保留。
 */
void ThmlibUsbCdc_Receive(USBD_HandleTypeDef *handle, const uint8_t *data, uint32_t size);

#ifdef __cplusplus
}
#endif

#endif /* UNIMUX_STM32_USB_CDC_HOOK_H */
