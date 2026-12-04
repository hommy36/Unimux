/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-04
================================================================================
 * @brief 提供 STM32 HAL1 USB CDC 的板级钩子声明。
================================================================================
 */
#ifndef UNIMUX_STM32_USB_CDC_HOOK_H
#define UNIMUX_STM32_USB_CDC_HOOK_H

#include "usbd_def.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 在 CubeMX 生成的 usbd_cdc_if.c 的 USER CODE 段里调用,重新生成时会保留:
 *   CDC_Receive_FS:          ThmlibUsbCdc_Receive(&hUsbDeviceFS, Buf, *Len);
 *   CDC_TransmitCplt_FS:     ThmlibUsbCdc_TransmitCplt(&hUsbDeviceFS);
 *   CDC_Control_FS(SET_CONTROL_LINE_STATE):
 *                            ThmlibUsbCdc_ControlLineState(&hUsbDeviceFS,
 *                                (wLength >= 2U && (Buf[0] & 0x01U) != 0U) ? 1U : 0U);
 */
void ThmlibUsbCdc_Receive(USBD_HandleTypeDef *handle, const uint8_t *data, uint32_t size);
void ThmlibUsbCdc_TransmitCplt(USBD_HandleTypeDef *handle);
void ThmlibUsbCdc_ControlLineState(USBD_HandleTypeDef *handle, uint8_t dtr);

#ifdef __cplusplus
}
#endif

#endif /* UNIMUX_STM32_USB_CDC_HOOK_H */
