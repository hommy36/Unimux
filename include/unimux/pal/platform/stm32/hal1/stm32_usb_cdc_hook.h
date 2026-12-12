// ================================================================================
//
//           ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
//           ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
//           ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
//           ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
//           ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
//            ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
//
// ================================================================================

/**
 * @file stm32_usb_cdc_hook.h
 * @brief 提供 STM32 HAL1 USB CDC 的板级钩子声明。
 * @date 2026-12-04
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
 *   CDC_Receive_FS:          UnimuxUSBCDC_Receive(&hUsbDeviceFS, Buf, *Len);
 *   CDC_TransmitCplt_FS:     UnimuxUSBCDC_TransmitCplt(&hUsbDeviceFS);
 *   CDC_Control_FS(CDC_SET_CONTROL_LINE_STATE):
 *                            SET_CONTROL_LINE_STATE 无数据阶段(wLength==0),DTR 在 setup 请求的 wValue bit0:
 *                            UnimuxUSBCDC_ControlLineState(&hUsbDeviceFS,
 *                                (((const USBD_SetupReqTypedef *)pbuf)->wValue & 0x01U) != 0U ? 1U : 0U);
 */
/**
 * @brief 收到一帧 USB 数据,由 CDC_Receive_FS 转发
 * @param handle USB 设备句柄
 * @param data 接收缓冲区
 * @param size 字节数
 */
void UnimuxUSBCDC_Receive(USBD_HandleTypeDef *handle, const uint8_t *data, uint32_t size);

/**
 * @brief 发送完成,由 CDC_TransmitCplt_FS 转发
 * @param handle USB 设备句柄
 */
void UnimuxUSBCDC_TransmitCplt(USBD_HandleTypeDef *handle);

/**
 * @brief 主机改变控制线状态,由 CDC_Control_FS 在 SET_CONTROL_LINE_STATE 时转发
 * @param handle USB 设备句柄
 * @param dtr 非 0 表示主机已打开端口
 */
void UnimuxUSBCDC_ControlLineState(USBD_HandleTypeDef *handle, uint8_t dtr);

#ifdef __cplusplus
}
#endif

#endif /* UNIMUX_STM32_USB_CDC_HOOK_H */
