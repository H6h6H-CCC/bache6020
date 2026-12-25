#ifndef BACHE6020_H
#define BACHE6020_H

#include <stdint.h>

/* USB CDC 回调只把字节交给这里，命令解析在主循环中完成。 */
void Bache6020_USB_Receive(const uint8_t *data, uint32_t length);
void Bache6020_USB_ResetRx(void);
void Bache6020_USB_ResetTx(void);
void Bache6020_USB_TxComplete(void);

void Bache6020_Init(void);
void Bache6020_Update(void);

#endif
