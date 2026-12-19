#pragma once

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

void WK_UsbBootIfRequested(void);
bool WK_UsbStart(void);
void WK_UsbPoll(void);
void WK_UsbWrite(const char *data, size_t length);

#ifdef __cplusplus
}
#endif
