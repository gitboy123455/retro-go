#pragma once

#include <stdint.h>

void rg_usb_gamepad_init(void);
void rg_usb_gamepad_deinit(void);
uint32_t rg_usb_gamepad_read(void);
