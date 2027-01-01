#ifndef USB_HID_H
#define USB_HID_H

#include <stdint.h>

void usb_hid_init(void);
void usb_hid_send_key_a(void);
void usb_hid_send_key_release(void);

#ifdef ENABLE_DEBUG
int usb_hid_pop_istr(uint16_t *istr);
uint32_t usb_hid_get_istr_overflow(void);
#endif

uint16_t usb_hid_get_last_istr(void);

#endif
