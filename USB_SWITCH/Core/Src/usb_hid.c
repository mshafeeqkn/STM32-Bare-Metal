#include "usb_hid.h"
#include "stm32f1xx.h"
#include "led.h"
#include <stddef.h>

// USB packet-memory (PMA) byte offsets for endpoint 0 RX/TX and endpoint 1 IN.
#define USB_EP0_RX_ADDR  0x40U  // 64-byte control OUT/SETUP receive buffer.
#define USB_EP0_TX_ADDR  0x80U  // Control IN descriptor/status transmit buffer.
#define USB_EP1_TX_ADDR  0xC0U  // 8-byte HID keyboard interrupt-IN report buffer.

static volatile uint16_t *const pma = (volatile uint16_t *)USB_PMAADDR;
static volatile uint16_t *const ep_reg[8] = {
    &USB->EP0R, &USB->EP1R, &USB->EP2R, &USB->EP3R,
    &USB->EP4R, &USB->EP5R, &USB->EP6R, &USB->EP7R
};

static uint8_t configured;
static uint8_t pending_address;
static uint8_t report_pending;

#ifdef ENABLE_DEBUG
#define USB_ISTR_QUEUE_SIZE 32U
static volatile uint16_t istr_queue[USB_ISTR_QUEUE_SIZE];
static volatile uint16_t istr_queue_head;
static volatile uint16_t istr_queue_tail;
static volatile uint32_t istr_queue_overflow;

static void record_istr(uint16_t istr)
{
    uint16_t next = (uint16_t)((istr_queue_head + 1U) % USB_ISTR_QUEUE_SIZE);

    if (next == istr_queue_tail) {
        istr_queue_overflow++;
        return;
    }

    istr_queue[istr_queue_head] = istr;
    istr_queue_head = next;
}

int usb_hid_pop_istr(uint16_t *istr)
{
    if (istr_queue_head == istr_queue_tail) {
        return 0;
    }

    *istr = istr_queue[istr_queue_tail];
    istr_queue_tail = (uint16_t)((istr_queue_tail + 1U) % USB_ISTR_QUEUE_SIZE);
    return 1;
}

uint32_t usb_hid_get_istr_overflow(void)
{
    return istr_queue_overflow;
}
#endif

static void pma_write(uint16_t address, const uint8_t *data, uint16_t length)
{
    uint16_t i;
    for (i = 0U; i < length; i += 2U) {
        uint16_t word = data[i];
        if ((i + 1U) < length) word |= (uint16_t)((uint16_t)data[i + 1U] << 8);
        pma[address / 2U + i / 2U] = word;
    }
}

static void pma_read(uint16_t address, uint8_t *data, uint16_t length)
{
    uint16_t i;
    for (i = 0U; i < length; i += 2U) {
        uint16_t word = pma[address / 2U + i / 2U];
        data[i] = (uint8_t)word;
        if ((i + 1U) < length) data[i + 1U] = (uint8_t)(word >> 8);
    }
}

static void set_ep_status(uint8_t ep, uint16_t rx_status, uint16_t tx_status)
{
    uint16_t reg = *ep_reg[ep];
    reg &= ~(USB_EPRX_STAT | USB_EPTX_STAT | USB_EP_CTR_RX | USB_EP_CTR_TX);
    reg |= rx_status | tx_status;
    *ep_reg[ep] = reg;
}

static void ep0_tx(const uint8_t *data, uint16_t length)
{
    pma_write(USB_EP0_TX_ADDR, data, length);
    // EP0 TX descriptor COUNT register is BTABLE word 1.
    pma[1U] = length;
    set_ep_status(0U, USB_EP_RX_NAK, USB_EP_TX_VALID);
}

static void ep0_status(void)
{
    // A zero-length status stage uses EP0 TX COUNT = 0.
    pma[1U] = 0U;
    set_ep_status(0U, USB_EP_RX_VALID, USB_EP_TX_VALID);
}

// USB standard device descriptor (18 bytes):
// bLength=18, bDescriptorType=DEVICE, USB 2.00, vendor/class/device,
// packet size=8, VID=0483, PID=2050, release=0001, no strings, one config.
static const uint8_t device_descriptor[] = {
    18, 1, 0x10, 0x01, 0, 0, 0, 8,
    0x83, 0x04, 0x50, 0x20, 0x00, 0x01, 0, 0, 0, 1
};

// USB configuration descriptor (9 bytes), followed by HID and endpoint
// descriptors: 43 bytes total, 1 interface, bus-powered, 50 mA max.
static const uint8_t config_descriptor[] = {
    // bLength, bDescriptorType=CONFIGURATION, wTotalLength=43,
    // bNumInterfaces=1, bConfigurationValue=1, no config name, 5V bus, 50 mA.
    9, 2, 43, 0, 1, 1, 0, 0x80, 50,

    // HID interface: interface 0, alternate 0, one HID endpoint,
    // class=HID, subclass=keyboard boot interface, protocol=keyboard.
    9, 4, 0, 0, 1, 3, 1, 1, 0,

    // HID descriptor: HID 1.11, no country code, one class descriptor,
    // descriptor type=REPORT, and the 48-byte report descriptor length.
    9, 0x21, 0x11, 0x01, 0, 1, 0x22, 48, 0,

    // HID endpoint descriptor: IN endpoint 1, interrupt, 8-byte reports,
    // polled every 10 ms.
    7, 5, 0x81, 3, 8, 0, 10
};

// HID report descriptor for a standard 104-key keyboard report:
// one 8-bit modifier byte, one reserved byte, and six 8-bit keycodes.
static const uint8_t hid_report_descriptor[] = {
    // Usage page=Generic Desktop, usage=Keyboard, collection=Application.
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01,

    // Modifier byte: 8 buttons, usage page=Keyboard, values Left Ctrl through Right GUI.
    0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7,
    0x15, 0x00, 0x25, 0x01, 0x75, 0x01,
    0x95, 0x08, 0x81, 0x02,

    // Reserved byte: one 8-bit value with no defined usage.
    0x95, 0x01, 0x75, 0x08, 0x81, 0x01,

    // Key array: six 8-bit keycodes, 0 = no key, keyboard usage range 0x00-0x65.
    0x95, 0x06, 0x75, 0x08, 0x15, 0x00,
    0x25, 0x65, 0x19, 0x00, 0x29, 0x65,
    0x81, 0x00, 0xC0
};

// English (United States) language ID table: 4 bytes, bString=LANGID 0x0409.
static const uint8_t string_lang[] = {4, 3, 0x09, 0x04};

// Manufacturer string descriptor: 11 UTF-16LE characters preceded by 2-byte header.
static const uint8_t string_manufacturer[] = {
    22, 3, 'S',0, 'T',0, 'M',0, '3',0, '2',0
};

// Product string descriptor: HID keyboard name encoded as UTF-16LE.
static const uint8_t string_product[] = {
    18, 3, 'H',0, 'I',0, 'D',0, ' ',0, 'A',0
};

static void send_descriptor(const uint8_t *descriptor, uint16_t length, uint16_t requested)
{
    if (length > requested) length = requested;
    ep0_tx(descriptor, length);
}

static void handle_setup(void)
{
    uint8_t setup[8];
    pma_read(USB_EP0_RX_ADDR, setup, 8U);

    uint8_t request_type = setup[0];
    uint8_t request = setup[1];
    uint16_t value = (uint16_t)setup[2] | ((uint16_t)setup[3] << 8);
    uint16_t length = (uint16_t)setup[6] | ((uint16_t)setup[7] << 8);

    if (request_type == 0x80U && request == 0x06U) {
        uint8_t descriptor_type = (uint8_t)(value >> 8);
        if (descriptor_type == 0x01U) send_descriptor(device_descriptor, sizeof(device_descriptor), length);
        else if (descriptor_type == 0x02U) send_descriptor(config_descriptor, sizeof(config_descriptor), length);
        else if (descriptor_type == 0x03U) {
            uint8_t index = (uint8_t)value;
            if (index == 0U) send_descriptor(string_lang, sizeof(string_lang), length);
            else if (index == 1U) send_descriptor(string_manufacturer, sizeof(string_manufacturer), length);
            else send_descriptor(string_product, sizeof(string_product), length);
        } else if (descriptor_type == 0x22U) {
            send_descriptor(hid_report_descriptor, sizeof(hid_report_descriptor), length);
        } else ep0_status();
    } else if (request_type == 0x00U && request == 0x05U) {
        pending_address = (uint8_t)value;
        ep0_status();
    } else if (request_type == 0x00U && request == 0x09U) {
        configured = 1U;
        ep0_status();
    } else if (request_type == 0x81U && request == 0x00U) {
        static const uint8_t status[2] = {0, 0};
        send_descriptor(status, 2U, length);
    } else if (request_type == 0x21U && request == 0x0AU) {
        ep0_status();
    } else if (request_type == 0x21U && request == 0x09U) {
        ep0_status();
    } else if (request_type == 0xA1U && request == 0x01U) {
        static const uint8_t idle_report[8] = {0};
        send_descriptor(idle_report, 8U, length);
    } else {
        ep0_status();
    }
}

void USB_LP_CAN1_RX0_IRQHandler(void)
{
    uint16_t istr = USB->ISTR;

#ifdef ENABLE_DEBUG
    record_istr(istr);
#endif

    if ((istr & USB_ISTR_RESET) != 0U) {
        USB->ISTR = 0U;
        USB->DADDR = USB_DADDR_EF;
        configured = 0U;
        pending_address = 0U;

        // BTABLE layout: EP0 TX address/count, EP0 RX address/count,
        // then EP1 TX address/count.
        pma[0U] = USB_EP0_TX_ADDR;
        pma[1U] = 0U;
        pma[2U] = USB_EP0_RX_ADDR;
        pma[3U] = 0x8400U; // 64-byte RX buffer, 32-bit blocks.
        pma[4U] = USB_EP1_TX_ADDR;
        pma[5U] = 0U;

        USB->EP0R = USB_EP_CONTROL | USB_EP_RX_VALID | USB_EP_TX_NAK;
        USB->EP1R = USB_EP_INTERRUPT | 1U | USB_EP_RX_DIS | USB_EP_TX_NAK;
        USB->CNTR &= ~(USB_CNTR_RESETM);
        return;
    }

    if ((istr & USB_ISTR_CTR) != 0U) {
        uint8_t ep = (uint8_t)(istr & USB_ISTR_EP_ID);

        if (ep == 0U) {
            uint16_t ep0 = USB->EP0R;
            if ((ep0 & USB_EP_CTR_RX) != 0U) {
                if ((ep0 & USB_EP_SETUP) != 0U) handle_setup();
                else set_ep_status(0U, USB_EP_RX_VALID, USB_EP_TX_NAK);
                USB->EP0R = (uint16_t)(USB->EP0R & ~(USB_EP_CTR_RX));
            }
            if ((USB->EP0R & USB_EP_CTR_TX) != 0U) {
                USB->EP0R = (uint16_t)(USB->EP0R & ~(USB_EP_CTR_TX));
                if (pending_address != 0U) {
                    USB->DADDR = USB_DADDR_EF | pending_address;
                    pending_address = 0U;
                }
                set_ep_status(0U, USB_EP_RX_VALID, USB_EP_TX_NAK);
            }
        } else if (ep == 1U) {
            if ((USB->EP1R & USB_EP_CTR_TX) != 0U) {
                USB->EP1R = (uint16_t)(USB->EP1R & ~(USB_EP_CTR_TX));
                report_pending = 0U;
                set_ep_status(1U, USB_EP_RX_DIS, USB_EP_TX_NAK);
            }
        }
    }

    if ((istr & USB_ISTR_SUSP) != 0U) {
        USB->ISTR = (uint16_t)(USB->ISTR & ~USB_ISTR_SUSP);
        USB->CNTR |= USB_CNTR_FSUSP;
    }

    USB->ISTR = 0U;
}

void usb_hid_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_USBEN;

    // Force a proper USB peripheral reset: set power-down and force-reset,
    // wait, remove the reset while power is still down, wait, then power up.
    USB->CNTR = USB_CNTR_FRES | USB_CNTR_PDWN;
    for (volatile uint32_t i = 0U; i < 7200U; ++i) __asm volatile("nop");
    USB->CNTR = USB_CNTR_FRES;
    for (volatile uint32_t i = 0U; i < 7200U; ++i) __asm volatile("nop");
    USB->CNTR = 0U;

    USB->BTABLE = 0U;
    USB->ISTR = 0U;
    USB->CNTR = USB_CNTR_CTRM | USB_CNTR_RESETM | USB_CNTR_SUSPM;

    NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, 1U);
    NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);
}

void usb_hid_send_key_a(void)
{
    if (!configured || report_pending) return;

    static const uint8_t key_a_report[8] = {0, 0, 0x04, 0, 0, 0, 0, 0};
    pma_write(USB_EP1_TX_ADDR, key_a_report, 8U);
    // EP1 TX COUNT register is BTABLE word 5; valid byte count is 8.
    pma[5U] = 8U;

    report_pending = 1U;
    set_ep_status(1U, USB_EP_RX_DIS, USB_EP_TX_VALID);
}

void usb_hid_send_key_release(void)
{
    if (!configured || report_pending) return;

    static const uint8_t release_report[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    pma_write(USB_EP1_TX_ADDR, release_report, 8U);
    // EP1 TX COUNT is 8 bytes for an empty keyboard report.
    pma[5U] = 8U;

    report_pending = 1U;
    set_ep_status(1U, USB_EP_RX_DIS, USB_EP_TX_VALID);
}
