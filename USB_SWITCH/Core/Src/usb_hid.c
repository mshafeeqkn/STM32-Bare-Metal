#include "usb_hid.h"
#include "stm32f1xx.h"
#include "led.h"
#include <stddef.h>

// USB packet-memory (PMA) byte offsets for endpoint 0 RX/TX and endpoint 1 IN.
#define USB_EP0_RX_ADDR  0x40U  // 64-byte control OUT/SETUP receive buffer.
#define USB_EP0_TX_ADDR  0x80U  // Control IN descriptor/status transmit buffer.
#define USB_EP1_TX_ADDR  0xC0U  // 8-byte HID keyboard interrupt-IN report buffer.
#define PMA_WORD_INDEX(byte_address) (((uint16_t)(byte_address) / 2U) * 2U)

static volatile uint16_t *const pma = (volatile uint16_t *)USB_PMAADDR;
static volatile uint16_t *const ep_reg[8] = {
    &USB->EP0R, &USB->EP1R, &USB->EP2R, &USB->EP3R,
    &USB->EP4R, &USB->EP5R, &USB->EP6R, &USB->EP7R
};

static void btable_write(uint16_t byte_offset, uint16_t value);

static uint8_t configured;
static uint8_t pending_address;
static uint8_t report_pending;

typedef enum {
    EP0_IDLE,
    EP0_IN_DATA,
    EP0_STATUS_IN,
    EP0_STATUS_OUT,
    EP0_OUT_DATA
} Ep0State_t;

static Ep0State_t ep0_state;
static const uint8_t *ep0_in_data;
static uint16_t ep0_in_remaining;
static uint8_t address_pending;
static uint8_t pending_configuration;
static uint8_t configuration_pending;
static uint8_t active_configuration;

static void ep0_send_next_in_packet(void);
static void ep0_start_in(const uint8_t *data, uint16_t length, uint16_t requested);
static void ep0_start_status_in(void);
static void ep0_start_status_out(void);

#ifdef ENABLE_DEBUG
typedef struct {
    uint16_t istr;
    uint16_t ep0r;
    uint8_t setup[8];
} UsbIstrDebugEntry_t;

#define USB_ISTR_QUEUE_SIZE 32U
static volatile UsbIstrDebugEntry_t istr_queue[USB_ISTR_QUEUE_SIZE];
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

    istr_queue[istr_queue_head].istr = istr;
    istr_queue[istr_queue_head].ep0r = USB->EP0R;
    for (uint8_t i = 0U; i < 8U; i += 2U) {
        uint16_t word = pma[PMA_WORD_INDEX(USB_EP0_RX_ADDR) + (i / 2U) * 2U];
        istr_queue[istr_queue_head].setup[i] = (uint8_t)word;
        istr_queue[istr_queue_head].setup[i + 1U] = (uint8_t)(word >> 8);
    }
    istr_queue_head = next;
}

uint32_t usb_hid_get_istr_overflow(void)
{
    return istr_queue_overflow;
}

int usb_hid_pop_debug_entry(uint16_t *istr, uint16_t *ep0r, uint8_t setup[8])
{
    if (istr_queue_head == istr_queue_tail) {
        return 0;
    }

    volatile UsbIstrDebugEntry_t *entry = &istr_queue[istr_queue_tail];
    *istr = entry->istr;
    *ep0r = entry->ep0r;

    for (uint8_t i = 0U; i < 8U; i++) {
        setup[i] = entry->setup[i];
    }

    istr_queue_tail = (uint16_t)((istr_queue_tail + 1U) % USB_ISTR_QUEUE_SIZE);
    return 1;
}
#endif

static void pma_write(uint16_t address, const uint8_t *data, uint16_t length)
{
    uint16_t i;
    for (i = 0U; i < length; i += 2U) {
        uint16_t word = data[i];
        if ((i + 1U) < length) word |= (uint16_t)((uint16_t)data[i + 1U] << 8);
        pma[PMA_WORD_INDEX(address) + (i / 2U) * 2U] = word;
    }
}

static void pma_read(uint16_t address, uint8_t *data, uint16_t length)
{
    uint16_t i;
    for (i = 0U; i < length; i += 2U) {
        uint16_t word = pma[PMA_WORD_INDEX(address) + (i / 2U) * 2U];
        data[i] = (uint8_t)word;
        if ((i + 1U) < length) data[i + 1U] = (uint8_t)(word >> 8);
    }
}

static void set_ep_status(uint8_t ep, uint16_t rx_status, uint16_t tx_status)
{
    uint16_t reg = *ep_reg[ep];
    uint16_t status_toggles = (uint16_t)
        (((reg & USB_EPRX_STAT) ^ rx_status) |
         ((reg & USB_EPTX_STAT) ^ tx_status));

    // STAT_RX/TX bits toggle when written as 1. Write only bits whose
    // current values differ from the requested state. Preserve CTR flags.
    *ep_reg[ep] = (uint16_t)((reg & USB_EPREG_MASK) | status_toggles);
}

static void clear_ep_ctr(uint8_t ep, uint16_t ctr_flags)
{
    // EPnR CTR bits are cleared by writing zero; STAT/DTOG fields are excluded
    // because they have toggle-on-write semantics.
    uint16_t reg = *ep_reg[ep] & USB_EPREG_MASK;
    reg &= (uint16_t)~ctr_flags;
    *ep_reg[ep] = reg;
}

// USB standard device descriptor (18 bytes):
// bLength=18, bDescriptorType=DEVICE, USB 2.00, vendor/class/device,
// packet size=8, VID=0483, PID=2050, release=0001, no strings, one config.
static const uint8_t device_descriptor[] = {
    18, 1, 0x10, 0x01, 0, 0, 0, 8,
    0x83, 0x04, 0x50, 0x20, 0x00, 0x01, 1, 2, 0, 1
};

// USB configuration descriptor and its interface, HID, and endpoint descriptors:
// 34 bytes total, one interface, bus-powered, 50 mA max.
static const uint8_t config_descriptor[] = {
    // bLength, bDescriptorType=CONFIGURATION, wTotalLength=34,
    // bNumInterfaces=1, bConfigurationValue=1, no config name, bus-powered, 50 mA.
    9, 2, 34, 0, 1, 1, 0, 0x80, 50,

    // HID interface: interface 0, alternate 0, one HID endpoint,
    // class=HID, subclass=keyboard boot interface, protocol=keyboard.
    9, 4, 0, 0, 1, 3, 1, 1, 0,

    // HID descriptor: HID 1.11, no country code, one class descriptor,
    // descriptor type=REPORT, report descriptor is 43 bytes.
    9, 0x21, 0x11, 0x01, 0, 1, 0x22, 43, 0,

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

// Manufacturer string descriptor: five UTF-16LE characters plus the 2-byte header.
static const uint8_t string_manufacturer[] = {
    12, 3, 'S',0, 'T',0, 'M',0, '3',0, '2',0
};

// Product string descriptor: five UTF-16LE characters plus the 2-byte header.
static const uint8_t string_product[] = {
    12, 3, 'H',0, 'I',0, 'D',0, ' ',0, 'A',0
};

static void send_descriptor(const uint8_t *descriptor, uint16_t length, uint16_t requested)
{
    ep0_start_in(descriptor, length, requested);
}

static void handle_setup(void)
{
    uint8_t setup[8];
    pma_read(USB_EP0_RX_ADDR, setup, 8U);

    uint8_t request_type = setup[0];
    uint8_t request = setup[1];
    uint16_t value = (uint16_t)setup[2] | ((uint16_t)setup[3] << 8);
    uint16_t length = (uint16_t)setup[6] | ((uint16_t)setup[7] << 8);

    // Any new SETUP aborts the previous control transfer.
    ep0_state = EP0_IDLE;
    address_pending = 0U;
    configuration_pending = 0U;
    pending_configuration = 0U;

    if (request == 0x06U && (request_type == 0x80U || request_type == 0x81U)) {
        uint8_t descriptor_type = (uint8_t)(value >> 8);
        uint8_t descriptor_index = (uint8_t)value;

        if (request_type == 0x80U && descriptor_type == 0x01U) {
            send_descriptor(device_descriptor, sizeof(device_descriptor), length);
        } else if (request_type == 0x80U && descriptor_type == 0x02U) {
            send_descriptor(config_descriptor, sizeof(config_descriptor), length);
        } else if (request_type == 0x80U && descriptor_type == 0x03U) {
            if (descriptor_index == 0U) send_descriptor(string_lang, sizeof(string_lang), length);
            else if (descriptor_index == 1U) send_descriptor(string_manufacturer, sizeof(string_manufacturer), length);
            else if (descriptor_index == 2U) send_descriptor(string_product, sizeof(string_product), length);
            else ep0_start_status_in();
        } else if (request_type == 0x81U && descriptor_type == 0x22U &&
                   (uint8_t)setup[4] == 0U) {
            send_descriptor(hid_report_descriptor, sizeof(hid_report_descriptor), length);
        } else {
            ep0_start_status_in();
        }
    } else if (request_type == 0x00U && request == 0x05U) {
        pending_address = (uint8_t)(value & 0x7FU);
        address_pending = 1U;
        ep0_start_status_in();
    } else if (request_type == 0x00U && request == 0x09U) {
        pending_configuration = (uint8_t)value;
        configuration_pending = 1U;
        ep0_start_status_in();
    } else if (request_type == 0x80U && request == 0x08U) {
        send_descriptor(&active_configuration, sizeof(active_configuration), length);
    } else if ((request_type == 0x80U || request_type == 0x81U || request_type == 0x82U) &&
               request == 0x00U) {
        static const uint8_t status[2] = {0U, 0U};
        ep0_start_in(status, sizeof(status), length);
    } else if (request_type == 0x21U && request == 0x0AU) {
        // SET_IDLE has no data stage; status is returned IN.
        ep0_start_status_in();
    } else if (request_type == 0x21U && request == 0x0BU) {
        // SET_PROTOCOL has no data stage; status is returned IN.
        ep0_start_status_in();
    } else if (request_type == 0x21U && request == 0x09U) {
        // Accept the optional one-byte keyboard LED output report, then status IN.
        ep0_state = EP0_OUT_DATA;
        set_ep_status(0U, USB_EP_RX_VALID, USB_EP_TX_NAK);
    } else if (request_type == 0xA1U && request == 0x01U) {
        static const uint8_t idle_report[8] = {0U};
        ep0_start_in(idle_report, sizeof(idle_report), length);
    } else if (request_type == 0xA1U && request == 0x02U) {
        static const uint8_t idle_rate = 0U;
        ep0_start_in(&idle_rate, sizeof(idle_rate), length);
    } else if (request_type == 0xA1U && request == 0x03U) {
        static const uint8_t boot_protocol = 1U;
        ep0_start_in(&boot_protocol, sizeof(boot_protocol), length);
    } else {
        // Unsupported request: STALL both EP0 directions rather than falsely ACK it.
        ep0_state = EP0_IDLE;
        set_ep_status(0U, USB_EP_RX_STALL, USB_EP_TX_STALL);
    }
}

void USB_LP_CAN1_RX0_IRQHandler(void)
{
    uint16_t istr = USB->ISTR;

#ifdef ENABLE_DEBUG
    record_istr(istr);
#endif

    if ((istr & USB_ISTR_RESET) != 0U) {
        // USB ISTR status flags are cleared by writing zero to that flag.
        // ISTR flags are cleared by writing zero to the selected flag and one
        // to all other flags; avoid read-modify-write, which may clear others.
        USB->ISTR = (uint16_t)~USB_ISTR_RESET;
        USB->DADDR = USB_DADDR_EF;
        configured = 0U;
        pending_address = 0U;
        address_pending = 0U;
        configuration_pending = 0U;
        pending_configuration = 0U;
        active_configuration = 0U;
        ep0_state = EP0_IDLE;
        ep0_in_data = NULL;
        ep0_in_remaining = 0U;
        report_pending = 0U;

        // BTABLE layout: EP0 TX address/count, EP0 RX address/count,
        // then EP1 TX address/count.
        btable_write(0x00U, USB_EP0_TX_ADDR);
        btable_write(0x02U, 0U);
        btable_write(0x04U, USB_EP0_RX_ADDR);
        btable_write(0x06U, 0x8400U); // 64-byte RX buffer, 32-bit blocks.
        btable_write(0x08U, USB_EP1_TX_ADDR);
        btable_write(0x0AU, 0U);

        USB->EP0R = USB_EP_CONTROL | USB_EP_RX_VALID | USB_EP_TX_NAK;
        USB->EP1R = USB_EP_INTERRUPT | 1U | USB_EP_RX_DIS | USB_EP_TX_NAK;

        // Keep RESETM set so a later host bus reset is reported as well.
        USB->CNTR = USB_CNTR_CTRM | USB_CNTR_RESETM;
        return;
    }

    // A CTR flag remains pending until its matching endpoint CTR bit is cleared.
    // Drain both RX and TX completions here before leaving the IRQ.
    while ((USB->ISTR & USB_ISTR_CTR) != 0U) {
        uint16_t current_istr = USB->ISTR;
        uint8_t ep = (uint8_t)(current_istr & USB_ISTR_EP_ID);

        if (ep == 0U) {
            uint16_t ep0 = USB->EP0R;

            if ((ep0 & USB_EP_CTR_RX) != 0U) {
                uint8_t is_setup = (uint8_t)((ep0 & USB_EP_SETUP) != 0U);
                clear_ep_ctr(0U, USB_EP_CTR_RX);

                if (is_setup != 0U) {
                    handle_setup();
                } else if (ep0_state == EP0_STATUS_OUT) {
                    // Status OUT completes a control-read transfer.
                    ep0_state = EP0_IDLE;
                    set_ep_status(0U, USB_EP_RX_VALID, USB_EP_TX_NAK);
                } else if (ep0_state == EP0_OUT_DATA) {
                    // SET_REPORT payload received; return its zero-length status IN.
                    ep0_start_status_in();
                } else {
                    set_ep_status(0U, USB_EP_RX_VALID, USB_EP_TX_NAK);
                }
            }

            ep0 = USB->EP0R;
            if ((ep0 & USB_EP_CTR_TX) != 0U) {
                clear_ep_ctr(0U, USB_EP_CTR_TX);

                if (ep0_state == EP0_IN_DATA) {
                    if (ep0_in_remaining != 0U) {
                        ep0_send_next_in_packet();
                    } else {
                        // Control-read data is done; host now sends status OUT.
                        ep0_start_status_out();
                    }
                } else if (ep0_state == EP0_STATUS_IN) {
                    if (address_pending != 0U) {
                        USB->DADDR = USB_DADDR_EF | pending_address;
                        address_pending = 0U;
                    }
                    if (configuration_pending != 0U) {
                        configured = (uint8_t)(pending_configuration != 0U);
                        active_configuration = pending_configuration;
                        configuration_pending = 0U;
                    }
                    ep0_state = EP0_IDLE;
                    set_ep_status(0U, USB_EP_RX_VALID, USB_EP_TX_NAK);
                } else {
                    set_ep_status(0U, USB_EP_RX_VALID, USB_EP_TX_NAK);
                }
            }
        } else if (ep == 1U) {
            uint16_t ep1 = USB->EP1R;
            if ((ep1 & USB_EP_CTR_TX) != 0U) {
                clear_ep_ctr(1U, USB_EP_CTR_TX);
                report_pending = 0U;
                set_ep_status(1U, USB_EP_RX_DIS, USB_EP_TX_NAK);
            }
            if ((ep1 & USB_EP_CTR_RX) != 0U) {
                clear_ep_ctr(1U, USB_EP_CTR_RX);
                set_ep_status(1U, USB_EP_RX_DIS, USB_EP_TX_NAK);
            }
        } else {
            // Avoid an unhandled endpoint CTR condition retriggering forever.
            uint16_t endpoint = *ep_reg[ep];
            if ((endpoint & USB_EP_CTR_RX) != 0U) clear_ep_ctr(ep, USB_EP_CTR_RX);
            if ((endpoint & USB_EP_CTR_TX) != 0U) clear_ep_ctr(ep, USB_EP_CTR_TX);
        }
    }
}

void usb_hid_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_USBEN;

    // Force a proper USB peripheral reset: set power-down and force-reset,
    // wait, remove the reset while power is still down, wait, then power up.
    USB->CNTR = USB_CNTR_FRES;
    USB->CNTR = 0U;

    USB->BTABLE = 0U;
    USB->ISTR = 0U;
    USB->CNTR = USB_CNTR_RESETM;

    NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, 1U);
    NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);
}

void usb_hid_send_key_a(void)
{
    if (!configured || report_pending) return;

    static const uint8_t key_a_report[8] = {0, 0, 0x04, 0, 0, 0, 0, 0};
    pma_write(USB_EP1_TX_ADDR, key_a_report, 8U);
    // EP1 TX COUNT register is BTABLE word 5; valid byte count is 8.
    btable_write(0x0AU, 8U);

    report_pending = 1U;
    set_ep_status(1U, USB_EP_RX_DIS, USB_EP_TX_VALID);
}

void usb_hid_send_key_release(void)
{
    if (!configured || report_pending) return;

    static const uint8_t release_report[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    pma_write(USB_EP1_TX_ADDR, release_report, 8U);
    // EP1 TX COUNT is 8 bytes for an empty keyboard report.
    btable_write(0x0AU, 8U);

    report_pending = 1U;
    set_ep_status(1U, USB_EP_RX_DIS, USB_EP_TX_VALID);
}

static void btable_write(uint16_t byte_offset, uint16_t value)
{
    pma[PMA_WORD_INDEX(byte_offset)] = value;
}

static void ep0_send_next_in_packet(void)
{
    uint16_t packet_length = (ep0_in_remaining > 8U) ? 8U : ep0_in_remaining;

    if (packet_length != 0U) {
        pma_write(USB_EP0_TX_ADDR, ep0_in_data, packet_length);
        ep0_in_data += packet_length;
        ep0_in_remaining -= packet_length;
    }

    btable_write(0x02U, packet_length);
    ep0_state = EP0_IN_DATA;
    set_ep_status(0U, USB_EP_RX_NAK, USB_EP_TX_VALID);
}

static void ep0_start_in(const uint8_t *data, uint16_t length, uint16_t requested)
{
    if (length > requested) length = requested;
    ep0_in_data = data;
    ep0_in_remaining = length;

    if (length == 0U) {
        ep0_state = EP0_STATUS_OUT;
        set_ep_status(0U, USB_EP_RX_VALID, USB_EP_TX_NAK);
        return;
    }

    ep0_send_next_in_packet();
}

static void ep0_start_status_in(void)
{
    btable_write(0x02U, 0U);
    ep0_state = EP0_STATUS_IN;
    set_ep_status(0U, USB_EP_RX_NAK, USB_EP_TX_VALID);
}

static void ep0_start_status_out(void)
{
    ep0_state = EP0_STATUS_OUT;
    set_ep_status(0U, USB_EP_RX_VALID, USB_EP_TX_NAK);
}
