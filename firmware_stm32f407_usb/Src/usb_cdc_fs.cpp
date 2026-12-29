#include "usb_cdc_fs.hpp"
#include <cstring>
#include "stm32f4xx.h"

namespace usb_cdc_fs {

namespace {

constexpr uint8_t EP0_MPS = 64u;
constexpr uint8_t EP1_MPS = 64u;
constexpr uint8_t EP2_MPS = 8u;

inline USB_OTG_DeviceTypeDef* otg_dev() {
    return reinterpret_cast<USB_OTG_DeviceTypeDef*>(
        USB_OTG_FS_PERIPH_BASE + USB_OTG_DEVICE_BASE);
}

inline USB_OTG_INEndpointTypeDef* otg_in_ep(uint8_t ep_num) {
    return reinterpret_cast<USB_OTG_INEndpointTypeDef*>(
        USB_OTG_FS_PERIPH_BASE + USB_OTG_IN_ENDPOINT_BASE +
        (static_cast<uint32_t>(ep_num) * USB_OTG_EP_REG_SIZE));
}

inline USB_OTG_OUTEndpointTypeDef* otg_out_ep(uint8_t ep_num) {
    return reinterpret_cast<USB_OTG_OUTEndpointTypeDef*>(
        USB_OTG_FS_PERIPH_BASE + USB_OTG_OUT_ENDPOINT_BASE +
        (static_cast<uint32_t>(ep_num) * USB_OTG_EP_REG_SIZE));
}

inline volatile uint32_t* ep_fifo(uint8_t ep_num) {
    return reinterpret_cast<volatile uint32_t*>(
        USB_OTG_FS_PERIPH_BASE + USB_OTG_FIFO_BASE +
        (static_cast<uint32_t>(ep_num) * 0x1000u));
}

// --- USB CDC ACM Descriptor Tablolari ---
constexpr uint8_t DEVICE_DESC[18] = {
    18, 0x01, 0x00, 0x02, 0x02, 0x00, 0x00, EP0_MPS,
    0x83, 0x04, 0x40, 0x57, 0x00, 0x02, 1, 2, 3, 1
};

constexpr uint8_t CONFIG_DESC[67] = {
    9, 0x02, 67, 0x00, 2, 1, 0, 0xC0, 50,
    9, 0x04, 0, 0, 1, 0x02, 0x02, 0x01, 0,
    5, 0x24, 0x00, 0x10, 0x01,
    5, 0x24, 0x01, 0x00, 1,
    4, 0x24, 0x02, 0x02,
    5, 0x24, 0x06, 0x00, 1,
    7, 0x05, 0x82, 0x03, EP2_MPS, 0x00, 16,
    9, 0x04, 1, 0, 2, 0x0A, 0x00, 0x00, 0,
    7, 0x05, 0x01, 0x02, EP1_MPS, 0x00, 0,
    7, 0x05, 0x81, 0x02, EP1_MPS, 0x00, 0
};

constexpr uint8_t LANG_DESC[4] = { 4, 0x03, 0x09, 0x04 };

constexpr char STR_MANUF[]  = "STM32-WebHIL";
constexpr char STR_PROD[]   = "WebHIL-STM32F407-VCU";
constexpr char STR_SERIAL[] = "WHILF40701";

volatile bool g_configured = false;
volatile bool g_dtr        = false;
volatile uint8_t g_ep0_buf[64];
volatile uint8_t g_ep0_setup[8];

constexpr uint32_t RX_RING_SIZE = 256u;
volatile uint8_t  g_rx_ring[RX_RING_SIZE];
volatile uint32_t g_rx_head = 0u;
volatile uint32_t g_rx_tail = 0u;

void rx_ring_push(uint8_t b) {
    const uint32_t next = (g_rx_head + 1u) % RX_RING_SIZE;
    if (next != g_rx_tail) {
        g_rx_ring[g_rx_head] = b;
        g_rx_head = next;
    }
}

void ep0_write_chunk(const uint8_t* data, uint32_t len) {
    if (len > EP0_MPS) len = EP0_MPS;
    otg_in_ep(0)->DIEPINT = USB_OTG_DIEPINT_XFRC;
    otg_in_ep(0)->DIEPTSIZ = (1u << USB_OTG_DIEPTSIZ_PKTCNT_Pos) | len;
    otg_in_ep(0)->DIEPCTL |= USB_OTG_DIEPCTL_EPENA | USB_OTG_DIEPCTL_CNAK;

    const uint32_t words = (len + 3u) / 4u;
    volatile uint32_t* fifo = ep_fifo(0);
    for (uint32_t w = 0u; w < words; ++w) {
        uint32_t word = 0u;
        for (uint32_t b = 0u; b < 4u; ++b) {
            const uint32_t idx = w * 4u + b;
            if (idx < len) {
                word |= (static_cast<uint32_t>(data[idx]) << (b * 8u));
            }
        }
        *fifo = word;
    }
}

void ep0_write_transfer(const uint8_t* data, uint32_t len) {
    if (len == 0u) {
        ep0_write_chunk(nullptr, 0u);
        return;
    }
    uint32_t offset = 0u;
    while (offset < len) {
        const uint32_t chunk = ((len - offset) > EP0_MPS) ? EP0_MPS : (len - offset);
        ep0_write_chunk(data + offset, chunk);
        offset += chunk;
        if (offset < len) {
            uint32_t timeout = 200000u;
            while (((otg_in_ep(0)->DIEPINT & USB_OTG_DIEPINT_XFRC) == 0u) && (--timeout > 0u)) {}
        }
    }
}

void ep0_send_zlp() {
    ep0_write_chunk(nullptr, 0u);
}

void ep1_out_arm() {
    otg_out_ep(1)->DOEPTSIZ = (1u << USB_OTG_DOEPTSIZ_PKTCNT_Pos) | EP1_MPS;
    otg_out_ep(1)->DOEPCTL |= USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_CNAK;
}

void send_string_desc(const char* str, uint16_t max_len) {
    const uint32_t slen = static_cast<uint32_t>(std::strlen(str));
    uint8_t buf[64];
    uint32_t idx = 0u;
    buf[idx++] = static_cast<uint8_t>(2u + slen * 2u);
    buf[idx++] = 0x03u;
    for (uint32_t i = 0u; i < slen && idx + 1u < sizeof(buf); ++i) {
        buf[idx++] = static_cast<uint8_t>(str[i]);
        buf[idx++] = 0x00u;
    }
    const uint32_t n = (max_len < idx) ? max_len : idx;
    ep0_write_transfer(buf, n);
}

void handle_setup_packet() {
    const uint8_t bmRequestType = g_ep0_setup[0];
    const uint8_t bRequest      = g_ep0_setup[1];
    const uint16_t wValue       = static_cast<uint16_t>(g_ep0_setup[2]) |
                                  (static_cast<uint16_t>(g_ep0_setup[3]) << 8);
    const uint16_t wLength      = static_cast<uint16_t>(g_ep0_setup[6]) |
                                  (static_cast<uint16_t>(g_ep0_setup[7]) << 8);

    // Standart GET_DESCRIPTOR (0x06)
    if (bRequest == 0x06u) {
        const uint8_t desc_type  = static_cast<uint8_t>((wValue >> 8) & 0xFFu);
        const uint8_t desc_index = static_cast<uint8_t>(wValue & 0xFFu);

        if (desc_type == 0x01u) {
            const uint32_t n = (wLength < sizeof(DEVICE_DESC)) ? wLength : sizeof(DEVICE_DESC);
            ep0_write_transfer(DEVICE_DESC, n);
            return;
        }
        if (desc_type == 0x02u) {
            const uint32_t n = (wLength < sizeof(CONFIG_DESC)) ? wLength : sizeof(CONFIG_DESC);
            ep0_write_transfer(CONFIG_DESC, n);
            return;
        }
        if (desc_type == 0x03u) {
            if (desc_index == 0u) {
                const uint32_t n = (wLength < sizeof(LANG_DESC)) ? wLength : sizeof(LANG_DESC);
                ep0_write_transfer(LANG_DESC, n);
            } else if (desc_index == 1u) {
                send_string_desc(STR_MANUF, wLength);
            } else if (desc_index == 2u) {
                send_string_desc(STR_PROD, wLength);
            } else {
                send_string_desc(STR_SERIAL, wLength);
            }
            return;
        }
    }

    // SET_ADDRESS (0x05)
    if (bmRequestType == 0x00u && bRequest == 0x05u) {
        otg_dev()->DCFG &= ~USB_OTG_DCFG_DAD_Msk;
        otg_dev()->DCFG |= (static_cast<uint32_t>(wValue & 0x7Fu) << USB_OTG_DCFG_DAD_Pos);
        ep0_send_zlp();
        return;
    }

    // SET_CONFIGURATION (0x09)
    if (bmRequestType == 0x00u && bRequest == 0x09u) {
        if (wValue != 0u) {
            otg_in_ep(1)->DIEPCTL =
                (EP1_MPS << USB_OTG_DIEPCTL_MPSIZ_Pos) |
                (2u << USB_OTG_DIEPCTL_EPTYP_Pos) |
                USB_OTG_DIEPCTL_SD0PID_SEVNFRM |
                (1u << USB_OTG_DIEPCTL_TXFNUM_Pos) |
                USB_OTG_DIEPCTL_USBAEP |
                USB_OTG_DIEPCTL_CNAK;

            otg_out_ep(1)->DOEPCTL =
                (EP1_MPS << USB_OTG_DOEPCTL_MPSIZ_Pos) |
                (2u << USB_OTG_DOEPCTL_EPTYP_Pos) |
                USB_OTG_DOEPCTL_SD0PID_SEVNFRM |
                USB_OTG_DOEPCTL_USBAEP;
            ep1_out_arm();

            g_configured = true;
        } else {
            g_configured = false;
            g_dtr = false;
        }
        ep0_send_zlp();
        return;
    }

    // CDC Class istekleri (SET_LINE_CODING = 0x20, SET_CONTROL_LINE_STATE = 0x22)
    if ((bmRequestType & 0x60u) == 0x20u) {
        if (bRequest == 0x22u) {
            g_dtr = ((wValue & 0x01u) != 0u);
            ep0_send_zlp();
            return;
        }
        if (bRequest == 0x20u) {
            ep0_send_zlp();
            return;
        }
    }

    otg_in_ep(0)->DIEPCTL |= USB_OTG_DIEPCTL_STALL;
}

void on_usb_reset() {
    g_configured = false;
    g_dtr        = false;
    otg_dev()->DCFG &= ~USB_OTG_DCFG_DAD_Msk;

    USB_OTG_FS->GRXFSIZ = 128u;
    USB_OTG_FS->DIEPTXF0_HNPTXFSIZ = (64u << 16) | 128u;
    USB_OTG_FS->DIEPTXF[0] = (128u << 16) | 192u;

    otg_out_ep(0)->DOEPTSIZ = (3u << USB_OTG_DOEPTSIZ_STUPCNT_Pos) | EP0_MPS;
    otg_out_ep(0)->DOEPCTL |= USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_CNAK;

    otg_dev()->DAINTMSK |= (1u << 0) | (1u << 16) | (1u << 1) | (1u << 17);
    otg_dev()->DOEPMSK  |= USB_OTG_DOEPMSK_XFRCM | USB_OTG_DOEPMSK_STUPM;
    otg_dev()->DIEPMSK  |= USB_OTG_DIEPMSK_XFRCM;
}

void poll_rx_fifo() {
    while ((USB_OTG_FS->GINTSTS & USB_OTG_GINTSTS_RXFLVL) != 0u) {
        const uint32_t sts = USB_OTG_FS->GRXSTSP;
        const uint8_t ep_num  = static_cast<uint8_t>(sts & USB_OTG_GRXSTSP_EPNUM_Msk);
        const uint16_t bcnt   = static_cast<uint16_t>((sts & USB_OTG_GRXSTSP_BCNT_Msk) >> USB_OTG_GRXSTSP_BCNT_Pos);
        const uint8_t pkt_sts = static_cast<uint8_t>((sts & USB_OTG_GRXSTSP_PKTSTS_Msk) >> USB_OTG_GRXSTSP_PKTSTS_Pos);

        const uint32_t words = (bcnt + 3u) / 4u;
        volatile uint32_t* fifo = ep_fifo(0);

        if (pkt_sts == 0x06u && ep_num == 0u) { // SETUP packet
            for (uint32_t w = 0u; w < words && w < 2u; ++w) {
                const uint32_t word = *fifo;
                for (uint32_t b = 0u; b < 4u; ++b) {
                    const uint32_t idx = w * 4u + b;
                    if (idx < 8u) {
                        g_ep0_setup[idx] = static_cast<uint8_t>((word >> (b * 8u)) & 0xFFu);
                    }
                }
            }
            handle_setup_packet();
            otg_out_ep(0)->DOEPCTL |= USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_CNAK;
        } else if (pkt_sts == 0x02u) { // OUT data packet
            for (uint32_t w = 0u; w < words; ++w) {
                const uint32_t word = *fifo;
                for (uint32_t b = 0u; b < 4u; ++b) {
                    const uint32_t idx = w * 4u + b;
                    if (idx < bcnt) {
                        const uint8_t byte_val = static_cast<uint8_t>((word >> (b * 8u)) & 0xFFu);
                        if (ep_num == 1u) {
                            rx_ring_push(byte_val);
                        } else if (ep_num == 0u && idx < sizeof(g_ep0_buf)) {
                            g_ep0_buf[idx] = byte_val;
                        }
                    }
                }
            }
            if (ep_num == 1u) {
                ep1_out_arm();
            }
        } else {
            for (uint32_t w = 0u; w < words; ++w) {
                (void)(*fifo);
            }
        }
    }
}

bool ep1_in_send_chunk(const uint8_t* data, uint32_t len) {
    if (len > EP1_MPS) len = EP1_MPS;
    if ((otg_in_ep(1)->DIEPCTL & USB_OTG_DIEPCTL_EPENA) != 0u) return false;

    otg_in_ep(1)->DIEPINT = USB_OTG_DIEPINT_XFRC;
    otg_in_ep(1)->DIEPTSIZ = (1u << USB_OTG_DIEPTSIZ_PKTCNT_Pos) | len;
    otg_in_ep(1)->DIEPCTL |= USB_OTG_DIEPCTL_EPENA | USB_OTG_DIEPCTL_CNAK;

    const uint32_t words = (len + 3u) / 4u;
    volatile uint32_t* fifo = ep_fifo(1);
    for (uint32_t w = 0u; w < words; ++w) {
        uint32_t word = 0u;
        for (uint32_t b = 0u; b < 4u; ++b) {
            const uint32_t idx = w * 4u + b;
            if (idx < len) {
                word |= (static_cast<uint32_t>(data[idx]) << (b * 8u));
            }
        }
        *fifo = word;
    }

    uint32_t timeout = 200000u;
    while (((otg_in_ep(1)->DIEPINT & USB_OTG_DIEPINT_XFRC) == 0u) && (--timeout > 0u)) {
        poll_rx_fifo();
        if (!g_configured || !g_dtr) return false;
    }
    if (timeout == 0u) return false;

    otg_in_ep(1)->DIEPINT = USB_OTG_DIEPINT_XFRC;
    return true;
}

} // namespace

void init() {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    GPIOA->MODER &= ~((3u << (11u * 2u)) | (3u << (12u * 2u)));
    GPIOA->MODER |=  ((2u << (11u * 2u)) | (2u << (12u * 2u)));
    GPIOA->OTYPER &= ~((1u << 11u) | (1u << 12u));
    GPIOA->OSPEEDR |= ((3u << (11u * 2u)) | (3u << (12u * 2u)));
    GPIOA->PUPDR &= ~((3u << (11u * 2u)) | (3u << (12u * 2u)));
    GPIOA->AFR[1] &= ~((0xFu << ((11u - 8u) * 4u)) | (0xFu << ((12u - 8u) * 4u)));
    GPIOA->AFR[1] |=  ((10u << ((11u - 8u) * 4u)) | (10u << ((12u - 8u) * 4u)));

    RCC->AHB2ENR |= RCC_AHB2ENR_OTGFSEN;

    USB_OTG_FS->GRSTCTL |= USB_OTG_GRSTCTL_CSRST;
    while ((USB_OTG_FS->GRSTCTL & USB_OTG_GRSTCTL_CSRST) != 0u) {}
    for (volatile uint32_t i = 0u; i < 10000u; ++i) {}

    // Dahili FS transceiver + VBUS algilama baypas
    USB_OTG_FS->GCCFG |= USB_OTG_GCCFG_PWRDWN | USB_OTG_GCCFG_NOVBUSSENS;
    USB_OTG_FS->GUSBCFG &= ~USB_OTG_GUSBCFG_FHMOD;
    USB_OTG_FS->GUSBCFG |=  USB_OTG_GUSBCFG_FDMOD;

    otg_dev()->DCFG &= ~USB_OTG_DCFG_DSPD_Msk;
    otg_dev()->DCFG |=  (3u << USB_OTG_DCFG_DSPD_Pos);
    otg_dev()->DCTL &= ~USB_OTG_DCTL_SDIS;

    USB_OTG_FS->GINTMSK = USB_OTG_GINTMSK_USBRST |
                          USB_OTG_GINTMSK_ENUMDNEM |
                          USB_OTG_GINTMSK_RXFLVLM;
    USB_OTG_FS->GAHBCFG |= USB_OTG_GAHBCFG_GINT;
}

bool is_configured() {
    poll_rx_fifo();
    if ((USB_OTG_FS->GINTSTS & USB_OTG_GINTSTS_USBRST) != 0u) {
        USB_OTG_FS->GINTSTS = USB_OTG_GINTSTS_USBRST;
        on_usb_reset();
    }
    if ((USB_OTG_FS->GINTSTS & USB_OTG_GINTSTS_ENUMDNE) != 0u) {
        USB_OTG_FS->GINTSTS = USB_OTG_GINTSTS_ENUMDNE;
    }
    return g_configured && g_dtr;
}

bool read_byte(uint8_t* out_byte) {
    poll_rx_fifo();
    if (!out_byte || g_rx_head == g_rx_tail) return false;
    *out_byte = g_rx_ring[g_rx_tail];
    g_rx_tail = (g_rx_tail + 1u) % RX_RING_SIZE;
    return true;
}

void write_bytes(const uint8_t* data, uint32_t len) {
    if (!data || len == 0u) return;
    uint32_t offset = 0u;
    while (offset < len) {
        if (!is_configured()) return;
        const uint32_t chunk = ((len - offset) > EP1_MPS) ? EP1_MPS : (len - offset);
        if (!ep1_in_send_chunk(data + offset, chunk)) return;
        offset += chunk;
    }
}

} // namespace usb_cdc_fs
