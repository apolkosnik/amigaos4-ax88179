/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright (C) 2026 Adam Polkosnik */
/*
 * ax88179.device - SANA-II driver for ASIX AX88179 / AX88178A USB Ethernet
 * adapters (USB 3.0/2.0 gigabit dongles), for AmigaOS 4.1.
 *
 * The chip protocol follows the Linux ax88179_178a driver: vendor control
 * requests on endpoint 0 for registers and the PHY, a bulk IN endpoint that
 * delivers several frames per transfer with a trailer of per-frame headers,
 * and a bulk OUT endpoint taking frames with an 8-byte length header.
 * The SANA-II side is the same as gmac.device's.
 *
 * The adapter is claimed through usbsys.device when the unit is opened, and
 * claimed again when it is plugged back in after being pulled.
 *
 * Environment variables (all optional, read when the unit starts):
 *   AX_DEBUG=1                 write a log (RAM:ax88179.log unless AX_LOG)
 *   AX_LOG=<file>              log file
 *   AX_MAC=xx:xx:xx:xx:xx:xx   station address to use
 */

#include <exec/exec.h>
#include <exec/devices.h>
#include <exec/errors.h>
#include <exec/resident.h>
#include <exec/interfaces.h>
#include <exec/emulation.h>
#include <devices/sana2.h>
#include <devices/newstyle.h>
#include <devices/timer.h>
#include <dos/dos.h>
#include <dos/dostags.h>
#include <dos/var.h>
#include <usb/usb.h>
#include <usb/system.h>
#include <proto/exec.h>
#include <proto/dos.h>
#include <proto/usbsys.h>

#include <stddef.h>

#define DEVNAME   "ax88179.device"
#define VERSION   0
#define REVISION  6
#define VSTRING   "ax88179.device 0.6 (30.12.2026)"

#define ETH_HLEN       14
#define ETH_MTU        1500
#define ETH_MAXFRAME   (ETH_HLEN + ETH_MTU)
#define ETH_MINFRAME   60

#define NRX            2              /* bulk IN transfers kept in flight */
#define RX_BUF         (1024 * (0x18 + 2))   /* as Linux rx_urb_size */
#define NTX            8              /* bulk OUT transfers */
#define TX_BUF         (8 + ETH_MAXFRAME + 8)

/* ---- AX88179 (from Linux ax88179_178a.c) ------------------------------ */
#define AX_ACCESS_MAC           0x01
#define AX_ACCESS_PHY           0x02
#define AX_ACCESS_EEPROM        0x04
#define AX88179_PHY_ID          0x03
#define AX_PAUSE_WATERLVL_HIGH  0x54
#define AX_PAUSE_WATERLVL_LOW   0x55
#define PHYSICAL_LINK_STATUS    0x02
#define   AX_USB_SS             0x04
#define   AX_USB_HS             0x02
#define AX_RX_CTL               0x0b
#define   AX_RX_CTL_DROPCRCERR  0x0100
#define   AX_RX_CTL_IPE         0x0200
#define   AX_RX_CTL_START       0x0080
#define   AX_RX_CTL_AP          0x0020
#define   AX_RX_CTL_AM          0x0010
#define   AX_RX_CTL_AB          0x0008
#define   AX_RX_CTL_AMALL       0x0002
#define   AX_RX_CTL_PRO         0x0001
#define AX_NODE_ID              0x10
#define AX_MEDIUM_STATUS_MODE   0x22
#define   AX_MEDIUM_GIGAMODE    0x01
#define   AX_MEDIUM_FULL_DUPLEX 0x02
#define   AX_MEDIUM_EN_125MHZ   0x08
#define   AX_MEDIUM_RXFLOW_CTRLEN 0x10
#define   AX_MEDIUM_TXFLOW_CTRLEN 0x20
#define   AX_MEDIUM_RECEIVE_EN  0x100
#define   AX_MEDIUM_PS          0x200
#define AX_MONITOR_MOD          0x24
#define AX_PHYPWR_RSTCTL        0x26
#define   AX_PHYPWR_RSTCTL_IPRL 0x0020
#define   AX_PHYPWR_RSTCTL_AT   0x1000
#define AX_RX_BULKIN_QCTRL      0x2e
#define AX_CLK_SELECT           0x33
#define   AX_CLK_SELECT_BCS     0x01
#define   AX_CLK_SELECT_ACS     0x02
#define   AX_CLK_SELECT_ULR     0x08
#define AX_RXCOE_CTL            0x34
#define AX_TXCOE_CTL            0x35
#define GMII_PHY_PHYSR          0x11
#define   GMII_PHY_PHYSR_SMASK  0xc000
#define   GMII_PHY_PHYSR_GIGA   0x8000
#define   GMII_PHY_PHYSR_100    0x4000
#define   GMII_PHY_PHYSR_FULL   0x2000
#define   GMII_PHY_PHYSR_LINK   0x0400
#define GMII_PHY_PAGE_SELECT    0x1f
#define MII_BMCR                0x00
#define   BMCR_ANENABLE         0x1000
#define   BMCR_ANRESTART        0x0200
#define MII_PHYADDR             0x19
#define MII_MMD_CTRL            0x0d
#define MII_MMD_DATA            0x0e
#define   MII_MMD_CTRL_NOINCR   0x4000
#define MDIO_MMD_AN             7
#define MDIO_AN_EEE_ADV         60

#define AX_RXHDR_CRC_ERR        0x20000000UL
#define AX_RXHDR_DROP_ERR       0x80000000UL

/* AX_RX_BULKIN_QCTRL settings: ctrl, timer_l, timer_h, size, ifg */
static const uint8 bulkin_size[4][5] = {
    { 7, 0x4f, 0,    0x12, 0xff },   /* USB 3 */
    { 7, 0x20, 3,    0x16, 0xff },   /* USB 2, gigabit */
    { 7, 0xae, 7,    0x18, 0xff },   /* USB 2/3, 100 Mbit/s */
    { 7, 0xcc, 0x4c, 0x18, 8    },   /* USB 1.1, or 10 Mbit/s */
};

/* adapters using the chip, from the Linux ID table */
static const uint16 ax_ids[][2] = {
    { 0x0b95, 0x1790 }, { 0x0b95, 0x178a }, { 0x04b4, 0x3610 }, { 0x2001, 0x4a00 },
    { 0x0df6, 0x0072 }, { 0x04e8, 0xa100 }, { 0x17ef, 0x304b }, { 0x050d, 0x0128 },
    { 0x0930, 0x0a13 }, { 0x0711, 0x0179 }, { 0x07c9, 0x000e }, { 0x07c9, 0x000f },
    { 0x07c9, 0x0010 }, { 0, 0 }
};

int32 _start(void) { return -1; }

/* ---------------------------------------------------------------------- */

struct Opener
{
    struct MinNode node;
    struct MinList read_list;
    struct MinList orphan_list;
    struct MinList event_list;
    APTR rx_copy;
    APTR tx_copy;
    struct Hook *hook;            /* S2_SANA2HOOK: native code, or NULL */
    BOOL hook_rx, hook_tx;        /* the methods it knows */
    BOOL prom;
};

struct AXUnit
{
    struct Unit u;
    struct SignalSemaphore lock;
    struct MinList openers;
    struct MinList pending_writes;

    struct Task *task;
    struct MsgPort *port;          /* SANA-II requests */
    struct Task *parent;
    int8 parent_sig;
    BOOL init_ok;
    volatile BOOL stop;

    /* USB */
    struct MsgPort *usbport;       /* usbsys.device open/control requests */
    struct MsgPort *ioport;        /* bulk transfer replies */
    struct MsgPort *notport;       /* detach notifications */
    struct IORequest *usbreq;
    BOOL usb_open;
    struct UsbRawFunction *rawfkt;
    struct UsbFunction *fkt;
    struct UsbInterface *ifc;
    struct UsbEndPoint *ep0, *ep_in, *ep_out;
    uint32 out_maxpkt;
    BOOL attached;
    uint16 vid, pid;

    struct USBIOReq *rxreq[NRX];
    uint8 *rxbuf[NRX];
    BOOL rx_busy[NRX];
    uint32 rx_errors_row, tx_errors;

    struct USBIOReq *txreq[NTX];
    uint8 *txbuf[NTX];
    BOOL tx_busy[NTX];

    /* timer */
    struct MsgPort *tport;
    struct TimeRequest *treq;
    BOOL timer_open, timer_busy;

    /* state */
    uint8 dev_addr[6], cur_addr[6];
    BOOL have_addr;
    BOOL configured, online, link_up, full_duplex;
    uint32 speed;
    uint32 mcast_count;
    uint16 rxctl;
    struct Sana2DeviceStats stats;
};

struct AXBase
{
    struct Device dev;
    BPTR seglist;
    struct SignalSemaphore lock;
    struct AXUnit *unit;
};

struct ExecIFace *IExec;
struct DOSIFace *IDOS;
struct USBSysIFace *IUSBSys;
struct Library *DOSBase;
static struct AXBase *gbase;
static struct AXUnit *gunit;
static BPTR logfh;
static BOOL dbg;
static uint32 dbg_left = 200;     /* detailed RX/TX lines still to log */

/* ---------------------------------------------------------------------- */
/* Small helpers (no C library)                                           */

void *memset(void *d, int c, size_t n)
{
    uint8 *p = d;
    while (n--) *p++ = (uint8)c;
    return d;
}

void *memcpy(void *d, const void *s, size_t n)
{
    uint8 *p = d;
    const uint8 *q = s;
    while (n--) *p++ = *q++;
    return d;
}

static void new_list(struct MinList *l)
{
    l->mlh_Head = (struct MinNode *)&l->mlh_Tail;
    l->mlh_Tail = NULL;
    l->mlh_TailPred = (struct MinNode *)&l->mlh_Head;
}

#define LIST_EMPTY(l)  ((l)->mlh_TailPred == (struct MinNode *)(l))
#define FOR_LIST(l, n, nx) for ((n) = (APTR)(l)->mlh_Head; ((nx) = (APTR)((struct MinNode *)(n))->mln_Succ); (n) = (nx))

/* Log file only (AX_DEBUG): no DebugPrintF, which on the Mac mini goes out
   of the built-in Ethernet and, with older kernel patches, stalls gmac.device */
#define LOG(fmt, ...) do { \
    if (logfh) { IDOS->FPrintf(logfh, fmt, ##__VA_ARGS__); IDOS->FFlush(logfh); } \
} while (0)

static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static BOOL parse_mac(const char *s, uint8 *mac)
{
    int i;
    for (i = 0; i < 6; i++)
    {
        int h = hexval(s[0]), l = hexval(s[1]);
        if (h < 0 || l < 0) return FALSE;
        mac[i] = (uint8)(h << 4 | l);
        s += 2;
        if (i < 5) { if (*s != ':' && *s != '-') return FALSE; s++; }
    }
    return TRUE;
}

static BOOL get_env(const char *name, char *buf, int32 size)
{
    return IDOS && IDOS->GetVar(name, buf, size, GVF_GLOBAL_ONLY) > 0;
}

static BOOL addr_is_zero(const uint8 *a)
{
    return !(a[0] | a[1] | a[2] | a[3] | a[4] | a[5]);
}

static uint32 le32(const uint8 *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32)p[3] << 24; }
static void put_le32(uint8 *p, uint32 v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }

static void delay_ms(uint32 ms)
{
    IDOS->Delay((ms + 19) / 20);
}

/* ---------------------------------------------------------------------- */
/* Register access (vendor control requests on endpoint 0)                */

static LONG ax_read(struct AXUnit *u, uint8 cmd, uint16 value, uint16 index, uint16 size, void *data)
{
    LONG err;
    if (!u->attached) return USBERR_DETACHED;
    err = IUSBSys->USBEPControlXfer(u->usbreq, u->ep0, cmd,
              USBSDT_DIR_DEVTOHOST | USBSDT_TYP_VENDOR | USBSDT_REC_DEVICE,
              value, index, data, size, TAG_DONE);
    if (err) LOG("read %02lx %04lx %04lx failed (%ld)\n", (ULONG)cmd, (ULONG)value, (ULONG)index, err);
    return err;
}

static LONG ax_write(struct AXUnit *u, uint8 cmd, uint16 value, uint16 index, uint16 size, const void *data)
{
    LONG err;
    if (!u->attached) return USBERR_DETACHED;
    err = IUSBSys->USBEPControlXfer(u->usbreq, u->ep0, cmd,
              USBSDT_DIR_HOSTTODEV | USBSDT_TYP_VENDOR | USBSDT_REC_DEVICE,
              value, index, (APTR)data, size, TAG_DONE);
    if (err) LOG("write %02lx %04lx %04lx failed (%ld)\n", (ULONG)cmd, (ULONG)value, (ULONG)index, err);
    return err;
}

static uint8 mac_rd8(struct AXUnit *u, uint16 reg)
{
    uint8 v = 0;
    ax_read(u, AX_ACCESS_MAC, reg, 1, 1, &v);
    return v;
}

static void mac_wr8(struct AXUnit *u, uint16 reg, uint8 v)
{
    ax_write(u, AX_ACCESS_MAC, reg, 1, 1, &v);
}

static uint16 mac_rd16(struct AXUnit *u, uint16 reg)
{
    uint8 b[2] = { 0, 0 };
    ax_read(u, AX_ACCESS_MAC, reg, 2, 2, b);
    return b[0] | b[1] << 8;
}

static void mac_wr16(struct AXUnit *u, uint16 reg, uint16 v)
{
    uint8 b[2];
    b[0] = v; b[1] = v >> 8;
    ax_write(u, AX_ACCESS_MAC, reg, 2, 2, b);
}

static uint16 phy_rd(struct AXUnit *u, uint16 reg)
{
    uint8 b[2] = { 0xff, 0xff };
    ax_read(u, AX_ACCESS_PHY, AX88179_PHY_ID, reg, 2, b);
    return b[0] | b[1] << 8;
}

static void phy_wr(struct AXUnit *u, uint16 reg, uint16 v)
{
    uint8 b[2];
    b[0] = v; b[1] = v >> 8;
    ax_write(u, AX_ACCESS_PHY, AX88179_PHY_ID, reg, 2, b);
}

/* ---------------------------------------------------------------------- */
/* Chip setup (as Linux ax88179_reset / ax88179_link_reset)               */

static void apply_rxctl(struct AXUnit *u)
{
    struct Opener *o, *nx;
    BOOL prom = FALSE;
    FOR_LIST(&u->openers, o, nx) if (o->prom) prom = TRUE;
    u->rxctl = AX_RX_CTL_DROPCRCERR | AX_RX_CTL_IPE | AX_RX_CTL_AB;
    if (u->online) u->rxctl |= AX_RX_CTL_START;
    if (prom) u->rxctl |= AX_RX_CTL_PRO;
    if (u->mcast_count) u->rxctl |= AX_RX_CTL_AMALL;
    mac_wr16(u, AX_RX_CTL, u->rxctl);
}

static void set_node_id(struct AXUnit *u)
{
    ax_write(u, AX_ACCESS_MAC, AX_NODE_ID, 6, 6, u->cur_addr);
}

static void chip_reset(struct AXUnit *u)
{
    uint16 eep = 0xffff;
    uint8 b[6];

    /* PHY power-up */
    mac_wr16(u, AX_PHYPWR_RSTCTL, 0);
    mac_wr16(u, AX_PHYPWR_RSTCTL, AX_PHYPWR_RSTCTL_IPRL);
    delay_ms(500);
    mac_wr8(u, AX_CLK_SELECT, AX_CLK_SELECT_ACS | AX_CLK_SELECT_BCS);
    delay_ms(200);

    /* PHY auto-detach, when the EEPROM asks for it */
    if (ax_read(u, AX_ACCESS_EEPROM, 0x43, 1, 2, b) == 0)
    {
        eep = b[0] | b[1] << 8;
        if (eep != 0xffff && (eep & 0x0100))
        {
            mac_wr8(u, AX_CLK_SELECT, mac_rd8(u, AX_CLK_SELECT) | AX_CLK_SELECT_ULR);
            mac_wr16(u, AX_PHYPWR_RSTCTL, mac_rd16(u, AX_PHYPWR_RSTCTL) | AX_PHYPWR_RSTCTL_AT);
        }
    }

    /* station address */
    if (!u->have_addr)
    {
        memset(b, 0, 6);
        ax_read(u, AX_ACCESS_MAC, AX_NODE_ID, 6, 6, b);
        if (!addr_is_zero(b) && !(b[0] & 1))
            memcpy(u->dev_addr, b, 6);
        else
        {
            static const uint8 fallback[6] = { 0x02, 0x41, 0x58, 0x17, 0x90, 0x01 };
            memcpy(u->dev_addr, fallback, 6);
            LOG("no MAC address in the chip; using a local one (set AX_MAC to change it)\n");
        }
        memcpy(u->cur_addr, u->dev_addr, 6);
        u->have_addr = TRUE;
    }
    set_node_id(u);

    ax_write(u, AX_ACCESS_MAC, AX_RX_BULKIN_QCTRL, 5, 5, bulkin_size[3]);
    mac_wr8(u, AX_PAUSE_WATERLVL_LOW, 0x34);
    mac_wr8(u, AX_PAUSE_WATERLVL_HIGH, 0x52);

    /* no checksum offload: Roadshow does its own */
    mac_wr8(u, AX_RXCOE_CTL, 0);
    mac_wr8(u, AX_TXCOE_CTL, 0);

    apply_rxctl(u);
    mac_wr8(u, AX_MONITOR_MOD, 0);
    mac_wr16(u, AX_MEDIUM_STATUS_MODE, AX_MEDIUM_RECEIVE_EN | AX_MEDIUM_TXFLOW_CTRLEN |
             AX_MEDIUM_RXFLOW_CTRLEN | AX_MEDIUM_FULL_DUPLEX | AX_MEDIUM_GIGAMODE);

    /* Energy Efficient Ethernet off, as Linux does */
    phy_wr(u, GMII_PHY_PAGE_SELECT, 3);
    phy_wr(u, MII_PHYADDR, 0x3246);
    phy_wr(u, GMII_PHY_PAGE_SELECT, 0);
    phy_wr(u, MII_MMD_CTRL, MDIO_MMD_AN);
    phy_wr(u, MII_MMD_DATA, MDIO_AN_EEE_ADV);
    phy_wr(u, MII_MMD_CTRL, MDIO_MMD_AN | MII_MMD_CTRL_NOINCR);
    phy_wr(u, MII_MMD_DATA, 0);

    /* restart autonegotiation */
    {
        uint16 bmcr = phy_rd(u, MII_BMCR);
        if (bmcr != 0xffff && (bmcr & BMCR_ANENABLE))
            phy_wr(u, MII_BMCR, bmcr | BMCR_ANRESTART);
    }
    u->link_up = FALSE;
    LOG("chip reset done, MAC %02lx:%02lx:%02lx:%02lx:%02lx:%02lx\n",
        (ULONG)u->cur_addr[0], (ULONG)u->cur_addr[1], (ULONG)u->cur_addr[2],
        (ULONG)u->cur_addr[3], (ULONG)u->cur_addr[4], (ULONG)u->cur_addr[5]);
}

static void link_setup(struct AXUnit *u, uint16 physr)
{
    uint8 link_sts = mac_rd8(u, PHYSICAL_LINK_STATUS);
    uint16 mode = AX_MEDIUM_RECEIVE_EN | AX_MEDIUM_TXFLOW_CTRLEN | AX_MEDIUM_RXFLOW_CTRLEN;
    const uint8 *q = bulkin_size[3];
    uint8 b[4];
    int i;

    /* wait for the TX FIFO to drain, as Linux does */
    for (i = 0; i < 5; i++)
    {
        mac_wr16(u, AX_RX_CTL, 0);
        mac_wr16(u, AX_RX_CTL, u->rxctl);
        memset(b, 0, 4);
        ax_read(u, 0x81, 0x8c, 0, 4, b);
        if (!(le32(b) & 0x40000000)) break;
        delay_ms(20);
    }

    if ((physr & GMII_PHY_PHYSR_SMASK) == GMII_PHY_PHYSR_GIGA)
    {
        mode |= AX_MEDIUM_GIGAMODE | AX_MEDIUM_EN_125MHZ;
        u->speed = 1000;
        q = (link_sts & AX_USB_SS) ? bulkin_size[0] : (link_sts & AX_USB_HS) ? bulkin_size[1] : bulkin_size[3];
    }
    else if ((physr & GMII_PHY_PHYSR_SMASK) == GMII_PHY_PHYSR_100)
    {
        mode |= AX_MEDIUM_PS;
        u->speed = 100;
        q = (link_sts & (AX_USB_SS | AX_USB_HS)) ? bulkin_size[2] : bulkin_size[3];
    }
    else
        u->speed = 10;
    ax_write(u, AX_ACCESS_MAC, AX_RX_BULKIN_QCTRL, 5, 5, q);

    u->full_duplex = (physr & GMII_PHY_PHYSR_FULL) != 0;
    if (u->full_duplex) mode |= AX_MEDIUM_FULL_DUPLEX;
    mac_wr16(u, AX_MEDIUM_STATUS_MODE, mode);
    LOG("link up, %ld Mbit/s %s duplex, USB %s\n", (LONG)u->speed,
        u->full_duplex ? (STRPTR)"full" : (STRPTR)"half",
        (link_sts & AX_USB_SS) ? (STRPTR)"3" : (link_sts & AX_USB_HS) ? (STRPTR)"2" : (STRPTR)"1.1");
}

/* ---------------------------------------------------------------------- */
/* USB attach / detach                                                    */

static void usb_release(struct AXUnit *u);

static BOOL usb_attach(struct AXUnit *u)
{
    struct USBBusCfgDsc *cfg = NULL;
    struct USBBusDscHead *d;
    uint8 in_addr = 0, out_addr = 0;
    int i;

    for (i = 0; ax_ids[i][0] && !u->rawfkt; i++)
        u->rawfkt = IUSBSys->USBFindFunction(NULL, USBA_VendorID, ax_ids[i][0],
                                             USBA_ProductID, ax_ids[i][1], TAG_DONE);
    if (!u->rawfkt) return FALSE;
    u->vid = ax_ids[i - 1][0];
    u->pid = ax_ids[i - 1][1];

    if (!(u->fkt = IUSBSys->USBClaimFunction(u->rawfkt, (APTR)u, u->notport)))
    {
        LOG("adapter %04lx:%04lx is in use by another driver\n", (ULONG)u->vid, (ULONG)u->pid);
        goto fail;
    }
    if (!(cfg = IUSBSys->USBFktGetCfgDescriptors(u->usbreq, u->fkt, 0, TAG_DONE)))
    { LOG("cannot read the configuration descriptor\n"); goto fail; }
    if (IUSBSys->USBFktSetConfiguration(u->usbreq, u->fkt, cfg, TAG_DONE) != USBSETCONFIG_OK)
    { LOG("cannot set the configuration\n"); goto fail; }

    /* bulk endpoints of interface 0 */
    for (d = (struct USBBusDscHead *)cfg; d; d = IUSBSys->USBNextDescriptor(d))
    {
        if (d->dh_Type == USBDESC_INTERFACE && ((struct USBBusIntDsc *)d)->id_InterfaceID != 0)
            break;
        if (d->dh_Type == USBDESC_ENDPOINT)
        {
            struct USBBusEPDsc *e = (struct USBBusEPDsc *)d;
            if ((e->ed_Attributes & USBEPATRM_TRANSFERTYPE) != USBEPTT_BULK) continue;
            if (e->ed_Address & USBEPADR_DIR_IN) { if (!in_addr) in_addr = e->ed_Address; }
            else if (!out_addr)
            {
                out_addr = e->ed_Address;
                u->out_maxpkt = LE_WORD(e->ed_MaxPacketSize) & 0x7ff;
            }
        }
    }
    IUSBSys->USBFreeDescriptors((struct USBBusDscHead *)cfg);
    cfg = NULL;
    if (!in_addr || !out_addr) { LOG("bulk endpoints not found\n"); goto fail; }
    if (!u->out_maxpkt) u->out_maxpkt = 64;

    if (!(u->ifc = IUSBSys->USBGetInterface(u->fkt, 0))) { LOG("no interface 0\n"); goto fail; }
    u->ep0 = IUSBSys->USBGetEndPoint(u->fkt, NULL, 0);
    u->ep_in = IUSBSys->USBGetEndPoint(NULL, u->ifc, in_addr);
    u->ep_out = IUSBSys->USBGetEndPoint(NULL, u->ifc, out_addr);
    if (!u->ep0 || !u->ep_in || !u->ep_out) { LOG("endpoints not available\n"); goto fail; }

    for (i = 0; i < NRX; i++)
    {
        u->rxreq[i]->io_EndPoint = u->ep_in;
        u->rx_busy[i] = FALSE;
    }
    for (i = 0; i < NTX; i++)
    {
        u->txreq[i]->io_EndPoint = u->ep_out;
        u->tx_busy[i] = FALSE;
    }
    u->attached = TRUE;
    u->rx_errors_row = 0;
    LOG("adapter %04lx:%04lx claimed, bulk in %02lx out %02lx (packet %ld)\n",
        (ULONG)u->vid, (ULONG)u->pid, (ULONG)in_addr, (ULONG)out_addr, (LONG)u->out_maxpkt);
    chip_reset(u);
    return TRUE;

fail:
    if (cfg) IUSBSys->USBFreeDescriptors((struct USBBusDscHead *)cfg);
    usb_release(u);
    return FALSE;
}

static void abort_usb_io(struct AXUnit *u)
{
    int i;
    for (i = 0; i < NRX; i++)
        if (u->rx_busy[i])
        {
            IExec->AbortIO((struct IORequest *)u->rxreq[i]);
            IExec->WaitIO((struct IORequest *)u->rxreq[i]);
            u->rx_busy[i] = FALSE;
        }
    for (i = 0; i < NTX; i++)
        if (u->tx_busy[i])
        {
            IExec->AbortIO((struct IORequest *)u->txreq[i]);
            IExec->WaitIO((struct IORequest *)u->txreq[i]);
            u->tx_busy[i] = FALSE;
        }
}

static void usb_release(struct AXUnit *u)
{
    abort_usb_io(u);
    u->attached = FALSE;
    u->ep0 = u->ep_in = u->ep_out = NULL;
    if (u->ifc) IUSBSys->USBDeclaimInterface(u->ifc);
    u->ifc = NULL;
    if (u->fkt) IUSBSys->USBDeclaimFunction(u->fkt);
    u->fkt = NULL;
    if (u->rawfkt) IUSBSys->USBUnlockFunction(u->rawfkt);
    u->rawfkt = NULL;
    u->link_up = FALSE;
}

/* ---------------------------------------------------------------------- */
/* SANA-II plumbing                                                       */

static void reply(struct IOSana2Req *req, BYTE err, ULONG wire)
{
    req->ios2_Req.io_Error = err;
    req->ios2_WireError = wire;
    IExec->ReplyMsg(&req->ios2_Req.io_Message);
}

static void fire_event(struct AXUnit *u, ULONG ev)
{
    struct Opener *o, *onx;
    struct IOSana2Req *r, *rnx;
    FOR_LIST(&u->openers, o, onx)
        FOR_LIST(&o->event_list, r, rnx)
            if (r->ios2_WireError & ev)
            {
                IExec->Remove((struct Node *)r);
                reply(r, 0, ev);
            }
}

typedef BOOL (*native_copy_fn)(APTR to, APTR from, ULONG n);

/* The AmigaOS 4 way: one hook for all buffer functions, told by the message
   which one is meant. Roadshow's is PowerPC code, so that the emulator is
   out of it. As in gmac.device 0.11. */
typedef ULONG (*native_hook_fn)(struct Hook *hook, APTR object, APTR message);

static void set_hook(struct Opener *o, struct IOSana2Req *r)
{
    struct Sana2Hook *h = r->ios2_Data;
    const Tag *m;

    o->hook = NULL;
    o->hook_rx = o->hook_tx = FALSE;
    if (!h) { reply(r, 0, 0); return; }                 /* back to the functions */
    if (r->ios2_DataLength < sizeof(*h) || !h->s2h_Methods || !h->s2h_Hook.h_Entry)
    { reply(r, S2ERR_BAD_ARGUMENT, S2WERR_GENERIC_ERROR); return; }
    if (!IExec->IsNative((APTR)h->s2h_Hook.h_Entry))    /* no gain: keep the functions */
    { reply(r, S2ERR_NOT_SUPPORTED, S2WERR_GENERIC_ERROR); return; }
    for (m = h->s2h_Methods; *m != TAG_DONE; m++)
    {
        if (*m == S2_CopyToBuff) o->hook_rx = TRUE;
        else if (*m == S2_CopyFromBuff) o->hook_tx = TRUE;
    }
    o->hook = &h->s2h_Hook;
    LOG("native buffer copy hook %08lx (receive %ld, send %ld)\n",
        (ULONG)h->s2h_Hook.h_Entry, (LONG)o->hook_rx, (LONG)o->hook_tx);
    reply(r, 0, 0);
}

static BOOL buf_copy(struct Opener *o, BOOL rx, APTR to, APTR from, ULONG n)
{
    APTR fn = rx ? o->rx_copy : o->tx_copy;

    if (o->hook && (rx ? o->hook_rx : o->hook_tx))
    {
        struct SANA2CopyHookMsg m;
        m.schm_Method = rx ? S2_CopyToBuff : S2_CopyFromBuff;
        m.schm_MsgSize = sizeof(m);
        m.schm_To = to;
        m.schm_From = from;
        m.schm_Size = n;
        /* the hook's object is the request's ios2_Data, the packet: the
           hook takes that end of the copy from here, not from the message */
        return ((native_hook_fn)o->hook->h_Entry)(o->hook, rx ? to : from, &m) != 0;
    }
    if (IExec->IsNative(fn))
        return ((native_copy_fn)fn)(to, from, n) != 0;
    return IExec->EmulateTags(fn,
        ET_RegisterA0, to,
        ET_RegisterA1, from,
        ET_RegisterD0, n,
        TAG_DONE) != 0;
}

static void fill_read(struct Opener *o, struct IOSana2Req *r, uint8 *frame, uint32 len)
{
    uint16 type = (uint16)(frame[12] << 8 | frame[13]);
    BOOL raw = (r->ios2_Req.io_Flags & SANA2IOF_RAW) != 0;
    uint8 *data = raw ? frame : frame + ETH_HLEN;
    uint32 dlen = raw ? len : len - ETH_HLEN;
    BOOL bcast = (frame[0] & frame[1] & frame[2] & frame[3] & frame[4] & frame[5]) == 0xff;

    memset(r->ios2_DstAddr, 0, SANA2_MAX_ADDR_BYTES);
    memset(r->ios2_SrcAddr, 0, SANA2_MAX_ADDR_BYTES);
    memcpy(r->ios2_DstAddr, frame, 6);
    memcpy(r->ios2_SrcAddr, frame + 6, 6);
    r->ios2_PacketType = type;
    r->ios2_DataLength = dlen;
    r->ios2_Req.io_Flags &= ~(SANA2IOF_BCAST | SANA2IOF_MCAST);
    if (bcast) r->ios2_Req.io_Flags |= SANA2IOF_BCAST;
    else if (frame[0] & 1) r->ios2_Req.io_Flags |= SANA2IOF_MCAST;

    if (buf_copy(o, TRUE, r->ios2_Data, data, dlen)) reply(r, 0, 0);
    else reply(r, S2ERR_NO_RESOURCES, S2WERR_BUFF_ERROR);
}

static void deliver(struct AXUnit *u, uint8 *frame, uint32 len)
{
    uint16 type = (uint16)(frame[12] << 8 | frame[13]);
    struct Opener *o, *onx;
    struct IOSana2Req *r, *rnx;
    BOOL taken = FALSE;

    FOR_LIST(&u->openers, o, onx)
    {
        FOR_LIST(&o->read_list, r, rnx)
        {
            if (r->ios2_PacketType == type || (type <= ETH_MTU && r->ios2_PacketType <= ETH_MTU))
            {
                IExec->Remove((struct Node *)r);
                fill_read(o, r, frame, len);
                taken = TRUE;
                break;
            }
        }
    }
    if (!taken)
    {
        u->stats.UnknownTypesReceived++;
        FOR_LIST(&u->openers, o, onx)
            if (!LIST_EMPTY(&o->orphan_list))
            {
                r = (struct IOSana2Req *)o->orphan_list.mlh_Head;
                IExec->Remove((struct Node *)r);
                fill_read(o, r, frame, len);
                break;
            }
    }
}

/* one bulk IN transfer: frames, each padded to 8 bytes, then 4-byte
   headers (length, error bits), then a trailer: count and header offset */
static void rx_parse(struct AXUnit *u, uint8 *buf, uint32 n)
{
    uint32 hdr, cnt, off, pos = 0;

    if (n < 4) return;
    hdr = le32(buf + n - 4);
    cnt = hdr & 0xffff;
    off = hdr >> 16;
    if (!cnt || off + cnt * 4 > n - 4) { if (cnt) u->stats.BadData++; return; }
    if (dbg && dbg_left && cnt > 2)
    {
        uint32 k;
        dbg_left--;
        LOG("rx transfer %ld bytes, %ld headers at %ld:", (LONG)n, (LONG)cnt, (LONG)off);
        for (k = 0; k < cnt; k++) LOG(" %08lx", le32(buf + off + 4 * k));
        LOG("\n");
    }

    for (; cnt; cnt--, off += 4)
    {
        uint32 ph = le32(buf + off);
        uint32 plen = (ph >> 16) & 0x1fff;
        uint32 padded = (plen + 7) & ~7UL;
        if (!plen) continue;                       /* alignment dummy */
        if (pos + padded > n) { u->stats.BadData++; return; }
        if (dbg && dbg_left && plen > 1400)
        {
            dbg_left--;
            LOG("rx frame len %ld hdr %08lx (transfer %ld)\n", (LONG)plen, ph, (LONG)n);
        }
        if ((ph & (AX_RXHDR_CRC_ERR | AX_RXHDR_DROP_ERR)) || plen < 2 + ETH_HLEN + 4 || plen - 6 > ETH_MAXFRAME)
        {
            u->stats.BadData++;
            if (dbg && dbg_left) { dbg_left--; LOG("rx frame rejected: len %ld hdr %08lx\n", (LONG)plen, ph); }
        }
        else
        {
            u->stats.PacketsReceived++;
            if (dbg && dbg_left && plen > 1400)
            {
                uint8 *f = buf + pos + 2;
                uint32 k;
                dbg_left--;
                LOG("  at %ld len %ld:", (LONG)pos, (LONG)(plen - 6));
                for (k = 0; k < 38; k++) LOG(" %02lx", (ULONG)f[k]);
                LOG("\n");
            }
            /* the length counts the 2-byte IP alignment pad in front and
               the 4-byte FCS behind the frame: pass neither on (with the FCS
               a full-size frame is 4 bytes over the MTU and gets dropped) */
            deliver(u, buf + pos + 2, plen - 6);
        }
        pos += padded;
    }
}

static void rx_submit(struct AXUnit *u, int i)
{
    struct USBIOReq *r = u->rxreq[i];
    if (!u->attached || !u->online || u->rx_busy[i]) return;
    r->io_Command = CMD_READ;
    r->io_Data = u->rxbuf[i];
    r->io_Length = RX_BUF;
    r->io_SetupData = NULL;
    r->io_SetupLength = 0;
    IExec->SendIO((struct IORequest *)r);
    u->rx_busy[i] = TRUE;
}

static int tx_slot(struct AXUnit *u)
{
    int i;
    for (i = 0; i < NTX; i++) if (!u->tx_busy[i]) return i;
    return -1;
}

/* FALSE: no free transfer, request untouched */
static BOOL tx_send(struct AXUnit *u, struct IOSana2Req *r)
{
    struct Opener *o = r->ios2_BufferManagement;
    int i = tx_slot(u);
    uint8 *buf, *f;
    uint32 len;
    struct USBIOReq *t;

    if (i < 0) return FALSE;
    buf = u->txbuf[i];
    f = buf + 8;
    if (r->ios2_Req.io_Flags & SANA2IOF_RAW)
    {
        len = r->ios2_DataLength;
        if (len < ETH_HLEN || len > ETH_MAXFRAME) { reply(r, S2ERR_MTU_EXCEEDED, S2WERR_GENERIC_ERROR); return TRUE; }
        if (!buf_copy(o, FALSE, f, r->ios2_Data, len)) { reply(r, S2ERR_NO_RESOURCES, S2WERR_BUFF_ERROR); return TRUE; }
    }
    else
    {
        if (r->ios2_DataLength > ETH_MTU) { reply(r, S2ERR_MTU_EXCEEDED, S2WERR_GENERIC_ERROR); return TRUE; }
        memcpy(f, r->ios2_DstAddr, 6);
        memcpy(f + 6, u->cur_addr, 6);
        f[12] = (uint8)(r->ios2_PacketType >> 8);
        f[13] = (uint8)r->ios2_PacketType;
        len = ETH_HLEN + r->ios2_DataLength;
        if (!buf_copy(o, FALSE, f + ETH_HLEN, r->ios2_Data, r->ios2_DataLength))
        { reply(r, S2ERR_NO_RESOURCES, S2WERR_BUFF_ERROR); return TRUE; }
    }
    if (len < ETH_MINFRAME) { memset(f + len, 0, ETH_MINFRAME - len); len = ETH_MINFRAME; }

    put_le32(buf, len);
    put_le32(buf + 4, 0);
    t = u->txreq[i];
    t->io_Length = len + 8;
    /* a transfer ending exactly on a packet boundary would need a zero-length
       packet: send one pad byte instead and tell the chip (as Linux usbnet) */
    if ((len + 8) % u->out_maxpkt == 0)
    {
        put_le32(buf + 4, 0x80008000UL);
        buf[len + 8] = 0;
        t->io_Length = len + 9;
    }
    t->io_Command = CMD_WRITE;
    t->io_Data = buf;
    t->io_SetupData = NULL;
    t->io_SetupLength = 0;
    IExec->SendIO((struct IORequest *)t);
    u->tx_busy[i] = TRUE;
    u->stats.PacketsSent++;
    reply(r, 0, 0);                            /* data copied: done for the caller */
    return TRUE;
}

static void tx_kick(struct AXUnit *u)
{
    struct IOSana2Req *r;
    while (!LIST_EMPTY(&u->pending_writes))
    {
        r = (struct IOSana2Req *)u->pending_writes.mlh_Head;
        IExec->Remove((struct Node *)r);
        if (!tx_send(u, r))
        {
            IExec->AddHead((struct List *)&u->pending_writes, (struct Node *)r);
            break;
        }
    }
}

static void fail_all_io(struct AXUnit *u, BYTE err, ULONG wire)
{
    struct Opener *o, *onx;
    struct IOSana2Req *r, *rnx;
    FOR_LIST(&u->openers, o, onx)
    {
        FOR_LIST(&o->read_list, r, rnx) { IExec->Remove((struct Node *)r); reply(r, err, wire); }
        FOR_LIST(&o->orphan_list, r, rnx) { IExec->Remove((struct Node *)r); reply(r, err, wire); }
    }
    FOR_LIST(&u->pending_writes, r, rnx) { IExec->Remove((struct Node *)r); reply(r, err, wire); }
}

static void go_online(struct AXUnit *u)
{
    int i;
    if (u->online || !u->attached) return;
    u->online = TRUE;
    set_node_id(u);
    apply_rxctl(u);
    for (i = 0; i < NRX; i++) rx_submit(u, i);
    LOG("online\n");
    fire_event(u, S2EVENT_ONLINE);
}

static void go_offline(struct AXUnit *u)
{
    if (!u->online) return;
    u->online = FALSE;
    abort_usb_io(u);
    if (u->attached) apply_rxctl(u);
    fail_all_io(u, S2ERR_OUTOFSERVICE, S2WERR_UNIT_OFFLINE);
    LOG("offline\n");
    fire_event(u, S2EVENT_OFFLINE);
}

/* the adapter was pulled out: the interface stays up (reads wait, writes
   fail) and carries on when it is plugged back in */
static void detached(struct AXUnit *u)
{
    struct IOSana2Req *r, *rnx;
    LOG("adapter unplugged\n");
    usb_release(u);
    FOR_LIST(&u->pending_writes, r, rnx) { IExec->Remove((struct Node *)r); reply(r, S2ERR_OUTOFSERVICE, S2WERR_UNIT_DISCONNECTED); }
    fire_event(u, S2EVENT_HARDWARE);
}

static void link_check(struct AXUnit *u)
{
    uint16 physr;
    BOOL up;

    if (!u->attached) return;
    physr = phy_rd(u, GMII_PHY_PHYSR);
    up = physr != 0xffff && (physr & GMII_PHY_PHYSR_LINK);
    if (up && !u->link_up)
    {
        u->link_up = TRUE;
        link_setup(u, physr);
    }
    else if (!up && u->link_up)
    {
        u->link_up = FALSE;
        LOG("link down\n");
    }
}

/* ---------------------------------------------------------------------- */
/* Commands                                                               */

static const UWORD supported_cmds[] = {
    CMD_READ, CMD_WRITE, CMD_FLUSH, S2_DEVICEQUERY, S2_GETSTATIONADDRESS,
    S2_CONFIGINTERFACE, S2_ADDMULTICASTADDRESS, S2_DELMULTICASTADDRESS,
    S2_MULTICAST, S2_BROADCAST, S2_TRACKTYPE, S2_UNTRACKTYPE, S2_GETTYPESTATS,
    S2_GETSPECIALSTATS, S2_GETGLOBALSTATS, S2_ONEVENT, S2_READORPHAN,
    S2_ONLINE, S2_OFFLINE, S2_ADDMULTICASTADDRESSES, S2_DELMULTICASTADDRESSES,
    S2_SANA2HOOK, NSCMD_DEVICEQUERY, 0
};

static void do_write(struct AXUnit *u, struct IOSana2Req *r)
{
    if (!u->configured) { reply(r, S2ERR_BAD_STATE, S2WERR_NOT_CONFIGURED); return; }
    if (!u->online || !u->attached) { reply(r, S2ERR_OUTOFSERVICE, S2WERR_UNIT_OFFLINE); return; }
    if (!LIST_EMPTY(&u->pending_writes) || !tx_send(u, r))
        IExec->AddTail((struct List *)&u->pending_writes, (struct Node *)r);
}

static void dispatch(struct AXUnit *u, struct IOSana2Req *r)
{
    struct Opener *o = r->ios2_BufferManagement;

    switch (r->ios2_Req.io_Command)
    {
    case CMD_READ:
        if (!u->online) { reply(r, S2ERR_OUTOFSERVICE, S2WERR_UNIT_OFFLINE); break; }
        IExec->AddTail((struct List *)&o->read_list, (struct Node *)r);
        break;

    case S2_READORPHAN:
        if (!u->online) { reply(r, S2ERR_OUTOFSERVICE, S2WERR_UNIT_OFFLINE); break; }
        IExec->AddTail((struct List *)&o->orphan_list, (struct Node *)r);
        break;

    case CMD_WRITE:
        do_write(u, r);
        break;

    case S2_BROADCAST:
        memset(r->ios2_DstAddr, 0xff, 6);
        do_write(u, r);
        break;

    case S2_MULTICAST:
        if (!(r->ios2_DstAddr[0] & 1)) { reply(r, S2ERR_BAD_ADDRESS, S2WERR_BAD_MULTICAST); break; }
        do_write(u, r);
        break;

    case S2_DEVICEQUERY:
    {
        struct Sana2DeviceQuery q, *dst = r->ios2_StatData;
        if (!dst) { reply(r, S2ERR_BAD_ARGUMENT, S2WERR_BAD_STATDATA); break; }
        memset(&q, 0, sizeof(q));
        q.SizeAvailable = dst->SizeAvailable;
        q.SizeSupplied = q.SizeAvailable < sizeof(q) ? q.SizeAvailable : sizeof(q);
        q.AddrFieldSize = 48;
        q.MTU = ETH_MTU;
        q.BPS = (u->link_up ? u->speed : 100) * 1000000;
        q.HardwareType = S2WireType_Ethernet;
        q.RawMTU = ETH_MAXFRAME;
        memcpy(dst, &q, q.SizeSupplied);
        reply(r, 0, 0);
        break;
    }

    case S2_GETSTATIONADDRESS:
        memset(r->ios2_SrcAddr, 0, SANA2_MAX_ADDR_BYTES);
        memset(r->ios2_DstAddr, 0, SANA2_MAX_ADDR_BYTES);
        memcpy(r->ios2_SrcAddr, u->cur_addr, 6);
        memcpy(r->ios2_DstAddr, u->dev_addr, 6);
        reply(r, 0, 0);
        break;

    case S2_CONFIGINTERFACE:
        if (u->configured) { reply(r, S2ERR_BAD_STATE, S2WERR_IS_CONFIGURED); break; }
        if (!addr_is_zero(r->ios2_SrcAddr) && !(r->ios2_SrcAddr[0] & 1))
            memcpy(u->cur_addr, r->ios2_SrcAddr, 6);
        u->configured = TRUE;
        u->stats.Reconfigurations++;
        go_online(u);
        reply(r, 0, 0);
        break;

    case S2_ONLINE:
        if (!u->configured) { reply(r, S2ERR_BAD_STATE, S2WERR_NOT_CONFIGURED); break; }
        go_online(u);
        reply(r, 0, 0);
        break;

    case S2_OFFLINE:
        go_offline(u);
        reply(r, 0, 0);
        break;

    case S2_ADDMULTICASTADDRESS:
    case S2_ADDMULTICASTADDRESSES:
        u->mcast_count++;
        if (u->attached) apply_rxctl(u);
        reply(r, 0, 0);
        break;

    case S2_DELMULTICASTADDRESS:
    case S2_DELMULTICASTADDRESSES:
        if (u->mcast_count) u->mcast_count--;
        if (u->attached) apply_rxctl(u);
        reply(r, 0, 0);
        break;

    case S2_ONEVENT:
    {
        ULONG ev = r->ios2_WireError;
        ULONG ok = S2EVENT_ERROR | S2EVENT_TX | S2EVENT_RX | S2EVENT_ONLINE | S2EVENT_OFFLINE |
                   S2EVENT_BUFF | S2EVENT_HARDWARE | S2EVENT_SOFTWARE;
        if (ev & ~ok) { reply(r, S2ERR_NOT_SUPPORTED, S2WERR_BAD_EVENT); break; }
        if ((ev & S2EVENT_ONLINE) && u->online) { reply(r, 0, S2EVENT_ONLINE); break; }
        if ((ev & S2EVENT_OFFLINE) && !u->online) { reply(r, 0, S2EVENT_OFFLINE); break; }
        IExec->AddTail((struct List *)&o->event_list, (struct Node *)r);
        break;
    }

    case S2_GETGLOBALSTATS:
        if (!r->ios2_StatData) { reply(r, S2ERR_BAD_ARGUMENT, S2WERR_BAD_STATDATA); break; }
        memcpy(r->ios2_StatData, &u->stats, sizeof(u->stats));
        reply(r, 0, 0);
        break;

    case S2_GETSPECIALSTATS:
    {
        struct Sana2SpecialStatHeader *h = r->ios2_StatData;
        if (!h) { reply(r, S2ERR_BAD_ARGUMENT, S2WERR_BAD_STATDATA); break; }
        h->RecordCountSupplied = 0;
        reply(r, 0, 0);
        break;
    }

    case S2_TRACKTYPE:
    case S2_UNTRACKTYPE:
        reply(r, 0, 0);
        break;

    case S2_GETTYPESTATS:
        reply(r, S2ERR_BAD_STATE, S2WERR_NOT_TRACKED);
        break;

    case S2_SANA2HOOK:
        set_hook(o, r);
        break;

    case CMD_FLUSH:
    {
        struct Opener *op, *onx;
        struct IOSana2Req *q, *qnx;
        FOR_LIST(&u->openers, op, onx)
        {
            FOR_LIST(&op->read_list, q, qnx) { IExec->Remove((struct Node *)q); reply(q, IOERR_ABORTED, 0); }
            FOR_LIST(&op->orphan_list, q, qnx) { IExec->Remove((struct Node *)q); reply(q, IOERR_ABORTED, 0); }
            FOR_LIST(&op->event_list, q, qnx) { IExec->Remove((struct Node *)q); reply(q, IOERR_ABORTED, 0); }
        }
        reply(r, 0, 0);
        break;
    }

    case NSCMD_DEVICEQUERY:
    {
        struct IOStdReq *std = (struct IOStdReq *)r;
        struct NSDeviceQueryResult *res = std->io_Data;
        if (!res || std->io_Length < sizeof(*res)) { reply(r, IOERR_BADLENGTH, 0); break; }
        res->DevQueryFormat = 0;
        res->SizeAvailable = sizeof(*res);
        res->DeviceType = NSDEVTYPE_SANA2;
        res->DeviceSubType = 0;
        res->SupportedCommands = (UWORD *)supported_cmds;
        std->io_Actual = sizeof(*res);
        reply(r, 0, 0);
        break;
    }

    default:
        reply(r, IOERR_NOCMD, S2WERR_GENERIC_ERROR);
        break;
    }
}

/* ---------------------------------------------------------------------- */
/* Unit process                                                           */

static void usb_io_done(struct AXUnit *u, struct USBIOReq *r)
{
    int i;
    for (i = 0; i < NRX; i++)
        if (r == u->rxreq[i])
        {
            u->rx_busy[i] = FALSE;
            if (r->io_Error == 0)
            {
                u->rx_errors_row = 0;
                rx_parse(u, u->rxbuf[i], r->io_Actual);
            }
            else if (r->io_Error == USBERR_DETACHED || r->io_Error == IOERR_ABORTED)
                return;
            else
            {
                u->stats.BadData++;
                if (dbg && dbg_left)
                {
                    dbg_left--;
                    LOG("bulk in error %ld, actual %ld\n", (LONG)r->io_Error, (LONG)r->io_Actual);
                }
                if (r->io_Error == USBERR_STALL) IUSBSys->USBEPDestall(u->usbreq, u->ep_in);
                if (++u->rx_errors_row == 10) LOG("bulk in errors (last %ld)\n", (LONG)r->io_Error);
                if (u->rx_errors_row >= 10) return;   /* the 1 s tick retries */
            }
            rx_submit(u, i);
            return;
        }
    for (i = 0; i < NTX; i++)
        if (r == u->txreq[i])
        {
            u->tx_busy[i] = FALSE;
            if (r->io_Error && r->io_Error != IOERR_ABORTED && r->io_Error != USBERR_DETACHED)
            {
                u->tx_errors++;
                if (dbg && dbg_left)
                {
                    dbg_left--;
                    LOG("bulk out error %ld, length %ld\n", (LONG)r->io_Error, (LONG)r->io_Length);
                }
                if (r->io_Error == USBERR_STALL) IUSBSys->USBEPDestall(u->usbreq, u->ep_out);
            }
            return;
        }
}

static void timer_start(struct AXUnit *u)
{
    u->treq->Request.io_Command = TR_ADDREQUEST;
    u->treq->Time.Seconds = 1;
    u->treq->Time.Microseconds = 0;
    IExec->SendIO((struct IORequest *)u->treq);
    u->timer_busy = TRUE;
}

static void main_loop(struct AXUnit *u)
{
    ULONG portsig = 1UL << u->port->mp_SigBit, iosig = 1UL << u->ioport->mp_SigBit;
    ULONG notsig = 1UL << u->notport->mp_SigBit, tsig = 1UL << u->tport->mp_SigBit;

    timer_start(u);
    for (;;)
    {
        ULONG got = IExec->Wait(portsig | iosig | notsig | tsig | SIGBREAKF_CTRL_C);
        struct IOSana2Req *r;
        struct USBIOReq *io;
        struct USBNotifyMsg *nm;
        BOOL gone = FALSE;

        if ((got & SIGBREAKF_CTRL_C) && u->stop) break;

        IExec->ObtainSemaphore(&u->lock);

        while ((nm = (struct USBNotifyMsg *)IExec->GetMsg(u->notport)))
        {
            if (nm->Type == USBNM_TYPE_FUNCTIONDETACH) gone = TRUE;
            IExec->ReplyMsg((struct Message *)nm);
        }
        while ((io = (struct USBIOReq *)IExec->GetMsg(u->ioport)))
            usb_io_done(u, io);
        if (gone && u->attached) detached(u);

        while ((r = (struct IOSana2Req *)IExec->GetMsg(u->port)))
            dispatch(u, r);

        if (u->online && u->attached) tx_kick(u);

        if ((got & tsig) && IExec->CheckIO((struct IORequest *)u->treq))
        {
            IExec->WaitIO((struct IORequest *)u->treq);
            u->timer_busy = FALSE;
            if (!u->attached)
            {
                /* plugged back in? */
                if (usb_attach(u))
                {
                    int i;
                    LOG("adapter back\n");
                    link_check(u);
                    if (u->online)
                    {
                        apply_rxctl(u);
                        for (i = 0; i < NRX; i++) rx_submit(u, i);
                    }
                }
            }
            else
            {
                int i;
                link_check(u);
                if (u->rx_errors_row >= 10) u->rx_errors_row = 0;
                if (u->online) for (i = 0; i < NRX; i++) rx_submit(u, i);
            }
            timer_start(u);
        }

        IExec->ReleaseSemaphore(&u->lock);
    }

    if (u->timer_busy)
    {
        IExec->AbortIO((struct IORequest *)u->treq);
        IExec->WaitIO((struct IORequest *)u->treq);
        u->timer_busy = FALSE;
    }
}

static BOOL hw_start(struct AXUnit *u)
{
    char buf[128];
    int i;

    if (get_env("AX_DEBUG", buf, sizeof(buf)) && buf[0] == '1')
    {
        /* create it, then keep it open shared so it can be read meanwhile */
        if (!get_env("AX_LOG", buf, sizeof(buf)))
        {
            buf[0] = 0;
            memcpy(buf, "RAM:ax88179.log", 16);
        }
        if ((logfh = IDOS->Open(buf, MODE_NEWFILE)))
        {
            IDOS->Close(logfh);
            logfh = IDOS->Open(buf, MODE_READWRITE);
        }
        dbg = TRUE;
    }
    LOG("%s starting\n", VSTRING);

    if (get_env("AX_MAC", buf, sizeof(buf)) && parse_mac(buf, u->dev_addr) && !(u->dev_addr[0] & 1))
    {
        memcpy(u->cur_addr, u->dev_addr, 6);
        u->have_addr = TRUE;
        LOG("MAC address from AX_MAC\n");
    }

    if (!(u->port = IExec->CreateMsgPort())) return FALSE;
    if (!(u->usbport = IExec->CreateMsgPort())) return FALSE;
    if (!(u->ioport = IExec->CreateMsgPort())) return FALSE;
    if (!(u->notport = IExec->CreateMsgPort())) return FALSE;

    if (!(u->tport = IExec->CreateMsgPort())) return FALSE;
    if (!(u->treq = (struct TimeRequest *)IExec->CreateIORequest(u->tport, sizeof(struct TimeRequest)))) return FALSE;
    if (IExec->OpenDevice("timer.device", UNIT_MICROHZ, (struct IORequest *)u->treq, 0) != 0) return FALSE;
    u->timer_open = TRUE;

    if (!(u->usbreq = IExec->CreateIORequest(u->usbport, sizeof(struct IORequest)))) return FALSE;
    if (IExec->OpenDevice("usbsys.device", 0, u->usbreq, 0) != 0)
    { LOG("cannot open usbsys.device\n"); return FALSE; }
    u->usb_open = TRUE;
    if (!(IUSBSys = (struct USBSysIFace *)IExec->GetInterface((struct Library *)u->usbreq->io_Device, "main", 1, NULL)))
    { LOG("no usbsys interface\n"); return FALSE; }

    for (i = 0; i < NRX; i++)
    {
        if (!(u->rxreq[i] = IUSBSys->USBAllocRequest(u->usbreq, TAG_DONE))) return FALSE;
        u->rxreq[i]->io_Message.mn_ReplyPort = u->ioport;
        if (!(u->rxbuf[i] = IExec->AllocVecTags(RX_BUF, AVT_Type, MEMF_SHARED, TAG_DONE))) return FALSE;
    }
    for (i = 0; i < NTX; i++)
    {
        if (!(u->txreq[i] = IUSBSys->USBAllocRequest(u->usbreq, TAG_DONE))) return FALSE;
        u->txreq[i]->io_Message.mn_ReplyPort = u->ioport;
        if (!(u->txbuf[i] = IExec->AllocVecTags(TX_BUF, AVT_Type, MEMF_SHARED, TAG_DONE))) return FALSE;
    }

    if (!usb_attach(u))
    {
        LOG("no AX88179 adapter found\n");
        return FALSE;
    }
    link_check(u);
    return TRUE;
}

static void hw_stop(struct AXUnit *u)
{
    int i;
    if (IUSBSys)
    {
        if (u->attached)
        {
            mac_wr16(u, AX_RX_CTL, 0);
            mac_wr16(u, AX_MEDIUM_STATUS_MODE, mac_rd16(u, AX_MEDIUM_STATUS_MODE) & ~AX_MEDIUM_RECEIVE_EN);
        }
        usb_release(u);
        for (i = 0; i < NRX; i++)
        {
            if (u->rxreq[i]) IUSBSys->USBFreeRequest(u->rxreq[i]);
            u->rxreq[i] = NULL;
        }
        for (i = 0; i < NTX; i++)
        {
            if (u->txreq[i]) IUSBSys->USBFreeRequest(u->txreq[i]);
            u->txreq[i] = NULL;
        }
        IExec->DropInterface((struct Interface *)IUSBSys);
        IUSBSys = NULL;
    }
    for (i = 0; i < NRX; i++) { if (u->rxbuf[i]) IExec->FreeVec(u->rxbuf[i]); u->rxbuf[i] = NULL; }
    for (i = 0; i < NTX; i++) { if (u->txbuf[i]) IExec->FreeVec(u->txbuf[i]); u->txbuf[i] = NULL; }
    if (u->usb_open) IExec->CloseDevice(u->usbreq);
    u->usb_open = FALSE;
    if (u->usbreq) IExec->DeleteIORequest(u->usbreq);
    u->usbreq = NULL;
    if (u->timer_open) IExec->CloseDevice((struct IORequest *)u->treq);
    u->timer_open = FALSE;
    if (u->treq) IExec->DeleteIORequest((struct IORequest *)u->treq);
    u->treq = NULL;
    if (u->tport) IExec->DeleteMsgPort(u->tport);
    u->tport = NULL;
    if (u->notport)
    {
        struct Message *m;
        while ((m = IExec->GetMsg(u->notport))) IExec->ReplyMsg(m);
        IExec->DeleteMsgPort(u->notport);
    }
    u->notport = NULL;
    if (u->ioport) IExec->DeleteMsgPort(u->ioport);
    u->ioport = NULL;
    if (u->usbport) IExec->DeleteMsgPort(u->usbport);
    u->usbport = NULL;
    if (u->port) IExec->DeleteMsgPort(u->port);
    u->port = NULL;
    if (logfh) { LOG("stopped\n"); IDOS->Close(logfh); }
    logfh = ZERO;
}

static int32 unit_proc(STRPTR args, int32 len, struct ExecBase *sysbase)
{
    struct AXUnit *u = gunit;
    (void)args; (void)len; (void)sysbase;

    u->init_ok = hw_start(u);
    if (!u->init_ok)
    {
        hw_stop(u);
        IExec->Forbid();
        IExec->Signal(u->parent, 1UL << u->parent_sig);
        return 0;
    }
    IExec->Signal(u->parent, 1UL << u->parent_sig);

    main_loop(u);

    IExec->ObtainSemaphore(&u->lock);
    go_offline(u);
    IExec->ReleaseSemaphore(&u->lock);
    hw_stop(u);
    IExec->Forbid();
    IExec->Signal(u->parent, 1UL << u->parent_sig);
    return 0;
}

static BOOL unit_start(struct AXUnit *u)
{
    BOOL ok;

    if (!DOSBase)
    {
        if (!(DOSBase = IExec->OpenLibrary("dos.library", 50))) return FALSE;
        if (!(IDOS = (struct DOSIFace *)IExec->GetInterface(DOSBase, "main", 1, NULL)))
        { IExec->CloseLibrary(DOSBase); DOSBase = NULL; return FALSE; }
    }
    u->configured = u->online = u->link_up = u->full_duplex = u->attached = FALSE;
    u->have_addr = FALSE;
    u->speed = 0;
    u->mcast_count = 0;
    memset(u->dev_addr, 0, 6);
    memset(u->cur_addr, 0, 6);
    memset(&u->stats, 0, sizeof(u->stats));

    u->parent = IExec->FindTask(NULL);
    if ((u->parent_sig = IExec->AllocSignal(-1)) < 0) return FALSE;
    IExec->SetSignal(0, 1UL << u->parent_sig);
    u->stop = FALSE;

    u->task = (struct Task *)IDOS->CreateNewProcTags(
        NP_Entry, unit_proc,
        NP_Name, "ax88179.device unit 0",
        NP_Priority, 5,
        NP_StackSize, 32768,
        TAG_DONE);
    if (!u->task) { IExec->FreeSignal(u->parent_sig); return FALSE; }

    IExec->Wait(1UL << u->parent_sig);
    ok = u->init_ok;
    IExec->FreeSignal(u->parent_sig);
    if (!ok) u->task = NULL;
    return ok;
}

static void unit_stop(struct AXUnit *u)
{
    if (!u->task) return;
    u->parent = IExec->FindTask(NULL);
    u->parent_sig = IExec->AllocSignal(-1);
    IExec->SetSignal(0, 1UL << u->parent_sig);
    u->stop = TRUE;
    IExec->Signal(u->task, SIGBREAKF_CTRL_C);
    IExec->Wait(1UL << u->parent_sig);
    IExec->FreeSignal(u->parent_sig);
    u->task = NULL;
}

/* ---------------------------------------------------------------------- */
/* Device interface                                                       */

static uint32 mgr_Obtain(struct DeviceManagerInterface *Self) { return ++Self->Data.RefCount; }
static uint32 mgr_Release(struct DeviceManagerInterface *Self) { return --Self->Data.RefCount; }

static BPTR do_expunge(void)
{
    BPTR seg;
    if (gbase->dev.dd_Library.lib_OpenCnt)
    {
        gbase->dev.dd_Library.lib_Flags |= LIBF_DELEXP;
        return ZERO;
    }
    seg = gbase->seglist;
    IExec->Remove(&gbase->dev.dd_Library.lib_Node);
    if (IDOS) IExec->DropInterface((struct Interface *)IDOS);
    if (DOSBase) IExec->CloseLibrary(DOSBase);
    IDOS = NULL; DOSBase = NULL;
    if (gunit) IExec->FreeVec(gunit);
    gunit = NULL;
    IExec->DeleteLibrary(&gbase->dev.dd_Library);
    return seg;
}

static APTR mgr_Expunge(struct DeviceManagerInterface *Self)
{
    (void)Self;
    return (APTR)do_expunge();
}

static const struct TagItem *next_tag(const struct TagItem **tp)
{
    const struct TagItem *t;
    while ((t = *tp))
    {
        switch (t->ti_Tag)
        {
        case TAG_DONE: *tp = NULL; return NULL;
        case TAG_IGNORE: *tp = t + 1; break;
        case TAG_MORE: *tp = (const struct TagItem *)t->ti_Data; break;
        case TAG_SKIP: *tp = t + 1 + t->ti_Data; break;
        default: *tp = t + 1; return t;
        }
    }
    return NULL;
}

static VOID mgr_Open(struct DeviceManagerInterface *Self, struct IORequest *ior, uint32 unitnum, uint32 flags)
{
    struct IOSana2Req *r = (struct IOSana2Req *)ior;
    struct AXUnit *u;
    struct Opener *o = NULL;
    const struct TagItem *tags, *t;
    (void)Self;

    gbase->dev.dd_Library.lib_OpenCnt++;
    ior->io_Error = IOERR_OPENFAIL;

    if (unitnum != 0 || ior->io_Message.mn_Length < sizeof(struct IOSana2Req))
        goto fail;

    IExec->ObtainSemaphore(&gbase->lock);
    u = gunit;
    if (u->u.unit_OpenCnt && ((flags & SANA2OPF_MINE) || (u->u.unit_flags & UNITF_ACTIVE)))
    { ior->io_Error = IOERR_UNITBUSY; goto fail_locked; }

    if (!(o = IExec->AllocVec(sizeof(*o), MEMF_PUBLIC | MEMF_CLEAR))) goto fail_locked;
    new_list(&o->read_list);
    new_list(&o->orphan_list);
    new_list(&o->event_list);
    o->prom = (flags & SANA2OPF_PROM) != 0;
    tags = r->ios2_BufferManagement;
    while ((t = next_tag(&tags)))
    {
        if (t->ti_Tag == S2_CopyToBuff) o->rx_copy = (APTR)t->ti_Data;
        else if (t->ti_Tag == S2_CopyFromBuff) o->tx_copy = (APTR)t->ti_Data;
    }
    if (!o->rx_copy || !o->tx_copy) goto fail_locked;

    if (u->u.unit_OpenCnt == 0)
    {
        new_list(&u->openers);
        new_list(&u->pending_writes);
        if (!unit_start(u)) goto fail_locked;
    }

    IExec->ObtainSemaphore(&u->lock);
    IExec->AddTail((struct List *)&u->openers, (struct Node *)o);
    if (o->prom && u->attached) apply_rxctl(u);
    IExec->ReleaseSemaphore(&u->lock);

    if (flags & SANA2OPF_MINE) u->u.unit_flags |= UNITF_ACTIVE;
    u->u.unit_OpenCnt++;
    r->ios2_BufferManagement = o;
    ior->io_Unit = &u->u;
    ior->io_Error = 0;
    gbase->dev.dd_Library.lib_Flags &= ~LIBF_DELEXP;
    IExec->ReleaseSemaphore(&gbase->lock);
    return;

fail_locked:
    IExec->ReleaseSemaphore(&gbase->lock);
fail:
    if (o) IExec->FreeVec(o);
    ior->io_Device = (struct Device *)-1;
    ior->io_Unit = (struct Unit *)-1;
    gbase->dev.dd_Library.lib_OpenCnt--;
}

static APTR mgr_Close(struct DeviceManagerInterface *Self, struct IORequest *ior)
{
    struct IOSana2Req *r = (struct IOSana2Req *)ior;
    struct AXUnit *u = (struct AXUnit *)ior->io_Unit;
    struct Opener *o = r->ios2_BufferManagement;
    struct IOSana2Req *q, *qnx;
    (void)Self;

    IExec->ObtainSemaphore(&gbase->lock);
    IExec->ObtainSemaphore(&u->lock);
    FOR_LIST(&o->read_list, q, qnx) { IExec->Remove((struct Node *)q); reply(q, IOERR_ABORTED, 0); }
    FOR_LIST(&o->orphan_list, q, qnx) { IExec->Remove((struct Node *)q); reply(q, IOERR_ABORTED, 0); }
    FOR_LIST(&o->event_list, q, qnx) { IExec->Remove((struct Node *)q); reply(q, IOERR_ABORTED, 0); }
    IExec->Remove((struct Node *)o);
    if (o->prom && u->attached) apply_rxctl(u);
    IExec->ReleaseSemaphore(&u->lock);
    IExec->FreeVec(o);

    if (--u->u.unit_OpenCnt == 0)
    {
        u->u.unit_flags &= ~UNITF_ACTIVE;
        unit_stop(u);
    }
    ior->io_Device = (struct Device *)-1;
    ior->io_Unit = (struct Unit *)-1;
    IExec->ReleaseSemaphore(&gbase->lock);

    if (--gbase->dev.dd_Library.lib_OpenCnt == 0 && (gbase->dev.dd_Library.lib_Flags & LIBF_DELEXP))
        return (APTR)do_expunge();
    return NULL;
}

static VOID mgr_BeginIO(struct DeviceManagerInterface *Self, struct IORequest *ior)
{
    struct AXUnit *u = (struct AXUnit *)ior->io_Unit;
    (void)Self;
    ior->io_Message.mn_Node.ln_Type = NT_MESSAGE;
    ior->io_Flags &= ~IOF_QUICK;
    IExec->PutMsg(u->port, &ior->io_Message);
}

static BOOL remove_if_in(struct MinList *l, struct IORequest *ior)
{
    struct MinNode *n, *nx;
    FOR_LIST(l, n, nx)
        if (n == (struct MinNode *)ior)
        {
            IExec->Remove((struct Node *)n);
            return TRUE;
        }
    return FALSE;
}

static VOID mgr_AbortIO(struct DeviceManagerInterface *Self, struct IORequest *ior)
{
    struct AXUnit *u = (struct AXUnit *)ior->io_Unit;
    struct Opener *o = ((struct IOSana2Req *)ior)->ios2_BufferManagement;
    BOOL found;
    (void)Self;

    IExec->ObtainSemaphore(&u->lock);
    IExec->Disable();
    found = remove_if_in((struct MinList *)&u->port->mp_MsgList, ior);
    IExec->Enable();
    if (!found) found = remove_if_in(&o->read_list, ior) || remove_if_in(&o->orphan_list, ior) ||
                        remove_if_in(&o->event_list, ior) || remove_if_in(&u->pending_writes, ior);
    if (found) reply((struct IOSana2Req *)ior, IOERR_ABORTED, 0);
    IExec->ReleaseSemaphore(&u->lock);
}

static const APTR mgr_vectors[] = {
    (APTR)mgr_Obtain,
    (APTR)mgr_Release,
    NULL,
    NULL,
    (APTR)mgr_Open,
    (APTR)mgr_Close,
    (APTR)mgr_Expunge,
    NULL,
    (APTR)mgr_BeginIO,
    (APTR)mgr_AbortIO,
    (APTR)-1
};

static const struct TagItem mgr_tags[] = {
    { MIT_Name, (Tag)"__device" },
    { MIT_VectorTable, (Tag)mgr_vectors },
    { MIT_Version, 1 },
    { TAG_DONE, 0 }
};

static const uint32 dev_interfaces[] = { (uint32)mgr_tags, 0 };

static struct Library *dev_init(struct Library *lib, BPTR seglist, struct ExecIFace *iexec)
{
    struct AXBase *b = (struct AXBase *)lib;

    IExec = iexec;
    gbase = b;
    b->seglist = seglist;
    lib->lib_Node.ln_Type = NT_DEVICE;
    lib->lib_Node.ln_Pri = 0;
    lib->lib_Node.ln_Name = (STRPTR)DEVNAME;
    lib->lib_Flags = LIBF_SUMUSED | LIBF_CHANGED;
    lib->lib_Version = VERSION;
    lib->lib_Revision = REVISION;
    lib->lib_IdString = (STRPTR)VSTRING;
    IExec->InitSemaphore(&b->lock);

    if (!(gunit = IExec->AllocVec(sizeof(struct AXUnit), MEMF_PUBLIC | MEMF_CLEAR)))
        return NULL;
    IExec->InitSemaphore(&gunit->lock);
    new_list(&gunit->openers);
    new_list(&gunit->pending_writes);
    b->unit = gunit;
    return lib;
}

static const struct TagItem create_tags[] = {
    { CLT_DataSize, sizeof(struct AXBase) },
    { CLT_InitFunc, (Tag)dev_init },
    { CLT_Interfaces, (Tag)dev_interfaces },
    { TAG_DONE, 0 }
};

static const char __attribute__((used)) verstag[] = "$VER: " VSTRING;

const struct Resident __attribute__((used)) dev_resident = {
    RTC_MATCHWORD,
    (struct Resident *)&dev_resident,
    (APTR)(&dev_resident + 1),
    RTF_NATIVE | RTF_AUTOINIT,
    VERSION,
    NT_DEVICE,
    0,
    DEVNAME,
    VSTRING,
    (APTR)create_tags
};
