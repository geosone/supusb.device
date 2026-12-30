/*
 * pciusb.device - USB host controller driver of the SpeedUP PPC 1200 for the Neptune USB stack.
 *
 * Copyright (C) 2026 SpeedUP PPC 1200 project
 * Licence: AROS Public License 1.1 (LICENSE)
 *
 * The device is called pciusb.device, as the PCI USB driver of AROS is, so that set-ups written for that name
 * fit (user decision 2026-12-29); it shares nothing else with that driver. The repository keeps its name.
 *
 * Drives one OHCI function (PCI class 0C0310) that openpci.library has found, and speaks the classic host
 * controller interface (the V1 / V2 request of devices/usbhardware.h, described in Neptune's
 * docs/usbhardware.doc). Written for this project from that description and the OpenHCI register and
 * descriptor layout; no code of another driver is in here.
 *
 * How it works
 *  - One unit (0) = the first OHCI function. Opening it the first time finds the controller, takes the memory
 *    the controller works in and starts the driver task.
 *  - All transfers are done by the driver task. It is not interrupt driven: while something is under way it
 *    looks at the controller every 4 ms, otherwise every 40 ms (root hub changes). Simple and slow; enough
 *    for a keyboard and a mouse.
 *  - The controller's lists never change shape: a fixed set of endpoint descriptors hangs in the control,
 *    bulk and periodic lists (4 + 4 + 8), all skipped while unused. A transfer takes a free one, fills it and
 *    its transfer descriptors and lets it run. All data go through the slot's own pages (copied), so the
 *    caller's buffer may lie anywhere.
 *  - Requests to the same endpoint run one after the other, in the order they came.
 *  - The root hub is emulated: standard and hub class requests at its address, and its change endpoint.
 *
 * Not done: isochronous transfers, the real-time commands, suspend and resume of the bus, split transactions
 * (there is no high speed here), bandwidth accounting, the interval of interrupt endpoints (all are served
 * every frame), a terminating empty packet after OUT data that fill whole packets, more than 16 KiB data in
 * one control transfer, more than one controller, quick I/O, unloading.
 * Open for real hardware: processor caches against the controller's memory accesses, the interrupt line.
 *
 * Lives in the card ROM as a load file or in DEVS:. No global variables; -m68020-60.
 */
#include <stddef.h>
#include <exec/types.h>
#include <exec/execbase.h>
#include <exec/memory.h>
#include <exec/resident.h>
#include <exec/devices.h>
#include <exec/io.h>
#include <exec/errors.h>
#include <exec/tasks.h>
#include <exec/ports.h>
#include <devices/timer.h>
#include <utility/tagitem.h>
#include <dos/dos.h>
#include <devices/usbhardware.h>
#include <libraries/openpci.h>

#include <proto/exec.h>
#undef SysBase
#define SysBase (*(struct ExecBase **)4UL)

/* First code of the file (built with -fno-toplevel-reorder): started as a program, the device just returns. */
LONG pciusb_not_a_program(void)
{
    return -1;
}

#define REG(r, decl) register decl __asm(#r)

#define DEV_VERSION  1
#define DEV_REVISION 2

/* openpci.library: called through the base kept in the device, no global base */
#define OPCI(base, offset, type) ((type)((UBYTE *)(base)->openpci - (offset)))
typedef struct pci_dev *(*opci_class)(REG(d0, ULONG devclass), REG(a0, struct pci_dev *dev), REG(a6, struct Library *lib));
typedef ULONG (*opci_bus)(REG(a6, struct Library *lib));
typedef ULONG (*opci_read)(REG(d0, ULONG reg), REG(a0, struct pci_dev *dev), REG(a6, struct Library *lib));
typedef void (*opci_write)(REG(d0, ULONG reg), REG(d1, ULONG value), REG(a0, struct pci_dev *dev),
                           REG(a6, struct Library *lib));
typedef ULONG (*opci_master)(REG(a0, struct pci_dev *dev), REG(a6, struct Library *lib));
typedef ULONG (*opci_addint)(REG(a0, struct Interrupt *server), REG(a1, struct pci_dev *dev), REG(a6, struct Library *lib));
#define OPCI_BUS          30
#define OPCI_FIND_CLASS   96
#define OPCI_READ_WORD   114
#define OPCI_WRITE_WORD  132
#define OPCI_SET_MASTER  144
#define OPCI_ADD_INT     150

#define PCI_CLASS_OHCI 0x0C0310UL

/* controller registers */
#define HcRevision          0x00
#define HcControl           0x04
#define HcCommandStatus     0x08
#define HcInterruptStatus   0x0c
#define HcInterruptEnable   0x10
#define HcInterruptDisable  0x14
#define HcHCCA              0x18
#define HcControlHeadED     0x20
#define HcControlCurrentED  0x24
#define HcBulkHeadED        0x28
#define HcBulkCurrentED     0x2c
#define HcFmInterval        0x34
#define HcFmNumber          0x3c
#define HcPeriodicStart     0x40
#define HcRhDescriptorA     0x48
#define HcRhStatus          0x50
#define HcRhPortStatus      0x54

#define CTL_PLE          0x04UL
#define CTL_CLE          0x10UL
#define CTL_BLE          0x20UL
#define CTL_OPERATIONAL  0x80UL
#define CS_HCR           1UL
#define CS_CLF           2UL
#define CS_BLF           4UL

#define ED_SKIP      0x00004000UL
#define ED_LOWSPEED  0x00002000UL
#define TD_ROUND     0x00040000UL
#define TD_SETUP     0x00000000UL
#define TD_OUT       0x00080000UL
#define TD_IN        0x00100000UL
#define TD_NOINT     0x00e00000UL
#define TD_DATA0     0x02000000UL
#define TD_DATA1     0x03000000UL
#define TD_NEW       0xf0000000UL

#define CC_STALL      4
#define CC_NORESPONSE 5
#define CC_OVERRUN    8
#define CC_UNDERRUN   9
#define CC_UNTOUCHED  15

#define PAGE          4096UL
#define SLOTS         16
#define SLOT_TDS      7          /* six for a transfer and the one the queue ends at */
#define KIND_CONTROL  0
#define KIND_BULK     1
#define KIND_INT      2
#define MAX_PORTS     15
#define TICK_BUSY     4          /* ms */
#define TICK_IDLE     40

enum { FREE, ACTIVE, STOPPING, COOLING };

/* where a request is, kept in iouh_DriverPrivate1 */
#define AT_NOWHERE 0
#define AT_PORT    1
#define AT_PENDING 2
#define AT_ROOT    3
#define AT_SLOT    4

struct Slot {
    UBYTE kind, state, pages, tds;       /* tds: descriptors of the running pass */
    BYTE status_td;                      /* control: index of the status stage, -1 when it ran or there is none */
    BYTE error;                          /* while stopping: what to answer */
    UWORD ms;                            /* since the queue last moved */
    struct IOUsbHWReq *req;
    volatile ULONG *ed;                  /* four longs */
    volatile ULONG *td;                  /* SLOT_TDS * four longs, then 16 bytes for the setup packet */
    UBYTE *buf;
    ULONG done, pass_len, last_head;
    ULONG skip_frame;                    /* frame in which the skip bit was set */
};

struct SupUsb {
    struct Device dev;
    struct Library *openpci;
    struct pci_dev *pci;
    volatile ULONG *regs;
    BOOL swap;                           /* registers arrive byte-swapped */
    BOOL running;
    struct Task *task, *opener;
    struct MsgPort port;                 /* requests for the task */
    struct MsgPort timer_port;
    struct timerequest timer, pause;     /* the task's tick; its short waits */
    APTR memory;
    ULONG memory_size;
    volatile ULONG *hcca;
    struct Slot slot[SLOTS];
    struct List pending, root_int;
    UWORD root_address, ports;
    UWORD toggle_in[128], toggle_out[128];
    struct Interrupt irq;                /* the controller's interrupt, when the bus offers one */
    BOOL irq_on;
    ULONG irq_mask;                      /* the task's signal for it */
    ULONG td_noint;                      /* TD_NOINT while there is no interrupt, else 0 */
};

static const char dev_name[] = "pciusb.device";
static const char dev_id[] = "pciusb.device 1.2 (30.12.2026) SpeedUP PPC 1200 project\r\n";
static const char task_name[] = "pciusb.device";
static const char text_maker[] = "SpeedUP PPC 1200 project";
static const char text_product[] = "SpeedUP PPC 1200 USB (OHCI)";
static const char text_description[] = "OHCI host controller driver, polled";
static const char text_copyright[] = "Copyright (C) 2026 SpeedUP PPC 1200 project";

/* ---------------------------------------------------------------- small helpers */

static inline ULONG swap32(ULONG v)
{
    return __builtin_bswap32(v);
}
static inline UWORD swap16(UWORD v)
{
    return (UWORD)((v << 8) | (v >> 8));
}
static ULONG reg_read(struct SupUsb *u, ULONG reg)
{
    ULONG v = u->regs[reg / 4];
    return u->swap ? swap32(v) : v;
}
static void reg_write(struct SupUsb *u, ULONG reg, ULONG v)
{
    u->regs[reg / 4] = u->swap ? swap32(v) : v;
}
/* the controller's structures in memory are little endian */
#define MEM_GET(p)     swap32(*(p))
#define MEM_SET(p, v)  (*(p) = swap32(v))

static void copy_bytes(UBYTE *to, const UBYTE *from, ULONG n)
{
    while (n--)
        *to++ = *from++;
}

static void new_list(struct List *l)
{
    l->lh_Head = (struct Node *)&l->lh_Tail;
    l->lh_Tail = 0;
    l->lh_TailPred = (struct Node *)&l->lh_Head;
}

static void wait_ms(struct SupUsb *u, ULONG ms)
{
    /* a request of its own: the tick's request may be under way. Both answer to the same port, so the
     * port's signal is set again afterwards - the tick's answer may have come in meanwhile. */
    u->pause.tr_node.io_Command = TR_ADDREQUEST;
    u->pause.tr_time.tv_secs = ms / 1000;
    u->pause.tr_time.tv_micro = (ms % 1000) * 1000;
    DoIO(&u->pause.tr_node);
    SetSignal(1UL << u->timer_port.mp_SigBit, 1UL << u->timer_port.mp_SigBit);
}

static void finish(struct IOUsbHWReq *req, LONG error)
{
    req->iouh_Req.io_Error = error;
    req->iouh_DriverPrivate1 = (APTR)AT_NOWHERE;
    ReplyMsg(&req->iouh_Req.io_Message);
}

/* ---------------------------------------------------------------- root hub */

static const UBYTE hub_device_descriptor[18] = {
    18, 1, 0x10, 0x01, 9, 0, 0, 8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 1, 2, 0, 1
};
static const UBYTE hub_config_descriptor[25] = {
    9, 2, 25, 0, 1, 1, 0, 0x40, 0,
    9, 4, 0, 0, 1, 9, 0, 0, 0,
    7, 5, 0x81, 3, 1, 0, 255
};

static ULONG string_descriptor(UBYTE *to, const char *text)
{
    ULONG n = 0;

    while (text[n]) {
        to[2 + 2 * n] = text[n];
        to[3 + 2 * n] = 0;
        n++;
    }
    to[0] = 2 + 2 * n;
    to[1] = 3;
    return to[0];
}

/* a control request to the root hub: answered at once; -> error code */
static LONG root_control(struct SupUsb *u, struct IOUsbHWReq *req)
{
    const struct UsbSetupData *s = &req->iouh_SetupData;
    UWORD value = swap16(s->wValue), index = swap16(s->wIndex), length = swap16(s->wLength);
    UBYTE answer[80];
    ULONG n = 0, port_reg = HcRhPortStatus + 4 * (index - 1), v;
    BOOL port_ok = index >= 1 && index <= u->ports;

    if (length > req->iouh_Length)
        length = req->iouh_Length;
    switch ((s->bmRequestType << 8) | s->bRequest) {
    case 0x0005:                                           /* SetAddress */
        u->root_address = value & 0x7f;
        break;
    case 0x0009: case 0x0001: case 0x0003:                 /* SetConfiguration, device features */
    case 0x2001: case 0x2003:                              /* hub features */
        break;
    case 0x8008:                                           /* GetConfiguration */
        answer[0] = 1; n = 1;
        break;
    case 0x8000:                                           /* GetStatus: self powered */
        answer[0] = 1; answer[1] = 0; n = 2;
        break;
    case 0x8100: case 0x8200:
        answer[0] = answer[1] = 0; n = 2;
        break;
    case 0x8006:                                           /* GetDescriptor */
        switch (value >> 8) {
        case 1: copy_bytes(answer, hub_device_descriptor, n = 18); break;
        case 2: copy_bytes(answer, hub_config_descriptor, n = 25); break;
        case 3:
            if ((value & 0xff) == 0) {
                answer[0] = 4; answer[1] = 3; answer[2] = 0x09; answer[3] = 0x04; n = 4;
            } else if ((value & 0xff) == 1)
                n = string_descriptor(answer, "SpeedUP PPC 1200");
            else if ((value & 0xff) == 2)
                n = string_descriptor(answer, "OHCI root hub");
            else
                return UHIOERR_STALL;
            break;
        default: return UHIOERR_STALL;
        }
        break;
    case 0xa006:                                           /* GetHubDescriptor */
        v = reg_read(u, HcRhDescriptorA);
        answer[0] = 9; answer[1] = 0x29; answer[2] = u->ports;
        answer[3] = ((v & 0x0200) ? 0x02 : (v & 0x0100) ? 0x01 : 0x00) | ((v & 0x1000) ? 0x10 : (v & 0x0800) ? 0x08 : 0x00);
        answer[4] = 0; answer[5] = v >> 24; answer[6] = 0; answer[7] = 0; answer[8] = 0xff;
        n = 9;
        break;
    case 0xa000:                                           /* GetHubStatus */
        answer[0] = answer[1] = answer[2] = answer[3] = 0; n = 4;
        break;
    case 0xa300:                                           /* GetPortStatus: the register has the hub's layout */
        if (!port_ok)
            return UHIOERR_STALL;
        v = reg_read(u, port_reg);
        answer[0] = v; answer[1] = v >> 8; answer[2] = v >> 16; answer[3] = v >> 24; n = 4;
        break;
    case 0x2303:                                           /* SetPortFeature */
        if (!port_ok)
            return UHIOERR_STALL;
        switch (value) {
        case 1: reg_write(u, port_reg, 0x002); break;      /* enable */
        case 2: reg_write(u, port_reg, 0x004); break;      /* suspend */
        case 4: reg_write(u, port_reg, 0x010); break;      /* reset */
        case 8: reg_write(u, port_reg, 0x100); break;      /* power */
        default: return UHIOERR_STALL;
        }
        break;
    case 0x2301:                                           /* ClearPortFeature */
        if (!port_ok)
            return UHIOERR_STALL;
        switch (value) {
        case 1: reg_write(u, port_reg, 0x001); break;      /* enable */
        case 2: reg_write(u, port_reg, 0x008); break;      /* suspend */
        case 8: reg_write(u, port_reg, 0x200); break;      /* power */
        case 16: case 17: case 18: case 19: case 20:       /* the change bits */
            reg_write(u, port_reg, 1UL << value);
            break;
        default: return UHIOERR_STALL;
        }
        break;
    default:
        return UHIOERR_STALL;
    }
    if (n > length)
        n = length;
    if (n && req->iouh_Data)
        copy_bytes(req->iouh_Data, answer, n);
    req->iouh_Actual = n;
    return 0;
}

/* answers waiting requests to the root hub's change endpoint when a port has something to tell */
static void root_changes(struct SupUsb *u)
{
    struct IOUsbHWReq *req;
    ULONG map = 0, n;

    if (u->root_int.lh_Head->ln_Succ == 0)
        return;
    for (n = 0; n < u->ports; n++)
        if (reg_read(u, HcRhPortStatus + 4 * n) & 0x001f0000UL)
            map |= 2UL << n;
    if (!map)
        return;
    Forbid();
    req = (struct IOUsbHWReq *)RemHead(&u->root_int);
    Permit();
    if (req) {
        UBYTE *d = req->iouh_Data;
        if (req->iouh_Length >= 1)
            d[0] = map;
        if (req->iouh_Length >= 2)
            d[1] = map >> 8;
        req->iouh_Actual = req->iouh_Length >= 2 ? 2 : req->iouh_Length;
        finish(req, 0);
    }
}

/* ---------------------------------------------------------------- transfers */

static ULONG request_key(const struct IOUsbHWReq *req)
{
    ULONG key = ((ULONG)req->iouh_DevAddr << 8) | (req->iouh_Endpoint << 1);

    if (req->iouh_Req.io_Command != UHCMD_CONTROLXFER && req->iouh_Dir == UHDIR_IN)
        key |= 1;
    return key | ((ULONG)req->iouh_Req.io_Command << 16);
}

static void slot_kick(struct SupUsb *u, struct Slot *s)
{
    if (s->kind == KIND_CONTROL)
        reg_write(u, HcCommandStatus, CS_CLF);
    else if (s->kind == KIND_BULK)
        reg_write(u, HcCommandStatus, CS_BLF);
}

/* fills the slot's descriptors for the next part of its request and lets it run */
static void slot_pass(struct SupUsb *u, struct Slot *s)
{
    struct IOUsbHWReq *req = s->req;
    BOOL control = s->kind == KIND_CONTROL, in;
    ULONG left = req->iouh_Length - s->done, n = 0, at = 0, flags, toggle = 0, info;
    volatile ULONG *td = s->td;
    ULONG tail = (ULONG)(td + 4 * (SLOT_TDS - 1));

    if (control) {
        const struct UsbSetupData *sd = &req->iouh_SetupData;
        UBYTE *setup = (UBYTE *)(td + 4 * SLOT_TDS);

        in = (sd->bmRequestType & 0x80) != 0;
        copy_bytes(setup, (const UBYTE *)sd, 8);
        MEM_SET(td + 0, TD_NEW | TD_SETUP | u->td_noint | TD_DATA0);
        MEM_SET(td + 1, (ULONG)setup);
        MEM_SET(td + 3, (ULONG)setup + 7);
        n = 1;
    } else {
        in = req->iouh_Dir == UHDIR_IN;
        toggle = ((in ? u->toggle_in : u->toggle_out)[req->iouh_DevAddr & 127] >> (req->iouh_Endpoint & 15)) & 1;
    }
    if (left > s->pages * PAGE)
        left = s->pages * PAGE;
    s->pass_len = left;
    if (!in && left)
        copy_bytes(s->buf, (UBYTE *)req->iouh_Data + s->done, left);
    flags = TD_NEW | u->td_noint | (in ? TD_IN : TD_OUT);
    while (at < left || (!control && n == 0)) {
        ULONG part = left - at > PAGE ? PAGE : left - at;
        volatile ULONG *t = td + 4 * n;

        MEM_SET(t + 0, flags | (control && at == 0 ? TD_DATA1 : 0) | (in && at + part == left ? TD_ROUND : 0));
        MEM_SET(t + 1, part ? (ULONG)s->buf + at : 0);
        MEM_SET(t + 3, part ? (ULONG)s->buf + at + part - 1 : 0);
        at += part;
        n++;
        if (!part)
            break;
    }
    s->status_td = -1;
    if (control) {
        volatile ULONG *t = td + 4 * n;

        MEM_SET(t + 0, TD_NEW | u->td_noint | TD_DATA1 | (in && left ? TD_OUT : TD_IN));
        MEM_SET(t + 1, 0);
        MEM_SET(t + 3, 0);
        s->status_td = n++;
    }
    s->tds = n;
    for (at = 0; at < n; at++)
        MEM_SET(td + 4 * at + 2, at + 1 < n ? (ULONG)(td + 4 * (at + 1)) : tail);
    MEM_SET(td + 4 * (SLOT_TDS - 1) + 0, 0);
    MEM_SET(td + 4 * (SLOT_TDS - 1) + 2, 0);

    info = (req->iouh_DevAddr & 127) | ((ULONG)(req->iouh_Endpoint & 15) << 7) |
           ((ULONG)(req->iouh_MaxPktSize & 0x7ff) << 16) | ((req->iouh_Flags & UHFF_LOWSPEED) ? ED_LOWSPEED : 0) |
           (control ? 0 : in ? 0x1000 : 0x0800);
    MEM_SET(s->ed + 0, info | ED_SKIP);
    MEM_SET(s->ed + 1, tail);
    MEM_SET(s->ed + 2, (ULONG)td | (toggle << 1));
    s->last_head = (ULONG)td;
    s->ms = 0;
    MEM_SET(s->ed + 0, info);
    slot_kick(u, s);
}

/* what the descriptors of the running pass moved; -> completion code of the first that failed (0: none) */
static ULONG slot_result(struct Slot *s, ULONG *moved)
{
    ULONG n, total = 0, first = s->kind == KIND_CONTROL ? 1 : 0, at = 0;
    ULONG last = s->kind == KIND_CONTROL ? (ULONG)s->tds - 1 : s->tds;
    ULONG cc = 0;

    for (n = 0; n < s->tds; n++) {
        volatile ULONG *t = s->td + 4 * n;
        ULONG c = MEM_GET(t + 0) >> 28;

        if (c == CC_UNTOUCHED || c == CC_UNTOUCHED - 1)
            break;                                   /* did not run */
        if (n >= first && n < last) {
            ULONG part = s->pass_len - at > PAGE ? PAGE : s->pass_len - at;
            ULONG cbp = MEM_GET(t + 1);

            total += cbp ? cbp - ((ULONG)s->buf + at) : part;
            at += part;
        }
        if (c) {
            cc = c;
            break;
        }
    }
    *moved = total;
    return cc;
}

static LONG error_of(ULONG cc)
{
    switch (cc) {
    case 0: return 0;
    case CC_STALL: return UHIOERR_STALL;
    case CC_NORESPONSE: return UHIOERR_TIMEOUT;
    case CC_OVERRUN: return UHIOERR_OVERFLOW;
    case CC_UNDERRUN: return UHIOERR_RUNTPACKET;
    case 1: case 2: case 3: case 6: case 7: return UHIOERR_CRCERROR;
    default: return UHIOERR_HOSTERROR;
    }
}

/* hands the request of a slot back and lets the slot rest for a tick */
static void slot_end(struct SupUsb *u, struct Slot *s, LONG error, ULONG moved)
{
    struct IOUsbHWReq *req = s->req;
    BOOL in = s->kind == KIND_CONTROL ? (req->iouh_SetupData.bmRequestType & 0x80) != 0 : req->iouh_Dir == UHDIR_IN;

    MEM_SET(s->ed + 0, MEM_GET(s->ed + 0) | ED_SKIP);
    if (moved > s->pass_len)
        moved = s->pass_len;
    if (in && moved)
        copy_bytes((UBYTE *)req->iouh_Data + s->done, s->buf, moved);
    s->done += moved;
    req->iouh_Actual = s->done;
    if (s->kind != KIND_CONTROL) {
        UWORD *t = &(in ? u->toggle_in : u->toggle_out)[req->iouh_DevAddr & 127];
        UWORD bit = 1 << (req->iouh_Endpoint & 15);

        *t = (MEM_GET(s->ed + 2) & 2) ? *t | bit : *t & ~bit;
    } else if (!error) {
        const struct UsbSetupData *sd = &req->iouh_SetupData;

        if (sd->bmRequestType == 0x00 && sd->bRequest == 5) {
            /* SetAddress: the device starts again with all toggles at 0 */
            UWORD a = swap16(sd->wValue) & 127;
            u->toggle_in[a] = u->toggle_out[a] = 0;
        } else if (sd->bmRequestType == 0x02 && sd->bRequest == 1 && sd->wValue == 0) {
            /* ClearFeature(endpoint halt) */
            UWORD e = swap16(sd->wIndex), bit = 1 << (e & 15);
            if (e & 0x80)
                u->toggle_in[req->iouh_DevAddr & 127] &= ~bit;
            else
                u->toggle_out[req->iouh_DevAddr & 127] &= ~bit;
        }
    }
    if (!error && in && s->done < req->iouh_Length && !(req->iouh_Flags & UHFF_ALLOWRUNTPKTS))
        error = UHIOERR_RUNTPACKET;
    s->req = 0;
    s->skip_frame = reg_read(u, HcFmNumber) & 0xffff;
    s->state = COOLING;
    finish(req, error);
}

static void slot_poll(struct SupUsb *u, struct Slot *s, ULONG tick)
{
    struct IOUsbHWReq *req = s->req;
    ULONG head, tail, moved, cc;

    /* the controller looks at the skip bit when it comes to the descriptor: only in a later frame it has
     * left it for sure (two on, as the bit may have been set while the frame's lists were under way) */
    if ((s->state == COOLING || s->state == STOPPING) &&
        (((reg_read(u, HcFmNumber) & 0xffff) - s->skip_frame) & 0xffff) < 2)
        return;
    if (s->state == COOLING) {
        s->state = FREE;
        return;
    }
    if (s->state == STOPPING) {
        /* the skip bit was set a tick ago: the controller has left the queue */
        slot_result(s, &moved);
        slot_end(u, s, s->error, moved);
        return;
    }
    if (s->state != ACTIVE)
        return;
    head = MEM_GET(s->ed + 2);
    tail = MEM_GET(s->ed + 1) & ~15UL;
    if ((head & ~15UL) != tail && !(head & 1)) {
        /* still under way */
        if ((head & ~15UL) != s->last_head) {
            s->last_head = head & ~15UL;
            s->ms = 0;
        } else if (s->ms < 60000)
            s->ms += tick;
        if (req->iouh_DriverPrivate2) {
            s->error = IOERR_ABORTED;
        } else if ((req->iouh_Flags & UHFF_NAKTIMEOUT) && s->ms > req->iouh_NakTimeout) {
            s->error = UHIOERR_NAKTIMEOUT;
        } else
            return;
        MEM_SET(s->ed + 0, MEM_GET(s->ed + 0) | ED_SKIP);
        s->skip_frame = reg_read(u, HcFmNumber) & 0xffff;
        s->state = STOPPING;
        return;
    }
    cc = slot_result(s, &moved);
    if (cc == CC_UNDERRUN) {
        /* fewer data than asked for: not an error by itself; a control transfer still has its status stage */
        cc = 0;
        if (s->kind == KIND_CONTROL && s->status_td >= 0) {
            ULONG st = (ULONG)(s->td + 4 * s->status_td);
            ULONG c = MEM_GET(s->td + 4 * s->status_td) >> 28;

            if (c >= CC_UNTOUCHED - 1) {
                /* take the data now, then let the status stage run alone */
                if (moved > s->pass_len)
                    moved = s->pass_len;
                copy_bytes((UBYTE *)req->iouh_Data + s->done, s->buf, moved);
                s->done += moved;
                s->pass_len = 0;
                MEM_SET(s->td + 0, TD_NEW);          /* nothing of this pass counts any more */
                s->tds = 0;
                s->status_td = -1;
                MEM_SET(s->ed + 2, st);
                s->last_head = st;
                s->ms = 0;
                slot_kick(u, s);
                return;
            }
        }
    }
    if (!cc && s->kind != KIND_CONTROL && moved == s->pass_len && s->done + moved < req->iouh_Length) {
        /* the next part of a long transfer */
        BOOL in = req->iouh_Dir == UHDIR_IN;
        UWORD *t = &(in ? u->toggle_in : u->toggle_out)[req->iouh_DevAddr & 127];
        UWORD bit = 1 << (req->iouh_Endpoint & 15);

        if (in)
            copy_bytes((UBYTE *)req->iouh_Data + s->done, s->buf, moved);
        s->done += moved;
        *t = (head & 2) ? *t | bit : *t & ~bit;
        slot_pass(u, s);
        return;
    }
    slot_end(u, s, error_of(cc), moved);
}

/* starts waiting requests whose endpoint is free, oldest first */
static void start_pending(struct SupUsb *u)
{
    struct IOUsbHWReq *req, *next;
    ULONG held[SLOTS + 8], nheld = 0, n;

    for (n = 0; n < SLOTS; n++)
        if (u->slot[n].req && nheld < SLOTS)
            held[nheld++] = request_key(u->slot[n].req);
    for (req = (struct IOUsbHWReq *)u->pending.lh_Head; (next = (struct IOUsbHWReq *)req->iouh_Req.io_Message.mn_Node.ln_Succ); req = next) {
        ULONG key = request_key(req);
        UBYTE kind = req->iouh_Req.io_Command == UHCMD_CONTROLXFER ? KIND_CONTROL :
                     req->iouh_Req.io_Command == UHCMD_BULKXFER ? KIND_BULK : KIND_INT;
        struct Slot *s = 0;

        for (n = 0; n < nheld; n++)
            if (held[n] == key)
                break;
        if (n < nheld)
            continue;
        if (req->iouh_DriverPrivate2) {
            Forbid();
            Remove(&req->iouh_Req.io_Message.mn_Node);
            Permit();
            finish(req, IOERR_ABORTED);
            continue;
        }
        for (n = 0; n < SLOTS; n++)
            if (u->slot[n].kind == kind && u->slot[n].state == FREE) {
                s = &u->slot[n];
                break;
            }
        if (nheld < SLOTS + 8)
            held[nheld++] = key;           /* started or not: later requests to it stay behind this one */
        if (!s)
            continue;
        Forbid();
        Remove(&req->iouh_Req.io_Message.mn_Node);
        Permit();
        req->iouh_DriverPrivate1 = (APTR)AT_SLOT;
        s->req = req;
        s->state = ACTIVE;
        s->done = 0;
        slot_pass(u, s);
    }
}

/* ---------------------------------------------------------------- controller */

static void fail_all(struct SupUsb *u, LONG error)
{
    struct IOUsbHWReq *req;
    ULONG n;

    for (n = 0; n < SLOTS; n++) {
        struct Slot *s = &u->slot[n];

        MEM_SET(s->ed + 0, ED_SKIP);
        if (s->req) {
            req = s->req;
            s->req = 0;
            req->iouh_Actual = s->done;
            finish(req, error);
        }
        s->state = FREE;
    }
    for (;;) {
        Forbid();
        req = (struct IOUsbHWReq *)RemHead(&u->pending);
        if (!req)
            req = (struct IOUsbHWReq *)RemHead(&u->root_int);
        Permit();
        if (!req)
            break;
        finish(req, error);
    }
}

/* resets the controller and the bus and brings both into operation */
static void controller_start(struct SupUsb *u)
{
    ULONG n, first[3] = { 0, 0, 0 };

    fail_all(u, UHIOERR_USBOFFLINE);
    reg_write(u, HcInterruptDisable, 0xffffffffUL);
    reg_write(u, HcCommandStatus, CS_HCR);
    for (n = 0; n < 20 && (reg_read(u, HcCommandStatus) & CS_HCR); n++)
        wait_ms(u, 1);
    reg_write(u, HcControl, 0);                       /* bus reset */
    wait_ms(u, 50);

    /* the fixed lists: every kind's descriptors in a row, all skipped */
    for (n = 0; n < SLOTS; n++) {
        struct Slot *s = &u->slot[n];
        ULONG next = 0, m;

        for (m = n + 1; m < SLOTS; m++)
            if (u->slot[m].kind == s->kind) {
                next = (ULONG)u->slot[m].ed;
                break;
            }
        MEM_SET(s->ed + 0, ED_SKIP);
        MEM_SET(s->ed + 1, 0);
        MEM_SET(s->ed + 2, 0);
        MEM_SET(s->ed + 3, next);
        if (!first[s->kind])
            first[s->kind] = (ULONG)s->ed;
    }
    for (n = 0; n < 64; n++)
        MEM_SET(u->hcca + n, n < 32 ? first[KIND_INT] : 0);
    for (n = 0; n < 128; n++)
        u->toggle_in[n] = u->toggle_out[n] = 0;
    u->root_address = 0;

    reg_write(u, HcHCCA, (ULONG)u->hcca);
    reg_write(u, HcControlHeadED, first[KIND_CONTROL]);
    reg_write(u, HcControlCurrentED, 0);
    reg_write(u, HcBulkHeadED, first[KIND_BULK]);
    reg_write(u, HcBulkCurrentED, 0);
    reg_write(u, HcFmInterval, 0xa7782edfUL);
    reg_write(u, HcPeriodicStart, 0x2a2f);
    reg_write(u, HcControl, CTL_OPERATIONAL | CTL_PLE | CTL_CLE | CTL_BLE | 3);
    reg_write(u, HcRhStatus, 0x00010000UL);           /* power to all ports */
    u->ports = reg_read(u, HcRhDescriptorA) & 0xff;
    if (u->ports > MAX_PORTS)
        u->ports = MAX_PORTS;
    wait_ms(u, 20);
    u->running = TRUE;
    if (u->irq_on)                                    /* done queue and root hub changes wake the task */
        reg_write(u, HcInterruptEnable, 0x80000042UL);
}

static void task_request(struct SupUsb *u, struct IOUsbHWReq *req)
{
    if (req->iouh_DriverPrivate2) {
        /* aborted while it waited in the port */
        finish(req, IOERR_ABORTED);
        return;
    }
    switch (req->iouh_Req.io_Command) {
    case UHCMD_USBRESET:
        controller_start(u);
        req->iouh_State = UHSF_OPERATIONAL;
        finish(req, 0);
        break;
    case CMD_FLUSH:
        fail_all(u, IOERR_ABORTED);
        finish(req, 0);
        break;
    case UHCMD_INTXFER:
        if (req->iouh_DevAddr == u->root_address) {
            if (req->iouh_Endpoint != 1) {
                finish(req, UHIOERR_BADPARAMS);
                break;
            }
            req->iouh_DriverPrivate1 = (APTR)AT_ROOT;
            Forbid();
            AddTail(&u->root_int, &req->iouh_Req.io_Message.mn_Node);
            Permit();
            break;
        }
        /* fall through */
    case UHCMD_CONTROLXFER:
    case UHCMD_BULKXFER:
        if (!u->running) {
            finish(req, UHIOERR_USBOFFLINE);
            break;
        }
        if (req->iouh_Req.io_Command == UHCMD_CONTROLXFER) {
            if (req->iouh_DevAddr == u->root_address) {
                finish(req, root_control(u, req));
                break;
            }
            if (req->iouh_Length > 4 * PAGE) {
                finish(req, UHIOERR_PKTTOOLARGE);
                break;
            }
        } else if (req->iouh_Req.io_Command == UHCMD_INTXFER && req->iouh_Length > PAGE) {
            finish(req, UHIOERR_PKTTOOLARGE);
            break;
        }
        req->iouh_Actual = 0;
        req->iouh_DriverPrivate1 = (APTR)AT_PENDING;
        Forbid();
        AddTail(&u->pending, &req->iouh_Req.io_Message.mn_Node);
        Permit();
        break;
    default:
        finish(req, IOERR_NOCMD);
    }
}

/* Interrupt server on the PCI interrupt chain: when the controller asks, its master enable is switched off
 * (so the line goes quiet) and the task is woken; the task acknowledges and switches it on again. */
static ULONG irq_server(REG(a1, struct SupUsb *u))
{
    if (u->running && (reg_read(u, HcInterruptStatus) & reg_read(u, HcInterruptEnable) & 0x7fffffffUL)) {
        reg_write(u, HcInterruptDisable, 0x80000000UL);
        Signal(u->task, u->irq_mask);
    }
    return 0;                                         /* the chain goes on: other functions share the line */
}

static void driver_task(void)
{
    struct SupUsb *u = (struct SupUsb *)FindTask(0)->tc_UserData;
    ULONG port_bit, timer_bit, tick = TICK_IDLE, sent = 0, elapsed, n;
    BOOL ok = FALSE, timer_out = FALSE;

    u->port.mp_SigBit = AllocSignal(-1);
    u->port.mp_SigTask = FindTask(0);
    u->port.mp_Flags = PA_SIGNAL;
    u->timer_port.mp_SigBit = AllocSignal(-1);
    u->timer_port.mp_SigTask = FindTask(0);
    u->timer_port.mp_Flags = PA_SIGNAL;
    u->timer.tr_node.io_Message.mn_ReplyPort = &u->timer_port;
    u->timer.tr_node.io_Message.mn_Length = sizeof u->timer;
    if (!OpenDevice((STRPTR)"timer.device", UNIT_MICROHZ, &u->timer.tr_node, 0)) {
        u->pause = u->timer;
        ok = TRUE;
    }
    u->running = FALSE;
    u->task = ok ? FindTask(0) : 0;
    Signal(u->opener, SIGF_SINGLE);
    if (!ok) {
        Wait(0);
    }
    port_bit = 1UL << u->port.mp_SigBit;
    timer_bit = 1UL << u->timer_port.mp_SigBit;

    /* the controller's interrupt, if the PCI library hands one out; without it the ticks below do all the work */
    u->td_noint = TD_NOINT;
    n = AllocSignal(-1);
    if (n != (ULONG)-1) {
        u->irq_mask = 1UL << n;
        reg_write(u, HcInterruptDisable, 0xffffffffUL);
        u->irq.is_Node.ln_Type = NT_INTERRUPT;
        u->irq.is_Node.ln_Name = (char *)dev_name;
        u->irq.is_Data = u;
        u->irq.is_Code = (void (*)())irq_server;
        if (OPCI(u, OPCI_ADD_INT, opci_addint)(&u->irq, u->pci, u->openpci)) {
            u->irq_on = TRUE;
            u->td_noint = 0;
        }
    }

    for (;;) {
        struct IOUsbHWReq *req;
        BOOL busy = FALSE;

        /* the tick keeps running across wake-ups by requests and interrupts, so that the times counted
         * from it stay true */
        if (!timer_out) {
            u->timer.tr_node.io_Command = TR_ADDREQUEST;
            u->timer.tr_time.tv_secs = 0;
            u->timer.tr_time.tv_micro = tick * 1000;
            SendIO(&u->timer.tr_node);
            timer_out = TRUE;
            sent = tick;
        }
        Wait(port_bit | timer_bit | u->irq_mask);
        elapsed = 0;
        if (CheckIO(&u->timer.tr_node)) {
            WaitIO(&u->timer.tr_node);
            SetSignal(0, timer_bit);
            timer_out = FALSE;
            elapsed = sent;
        }

        while ((req = (struct IOUsbHWReq *)GetMsg(&u->port)))
            task_request(u, req);
        if (u->running) {
            reg_write(u, HcInterruptStatus, 0x7fffffffUL);     /* lets the controller hand over its done queue */
            for (n = 0; n < SLOTS; n++)
                slot_poll(u, &u->slot[n], elapsed);
            start_pending(u);
            root_changes(u);
            if (u->irq_on)
                reg_write(u, HcInterruptEnable, 0x80000000UL);
        }
        for (n = 0; n < SLOTS; n++)
            if (u->slot[n].state != FREE)
                busy = TRUE;
        if (u->pending.lh_Head->ln_Succ)
            busy = TRUE;
        tick = busy ? TICK_BUSY : TICK_IDLE;
    }
}

/* finds the controller, takes its memory, starts the task; -> success */
static BOOL bring_up(struct SupUsb *u)
{
    struct pci_dev *dev = 0;
    struct Task *task;
    UBYTE *m;
    ULONG n, v, bus, pages = 0;
    UBYTE *p;

    if (!u->openpci)
        u->openpci = OpenLibrary((STRPTR)"openpci.library", 2);
    if (!u->openpci)
        return FALSE;
    bus = OPCI(u, OPCI_BUS, opci_bus)(u->openpci);
    while ((dev = OPCI(u, OPCI_FIND_CLASS, opci_class)(PCI_CLASS_OHCI, dev, u->openpci))) {
        ULONG base = dev->base_address[0] & ~15UL;

        if (!base || base == 0xfffffff0UL)
            continue;
        OPCI(u, OPCI_WRITE_WORD, opci_write)(4, OPCI(u, OPCI_READ_WORD, opci_read)(4, dev, u->openpci) | 2, dev, u->openpci);
        if (!OPCI(u, OPCI_SET_MASTER, opci_master)(dev, u->openpci))
            continue;
        v = *(volatile ULONG *)base;                  /* revision register: 0x10 in the lowest byte */
        if ((v & 0xff) == 0x10)
            u->swap = FALSE;
        else if ((v >> 24) == 0x10)
            u->swap = TRUE;
        else
            continue;
        u->regs = (volatile ULONG *)base;
        u->pci = dev;
        break;
    }
    if (!u->pci)
        return FALSE;

    /* memory the controller reaches: one page for its own structures, then the slots' pages */
    for (n = 0; n < SLOTS; n++) {
        u->slot[n].kind = n < 4 ? KIND_CONTROL : n < 8 ? KIND_BULK : KIND_INT;
        u->slot[n].pages = n < 8 ? 4 : 1;
        pages += u->slot[n].pages;
    }
    u->memory_size = (pages + 2) * PAGE;
    u->memory = AllocMem(u->memory_size, MEMF_PUBLIC | MEMF_FAST | MEMF_CLEAR);
    if (!u->memory)
        return FALSE;
    /* on a bridge of the G-REX kind the controller reaches the card's memory only */
    if ((bus & (GrexA1200Bus | GrexA4000Bus)) &&
        ((ULONG)u->memory < 0x40000000UL || (ULONG)u->memory + u->memory_size > 0xC0000000UL)) {
        FreeMem(u->memory, u->memory_size);
        u->memory = 0;
        return FALSE;
    }
    m = (UBYTE *)(((ULONG)u->memory + PAGE - 1) & ~(PAGE - 1));
    u->hcca = (volatile ULONG *)m;                    /* 256 bytes */
    p = m + PAGE;
    for (n = 0; n < SLOTS; n++) {
        u->slot[n].ed = (volatile ULONG *)(m + 256 + 16 * n);
        u->slot[n].td = (volatile ULONG *)(m + 512 + 16 * (SLOT_TDS + 1) * n);
        u->slot[n].buf = p;
        p += u->slot[n].pages * PAGE;
    }
    new_list(&u->pending);
    new_list(&u->root_int);
    new_list(&u->port.mp_MsgList);
    new_list(&u->timer_port.mp_MsgList);
    u->port.mp_Node.ln_Type = NT_MSGPORT;
    u->port.mp_Flags = PA_IGNORE;
    u->timer_port.mp_Node.ln_Type = NT_MSGPORT;
    u->timer_port.mp_Flags = PA_IGNORE;

    task = AllocMem(sizeof *task + 8192, MEMF_PUBLIC | MEMF_CLEAR);
    if (!task)
        return FALSE;
    task->tc_Node.ln_Type = NT_TASK;
    task->tc_Node.ln_Pri = 15;
    task->tc_Node.ln_Name = (char *)task_name;
    task->tc_SPLower = task + 1;
    task->tc_SPUpper = (UBYTE *)(task + 1) + 8192;
    task->tc_SPReg = task->tc_SPUpper;
    task->tc_UserData = u;
    u->opener = FindTask(0);
    SetSignal(0, SIGF_SINGLE);
    AddTask(task, (APTR)driver_task, 0);
    Wait(SIGF_SINGLE);
    return u->task != 0;
}

/* ---------------------------------------------------------------- device interface */

static void store_tag(const struct TagItem *tags, ULONG tag, ULONG value, ULONG *count)
{
    for (; tags && tags->ti_Tag != TAG_DONE; tags++) {
        if (tags->ti_Tag == TAG_MORE) {
            tags = (const struct TagItem *)tags->ti_Data - 1;
            continue;
        }
        if (tags->ti_Tag == tag) {
            *(ULONG *)tags->ti_Data = value;
            (*count)++;
            return;
        }
    }
}

static void D_BeginIO(REG(a1, struct IOUsbHWReq *req), REG(a6, struct SupUsb *u))
{
    ULONG count = 0;

    req->iouh_Req.io_Message.mn_Node.ln_Type = NT_MESSAGE;
    req->iouh_Req.io_Error = 0;
    if (req->iouh_Req.io_Command == UHCMD_QUERYDEVICE) {
        const struct TagItem *tags = req->iouh_Data;

        store_tag(tags, UHA_State, u->running ? UHSF_OPERATIONAL : UHSF_RESET, &count);
        store_tag(tags, UHA_Manufacturer, (ULONG)text_maker, &count);
        store_tag(tags, UHA_ProductName, (ULONG)text_product, &count);
        store_tag(tags, UHA_Description, (ULONG)text_description, &count);
        store_tag(tags, UHA_Copyright, (ULONG)text_copyright, &count);
        store_tag(tags, UHA_Version, DEV_VERSION, &count);
        store_tag(tags, UHA_Revision, DEV_REVISION, &count);
        store_tag(tags, UHA_DriverVersion, 0x220, &count);
        store_tag(tags, UHA_Capabilities, 0, &count);
        req->iouh_Actual = count;
        if (!(req->iouh_Req.io_Flags & IOF_QUICK))
            ReplyMsg(&req->iouh_Req.io_Message);
        return;
    }
    /* everything else is the task's work */
    req->iouh_Req.io_Flags &= ~IOF_QUICK;
    req->iouh_DriverPrivate1 = (APTR)AT_PORT;
    req->iouh_DriverPrivate2 = 0;
    PutMsg(&u->port, &req->iouh_Req.io_Message);
}

static LONG D_AbortIO(REG(a1, struct IOUsbHWReq *req), REG(a6, struct SupUsb *u))
{
    /* the task takes the request out at its next look; a request that is done already is left alone */
    Forbid();
    if (req->iouh_DriverPrivate1 != (APTR)AT_NOWHERE)
        req->iouh_DriverPrivate2 = (APTR)1;
    if (req->iouh_DriverPrivate1 == (APTR)AT_ROOT) {
        Remove(&req->iouh_Req.io_Message.mn_Node);
        Permit();
        finish(req, IOERR_ABORTED);
        return 0;
    }
    Permit();
    if (u->task)
        Signal(u->task, 1UL << u->port.mp_SigBit);
    return 0;
}

static struct Device *D_Open(REG(a1, struct IORequest *io), REG(d0, ULONG unit), REG(d1, ULONG flags),
                             REG(a6, struct SupUsb *u))
{
    io->io_Error = IOERR_OPENFAIL;
    if (unit != 0)
        return 0;
    u->dev.dd_Library.lib_OpenCnt++;                  /* keeps an expunge away while this waits */
    if (!u->task && !bring_up(u)) {
        u->dev.dd_Library.lib_OpenCnt--;
        return 0;
    }
    u->dev.dd_Library.lib_Flags &= ~LIBF_DELEXP;
    io->io_Device = &u->dev;
    io->io_Unit = (struct Unit *)u;
    io->io_Error = 0;
    io->io_Message.mn_Node.ln_Type = NT_REPLYMSG;
    return &u->dev;
}

static BPTR D_Close(REG(a1, struct IORequest *io), REG(a6, struct SupUsb *u))
{
    io->io_Device = (struct Device *)-1;
    io->io_Unit = (struct Unit *)-1;
    if (u->dev.dd_Library.lib_OpenCnt)
        u->dev.dd_Library.lib_OpenCnt--;
    return 0;
}

/* The device stays: its task and the controller keep running. */
static BPTR D_Expunge(void)
{
    return 0;
}

static ULONG D_Nothing(void)
{
    return 0;
}

static struct Library *D_Init(REG(d0, struct SupUsb *u), REG(a0, BPTR segments), REG(a6, struct ExecBase *sys))
{
    u->dev.dd_Library.lib_Node.ln_Type = NT_DEVICE;
    u->dev.dd_Library.lib_Node.ln_Name = (char *)dev_name;
    u->dev.dd_Library.lib_Flags = LIBF_SUMUSED | LIBF_CHANGED;
    u->dev.dd_Library.lib_Version = DEV_VERSION;
    u->dev.dd_Library.lib_Revision = DEV_REVISION;
    u->dev.dd_Library.lib_IdString = (APTR)dev_id;
    return &u->dev.dd_Library;
}

static const APTR functions[] = {
    (APTR)D_Open, (APTR)D_Close, (APTR)D_Expunge, (APTR)D_Nothing,
    (APTR)D_BeginIO, (APTR)D_AbortIO,
    (APTR)-1
};

static const ULONG init_table[] = {
    sizeof(struct SupUsb), (ULONG)functions, 0, (ULONG)D_Init
};

/* long aligned: a device loaded from disk whose tag sat on a word boundary only was not found (emulator,
 * Kickstart 3.2, 2026-12-30) */
extern const struct Resident pciusb_resident __attribute__((aligned(4)));
const struct Resident pciusb_resident __attribute__((aligned(4))) = {
    RTC_MATCHWORD, (struct Resident *)&pciusb_resident, (APTR)(&pciusb_resident + 1),
    RTF_AUTOINIT | RTF_COLDSTART, DEV_VERSION, NT_DEVICE, 0,
    (char *)dev_name, (char *)dev_id, (APTR)init_table
};
