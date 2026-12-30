/*
 * pciusb.device - the device frame: ROM tag, initialisation, open, close, expunge, BeginIO and AbortIO.
 *
 * BeginIO and AbortIO are the ones of the AROS driver (rom/usb/pciusb/pciusb_dev.c, Copyright (C) The AROS
 * Development Team); the frame around them is written for AmigaOS 3.x, where no module generator supplies it.
 * Copyright (C) 2026 SpeedUP PPC 1200 project. AROS Public License 1.1.
 */
#include <proto/exec.h>
#include <exec/resident.h>
#include <exec/errors.h>
#include <dos/dos.h>

#include "uhwcmd.h"

#define DEV_VERSION  VERSION_NUMBER
#define DEV_REVISION REVISION_NUMBER

struct ExecBase *SysBase;
struct Library *OpenPciBase;
struct UtilityBase *UtilityBase;

/* run as a program: nothing happens */
LONG pciusb_not_a_program(void)
{
    return -1;
}

static const char dev_name[] = "pciusb.device";
static const char dev_id[] = "pciusb.device 2.0 (30.12.2026)\r\n";
static const APTR dev_init[4];
/* long-aligned: a tag at another offset was not accepted when the file was loaded from disk */
extern const struct Resident pciusb_resident __attribute__((aligned(4)));
const struct Resident pciusb_resident = {
    RTC_MATCHWORD, (struct Resident *)&pciusb_resident, (APTR)(&pciusb_resident + 1),
    RTF_AUTOINIT, DEV_VERSION, NT_DEVICE, 0, (char *)dev_name, (char *)dev_id, (APTR)dev_init
};

static void devBeginIO(register struct IOUsbHWReq *ioreq __asm("a1"), register struct PCIDevice *base __asm("a6"));
static LONG devAbortIO(register struct IOUsbHWReq *ioreq __asm("a1"), register struct PCIDevice *base __asm("a6"));

static struct Library *devInit(register struct PCIDevice *base __asm("d0"), register BPTR segments __asm("a0"),
                               register struct ExecBase *sys __asm("a6"))
{
    SysBase = sys;
    base->hd_SegList = segments;
    base->hd_Device.dd_Library.lib_Node.ln_Type = NT_DEVICE;
    base->hd_Device.dd_Library.lib_Node.ln_Name = (char *)dev_name;
    base->hd_Device.dd_Library.lib_Flags = LIBF_SUMUSED | LIBF_CHANGED;
    base->hd_Device.dd_Library.lib_Version = DEV_VERSION;
    base->hd_Device.dd_Library.lib_Revision = DEV_REVISION;
    base->hd_Device.dd_Library.lib_IdString = (APTR)dev_id;

    base->hd_UtilityBase = (struct UtilityBase *)OpenLibrary("utility.library", 37);
    UtilityBase = base->hd_UtilityBase;
    base->hd_MemPool = base->hd_UtilityBase ? CreatePool(MEMF_PUBLIC | MEMF_CLEAR, 16384, 4096) : NULL;
    if (!base->hd_MemPool) {
        if (base->hd_UtilityBase)
            CloseLibrary((struct Library *)base->hd_UtilityBase);
        FreeMem((UBYTE *)base - base->hd_Device.dd_Library.lib_NegSize,
                base->hd_Device.dd_Library.lib_NegSize + base->hd_Device.dd_Library.lib_PosSize);
        return NULL;
    }
    NEWLIST(&base->hd_Units);
    return &base->hd_Device.dd_Library;
}

static struct Device *devOpen(register struct IOUsbHWReq *ioreq __asm("a1"), register ULONG unit __asm("d0"),
                              register ULONG flags __asm("d1"), register struct PCIDevice *base __asm("a6"))
{
    base->hd_Device.dd_Library.lib_OpenCnt++;       /* keeps an expunge away while this waits */
    if (ioreq->iouh_Req.io_Message.mn_Length < sizeof(struct IOUsbHWReq)) {
        ioreq->iouh_Req.io_Error = IOERR_BADLENGTH;
    } else {
        ioreq->iouh_Req.io_Error = IOERR_OPENFAIL;
        ioreq->iouh_Req.io_Unit = Open_Unit(ioreq, unit, base);
        if (ioreq->iouh_Req.io_Unit) {
            ioreq->iouh_Req.io_Message.mn_Node.ln_Type = NT_REPLYMSG;
            ioreq->iouh_Req.io_Error = 0;
            ioreq->iouh_Req.io_Device = &base->hd_Device;
            base->hd_Device.dd_Library.lib_Flags &= ~LIBF_DELEXP;
            return &base->hd_Device;
        }
    }
    base->hd_Device.dd_Library.lib_OpenCnt--;
    return NULL;
}

static BPTR devClose(register struct IOUsbHWReq *ioreq __asm("a1"), register struct PCIDevice *base __asm("a6"))
{
    Close_Unit(base, (struct PCIUnit *)ioreq->iouh_Req.io_Unit, ioreq);
    ioreq->iouh_Req.io_Unit = (APTR)-1;
    ioreq->iouh_Req.io_Device = (APTR)-1;
    if (base->hd_Device.dd_Library.lib_OpenCnt)
        base->hd_Device.dd_Library.lib_OpenCnt--;
    return 0;
}

/* The device stays in memory once it has run: its interrupt code may still be reachable. */
static BPTR devExpunge(void)
{
    return 0;
}

static ULONG devNothing(void)
{
    return 0;
}

static const APTR dev_functions[] = {
    (APTR)devOpen, (APTR)devClose, (APTR)devExpunge, (APTR)devNothing,
    (APTR)devBeginIO, (APTR)devAbortIO,
    (APTR)-1
};
static const APTR dev_init[4] = { (APTR)sizeof(struct PCIDevice), (APTR)dev_functions, NULL, (APTR)devInit };

/*
 *===========================================================
 * devBeginIO(ioreq, base)
 *===========================================================
 *
 * This is the DEV_BEGINIO vector of the device.
 *
 */
static void devBeginIO(register struct IOUsbHWReq *ioreq __asm("a1"), register struct PCIDevice *base __asm("a6"))
{
    struct PCIUnit *unit = (struct PCIUnit *) ioreq->iouh_Req.io_Unit;
    WORD ret;

    //KPRINTF(1, ("devBeginIO ioreq: 0x%08lx base: 0x%08lx cmd: %lu\n", ioreq, base, ioreq->iouh_Req.io_Command));

    ioreq->iouh_Req.io_Message.mn_Node.ln_Type = NT_MESSAGE;
    ioreq->iouh_Req.io_Error                   = UHIOERR_NO_ERROR;

    if (ioreq->iouh_Req.io_Command < NSCMD_DEVICEQUERY) {
        switch (ioreq->iouh_Req.io_Command) {
        case CMD_RESET:
            ret = cmdReset(ioreq, unit, base);
            break;

        case CMD_FLUSH:
            ret = cmdFlush(ioreq, unit, base);
            break;

        case UHCMD_QUERYDEVICE:
            ret = cmdQueryDevice(ioreq, unit, base);
            break;

        case UHCMD_USBRESET:
            ret = cmdUsbReset(ioreq, unit, base);
            break;

        case UHCMD_USBRESUME:
            ret = cmdUsbResume(ioreq, unit, base);
            break;

        case UHCMD_USBSUSPEND:
            ret = cmdUsbSuspend(ioreq, unit, base);
            break;

        case UHCMD_USBOPER:
            ret = cmdUsbOper(ioreq, unit, base);
            break;

        case UHCMD_CONTROLXFER:
            ret = cmdControlXFer(ioreq, unit, base);
            break;

        case UHCMD_BULKXFER:
            ret = cmdBulkXFer(ioreq, unit, base);
            break;

        case UHCMD_INTXFER:
            ret = cmdIntXFer(ioreq, unit, base);
            break;

        case UHCMD_ISOXFER:
            ret = cmdIsoXFer(ioreq, unit, base);
            break;

#if defined(PCIUSB_WIP_ISO)
        case UHCMD_ADDISOHANDLER:
            ret = cmdAddIsoHandler(ioreq, unit, base);
            break;

        case UHCMD_REMISOHANDLER:
            ret = cmdRemIsoHandler(ioreq, unit, base);
            break;

        case UHCMD_STARTRTISO:
            ret = cmdStartRTIso(ioreq, unit, base);
            break;

        case UHCMD_STOPRTISO:
            ret = cmdStopRTIso(ioreq, unit, base);
            break;
#endif

        default:
            ret = IOERR_NOCMD;
            break;
        }
    } else {
        switch(ioreq->iouh_Req.io_Command) {
        case NSCMD_DEVICEQUERY:
            ret = cmdNSDeviceQuery((struct IOStdReq *) ioreq, unit, base);
            break;

        default:
            ret = IOERR_NOCMD;
            break;
        }
    }

    if(ret != RC_DONTREPLY) {
        if (ret != RC_OK) {
            KPRINTF(1, "TermIO <err %04x>\n", ret);
            /* Set error codes */
            ioreq->iouh_Req.io_Error = ret & 0xff;
        } else {
            KPRINTF(1, ("TermIO\n"));
        }
        /* Terminate the iorequest */
        TermIO(ioreq, base);
    }

}

/*
 *===========================================================
 * devAbortIO(ioreq, base)
 *===========================================================
 *
 * This is the DEV_ABORTIO vector of the device. It abort
 * the given iorequest, and set
 *
 */
static LONG devAbortIO(register struct IOUsbHWReq *ioreq __asm("a1"), register struct PCIDevice *base __asm("a6"))
{
    KPRINTF(50, "devAbortIO ioreq: 0x%p, command %ld, status %ld\n", ioreq, ioreq->iouh_Req.io_Command, ioreq->iouh_Req.io_Message.mn_Node.ln_Type);

    /* Is it pending? */
    if(ioreq->iouh_Req.io_Message.mn_Node.ln_Type == NT_MESSAGE) {
        if(cmdAbortIO(ioreq, base)) {
            return(0);
        }
    }
    return(-1);

}

