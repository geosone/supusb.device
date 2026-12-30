#ifndef PCIUSB_COMPAT_H
#define PCIUSB_COMPAT_H
/*
 * pciusb.device for the SpeedUP PPC 1200 - what the driver sources taken from AROS (rom/usb/pciusb) need to
 * build for AmigaOS 3.x with m68k-amigaos-gcc and to reach the PCI bus through openpci.library instead of the
 * AROS PCI classes. Included into every source file by the compiler option -include.
 *
 * Copyright (C) 2026 SpeedUP PPC 1200 project. Under the AROS Public License 1.1, as the driver.
 */
#include <exec/types.h>
#include <exec/lists.h>
#include <exec/interrupts.h>
#include <utility/tagitem.h>
#include <aros_compat.h>            /* of the Neptune USB stack: IPTR, byte order, list macros */
#include <libraries/openpci.h>
#include <string.h>

typedef unsigned long long UQUAD;
#ifndef __WORDSIZE
#define __WORDSIZE 32
#endif
#define AROS_QUAD2LE(x) ((UQUAD)__builtin_bswap64((UQUAD)(x)))
#define AROS_BIG_ENDIAN 1

/* Buffers the controller cannot reach go through a bounce buffer (buffer.c). AROS does this for buffers
 * above 4 GB on 64-bit machines; here it is memory outside the window the PCI bridge passes on. */
#define PCIUSB_BOUNCE 1
extern ULONG pciusb_dma_lo, pciusb_dma_hi;      /* the controller reaches lo <= address < hi */
extern UBYTE pciusb_regswap;                    /* registers arrive byte-swapped (set in pciInit) */

/* Interrupt code: exec hands is_Data over in A1. The value returned is 0, so that a server in a shared
 * chain lets the next one run. */
#define AROS_INTP(n) ULONG n(register APTR pciusb_int_data __asm("a1"))
#define AROS_INTH1(n, type, data)                                                   \
    ULONG n##_code(type data);                                                      \
    ULONG n(register APTR pciusb_int_data __asm("a1"))                              \
    {                                                                               \
        n##_code((type)pciusb_int_data);                                            \
        return 0;                                                                   \
    }                                                                               \
    ULONG n##_code(type data)
#define AROS_INTFUNC_INIT
#define AROS_INTFUNC_EXIT
#define AROS_INTC1(n, data) ((ULONG (*)(register APTR __asm("a1")))(n))(data)


/* AROS calls these at a machine reset; here the card's reset reaches the controller (hardware-open) */
#define AddResetCallback(i) ((void)(i))
#define RemResetCallback(i) ((void)(i))

/* exec of AmigaOS has no call that drops cache lines without writing them back first */
#define CACRF_InvalidateD CACRF_ClearD

/* no debug output: the AROS log calls end here */
#define KPrintF(...) ((void)0)

#define VERSION_NUMBER  2
#define REVISION_NUMBER 0
#define NSDEVTYPE_USBHARDWARE NSDEVTYPE_UNKNOWN     /* as the AROS header devices/newstyle.h has it */

/* I/O port access, used by the UHCI code only; UHCI controllers are not taken into the unit list */
#define WORDIN(port)        (0)
#define WORDOUT(port, val)  ((void)(val))
#define LONGOUT(port, val)  ((void)(val))

#define MEMF_31BIT 0
#define MEMF_SEM_PROTECTED 0

/* ---- the few calls of the AROS PCI classes the controller code makes, on openpci.library ---------------- */
typedef struct pci_dev OOP_Object;
enum {
    aHidd_PCIDevice_Base0 = 1, aHidd_PCIDevice_Base4, aHidd_PCIDevice_Size0, aHidd_PCIDevice_isMEM, aHidd_PCIDevice_isMaster,
    aHidd_PCIDevice_isIO
};
void pciusb_getattr(struct pci_dev *dev, ULONG attr, IPTR *value);
void pciusb_setattrs(struct pci_dev *dev, struct TagItem *tags);
APTR pciusb_allocdma(ULONG size);
void pciusb_freedma(APTR memory);
ULONG pciusb_cfg_read(struct pci_dev *dev, ULONG reg, ULONG width);
void pciusb_cfg_write(struct pci_dev *dev, ULONG reg, ULONG width, ULONG value);
#define OOP_GetAttr(obj, attr, value)   pciusb_getattr(obj, attr, (IPTR *)(value))
#define OOP_SetAttrs(obj, tags)         pciusb_setattrs(obj, tags)

#define READCONFIGBYTE(hc, obj, reg)        ((UBYTE)pciusb_cfg_read(obj, reg, 1))
#define READCONFIGWORD(hc, obj, reg)        ((UWORD)pciusb_cfg_read(obj, reg, 2))
#define READCONFIGLONG(hc, obj, reg)        pciusb_cfg_read(obj, reg, 4)
#define WRITECONFIGBYTE(hc, obj, reg, val)  pciusb_cfg_write(obj, reg, 1, val)
#define WRITECONFIGWORD(hc, obj, reg, val)  pciusb_cfg_write(obj, reg, 2, val)
#define WRITECONFIGLONG(hc, obj, reg, val)  pciusb_cfg_write(obj, reg, 4, val)
#define ALLOCPCIMEM(hc, obj, size)          pciusb_allocdma(size)
#define FREEPCIMEM(hc, obj, address)        pciusb_freedma(address)
#define MAPPCI(hc, obj, pciaddress, length) (pciaddress)
#define CPUTOPCI(hc, obj, address)          (address)
#define PCITOCPU(hc, obj, address)          (address)

#endif
