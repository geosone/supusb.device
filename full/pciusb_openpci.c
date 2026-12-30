/*
 * pciusb.device - PCI access through openpci.library (AmigaOS 3.x), in the place of the AROS file
 * pciusb_arospci.c.
 *
 * pciInit(), pciAllocUnit(), pciFreeUnit(), pciExpunge(), pciAllocAligned() and pciStrcat() follow the AROS
 * driver (rom/usb/pciusb/pciusb_arospci.c, by Chris Hodges and the AROS Development Team); the parts that
 * talked to the AROS PCI classes are written anew for openpci.library.
 * Copyright (C) 2026 SpeedUP PPC 1200 project. AROS Public License 1.1.
 */
#include <proto/exec.h>
#include <proto/openpci.h>
#include <exec/memory.h>

#include "uhwcmd.h"
#include "ohci/ohciproto.h"
#include "uhci/uhciproto.h"
#include "ehci/ehciproto.h"

extern struct Library *OpenPciBase;

ULONG pciusb_dma_lo = 0, pciusb_dma_hi = 0xFFFFFFFFUL;
UBYTE pciusb_regswap = TRUE;

/* ---- what compat.h declares ------------------------------------------------------------------------------ */
void pciusb_getattr(struct pci_dev *dev, ULONG attr, IPTR *value)
{
    switch (attr) {
    case aHidd_PCIDevice_Base0:
        *value = dev->base_address[0] & ~15UL;
        break;
    case aHidd_PCIDevice_Base4:
        *value = dev->base_address[4] & ~3UL;
        break;
    case aHidd_PCIDevice_Size0:
        *value = dev->base_size[0];
        break;
    default:
        *value = 0;
    }
}

void pciusb_setattrs(struct pci_dev *dev, struct TagItem *tags)
{
    UWORD command = pci_read_config_word(4, dev), old = command;

    for (; tags->ti_Tag != TAG_DONE; tags++) {
        UWORD bit = tags->ti_Tag == aHidd_PCIDevice_isIO ? 1 : tags->ti_Tag == aHidd_PCIDevice_isMEM ? 2 :
                    tags->ti_Tag == aHidd_PCIDevice_isMaster ? 4 : 0;

        if (tags->ti_Data)
            command |= bit;
        else
            command &= ~bit;
    }
    if (command != old)
        pci_write_config_word(4, command, dev);
}

ULONG pciusb_cfg_read(struct pci_dev *dev, ULONG reg, ULONG width)
{
    return width == 1 ? pci_read_config_byte(reg, dev) : width == 2 ? pci_read_config_word(reg, dev) :
           pci_read_config_long(reg, dev);
}

void pciusb_cfg_write(struct pci_dev *dev, ULONG reg, ULONG width, ULONG value)
{
    if (width == 1)
        pci_write_config_byte(reg, value, dev);
    else if (width == 2)
        pci_write_config_word(reg, value, dev);
    else
        pci_write_config_long(reg, value, dev);
}

/* Memory the controller reaches. The size is kept in front of the block. */
APTR pciusb_allocdma(ULONG size)
{
    ULONG *block = AllocMem(size + 16, MEMF_PUBLIC | MEMF_FAST | MEMF_CLEAR);

    if (!block)
        block = AllocMem(size + 16, MEMF_PUBLIC | MEMF_CLEAR);
    if (!block)
        return NULL;
    if ((ULONG)block < pciusb_dma_lo || (ULONG)block + size + 16 > pciusb_dma_hi) {
        FreeMem(block, size + 16);
        return NULL;
    }
    block[0] = size + 16;
    return (UBYTE *)block + 16;
}

void pciusb_freedma(APTR memory)
{
    ULONG *block = (ULONG *)((UBYTE *)memory - 16);

    FreeMem(block, block[0]);
}

/* ---- the driver's PCI layer ------------------------------------------------------------------------------- */
static void handleQuirks(struct PCIController *hc)
{
    struct pci_dev *dev = hc->hc_PCIDeviceObject;

    hc->hc_Quirks = 0;
    if (hc->hc_HCIType == HCITYPE_EHCI)
        hc->hc_Quirks |= (HCQ_EHCI_OVERLAY_CTRL_FILL|HCQ_EHCI_OVERLAY_INT_FILL|HCQ_EHCI_OVERLAY_BULK_FILL);
    hc->hc_VendID = dev->vendor;
    hc->hc_ProdID = dev->device;
    if (dev->vendor == 0x9710) {
        /* MosChip frame-counter register bug workaround */
        hc->hc_Quirks |= HCQ_EHCI_MOSC_FRAMECOUNTBUG;
    }
}

static void add_controllers(struct PCIDevice *hd, ULONG devclass, UWORD hcitype)
{
    struct pci_dev *dev = NULL;
    struct PCIController *hc;

    while ((dev = pci_find_class(devclass, dev))) {
        ULONG regs = dev->base_address[0] & ~15UL;

        if (!regs || regs == 0xfffffff0UL)
            continue;
        hc = AllocPooled(hd->hd_MemPool, sizeof(struct PCIController));
        if (!hc)
            continue;
        hc->hc_IsoPTDCount = PCIUSB_ISO_PTD_COUNT;
        hc->hc_Device = hd;
        hc->hc_DevID = ((ULONG)(dev->bus ? dev->bus->number : 0) << 16) | (dev->devfn >> 3);
        hc->hc_FunctionNum = dev->devfn & 7;
        hc->hc_HCIType = hcitype;
        hc->hc_PCIDeviceObject = dev;
        hc->hc_PCIDriverObject = NULL;
        hc->hc_PCIIntLine = dev->irq;
        hc->hc_PCIMemIsExec = FALSE;
        NEWLIST(&hc->hc_PeriodicTDQueue);
        NEWLIST(&hc->hc_CtrlXFerQueue);
        NEWLIST(&hc->hc_IntXFerQueue);
        NEWLIST(&hc->hc_IsoXFerQueue);
        NEWLIST(&hc->hc_BulkXFerQueue);
        NEWLIST(&hc->hc_TDQueue);
        NEWLIST(&hc->hc_AbortQueue);
        NEWLIST(&hc->hc_RTIsoHandlers);
        AddTail(&hd->hd_TempHCIList, &hc->hc_Node);
        handleQuirks(hc);

        if (hcitype == HCITYPE_OHCI) {
            /* the revision register tells how the bridge shows the registers: 0x10 in the lowest byte */
            ULONG revision;

            pci_write_config_word(4, pci_read_config_word(4, dev) | 2, dev);
            revision = *(volatile ULONG *)regs;
            if ((revision & 0xff) == 0x10)
                pciusb_regswap = FALSE;
            else if ((revision >> 24) == 0x10)
                pciusb_regswap = TRUE;
        }
    }
}

/* /// "pciInit()" */
BOOL pciInit(struct PCIDevice *hd)
{
    struct PCIController *hc;
    struct PCIController *nexthc;
    struct PCIUnit *hu;
    ULONG unitno = 0;
    ULONG bus;

    NEWLIST(&hd->hd_TempHCIList);

    if (!OpenPciBase)
        OpenPciBase = OpenLibrary("openpci.library", 2);
    if (!OpenPciBase)
        return FALSE;
    hd->hd_OpenPciBase = OpenPciBase;

    /* on a bridge of the G-REX kind the controller reaches the card's memory only */
    bus = pci_bus();
    if (bus & (GrexA1200Bus | GrexA4000Bus)) {
        pciusb_dma_lo = 0x40000000UL;
        pciusb_dma_hi = 0xC0000000UL;
    }

    usbInitBuffers();

    add_controllers(hd, 0x0C0310, HCITYPE_OHCI);
    add_controllers(hd, 0x0C0320, HCITYPE_EHCI);

    // Create units with a list of host controllers having the same bus and device number.
    while(hd->hd_TempHCIList.lh_Head->ln_Succ) {
        int     cnt;

        hu = AllocPooled(hd->hd_MemPool, sizeof(struct PCIUnit));
        if(!hu) {
            return FALSE;
        }
        hu->hu_Device = hd;
        hu->hu_UnitNo = unitno;

        NEWLIST(&hu->hu_Controllers);
        NEWLIST(&hu->hu_RHIOQueue);
        NEWLIST(&hu->hu_FreeRTIsoNodes);
        for(cnt = 0; cnt < MAX_ROOT_PORTS; cnt++) {
            hu->hu_RTIsoNodes[cnt].rtn_PTDs = NULL;
            hu->hu_RTIsoNodes[cnt].rtn_PTDCount = 0;
            AddTail((struct List *) &hu->hu_FreeRTIsoNodes, (struct Node *)&hu->hu_RTIsoNodes[cnt].rtn_Node);
        }

        hu->hu_DevID = (ULONG)-1;
        ForeachNodeSafe(&hd->hd_TempHCIList, hc, nexthc) {
            if (hu->hu_DevID == (ULONG)-1)
                hu->hu_DevID = hc->hc_DevID;

            if (hc->hc_DevID == hu->hu_DevID) {
                Remove(&hc->hc_Node);
                hc->hc_Node.ln_Name = NULL;
                hc->hc_Node.ln_Pri = hc->hc_HCIType;
                hc->hc_Unit = hu;
                Enqueue(&hu->hu_Controllers, &hc->hc_Node);
            }
        }
        AddTail(&hd->hd_Units, (struct Node *) hu);
        unitno++;
    }
    return TRUE;
}
/* \\\ */

/* /// "pciStrcat()" */
STRPTR pciStrcat(STRPTR d, STRPTR s)
{
    while(*d) d++;
    while((*d++ = *s++));
    return --d;
}
/* \\\ */

/* /// "pciAllocUnit()" */
BOOL pciAllocUnit(struct PCIUnit *hu)
{
    struct PCIController *hc;
    struct PCIController *ehci_list[16];
    struct PCIController *comp_list[16];
    struct PCIController *comp_by_func[16];
    UBYTE comp_used_ports[16];
    ULONG ehci_count = 0;
    ULONG comp_count = 0;

    BOOL allocgood = TRUE;
    ULONG usb11ports = 0;
    ULONG usb20ports = 0;
    ULONG cnt;
    ULONG i;

    ULONG ohcicnt = 0;
    ULONG uhcicnt = 0;
    ULONG ehcicnt = 0;
    STRPTR prodname;

    pciusbDebug("PCI", "Unit @ %p\n", hu);

    ForeachNode(&hu->hu_Controllers, hc) {
        hc->hc_Flags |= HCF_ALLOCATED;
    }

    if(allocgood) {
        // allocate necessary memory
        ForeachNode(&hu->hu_Controllers, hc) {
            switch(hc->hc_HCIType) {
            case HCITYPE_OHCI: {
                allocgood = ohciInit(hc,hu);
                if(allocgood) {
                    ohcicnt++;
                }
                break;
            }

            case HCITYPE_EHCI: {
                allocgood = ehciInit(hc,hu);
                if(allocgood) {
                    ehcicnt++;
                }
                break;
            }
            }
        }
    }

    if(!allocgood) {
        // free previously allocated boards
        ForeachNode(&hu->hu_Controllers, hc) {
            hc->hc_Flags &= ~HCF_ALLOCATED;
        }
        return FALSE;
    }

    /*
     * Build global port mapping.
     */

    /* Clear per-unit root port maps. */
    for (cnt = 0; cnt < MAX_ROOT_PORTS; cnt++) {
        hu->hu_PortMap11[cnt] = NULL;
        hu->hu_PortMap20[cnt] = NULL;
        hu->hu_PortNum11[cnt] = 0xFF;
        hu->hu_PortNum20[cnt] = 0xFF;
        hu->hu_PortOwner[cnt] = HCITYPE_UHCI;
    }
    hu->hu_RootPortChanges = 0;

    for (i = 0; i < 16; i++) {
        comp_by_func[i] = NULL;
        comp_used_ports[i] = 0;
    }

    /* Collect controllers and reset per-controller coverage fields. */
    ForeachNode(&hu->hu_Controllers, hc) {
        hc->hc_GlobalPortMask = 0;
        hc->hc_GlobalPortFirst = 0xFFFF;
        hc->hc_GlobalPortLast = 0;
        if (hc->hc_HCIType == HCITYPE_EHCI) {
            if (ehci_count < 16)
                ehci_list[ehci_count++] = hc;
        } else if ((hc->hc_HCIType == HCITYPE_UHCI) || (hc->hc_HCIType == HCITYPE_OHCI)) {
            if (comp_count < 16)
                comp_list[comp_count++] = hc;
            comp_by_func[hc->hc_FunctionNum & 0xF] = hc;
            usb11ports += hc->hc_NumPorts;
        }
    }

    /* Deterministic ordering: sort by PCI function number. */
    for (i = 0; i + 1 < ehci_count; i++) {
        ULONG j;
        for (j = i + 1; j < ehci_count; j++) {
            if (ehci_list[j]->hc_FunctionNum < ehci_list[i]->hc_FunctionNum) {
                struct PCIController *tmp = ehci_list[i];
                ehci_list[i] = ehci_list[j];
                ehci_list[j] = tmp;
            }
        }
    }
    for (i = 0; i + 1 < comp_count; i++) {
        ULONG j;
        for (j = i + 1; j < comp_count; j++) {
            if (comp_list[j]->hc_FunctionNum < comp_list[i]->hc_FunctionNum) {
                struct PCIController *tmp = comp_list[i];
                comp_list[i] = comp_list[j];
                comp_list[j] = tmp;
            }
        }
    }

    /* USB 2.0 (EHCI) global port layout. */
    usb20ports = 0;
    for (i = 0; i < ehci_count; i++) {
        UWORD lp;
        struct PCIController *ehc = ehci_list[i];
        for (lp = 0; lp < ehc->hc_NumPorts && usb20ports < MAX_ROOT_PORTS; lp++) {
            ULONG gport = usb20ports++;
            hu->hu_PortMap20[gport] = ehc;
            hu->hu_PortNum20[gport] = (UBYTE)lp;
            ehc->hc_PortNum[lp] = (UBYTE)gport;

            ehc->hc_GlobalPortMask |= (1UL << gport);
            if (ehc->hc_GlobalPortFirst == 0xFFFF)
                ehc->hc_GlobalPortFirst = (UWORD)gport;
            ehc->hc_GlobalPortLast = (UWORD)gport;
        }
        if (ehc->hc_NumPorts && usb20ports >= MAX_ROOT_PORTS) {
            pciusbWarn("PCI", "EHCI function %ld: root-hub ports exceed MAX_ROOT_PORTS (%d); extra ports ignored\n",
                       ehc->hc_FunctionNum, MAX_ROOT_PORTS);
        }
    }

    /* Cap total USB1.1 port count to our table size. */
    if (usb11ports > MAX_ROOT_PORTS)
        usb11ports = MAX_ROOT_PORTS;

    /* USB 1.1 mapping: first derive from EHCI PORTROUTE where available. */
    for (cnt = 0; cnt < usb20ports; cnt++) {
        struct PCIController *ehc = hu->hu_PortMap20[cnt];
        struct EhciHCPrivate *ehp = ehc ? (struct EhciHCPrivate *)ehc->hc_CPrivate : NULL;
        UWORD lp;
        UWORD func;
        UBYTE clp;
        struct PCIController *chc;

        if (!ehc || !ehp || !ehp->ehc_ComplexRouting)
            continue;

        lp = hu->hu_PortNum20[cnt];
        func = (UWORD)((ehc->hc_portroute >> (lp << 2)) & 0xF);
        chc = comp_by_func[func];
        if (!chc)
            continue;

        clp = comp_used_ports[func];
        if (clp >= chc->hc_NumPorts) {
            pciusbWarn("PCI", "Companion function %ld: PORTROUTE wants port %ld but controller has only %ld port(s)\n",
                       (ULONG)func, (ULONG)clp, (ULONG)chc->hc_NumPorts);
            continue;
        }

        hu->hu_PortMap11[cnt] = chc;
        hu->hu_PortNum11[cnt] = clp;
        chc->hc_PortNum[clp] = (UBYTE)cnt;
        comp_used_ports[func] = clp + 1;

        chc->hc_GlobalPortMask |= (1UL << cnt);
        if (chc->hc_GlobalPortFirst == 0xFFFF)
            chc->hc_GlobalPortFirst = (UWORD)cnt;
        chc->hc_GlobalPortLast = (UWORD)cnt;
    }

    /*
     * Non-extended routing case (no PORTROUTE): use per-EHCI HCSPARAMS companion
     * information when available. This preserves correct port range assignment
     * for common integrated multi-function devices.
     */
    {
        ULONG comp_base = 0;

        for (i = 0; i < ehci_count; i++) {
            struct PCIController *ehc = ehci_list[i];
            struct EhciHCPrivate *ehp = ehc ? (struct EhciHCPrivate *)ehc->hc_CPrivate : NULL;
            UWORD ppc;
            UWORD ncc;
            UWORD lp;

            if (!ehc || !ehp || ehp->ehc_ComplexRouting)
                continue;

            ncc = ehp->ehc_EhciNumCompanions;
            ppc = ehp->ehc_EhciPortsPerComp;
            if (!ncc || !ppc)
                continue;

            if (comp_base >= comp_count)
                break;

            for (lp = 0; lp < ehc->hc_NumPorts && lp < MAX_ROOT_PORTS; lp++) {
                UBYTE gport = ehc->hc_PortNum[lp];
                UWORD comp_index;
                struct PCIController *chc;
                UBYTE clp;
                UBYTE func;

                if (gport == 0xFF || gport >= MAX_ROOT_PORTS)
                    continue;
                if (hu->hu_PortMap11[gport] != NULL)
                    continue;

                comp_index = (UWORD)(lp / ppc);
                if (comp_index >= ncc)
                    continue;
                if ((comp_base + comp_index) >= comp_count)
                    continue;

                chc = comp_list[comp_base + comp_index];
                clp = (UBYTE)(lp % ppc);

                if (clp >= chc->hc_NumPorts) {
                    pciusbWarn("PCI", "Companion function %ld: expected port %ld (ppc=%ld) but controller has only %ld port(s)\n",
                               (ULONG)chc->hc_FunctionNum, (ULONG)clp, (ULONG)ppc, (ULONG)chc->hc_NumPorts);
                    continue;
                }

                hu->hu_PortMap11[gport] = chc;
                hu->hu_PortNum11[gport] = clp;
                chc->hc_PortNum[clp] = gport;

                func = (UBYTE)(chc->hc_FunctionNum & 0xF);
                if (comp_used_ports[func] <= clp)
                    comp_used_ports[func] = clp + 1;

                chc->hc_GlobalPortMask |= (1UL << gport);
                if (chc->hc_GlobalPortFirst == 0xFFFF)
                    chc->hc_GlobalPortFirst = (UWORD)gport;
                chc->hc_GlobalPortLast = (UWORD)gport;
            }

            comp_base += ncc;
        }
    }

    /* Fill any remaining USB 1.1 global ports sequentially across companions (fallback). */
    {
        ULONG gport = 0;
        for (i = 0; i < comp_count && gport < MAX_ROOT_PORTS; i++) {
            struct PCIController *chc = comp_list[i];
            UBYTE func = (UBYTE)(chc->hc_FunctionNum & 0xF);
            UBYTE lp = comp_used_ports[func];

            while (gport < MAX_ROOT_PORTS && hu->hu_PortMap11[gport] != NULL)
                gport++;

            for (; lp < chc->hc_NumPorts && gport < MAX_ROOT_PORTS; lp++) {
                while (gport < MAX_ROOT_PORTS && hu->hu_PortMap11[gport] != NULL)
                    gport++;
                if (gport >= MAX_ROOT_PORTS)
                    break;

                hu->hu_PortMap11[gport] = chc;
                hu->hu_PortNum11[gport] = lp;
                chc->hc_PortNum[lp] = (UBYTE)gport;

                chc->hc_GlobalPortMask |= (1UL << gport);
                if (chc->hc_GlobalPortFirst == 0xFFFF)
                    chc->hc_GlobalPortFirst = (UWORD)gport;
                chc->hc_GlobalPortLast = (UWORD)gport;

                gport++;
            }
            comp_used_ports[func] = lp;
        }
    }

    if ((usb11ports != usb20ports) && usb20ports) {
        pciusbWarn("PCI", "EHCI Ports (%ld), do not match USB 1.1 Ports (%ld)!\n", usb20ports, usb11ports);
    }

    hu->hu_RootHub11Ports = (UWORD)usb11ports;
    hu->hu_RootHub20Ports = (UWORD)usb20ports;
    hu->hu_RootHubPorts = (hu->hu_RootHub11Ports > hu->hu_RootHub20Ports) ? hu->hu_RootHub11Ports : hu->hu_RootHub20Ports;
    if (hu->hu_RootHubPorts > MAX_ROOT_PORTS)
        hu->hu_RootHubPorts = MAX_ROOT_PORTS;

    /* Initial port ownership. */
    for (cnt = 0; cnt < hu->hu_RootHubPorts; cnt++) {
        struct PCIController *ehc = hu->hu_PortMap20[cnt];
        if (ehc) {
            UWORD lp = hu->hu_PortNum20[cnt];
            ULONG portsc = READREG32_LE(ehc->hc_RegBase, EHCI_PORTSC1 + (lp<<2));
            if (portsc & EHPF_NOTPORTOWNER) {
                struct PCIController *chc = hu->hu_PortMap11[cnt];
                hu->hu_PortOwner[cnt] = chc ? chc->hc_HCIType : HCITYPE_UHCI;
            } else {
                hu->hu_PortOwner[cnt] = HCITYPE_EHCI;
            }
        } else if (hu->hu_PortMap11[cnt]) {
            hu->hu_PortOwner[cnt] = hu->hu_PortMap11[cnt]->hc_HCIType;
        } else {
            hu->hu_PortOwner[cnt] = HCITYPE_UHCI;
        }
    }

    pciusbDebug("PCI", "Unit %ld: USB Board %08lx:\n", (hu->hu_UnitNo & ~PCIUSBUNIT_MASK), hu->hu_DevID);
    if (hu->hu_RootHub11Ports) {
        pciusbDebug("PCI", "Unit %ld: - %ld USB1.1 port(s)\n", (hu->hu_UnitNo & ~PCIUSBUNIT_MASK), hu->hu_RootHub11Ports);
    }
    if (hu->hu_RootHub20Ports) {
        pciusbDebug("PCI", "Unit %ld: - %ld USB2.0 port(s)\n", (hu->hu_UnitNo & ~PCIUSBUNIT_MASK), hu->hu_RootHub20Ports);
    }

    hu->hu_FrameCounter = 1;
    hu->hu_RootHubAddr = 0;

    // create product name of device
    BOOL havetype = FALSE;
    int usbmaj = 1, usbmin = 0;
    prodname = hu->hu_ProductName;
    *prodname = 0;
    pciStrcat(prodname, "PCI ");
    if(ohcicnt + uhcicnt) {
        havetype = TRUE;
        if(ohcicnt + uhcicnt >1) {
            prodname[4] = ohcicnt + uhcicnt + '0';
            prodname[5] = 'x';
            prodname[6] = 0;
        }
        pciStrcat(prodname, ohcicnt ? "OHCI" : "UHCI");
        usbmin = 1;
    }
    if(ehcicnt) {
        if (havetype)
            pciStrcat(prodname, "/");
        havetype = TRUE;
        usbmaj = 2;
        usbmin = 0;
        pciStrcat(prodname, "EHCI");
    }

    // put em online
    ForeachNode(&hu->hu_Controllers, hc) {
        hc->hc_Flags |= HCF_ONLINE;
    }

    // now add the USB version information to the product name.
    STRPTR prodversstr = pciStrcat(prodname, " USB ");
    prodversstr[0] = usbmaj + '0';
    prodversstr[1] = '.';
    prodversstr[2] = usbmin + '0';
    prodversstr[3] = 0;
    pciStrcat(prodname, " Host Controller");
    pciusbDebug("PCI", "Unit allocated!\n");

    return TRUE;
}
/* \\\ */

/* /// "pciFreeUnit()" */
void pciFreeUnit(struct PCIUnit *hu)
{
    struct PCIController *hc;

    struct TagItem pciDeactivate[] = {
        { aHidd_PCIDevice_isIO,     FALSE },
        { aHidd_PCIDevice_isMEM,    FALSE },
        { aHidd_PCIDevice_isMaster, FALSE },
        { TAG_DONE, 0UL },
    };

    // put em offline
    ForeachNode(&hu->hu_Controllers, hc) {
        hc->hc_Flags &= ~HCF_ONLINE;
        switch (hc->hc_HCIType) {
        case HCITYPE_EHCI:
            ehciFree(hc, hu);
            break;
        case HCITYPE_OHCI:
            ohciFree(hc, hu);
            break;
        }
    }

    ForeachNode(&hu->hu_Controllers, hc) {
        if(hc->hc_PCIMem.me_Un.meu_Addr) {
            if (hc->hc_PCIMemIsExec) {
                FreeMem(hc->hc_PCIMem.me_Un.meu_Addr, hc->hc_PCIMem.me_Length);
                hc->hc_PCIMemIsExec = FALSE;
            } else {
                pciusb_freedma(hc->hc_PCIMem.me_Un.meu_Addr);
            }
            hc->hc_PCIMem.me_Un.meu_Addr = NULL;
        }
    }

    // disable and free board
    ForeachNode(&hu->hu_Controllers, hc) {
        if(hc->hc_PCIIntHandler.is_Node.ln_Name) {
            pci_rem_intserver(&hc->hc_PCIIntHandler, hc->hc_PCIDeviceObject);
            hc->hc_PCIIntHandler.is_Node.ln_Name = NULL;
        }
        pciusb_setattrs(hc->hc_PCIDeviceObject, pciDeactivate); // deactivate busmaster and IO/Mem
        hc->hc_Flags &= ~HCF_ALLOCATED;
    }
}
/* \\\ */

/* /// "pciExpunge()" */
void pciExpunge(struct PCIDevice *hd)
{
    struct PCIController *hc, *ct;
    struct PCIUnit *hu, *ut;

    ForeachNodeSafe(&hd->hd_Units, hu, ut) {
        Remove((struct Node *) hu);
        ForeachNodeSafe(&hu->hu_Controllers, hc, ct) {
            Remove(&hc->hc_Node);
            FreePooled(hd->hd_MemPool, hc, sizeof(struct PCIController));
        }
        FreePooled(hd->hd_MemPool, hu, sizeof(struct PCIUnit));
    }
}
/* \\\ */

BOOL PCIXAddInterrupt(struct PCIController *hc, struct Interrupt *interrupt)
{
    return pci_add_intserver(interrupt, hc->hc_PCIDeviceObject);
}

/* /// "pciAllocAligned()" */
APTR pciAllocAligned(struct PCIController *hc, struct MemEntry *alloc, ULONG Size, ULONG align, ULONG bounds)
{
    alloc->me_Length = align + Size;
    alloc->me_Un.meu_Addr = ALLOCPCIMEM(hc, hc->hc_PCIDriverObject, alloc->me_Length);
    if (alloc->me_Un.meu_Addr) {
        IPTR addrAligned = (((IPTR)alloc->me_Un.meu_Addr + (align-1)) & ~((IPTR)align-1));
        if ((addrAligned & (bounds - 1)) != ((addrAligned + Size -1 ) & (bounds-1))) {
            FREEPCIMEM(hc, hc->hc_PCIDriverObject, alloc->me_Un.meu_Addr);
            alloc->me_Length = bounds + Size;
            alloc->me_Un.meu_Addr = ALLOCPCIMEM(hc, hc->hc_PCIDriverObject, alloc->me_Length);
            addrAligned = (((IPTR)alloc->me_Un.meu_Addr + (bounds - 1)) & ~((IPTR)bounds - 1));
        }
        if (alloc->me_Un.meu_Addr) {
            return (APTR)addrAligned;
        }
    }
    return NULL;
}
/* \\\ */

/* /// "pciGetPhysical()" */
APTR pciGetPhysical(struct PCIController *hc, APTR virtaddr)
{
    /* the bridge passes the card's memory on at its own addresses */
    return virtaddr;
}
/* \\\ */
