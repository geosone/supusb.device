# pciusb.device, full driver (OHCI and EHCI)

The driver for the installed system. It carries the same name as the small driver in the directory above
(`../pciusb.c`, the one in the card ROM) and a higher version (2.x against 1.x), so that it takes the ROM
driver's place where both are present.

Everything said here was seen in the emulator only; nothing ran on hardware.

## Where the code comes from

The controller code is the `pciusb.device` of AROS (`rom/usb/pciusb`, state of the AROS tree of 2026-12-25,
commit 293cdf99), by Chris Hodges and the AROS Development Team, under the AROS Public License 1.1 - the licence
of this repository. Taken over:

| here | from AROS |
| --- | --- |
| `uhwcmd.c`, `uhwcmd.h`, `pciusb.h`, `hccommon.h`, `pci_aros.h`, `buffer.c`, `debug.h`, `debug.c` | `rom/usb/pciusb/` |
| `ohci/`, `ehci/`, `uhci/` | `rom/usb/pciusb/ohci/`, `ehci/`, `uhci/` |
| `compat/hardware/usb/ohci.h`, `ehci.h`, `uhci.h` | `compiler/include/hardware/usb/` |
| `pciusb_dev.c` (BeginIO, AbortIO) | `rom/usb/pciusb/pciusb_dev.c` |
| `pciusb_openpci.c` (unit and port mapping) | `rom/usb/pciusb/pciusb_arospci.c` |

Written for this driver: `compat.h` (what the AROS sources need under AmigaOS 3.x), the empty headers under
`compat/`, the device frame in `pciusb_dev.c` and the PCI access through openpci.library in `pciusb_openpci.c`.

## What was changed against AROS

- PCI access goes through openpci.library (class search, configuration space, bus mastering, interrupt
  server) instead of the AROS PCI classes; the few class calls the controller code makes are mapped in
  `compat.h`.
- The device frame (ROM tag, init, open, close) is written out; AROS generates it. The ROM tag is long-aligned.
- Registers: whether the bridge shows them byte-swapped is found out from the OHCI revision register at
  start; AROS always swaps on a big-endian machine.
- Bounce buffers: AROS uses them for buffers above 4 GB. Here they serve buffers outside the window the PCI
  bridge passes on (the card's memory, 40000000-BFFFFFFF, on a bridge of the G-REX kind); the region is 1 MiB of
  card memory.
- `CACRF_InvalidateD` does not exist in exec of AmigaOS; `CACRF_ClearD` stands in (writes a changed cache line
  back before dropping it).
- `NewMinList()` is an exec call of V45 in the NDK; the list macro is used, so that Kickstart 3.1 can run the
  driver.
- The driver reports interface version 2.20 (the classic request layout Neptune uses), not 3.00, and does not
  return a SuperSpeed flag.
- The UHCI code is built, as the common code and the EHCI port code refer to it, but UHCI controllers are not
  taken into the unit list: their registers lie in I/O space, which this driver does not reach.
- AROS calls a reset handler at a machine reset; AmigaOS 3.x has nothing of the kind. The controller keeps
  running across an Amiga reset unless the card's reset reaches it (hardware-open, as for the ROM driver).
- Byte order in the EHCI code: the fields of queue heads and transfer descriptors lie in memory in
  little-endian order, and so do the `..._Self` addresses. In several places a value read from such a field
  was written through the swapping macro again (`WRITEMEM32_LE(&eqh->eqh_NextTD, etd->etd_Self)` and the
  like: the first overlay of control, interrupt and bulk queue heads, the pointer to the first descriptor,
  the link written when a queue head is taken out of the asynchronous list). On a little-endian machine
  that is no change; on the 68k it turned the addresses round, and the first transfer stopped the
  controller. These are plain copies now (marked "both little-endian in memory", 44 lines). The table
  `ehc_IsoAnchor`, which the isochronous code treats as being in the processor's order, is filled that way.
- An aborted root hub request (the wait for a port change) is answered with `IOERR_ABORTED`; in the AROS
  code it was taken from the queue without an answer, and its sender waited for ever.
- No debug output.

Both corrections were checked against the unchanged AROS files: the 44 double-swap lines and the missing
answer are in the tree of 2026-12-25.

A property to know, unchanged from AROS: for a control transfer the driver's "endpoint busy" index includes
`iouh_Dir`. A caller has to set it to `UHDIR_SETUP`, as Neptune does for the default pipe; a request that
still carries `UHDIR_IN` from an earlier use leaves the endpoint marked busy after it ends.

## Build

Built with the small driver by the `CMakeLists.txt` above; the result is `<out>/full/pciusb.device`.

## State and tests (emulator only, 2026-12-30)

Version 2.0. FS-UAE with the SpeedUP PPC 1200 model (PI7C9X440SL: one OHCI and one EHCI function, two
ports). The model's OHCI part has also been driven by the AmigaOS 4.1 OHCI driver. Its EHCI schedules
(asynchronous list, queue heads of the periodic list) and the high-speed test device were written by this
project and compared with the EHCI specification 1.0 (registers, port bits, queue head and qTD fields,
queue advance, retirement); micro-frames, error and NAK counters, ping and the interrupt threshold are not
modelled, and no other driver has run against that part. So a pass on the EHCI path is weaker evidence than
one on the OHCI path.

- Direct test without a USB stack (`sim/fsuae/usbhwtest.c` of the main project), driver loaded from DEVS:,
  Kickstart 3.1 and 3.2, also with the emulator's 68k data cache model:
  - low-speed keyboard on port 1 and full-speed bulk device on port 2 - the driver starts the EHCI
    function, takes both ports, finds them not enabled after the reset, hands them to the OHCI function and
    works them there: 48 checks, all pass;
  - high-speed bulk device on port 2 - it stays with the EHCI function: 55 checks, all pass (control
    transfers, 10000 bytes out and back in 512-byte packets, short answers allowed and not allowed, NAK
    time-out, a halted endpoint and its recovery, data toggles as the device expects them, an interrupt
    endpoint: two reports, time-out, abort of a waiting transfer).
- In the card ROM in place of the small driver (test build, `-DSPEEDUP_ROM_USB_FULL=ON`), with Neptune's
  boot parts: the card's boot menu is operated with the USB test keyboard, and Esc held on it opens the
  menu (Kickstart 3.1 and 3.2).
- As the disk driver over the ROM's small one: `SUPModules` (main project) finds `DEVS:USBHardware/pciusb.device` 2.0
  newer than the running 1.2, keeps it over one reset, and the card's loader starts it instead; afterwards
  2.0 is the open device and the keyboard is enumerated again (Kickstart 3.1 and 3.2).

- With Neptune and the high-speed test device on the second port: the device gets its address and
  configuration through the EHCI function while the keyboard on the first port works through the OHCI
  function (Kickstart 3.2).
- On an installed AmigaOS 3.9: the main project's Installer script copies the driver to
  `DEVS:USBHardware` (the only drawer Neptune loads a controller driver from) and, on request, the Neptune
  stack; with a card ROM that has the USB boot parts the system restarts once and 2.0 is the device in
  memory afterwards; with a ROM without them Neptune loads the driver from disk. In both cases keyboard
  and mouse are bound.
- Stack and driver entirely from disk (ROM without USB parts): two keys typed on the test keyboard reach
  input.device (Kickstart 3.1 and 3.2).
- A ROM with the USB boot parts and nothing plugged in boots (Kickstart 3.1 and 3.2).

- USB drive, hub, unplugging (2026-12-30, with the Neptune stack; emulator's drive, hub and unplug switch):
  a drive is mounted and a file test passes (200000 bytes read, 300000 written and read back, checked in the
  image on the host) - full speed over OHCI and high speed over EHCI, Kickstart 3.1 and 3.2, also with the
  transfer buffer in chip memory; the drive and a mouse behind a full-speed hub; drive (both speeds), full-speed
  hub or keyboard pulled out and plugged in again work afterwards; a high-speed drive pulled out for good
  leaves no hang.
- Drive faults (2026-12-30, test `sim/fsuae/usbscsi.c` of the main project, after the emulator's drive and
  hub were compared with the bulk-only transport specification and chapter 11 of USB 2.0): a read the drive
  answers short and then stalls, a read and a write it refuses, and four phase-error cases (the class then
  does its reset recovery) come back with the right result and block 0 reads correctly after each - over
  OHCI (Kickstart 3.1, 3.2) and over EHCI (3.2), also with the drive behind the hub, and with a drive that
  does not stall after a short answer.
- Drive pulled out in the middle of a write or read command (2026-12-30, full speed, Kickstart 3.1 and 3.2):
  the transfer ends with a time-out within the same second, Neptune releases the device and enumerates it
  again after plugging in - over OHCI and over EHCI. With no file open (raw writes through `HD_SCSICMD`)
  everything recovers: the write returns an error, the partition is unmounted and mounted again, later reads
  are right. With a file open on the volume the program using it stays blocked and the partition is not
  mounted again; that sits between the file system and the class's unmount code, not in this driver. See
  the main project's `docs/card-rom.md`.
- Changed against AROS on 2026-12-30 (`ehci/ehci_hcd.c`, asynchronous list): when a transfer ends in a
  stall, the bytes that arrived before the stall are counted, as the OHCI path does. Before, a high-speed
  drive that sent 512 of 1024 announced bytes and stalled gave a transfer of 0 bytes.

Not tested: isochronous transfers, split transactions (a full- or low-speed device behind a high-speed
hub), a high-speed hub, more than one
device behind the EHCI function, suspend and resume, the UHCI code (built, never reached), anything on
hardware.

Open for hardware, besides what `../README.md` lists: the cache calls (`CACRF_ClearD` standing in for an
invalidate), 8- and 16-bit register accesses under the detected register view, and whether the controller's
EHCI function needs the overlay quirks AROS switches on for every EHCI controller.
