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
- An aborted root hub request (the wait for a port change) is answered with `IOERR_ABORTED`; in the AROS
  code it was taken from the queue without an answer, and its sender waited for ever.
- No debug output.

## Build

Built with the small driver by the `CMakeLists.txt` above; the result is `<out>/full/pciusb.device`.

## State

See `../README.md`.
