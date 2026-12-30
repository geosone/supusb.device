# supusb.device (builds `pciusb.device`)

USB host controller driver of the SpeedUP PPC 1200 (SUP1200) accelerator card for the
[Neptune USB stack](https://github.com/rondoval/neptune-usb-stack) on AmigaOS 3.x.

**State: early version (1.2), run in an emulator only. There is no hardware; nothing here is tested on a real
controller.**

Two drivers of the same device name live here:

- `pciusb.c` - the small one (1.x), OHCI only, written for this project. It is the one in the card ROM.
- `full/` - the full one (2.x), OHCI and EHCI, the AROS driver on openpci.library; see `full/README.md`. It
  is the one for the installed system and takes the ROM driver's place there.

On disk the driver belongs in `DEVS:USBHardware/pciusb.device`: the Neptune stack loads a host controller
driver that is not in memory from that drawer only.

The rest of this file is about the small driver.

## What it is

One file, `pciusb.c`: a device named **`pciusb.device`** - the name of the PCI USB driver of AROS, chosen
so that set-ups written for that name fit; it shares no code with that driver - that drives one OHCI function (PCI class 0C0310) found through
`openpci.library` and speaks the classic host controller interface of Neptune (`docs/usbhardware.doc` and
`include/devices/usbhardware.h` there). Written for this project from that description and the OpenHCI
register layout; it contains no code of another driver.

- Unit 0 is the first OHCI function. The first open finds the controller and starts the driver task.
- Control, interrupt and bulk transfers; the root hub is emulated.
- Since 1.1 the controller's interrupt (done queue, root hub change) wakes the task, when
  `pci_add_intserver()` of openpci.library hands one out; the tick (4 ms while something is under way, 40 ms
  idle) stays as the fall-back and counts the NAK time-outs. Without an interrupt the tick does all the work,
  as in 1.0.
- All data are copied through pages of the driver, so that the controller only touches memory it reaches.

Not done: isochronous transfers and the real-time commands, bus suspend / resume, high speed (the EHCI
function is left alone; that the ports then stay with the OHCI function is the usual behaviour and was not
checked in the chip's datasheet - nothing works behind a high-speed hub),
bandwidth accounting and interrupt intervals, a closing empty packet after OUT data that fill whole packets,
control transfers with more than 16 KiB of data, more than one controller, unloading.

Open for real hardware: processor caches against the controller's memory accesses, use of the interrupt
line, the limits of the card's PCI bridge for memory the controller may reach (taken as 40000000-BFFFFFFF on
a bridge of the G-REX kind; `lsata.device` takes 40000000-7FFFFFFF for the same bridge - to be made one), and
stopping the controller before a restart of the machine: left running, a real controller goes on writing
its frame number into memory unless the card resets its PCI side.

## Tested (emulator only, 2026-12-29)

FS-UAE with the SpeedUP PPC 1200 model, whose OHCI part and two test devices were written by the same project
from memory of the OHCI layout - so the model and the driver may share a misreading. Card ROM with this
driver, `neptune.library` 6.5, the hub and boot keyboard / mouse classes and Neptune's ROM start module:

- Kickstart 3.1 and 3.2: Neptune opens the driver, finds the root hub and both devices, gives them
  addresses and configures them; no transfer ends with an error (counted in the 3.1 run).
- A text typed by the test keyboard arrives in a console window (`hello`, `sup1200 ok`).
- The test mouse's reports are fetched and the pointer moves (screenshots with and without the mouse
  script compared).

- The card's boot menu is operated with the test keyboard, and Esc held on it opens the menu.
- The driver alone, without a USB stack (test program `sim/fsuae/usbhwtest.c` of the main project, 32
  checks - 33 since 2026-12-30, 48 with the bulk device -, all pass, also with the emulator's 68k data cache model): unit numbers, device query, bus reset,
  root hub requests, control transfers with short answers allowed and not allowed, a refused request and
  the recovery after it, an absent device address, data to the device, an interrupt transfer that gets a
  report, one that ends by its NAK time-out, aborting a waiting transfer and a waiting root hub request.
- The OHCI model itself was also driven by the AmigaOS 4.1 OHCI driver (Update 3), which enumerated both
  test devices - so the model is not only this driver's reading of the specification.

- Version 1.1: the same tests again in interrupt operation (direct test on both machine layouts, key text
  through Neptune, boot menu); the emulator's log shows the server switching the master enable off and the
  task switching it on again. That a PCI interrupt reaches a 68k server at all was checked separately
  (`sim/fsuae/pciirqtest.c`: about 1000 start-of-frame interrupts in a second, on both layouts).

- Version 1.2: that the interrupts carry the work was measured with scratch variants of the driver and the
  run time of the direct test: normal 1.0 s; tick slowed to 500 ms with interrupts 1.6 s; tick slowed
  without interrupts 7.5 s; normal tick without interrupts 1.1 s (the fall-back alone works).
- After the skip bit is set the driver waits until the controller's frame number has moved on by two
  (1.2); the emulator does a whole frame at once and cannot show the case this is for.
- A build whose resident tag sat on a word boundary, not a long boundary, did not open when loaded from
  DEVS: (Kickstart 3.1 and 3.2; which part refuses it was not isolated). The tag is long aligned now.

- Full speed and bulk (emulator's bulk test device, 15 more checks of the direct test, 47 in all): 10000
  bytes out and back unchanged, short answers, NAK time-out, a halted endpoint and its recovery, data
  toggles as the device expects them (a scratch driver without the toggle reset is caught).

- With the Neptune stack on top (2026-12-30, Kickstart 3.2): a full-speed USB drive (mass storage, bulk-only)
  is mounted and a file test passes (200000 bytes read, 300000 written and read back, checked in the image
  on the host); the same with the drive and a mouse behind a full-speed hub.

- Drive faults (2026-12-30, Kickstart 3.2, test `sim/fsuae/usbscsi.c` of the main project, after the
  emulator's drive was compared with the bulk-only transport specification): a read that the drive answers
  short and then stalls, a read and a write the drive refuses, and four phase-error cases come back with
  the right result, and block 0 reads correctly after each.

- Drive pulled out in the middle of a write command (2026-12-30, Kickstart 3.2): the transfer ends with
  a time-out at once, Neptune releases the device and enumerates it again after plugging in; the program
  using the file stays blocked and the partition is not mounted again (the same with the full driver;
  with no file open the full driver's runs recover completely, so this is not in the driver).

Not tested: unplugging an idle device with this driver (tested with the full driver only), more than
four devices, anything on hardware.

## Open: interrupts and a restart

From 1.1 on the controller's interrupts stay enabled while the driver runs, and the driver is never told
that the machine restarts. On hardware the function must be quiet after an Amiga reset: either the reset
reaches the chip, or early ROM code switches the function's interrupts off before the interrupt line is
served. The emulator resets the function at every Amiga reset, so it cannot show the problem.

## Build

    cmake -S . -B build [-DNEPTUNE_INCLUDE=<neptune>/include] [-DOPENPCI_INCLUDE=<openpci.library>]
    cmake --build build        # -> build/out/pciusb.device and build/out/full/pciusb.device

Needs `m68k-amigaos-gcc` (`M68K_BIN`, default `/opt/amiga/bin`) and the headers of two other repositories:
Neptune's `include/` and the openpci.library sources. A lone clone does not build without them. Inside the SpeedUP PPC 1200 tree it is built
as a subdirectory when the option `SPEEDUP_ROM_USB` is on.

## Licence

AROS Public License 1.1 (`LICENSE`), the licence of Neptune and of the AROS USB stack, so that code can go
back and forth.

Copyright (C) 2026 SpeedUP PPC 1200 project
