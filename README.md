# supusb.device

USB host controller driver of the SpeedUP PPC 1200 (SUP1200) accelerator card for the
[Neptune USB stack](https://github.com/rondoval/neptune-usb-stack) on AmigaOS 3.x.

**State: empty. Nothing is written yet, nothing has run, there is no hardware.**

Planned:

- a `.device` with the USB hardware interface Neptune talks to (`docs/usbhardware.doc` there),
  for the USB 2.0 controller of the card behind its PCI Express switch, found through
  `openpci.library`;
- usable from the card ROM together with Neptune's ROM start module, so that a USB keyboard
  and mouse work in the boot menu;
- CMake build, as all parts of the project.

Licence: AROS Public License 1.1 (`LICENSE`), the licence of Neptune and of the AROS USB
stack, so that code can go back and forth.

Copyright (C) 2026 SpeedUP PPC 1200 project
