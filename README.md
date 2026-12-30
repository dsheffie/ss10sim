# ss10sim

A functional SPARC V8 full-system simulator for the sun4m SPARCstation 10/20
(SuperSPARC). It is the reference ISS and test bed for the
[superdupersparc](https://github.com/dsheffie/superdupersparc) core. It was split
from indysim/interp_mips, and the history is kept.

Modeled: the SRMMU and IOMMU, the sun4m interrupt controller and timers, the ESCC
serial ports, the M48T08 NVRAM/RTC, and the ESP SCSI controller with its DMA (a
port of qemu 8.2 `esp.c`) driving SCSI-2 disk and CD-ROM targets.

What runs: the real SS-20 OBP 2.25 (to the `ok` prompt, `probe-scsi`, and
`boot disk`/`boot cdrom`), OpenBIOS with a Linux kernel through fw_cfg (boots
to a SCSI root), and the NeXTSTEP 3.3 install CD (to the installer).

## Build

```sh
make
```

Needs boost (program_options, serialization) and capstone.

## Run

```sh
# real OBP, a disk at target 3 and a CD at target 6, typing into ttya
./ss10sim --rom ss10-20-v2.25r-rom --nvram ss20_nvram.bin --ram 256 \
  --scsi-disk 3:disk.img --scsi-cdrom 6:cd.iso \
  --console-input keys.txt --console-input-at 5900000000

# OpenBIOS + Linux
./ss10sim --rom openbios-sparc32 --kernel vmlinux --append "root=/dev/sda rw" \
  --scsi-disk 0:guest/root.img
```

Other options: `--checkpoint-at`/`--checkpoint-out`/`--restore`, `-m` (the
instruction limit), and `--trace`/`--pctrace`. See `./ss10sim --help` for the
full list. The Sun ROM is proprietary and is not in this repo.

`guest/` builds test images: `mkroot.sh` makes an ext2 Linux root, and
`mksunboot.py` makes a Sun-labelled disk with an a.out boot block for OBP.

## Acknowledgments

The SPARC V8 CPU is documented well enough to build from the manuals. The
system around it is not, and much of what this simulator knows about the
SS-20's devices comes from other people's reverse engineering and driver
work. We had no SS-20 to test on, so their work stood in for the real
hardware. Thank you:

- **QEMU** (https://www.qemu.org). The sun4m device models here (`esp.cc`,
  `sun4m.cc`, `tcx.cc`, `lance.cc`) are ports of QEMU's MIT-licensed models
  by Fabrice Bellard, Hervé Poussineau, Mark Cave-Ayland, Robert Reif,
  Jocelyn Mayer and Antony T. Curtis; see `LICENSES/MIT-QEMU.txt`. qemu's
  SS-20 machine running Sun's OBP was also the reference this simulator was
  validated against.
- **keycodemapdb** (https://gitlab.com/keycodemap/keycodemapdb, shipped with
  QEMU) for the USB HID to Sun Type 5 key table in `keymap.hh`, used under
  its BSD-3-Clause terms (`LICENSES/BSD-3-Clause-keycodemapdb.txt`).
- **Linux**. The DBRI model (`dbri.cc`) follows the register and command
  semantics in Linux's `sound/sparc/dbri.c` (Rudolf Koenig, Brent Baccala,
  Martin Habets). The CG14 model (`cg14.cc`) uses the register layout in
  Linux's `drivers/video/fbdev/cg14.c` (David S. Miller). Only behaviour was
  taken; no driver code is in this tree.
- **NetBSD**. Its CG14 driver documents the pixel-depth modes `cg14.cc` uses.
- **OpenBIOS**, whose sparc32 firmware boots Linux here.
- **Sun's OpenBoot PROM 2.25** for the SS-10/20. It is Sun's proprietary
  code and is not in this repository.
- **Texas Instruments and Sun's manuals**: the Viking (TMS390Z50) user
  documentation, the SPARC Architecture Manual Version 8 and the SPARC MBus
  interface specification. The SRMMU and its fault reporting follow them.
- **libchdr** (Romain Tisserand, BSD-3-Clause, with its bundled zlib, zstd
  and LZMA SDK) reads MAME CHD disk images (`libchdr/`).
- **capstone** (Nguyen Anh Quynh and contributors) for the disassembler, and
  **Boost** for option parsing and checkpoints.

## How this tree was kept clear of license problems

The goal is that the C++ models say plainly where they came from and that
no GPL or LGPL code is in the tree.

- A provenance scan compared the sources against the open-source projects
  they might draw on (QEMU, Linux, NetBSD, MAME, glibc). It used shared code
  n-grams, comment phrases and identifiers, then read each candidate pair
  side by side.
- Two LGPL-derived pieces turned up:
  - `osx_elf.h`, a copy of glibc's `elf.h` used only on macOS. It was
    removed; macOS builds use MacPorts' libelf instead.
  - `mmu_bus_error()` in `interpret.cc`, which followed QEMU's
    `sparc_raise_mmu_fault`. It was rewritten clean-room: a fresh agent that
    had never seen the old body wrote the new one from the Viking manual and
    SPARC V8 Appendix H, running the old binary only as a black box.
- `scsi.cc`, the SCSI disk and CD-ROM target, had been written to follow
  QEMU's LGPL `scsi-disk.c`. It was rewritten clean-room the same way, from
  the SCSI-2 standard, against a compiled, run-only oracle of the old model.
  It keeps the identity strings OSes and existing disk labels already know
  ("QEMU HARDDISK"), which are behaviour, not code. The record is
  `docs/scsi-cleanroom-provenance.md` in superdupersparc, which shares this
  model.
- The MIT ports from QEMU were already in the tree. They now carry QEMU's
  notices and copyright holders.

## License

BSD 3-Clause (`LICENSE`), except the QEMU-derived device models, which keep
QEMU's MIT license (`LICENSES/MIT-QEMU.txt`), `keymap.hh` (keycodemapdb,
BSD-3-Clause) and the bundled `libchdr/` (its own licenses).
