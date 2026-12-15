# DL002 Firmware

Zephyr application firmware for the MOKO DL002 temperature probe
(EFR32BG22C224F512GM32, PT100 sensor via HCT6911), built on Silicon Labs'
[Simplicity SDK for Zephyr](https://github.com/SiliconLabsSoftware/zephyr-silabs)
with Trackonomy's Zephyr fork. MCUboot is the bootloader.

This repository is the **West manifest repo** and the **root of the workspace**.
It owns the application code and the DL002 board definition, and pins the exact
Zephyr and Silicon Labs SDK versions we build against ([`west.yml`](west.yml)).
Zephyr, the SiLabs HALs, MCUboot and the other modules are **not** stored here:
`west update` clones them as sibling folders.

## Workspace layout

```
dl002-workspace/            # West topdir (just a folder)
├── .west/config            # created by west init; points at dl002/
├── dl002/                  # THIS repo (origin = TrackFW_Zephyr_DL002)
│   ├── west.yml            # manifest: pins zephyr + zephyr-silabs
│   ├── boards/moko/dl002/  # DL002 board definition
│   └── applications/dl002/ # the firmware
│       ├── VERSION         # firmware version
│       ├── prj.conf
│       └── src/            # app_config.h holds the main settings
├── zephyr/                 # Trackonomy's Zephyr fork  ┐
├── zephyr-silabs/          # SiLabs' manifest repo     │ pulled by
├── modules/                # hal_silabs, ...           │ west update
└── bootloader/mcuboot/     # MCUboot                   ┘
```

## First-time setup

* Install the [Zephyr IDE Extension Pack](https://marketplace.visualstudio.com/items?itemName=mylonics.zephyr-ide-extension-pack)
* Clone this repo inside a workspace folder:
  `git clone https://github.com/ananawaretrk/TrackFW_Zephyr_DL002.git dl002-workspace/dl002`
* Open VSCode with `dl002-workspace` as the root
* In the Zephyr IDE extension: install the Host Tools, then "Install Zephyr SDK" → 0.17.4 → only the `arm-zephyr-eabi` toolchain
* "Workspace Setup" → "Create new workspace in current folder" → "From Workspace Directory" → "Use west.yml"
* In a terminal: `west blobs fetch hal_silabs`
* Install Simplicity Commander and SEGGER J-Link (both on the `PATH`)

## Build

From `dl002-workspace/dl002`:

```sh
west build -b dl002/efr32bg22c224f512gm32 applications/dl002 -p --sysbuild \
  -d applications/dl002/build/dl002 -- -DBOARD_ROOT=$PWD
```

## Flash

> **Always mass erase before flashing.**
> New MOKO boards come with their own firmware, and old data left in flash can
> stop the tape from starting correctly. A mass erase also resets the tape to a
> new, asleep tape (activation is cleared).

Needs a J-Link on SWD with the RESET line connected, and a powered tape (battery or supply).

```sh
commander device masserase --device EFR32BG22C224F512GM32
commander flash dl002_vX.Y.Z.hex --device EFR32BG22C224F512GM32
```

From a build instead of a release file:

```sh
commander device masserase --device EFR32BG22C224F512GM32
west flash -d applications/dl002/build/dl002
```

* **New MOKO board won't connect** ("Could not connect to target device"):
  `commander device recover --device EFR32BG22C224F512GM32`, then flash.
* **Check what's on a tape** (read only):
  `commander verify dl002_vX.Y.Z.hex --device EFR32BG22C224F512GM32`

## Release hex

The build makes two images, MCUboot and the signed app. Merge them into one file for release:

```sh
commander convert applications/dl002/build/dl002/mcuboot/zephyr/zephyr.hex \
  applications/dl002/build/dl002/dl002/zephyr/zephyr.signed.hex \
  -o dl002_vX.Y.Z.hex
```
