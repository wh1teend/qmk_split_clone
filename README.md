# split_clone

A QMK community module for RP2040 split keyboards: flash one half, and it copies its firmware to the other half over the split cable. No custom bootloader, no second USB plug.

Put either half into its boot ROM drive the usual way (`QK_BOOT` on the keymap, Bootmagic, double-tap reset) and drop the UF2 on `RPI-RP2`. When the halves are connected, the half with USB compares the CRC-32 of its firmware image with the other half's and, if they differ, streams the image over. Older or newer does not matter, only different. The other half stages it in spare flash, checks the CRC, that it was built for the same keyboard (`QMK_KEYBOARD`) and that the boot ROM could start it (stage 2 CRC, vector table), then copies it over its own firmware from RAM and resets.

Unofficial; not affiliated with Bastard Keyboards.

## Install

Add the repository under your userspace's `modules/` directory, in a namespace folder of your choice:

```sh
git submodule add https://github.com/wh1teend/qmk_split_clone modules/wh1teend/split_clone
```

and list it in the keymap's `keymap.json`:

```json
{
    "modules": ["wh1teend/split_clone"]
}
```

Both halves need firmware with the module once; flash them by hand the first time.

## Requirements

- RP2040 split keyboard with a working split RPC link (serial).
- Free flash at `0x100000`-`0x131000` for staging, and firmware up to 196 KB. Move it with `SPLIT_CLONE_STAGING_OFFSET` / `SPLIT_CLONE_STAGING_BYTES` in `config.h`: both must be multiples of 4096, the area must fit in `PICO_FLASH_SIZE_BYTES`, and must not overlap the wear-leveling store. The build fails otherwise.
- The module raises `RPC_M2S_BUFFER_SIZE` to 140 bytes unless the keyboard sets it.
- The clone RPC is pinned to split transaction 30 (`SPLIT_CLONE_RPC_SLOT`), so halves built from different keymaps or feature sets still reach each other. The build fails if earlier split transactions already reach that slot. A userspace that freezes the whole transaction table itself (and already puts a fencepost at 30) lists `RPC_ID_SPLIT_CLONE` in its own table with a fixed number and `#undef`s `SPLIT_TRANSACTION_IDS_MODULE_SPLIT_CLONE` before the enum is built.

## Lights

With RGB Matrix, both halves pulse blue while a clone runs, green for 3 seconds once it is done (`SPLIT_CLONE_DONE_LIGHT_MS`), and red when it failed. The USB half stays red until it restarts; the other half until the next attempt, or after 5 seconds without hearing from the sender mid-transfer.

## Risk

There is no bootloader behind the final copy. If the receiving half loses power during the few seconds it takes, it will not boot until it is flashed through its own BOOT button. Unchanged flash sectors are skipped to keep that window short.

## Debugging

With `CONSOLE_ENABLE = yes`, the USB half prints its sender state to the QMK console (`qmk console`) whenever the phase, result or attempt count changes, and once more 30 seconds after boot: own and other half's image ID, the last request and its status, bytes sent, and how many calls got a valid reply or failed. `not needed` with `failed calls` above zero and no replies means the other half never answered: it runs firmware without the module, or the split link drops the RPC.

## Link hardening

Stock QMK's split RPC target copies request lengths and transaction ids from the link without bounds checks. Since this module writes what arrives over that link into flash, it replaces those two target callbacks (`split_rpc_guard.c`) before the split link starts, and drops a malformed RPC instead of overrunning the shared buffers.

## Image adapters

The module only moves bytes: link, staging, retries, lights and log. What is sent, when a half wants it and how it gets installed come from an adapter (`split_clone.h`): `clone_image_size`, `clone_image_read`, `clone_image_id`, `clone_image_wanted`, `clone_image_valid` and `clone_install`.

The default, `split_clone_uf2.c`, sends the plain UF2 firmware, clones whenever the images differ and installs from RAM. A userspace with a bootloader of its own (signed packages, version checks) adds `OPT_DEFS += -DSPLIT_CLONE_ADAPTER_EXTERNAL` and implements those functions itself, for example sending the signed package, comparing versions and handing the staged package to the bootloader. The staging area stays where `SPLIT_CLONE_STAGING_*` puts it.

## Host tools

`split_clone_tx_report()` and `split_clone_tx_restart()` (`split_clone.h`) expose the sender's state and a restart; the userspace decides how a host reaches them, for example through a VIA custom value.

## Tests

```sh
make test
```

The core protocol (`split_clone_core.c`) is platform-free; the tests drive both halves with simulated flash and a lossy link: dropped, stale and corrupted messages, a stuck flash page, a wrong keyboard, an invalid image, a sender that disappears mid-transfer.

## License

GPL-2.0-or-later, like QMK.
