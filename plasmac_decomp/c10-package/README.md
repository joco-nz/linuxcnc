# plasmac-c10

Out-of-tree build of the decomposed PlasmaC controller (C1-C10) for
LinuxCNC.

## Supported target

- LinuxCNC **2.10+**, uspace realtime only.
- 2.9 is not supported: the sources use the 2.10 HAL API (`real`/`bool`/`sint`
  pin types and 64-bit integer pins).

## Build

Requires the LinuxCNC development package (`halcompile`, headers,
`Makefile.modinc`):

```sh
make modules
```

## Install

The modules must live in LinuxCNC's `RTLIBDIR` (usually
`/usr/lib/linuxcnc`):

```sh
sudo make install
```

## Use

Replace in your QtPlasmaC HAL:

```hal
loadrt plasmac
addf plasmac servo-thread
```

with `hal/plasmac_c10_replace.hal` (adjust the `source` path if you install
elsewhere). Keep the rest of your existing netlist unchanged.

The link file is generated for the `servo-thread` name. For another thread:

```sh
python3 tools/gen_c10_links.py --thread <thread-name> hal/plasmac_c10_links.hal
```

The external `plasmac.*` pin surface matches the 2.10 baseline, except the
approved LA-05 change: `low-cut-volts` is `real` instead of `sint`.

## Example

`configs/` contains a complete QtPlasmaC metric sim configuration using the
C10 stack. `tests/smoke/` loads every module with the generated link file in a
HAL session.

## Packaging

A binary Debian package can be built with `dpkg-buildpackage -b -us -uc`.
The package depends on the exact `linuxcnc-uspace` version it was built
against; the version is supplied as `${linuxcnc:Version}` at build time.
