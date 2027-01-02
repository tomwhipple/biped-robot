# pi/ — the biped's Pi, set up from this repo

The Pi 4B (`biped.local`, Debian 13, Raspberry Pi OS Lite) is brought into a usable state by idempotent
scripts here, never by a command typed once. Each script sets one thing up and reports it; with
`--check` it only reports (no sudo, no change). Run `make pi-setup`, reboot, then `make pi-check`.

The daemon that runs here, the control board's single commander and the biped on the lab's bus, is
`bipedd`: see [bipedd/README.md](bipedd/README.md). It is cross-built on the lab server and installed by
`make pi-deploy` ([below](#bipedd-cross-build-and-deploy)); nothing is compiled on the Pi.

| script | sets up | why |
|---|---|---|
| `board-uart.sh` | the header UART (GPIO14/15, `/dev/serial0`), the link to the ESP32 control board's UART0, 115200 8N1: the serial console is removed from `cmdline.txt`, no getty on it, `enable_uart=1` and `dtoverlay=disable-bt` under `[all]` in `config.txt` | with the control board on the header, the Pi's boot messages and login prompt would be typed into the firmware's command line; `disable-bt` puts the PL011 on the header (the mini UART's baud rate follows the core clock). Takes effect at the next boot. Reports whether `robot` can open the port (group `dialout`), changes nothing about it |
| `board-journal.sh` | the journal on the SD card across power cycles (`/etc/systemd/journald.conf.d/50-biped.conf`: at most 200M, 1G kept free, one month, synced every 30 s) | the robot is switched off at its battery without a shutdown; the default journal is in memory and is gone at the next boot |
| `board-time.sh` | the clock from the lab server (`timesyncd-lab.conf` as `/etc/systemd/timesyncd.conf.d/50-lab.conf`) | every lab machine takes its time from mira. Installed only when systemd-timesyncd is the Pi's NTP client and the lab server answers an SNTP query with synchronised time |
| `board-buslibs.sh` | `libprotobuf32t64` (apt) and `libzenohc` 1.10.2 from a reviewed `.deb` | the robot's daemon needs both. The `.deb`'s sha256 must equal the pin in `zenoh-lib.pins` before `dpkg -i`, and `/usr/lib/libzenohc.so` must then be the pinned file (16792256 bytes, the one the rover's cross-build links against). Refuses while the `.deb` pin is the placeholder. Never downloads |
| `board-wifi.sh` | nothing: it only checks that the Wi-Fi profile is a NetworkManager keyfile on the card (root's, 0600) that connects by itself, that none comes from netplan or is in use from memory only, that no netplan file or keyfile is empty, and that cloud-init writes no network config | NetworkManager rewrites its netplan file at every start, and a power cut during that write empties it: the Pi then never joins the network again ([below](#the-wi-fi-profile)) |
| `setup.sh` | runs the five in this order, goes on past a failure, prints one summary line each, exits 1 if any did not finish set up | refuses (exit 66) on a machine that is not a Raspberry Pi |

Before `board-uart.sh` first changes `cmdline.txt` or `config.txt` it keeps the original beside it as
`cmdline.txt.pre-board-uart` and `config.txt.pre-board-uart` (once, never overwritten). If the Pi does not
boot, put the SD card in another machine (the boot partition is FAT and readable anywhere) and copy each
`.pre-board-uart` file over the file it is named after.

`board-buslibs.sh` enforces the dependency review's conditions (`claude-runs/reviews/biped-robot-394-zenoh-pi.review.md`):
libzenohc is checked right after `dpkg -i` (status, version, architecture, `dpkg -V`, file size, hash, mode,
owner) and purged again if any check fails; it is then held with `apt-mark` and every later run re-checks it.
libprotobuf32t64 is installed only after `apt-get -s` shows that one package and nothing else.

## The Wi-Fi profile

The Pi's Wi-Fi is a NetworkManager keyfile, `/etc/NetworkManager/system-connections/<ssid>.nmconnection`
(root, 0600), which is written only when the profile changes. Raspberry Pi OS's own arrangement, a netplan
file that NetworkManager rewrites at every start, does not survive a robot that is switched off at its
battery: a power cut before the write reaches the card leaves the file at 0 bytes, and with it goes the
only Wi-Fi profile (tomwhipple/biped-robot#87). `/etc/cloud/cloud.cfg.d/99-robot-no-network-config.cfg`
(`network: {config: disabled}`) keeps cloud-init from writing a netplan file again.

**Who owns the fix:** Tom's Ansible play `robot-pi.yml` (`~/ansible` on his machine, not in this repo). It
makes the keyfile, moves the netplan files away and turns cloud-init's network config off. `make pi-setup`
and `make pi-check` only check (`board-wifi.sh`) and say what is wrong; they never open a netplan file or a
keyfile, so they cannot print the password, and cannot see a keyfile whose size is right and whose content is
not (the script's header lists what it cannot tell). When the check fails, run the play while the Pi is still on the
network. A Pi that no longer joins it needs the same three changes made on its SD card in another machine.

## Make targets (`mk/pi.mk`)

- `make pi-sync` copies `pi/` to `~/$(PI_DIR)/pi` on `$(PI_HOST)` by checksum.
- `make pi-setup` syncs, then runs `pi/setup.sh` there. `ZENOH_DEB=<path>` copies that `.deb` over first and
  hands it to `board-buslibs.sh`.
- `make pi-check` runs each script's `--check` by piping it over ssh; nothing on the Pi changes. It ends
  with one summary line (`pi-check: uart ok, journal ok, time NOT set up, buslibs ok, wifi ok`) and exits 1 if
  any item is not set up. The time item stays "NOT set up" until the lab server answers with synchronised time
  (tomwhipple/robo-control#44); `make pi-setup` then installs the drop-in, and until then the Pi's clock follows
  Debian's NTP servers, which the report says.

`PI_HOST` (default `biped.local`; `user@host` works), `PI_DIR` (default `biped`) and `PI_SSH` (default
`ssh`) are variables, so no ssh config entry is needed:

```
make pi-setup PI_HOST=claw@biped.local PI_SSH='ssh -i ~/.ssh/biped_ed25519 -o IdentitiesOnly=yes' ZENOH_DEB=/path/to/the-reviewed.deb
```

## bipedd: cross-build and deploy

`make deploy` is the policy's (into the firmware); the Pi's are `pi-deploy` and `pi-deployed`. They follow
rover-bot's `make deploy`/`make deployed` for `roverd`, for one program.

**The cross-build** (`pi/cross/`, `mk/cross.mk`) runs on the lab server, never on the Pi:

- the container is rover-bot's reviewed cross image, pinned by ID in `cross/image.pin` (Debian 13 arm64 cross
  toolchain, the Pi's release). It is built in the rover repo (`make cross-image` there); this repo never
  builds or pulls one and refuses any other;
- zenoh-c and zenoh-cpp 1.10.2 are the rover's release zips in `~/.cache/rover-bot/cross-dl` (its
  `make cross-fetch`), checked against `cross/zenoh.pins` before every use and never downloaded here. The
  libzenohc they unpack to must be the file `zenoh-lib.pins` pins on the Pi;
- `docker run --network none`, the checkout and robo-control's `core/` and `schemas/` read-only;
- `cross/check-binaries.sh` checks the binary: aarch64, its NEEDED libraries within `cross/allowed-needed.txt`
  (the Pi's libc, libstdc++, libgcc_s, libprotobuf32t64 and the pinned libzenohc), no RPATH or RUNPATH, symbol
  versions the Pi's libraries define (`cross/pi-verdef/`, `cross/pi-abi.txt`);
- `build/pi/` gets `bipedd` and `manifest`: both commits, whether either tree was dirty, bipedd's version,
  the image, the toolchain, and the binary's sha256.

**On the Pi**, `pi/deploy.sh` (run there by `make pi-deploy`, as the login user with sudo) installs:

| file | from | |
|---|---|---|
| `/usr/local/bin/bipedd` | the cross-build | root:root 0755, renamed into place; the one it replaces is kept as `bipedd.prev` |
| `/usr/local/share/biped/manifest`, `deployed.env` | the manifest; the description commit | the manifest only after bipedd is up |
| `/etc/systemd/system/bipedd.service` | `bipedd.service` | `User=robot`, `Restart=always`, `RuntimeDirectory=bipedd`, hardened; no `LD_LIBRARY_PATH`/`LD_PRELOAD` |
| `/etc/systemd/system/biped-halt.path`, `biped-halt.service` | the same names | the low-battery halt ([bipedd/README.md](bipedd/README.md#the-pis-low-battery-halt)): when `/run/bipedd/halt-request` appears, log it and power off |
| `/etc/biped.conf` | `biped.conf` | **only when the Pi has none**; an existing one is never overwritten or edited. As shipped it sets no board address: bipedd is on the bus and sends nothing |

Before it installs anything it checks the manifest (no note; not dirty unless `ALLOW_DIRTY=1`), the program's
sha256, size and `--version`, that `/usr/lib/libzenohc.so` is the pinned file, and that `ldd` (with no library
path or preload) resolves `libzenohc.so` to it. It runs `ldd` again on the installed program and starts nothing
unless that holds. It then enables and starts `biped-halt.path`, enables bipedd, restarts it, waits for it to
stay up (active, the same main PID a second later) and prints its first journal lines. If bipedd does not stay
up, the previous program and `deployed.env` are put back and bipedd restarted on them, and it exits 1. Run again
with nothing new, it changes nothing and calls no sudo; `deploy.sh --check` reports without changing anything.

```
make pi-deploy PI_HOST=claw@biped.local PI_SSH='ssh -i ~/.ssh/biped_ed25519 -o IdentitiesOnly=yes -o BatchMode=yes'
make pi-deployed PI_HOST=claw@biped.local PI_SSH='...'   # exit 0 only when the Pi runs this checkout's build
make pi-deploy-dry-run ...                               # print the commands, run nothing
```

To give bipedd the board, edit `/etc/biped.conf` on the Pi (`board_host = ...`; read the file's warning first:
bipedd becomes that board's only commander) and `sudo systemctl restart bipedd`.

## Exit codes

| script | 0 | 1 | 2 | 3 | other |
|---|---|---|---|---|---|
| `board-uart.sh` | set up and live | not set up | set up, **reboot needed** | | 64 bad argument |
| `board-journal.sh` | drop-in installed and `/var/log/journal` exists | otherwise | | | 64 |
| `board-time.sh` | drop-in installed and matching | not installed, or it did not take | systemd-timesyncd is not the NTP client; nothing changed | the lab server does not answer with synchronised time; nothing changed (set-up mode) | 64 |
| `board-buslibs.sh` | both libraries installed, libzenohc matches its pin | missing or wrong: no `.deb` given, wrong `.deb` hash, installed file not the pinned one | | refused: the `.deb` pin is the placeholder | 64 |
| `board-wifi.sh` | the Wi-Fi profile survives a power cut | it may not, or that cannot be told; nothing is changed | | | 64 |
| `setup.sh` | every script exited 0 | at least one did not | | | 64 bad argument, 66 not a Raspberry Pi |
| `deploy.sh` | installed and running (`--check`: nothing to do) | refused, failed (the previous program put back), or (`--check`) something to do | | | 64 |
| `deployed.sh` | the Pi runs this checkout's build | it does not (the last line says why) | | | |

## Tests

`tests/test_pi_setup.py` runs every script against scratch files with recording stubs for `sudo`,
`systemctl`, `apt-get`, `dpkg`, `nmcli` and the SNTP probe; it needs no Pi, root or network. The scripts read test-only
environment variables (`BOARD_UART_CMDLINE`, `BOARD_TIME_PROBE`, ...) that redirect their paths; each script's
header lists its own.

`tests/test_pi_deploy.py` (`make cross-test`) does the same for the cross-build and the deploy: `cross.sh` with
a stand-in docker, `deploy-send.sh` with stand-in ssh and rsync, `deploy.sh` and `deployed.sh` against a
scratch root with stubs for `sudo`, `systemctl`, `journalctl` and `ldd`, and the units' content. The real
cross-build is `make cross-build`, and the pre-push hook's `make cross-gate`, where the pinned image is present.
