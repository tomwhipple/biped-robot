# pi/ — the biped's Pi, set up from this repo

The Pi 4B (`biped.local`, Debian 13, Raspberry Pi OS Lite) is brought into a usable state by idempotent
scripts here, never by a command typed once. Each script sets one thing up and reports it; with
`--check` it only reports (no sudo, no change). Run `make pi-setup`, reboot, then `make pi-check`.

The daemon that will run here, the control board's single commander and the biped on the lab's bus, is
`bipedd`: see [bipedd/README.md](bipedd/README.md).

| script | sets up | why |
|---|---|---|
| `board-uart.sh` | the header UART (GPIO14/15, `/dev/serial0`), the link to the ESP32 control board's UART0, 115200 8N1: the serial console is removed from `cmdline.txt`, no getty on it, `enable_uart=1` and `dtoverlay=disable-bt` under `[all]` in `config.txt` | with the control board on the header, the Pi's boot messages and login prompt would be typed into the firmware's command line; `disable-bt` puts the PL011 on the header (the mini UART's baud rate follows the core clock). Takes effect at the next boot. Reports whether `robot` can open the port (group `dialout`), changes nothing about it |
| `board-journal.sh` | the journal on the SD card across power cycles (`/etc/systemd/journald.conf.d/50-biped.conf`: at most 200M, 1G kept free, one month, synced every 30 s) | the robot is switched off at its battery without a shutdown; the default journal is in memory and is gone at the next boot |
| `board-time.sh` | the clock from the lab server (`timesyncd-lab.conf` as `/etc/systemd/timesyncd.conf.d/50-lab.conf`) | every lab machine takes its time from mira. Installed only when systemd-timesyncd is the Pi's NTP client and the lab server answers an SNTP query with synchronised time |
| `board-buslibs.sh` | `libprotobuf32t64` (apt) and `libzenohc` 1.10.2 from a reviewed `.deb` | the robot's daemon needs both. The `.deb`'s sha256 must equal the pin in `zenoh-lib.pins` before `dpkg -i`, and `/usr/lib/libzenohc.so` must then be the pinned file (16792256 bytes, the one the rover's cross-build links against). Refuses while the `.deb` pin is the placeholder. Never downloads |
| `setup.sh` | runs the four in this order, goes on past a failure, prints one summary line each, exits 1 if any did not finish set up | refuses (exit 66) on a machine that is not a Raspberry Pi |

Before `board-uart.sh` first changes `cmdline.txt` or `config.txt` it keeps the original beside it as
`cmdline.txt.pre-board-uart` and `config.txt.pre-board-uart` (once, never overwritten). If the Pi does not
boot, put the SD card in another machine (the boot partition is FAT and readable anywhere) and copy each
`.pre-board-uart` file over the file it is named after.

`board-buslibs.sh` enforces the dependency review's conditions (`claude-runs/reviews/biped-robot-394-zenoh-pi.review.md`):
libzenohc is checked right after `dpkg -i` (status, version, architecture, `dpkg -V`, file size, hash, mode,
owner) and purged again if any check fails; it is then held with `apt-mark` and every later run re-checks it.
libprotobuf32t64 is installed only after `apt-get -s` shows that one package and nothing else.

## Make targets (`mk/pi.mk`)

- `make pi-sync` copies `pi/` to `~/$(PI_DIR)/pi` on `$(PI_HOST)` by checksum.
- `make pi-setup` syncs, then runs `pi/setup.sh` there. `ZENOH_DEB=<path>` copies that `.deb` over first and
  hands it to `board-buslibs.sh`.
- `make pi-check` runs each script's `--check` by piping it over ssh; nothing on the Pi changes. It ends
  with one summary line (`pi-check: uart ok, journal ok, time NOT set up, buslibs ok`) and exits 1 if any item
  is not set up. The time item stays "NOT set up" until the lab server answers with synchronised time
  (tomwhipple/robo-control#44); `make pi-setup` then installs the drop-in, and until then the Pi's clock follows
  Debian's NTP servers, which the report says.

`PI_HOST` (default `biped.local`; `user@host` works), `PI_DIR` (default `biped`) and `PI_SSH` (default
`ssh`) are variables, so no ssh config entry is needed:

```
make pi-setup PI_HOST=claw@biped.local PI_SSH='ssh -i ~/.ssh/biped_ed25519 -o IdentitiesOnly=yes' ZENOH_DEB=/path/to/the-reviewed.deb
```

## Exit codes

| script | 0 | 1 | 2 | 3 | other |
|---|---|---|---|---|---|
| `board-uart.sh` | set up and live | not set up | set up, **reboot needed** | | 64 bad argument |
| `board-journal.sh` | drop-in installed and `/var/log/journal` exists | otherwise | | | 64 |
| `board-time.sh` | drop-in installed and matching | not installed, or it did not take | systemd-timesyncd is not the NTP client; nothing changed | the lab server does not answer with synchronised time; nothing changed (set-up mode) | 64 |
| `board-buslibs.sh` | both libraries installed, libzenohc matches its pin | missing or wrong: no `.deb` given, wrong `.deb` hash, installed file not the pinned one | | refused: the `.deb` pin is the placeholder | 64 |
| `setup.sh` | every script exited 0 | at least one did not | | | 64 bad argument, 66 not a Raspberry Pi |

## Tests

`tests/test_pi_setup.py` runs every script against scratch files with recording stubs for `sudo`,
`systemctl`, `apt-get`, `dpkg` and the SNTP probe; it needs no Pi, root or network. The scripts read test-only
environment variables (`BOARD_UART_CMDLINE`, `BOARD_TIME_PROBE`, ...) that redirect their paths; each script's
header lists its own.
