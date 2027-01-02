# bipedd: the Pi's commander of the link

`bipedd` runs on the biped's Raspberry Pi. It is the single commander of the
ESP32 control board, and it puts the biped on the lab's Zenoh bus the way
`roverd` puts the rover there. The bus side is robo-control's interface
(`docs/interfaces.md` there): the keys, the messages of
`schemas/robo_v1.proto`, and the control lease of `core/` (`robo::ControlLease`,
not reimplemented here). The board side is the link of
[docs/control-channel.md](../../docs/control-channel.md), spoken with the
firmware's own codec (`firmware/components/linkproto`).

It is built and tested on a desktop against the plant-free twin
`link/link_twin.py`. For the Pi it is cross-built on the lab server and runs
there as the systemd service `bipedd` (`make pi-deploy`; see
[On the Pi](#on-the-pi) and [pi/README.md](../README.md)).

## Building and testing

```sh
make bipedd             # build/bipedd/bipedd and its unit tests (BIPEDD_SANITIZE=1: build/bipedd-asan)
make bipedd-test        # unit tests, then the real binary against link_twin.py on loopback
make robo-control       # what robo-control's console needs: bipedd and the command envelope
make tidy-bipedd        # clang-tidy (make tidy runs it); cppcheck covers it via make cppcheck
make cross-build        # bipedd for the Pi (aarch64) into build/pi with its manifest (pi/README.md)
```

It needs:

- a robo-control checkout (`ROBO_CONTROL_DIR`, default `../robo-control`);
- zenoh-c and zenoh-cpp, protobuf and `protoc` (`CMAKE_PREFIX_PATH`;
  `~/.local/opt/robo-native` is used when it exists and the variable is unset);
- the generated command envelope (`make envelope`).

The pytest suite runs on robo-control's reviewed interpreter,
`$ROBO_CONTROL_DIR/.venv/bin/python`, and installs nothing.
`make bipedd-prereq` names whatever is missing.

The suite keeps every test off the lab's bus and off the LAN:

- every test gets its own `ROBO_NS`, scouting off, and a loopback listen endpoint;
- the twin binds 127.0.0.1 on ports the test reserved (`tests/ports.py` at the
  repo's root: no other test on the machine gets them).

## Command line

```
bipedd [--board HOST[:PORT] | --board-uart DEVICE] [--tlm-port N] [--wcli-port N]
       [--flight-port N|off] [--flight-bind ADDR] [--flight-from ADDR]
       [--robot-id ID] [--simulated] [--description-commit HASH]
bipedd --version
```

| option | meaning |
|---|---|
| `--board HOST[:PORT]` | the control board on the network (UDP); port default 4210. Overrides the conf file's board |
| `--board-uart DEVICE` | the control board on a serial device wired to its UART0 (the Pi's `/dev/serial0`; [Over the header UART](#over-the-header-uart)). Overrides the conf file's board; not with `--board` |
| `--tlm-port N` | the local UDP port the beacons arrive on (default 4211, where the firmware sends them) |
| `--wcli-port N` | the board's Wi-Fi CLI port (default 4213; [The board's command line on the bus](#the-boards-command-line-on-the-bus)) |
| `--flight-port N\|off` | the UDP port the board's flight records arrive on (default 4220), or `off`; over the conf file's `flight_port` ([Flight records on the bus](#flight-records-on-the-bus)) |
| `--flight-bind ADDR` | the IPv4 address that port is opened on (default every address; 127.0.0.1 for a board on a loopback address); over `flight_bind` |
| `--flight-from ADDR` | take flight records from this IPv4 address only; over `flight_from` |
| `--robot-id ID` | the bus id (default `biped`) |
| `--simulated` | `Info.simulated`: the board is a twin |
| `--description-commit HASH` | `Info.description_commit`: the commit of `robo/robot.json` |
| `--version` | `bipedd <git describe> (link vN)` |

The conf file is `/etc/biped.conf`, or the file `$BIPED_CONF` names (which
must then exist). It holds `key = value` lines; `#` starts a comment. The
keys are `board_host` (may be empty), `board_port` (1..65535), `board_uart`
(a device's absolute path, may be empty), `wcli_key_file` (the absolute path
of the board's Wi-Fi CLI key, may be empty: see [The board's command line on
the bus](#the-boards-command-line-on-the-bus)), `pi_halt` (`on`, the
default, or `off`: see [The Pi's low-battery halt](#the-pis-low-battery-halt)),
and `flight_port` (1..65535 or `off`), `flight_bind` and `flight_from` (an IPv4
address, may be empty: see [Flight records on the bus](#flight-records-on-the-bus)). The board
is `board_host` or `board_uart`, never both: both set exits 1. An unknown key
or a bad value exits 1, naming the file and line, even when `--board` or
`--board-uart` is given. Bad arguments exit 2.
The file the Pi gets when it has none is [pi/biped.conf](../biped.conf):
every key commented out.

**With no board address** from either source, bipedd is still on the bus
(Info, ControlState, State with mode `NO_LINK` and the flag `NO_BOARD`, and
one `NO_BOARD` event). It opens no socket or device and never sends a frame.

**One commander per board.** With a board address, bipedd takes
`flock(LOCK_EX|LOCK_NB)` on `bipedd-<host>-<port>.lock` (on a serial device,
`bipedd-serial<path>.lock`, `/` as `_`) in `$RUNTIME_DIRECTORY`, else
`$XDG_RUNTIME_DIR`, else `/tmp`. A second bipedd for the same board exits 1,
naming the lock.

The bus settings are robo-control's: `ROBO_NS`, `ROBO_ZENOH_MODE`,
`ROBO_ZENOH_LISTEN`, `ROBO_ZENOH_CONNECT`, `ROBO_ZENOH_SCOUTING`. The default
listen endpoint is `tcp/[::]:7447`, or a free port if that one is taken.

## On the Pi

`make pi-deploy` cross-builds bipedd on the lab server (`pi/cross/`, in
rover-bot's pinned cross image, no network) and installs it on the Pi as
`/usr/local/bin/bipedd`, run by `/etc/systemd/system/bipedd.service`
([pi/bipedd.service](../bipedd.service)): as `robot`, restarted 2 s after any
exit, with `RuntimeDirectory=bipedd` (`/run/bipedd`, where the one-commander
lock and the halt request live). The service sets no `ROBO_*` variable, as
`roverd.service` sets none on the rover: bipedd is on the lab's bus with
robo-control's defaults, namespace `robo`, peer mode, multicast scouting on,
listening on **tcp port 7447** on every interface. The console finds it as
"a robot on the network" by scouting; where multicast does not reach, connect
to it by address (`ROBO_ZENOH_CONNECT=tcp/biped.local:7447`, or the host
typed into the console). `make pi-deployed` reports what the Pi runs.

## Over the header UART

With `board_uart = /dev/serial0` (or `--board-uart`) bipedd reaches the board
through the 40-pin header: the Pi's UART (set up by `pi/board-uart.sh`) wired
to the ESP32's UART0, which the board's USB port also reaches. The board's
Wi-Fi can stay off. The link is the radio's, frame for frame
([control-channel.md](../../docs/control-channel.md#on-uart0)), and every rule
on this page holds as it does over UDP:

- **The device.** Raw 8N1 at 115200 baud, no flow control, no modem lines, no
  hang-up on close, and `TIOCEXCL`: nothing else (root aside) opens the device
  while bipedd has it. A device that cannot be opened at start exits 1, as a
  taken UDP port does. One that hangs up later (a USB adapter unplugged) is
  logged, closed and opened again every second; the link meanwhile goes
  `NO_LINK` as it would out of radio reach.
- **Frames out.** Each frame goes out after a `\n`, so it starts a line for
  the board's demux whatever came before it. A 24 B frame whose first 14 bytes
  would read as a 14 B frame on the stream is never sent; the next seq is
  (`encodeFrameNext`, on every transport).
- **Beacons in.** The board's UART0 also carries its boot log, the CLI's
  replies and its asynchronous lines. `BeaconStream` finds the beacons among
  them by magic, version and a length whose CRC checks, the longest such
  length once 75 bytes are in or the line has been quiet for 20 ms. Every other
  line is logged as `board: <text>`, at most 20 lines per 10 s. A boot banner
  there means the board restarted.
- **The leg odometry.** A `LEG_ODOM=1` board also sends its pose
  ([control-channel.md](../../docs/control-channel.md#the-leg-odometry-pose)),
  on this line only after `stat odom tether on`. bipedd counts the frames
  (`leg poses` in the statistics line) and logs each new epoch; it does not
  publish them, and they do not count as beacons.
- **The board's side.** UART0 beacons only while the loop runs (the 31 B
  frame) until a command frame arrives on it. From bipedd's first frame on,
  the board beacons bipedd at 10 Hz in every mode, benched too, with the
  blocks it asks for, as over the radio. So registration, `NO_LINK` and
  adoption work unchanged. A board armed from the tether before bipedd sent
  anything shows its 31 B beacons, and bipedd adopts it as armed.
- **One commander.** A console on the board's USB port is on the same UART0:
  the frames it would send count as commands (see [bipedd is the only
  commander](#bipedd-is-the-only-commander)), and it sees bipedd's beacons as
  binary among the CLI text.

Tested over a pseudo-terminal against `link/link_twin.py --pty`, which plays
the firmware's UART0 (`tests/test_serial.py`); no test opens a real serial
port.

## The board's command line on the bus

With the board on the header UART and its Wi-Fi off, the tether's CLI
(`stat`, `cal ...`, `track ...`, `tether`, `run`, `bench`, ...) shares UART0
with bipedd, so bipedd is the way to type on it. It carries the CLI as
robo-control's `cli` topic (its `docs/interfaces.md` section 12;
`python -m robo.cli_relay` there is a terminal for it). A board on UDP gets
its lines through its Wi-Fi CLI instead ([Over UDP](#over-udp-the-wi-fi-cli)).

- **In** (`cli/in`, `CliLine`): a line is relayed only from the controller
  holding control, only when that holder is a person (`ROLE_HUMAN`; an agent
  may not, as it may not arm), and not while a stop is latched. That rule is
  robo-control's lease (`ControlLease::accept_cli`); from the holder a line is
  a heartbeat. bipedd also refuses:
  - with no board configured (`NO_LINK`), or no beacon for 500 ms;
  - a board on UDP with no Wi-Fi CLI key (below);
  - a secret: `wcli key <hex>` and `wifi <ssid> <psk>`. The bus is recorded,
    so these are typed on the USB tether; the event names the line with the
    secret redacted;
  - a line that is empty, longer than the firmware's 192 characters
    (`linkproto::kMaxCliLine`; `Info.limits` `cli_max_line`), holds anything
    but printable ASCII, or starts `BM` (the board's demux would take it for a
    command frame);
  - over the header UART, `run`, and while the robot runs anything but a
    status read ([A relayed line is a tether line](#a-relayed-line-is-a-tether-line));
  - more than 10 lines in a second (text on the UART crowds out the frames).

  Every refusal is the event `CLI_DENIED`, naming the sender, the line's seq
  and why; nothing is written. `Info.limits` `cli` is `uart` or `wifi` when
  lines are relayed, else `none (...)` and why.
- **On the wire** (`cli_rules.hpp`): 24 line ends, the line, a line end, in
  one write finished before anything else goes out (at most 200 ms waiting
  for the device), so a line never lands inside a frame and a frame never
  inside a line. The leading line ends finish whatever the board's demux still
  holds, even a frame cut short, and are blank lines to it otherwise.
- **Out** (`cli/out`, `CliOutput`): the relayed line itself (`input`), then
  every text line the board prints (the ones logged as `board: ...`, which
  are still logged, at most 20 per 10 s), whoever holds control and whether
  anyone does. Each carries the sender and seq of the latest line relayed:
  the CLI does not say which line a reply answers, and its asynchronous lines
  (verdicts, link edges, the boot log) come between. The relayed line is
  logged too (`cli from <id> line <seq>: <text>`).

### A relayed line is a tether line

Over the header UART the CLI cannot tell a relayed line from one typed on the
USB port: `run` would arm the robot through the firmware's mode request, not
through bipedd's arm level `L`, and an armed robot's CLI takes any line. So
bipedd applies the Wi-Fi CLI's mode rule to what it relays there
(`cliModeProblem` in `src/cli_rules.cpp`; the board applies the same rule
itself to a line over Wi-Fi):

- **`run` is never relayed** (the first word, any arguments; words split at
  spaces and tabs, as the CLI splits them): `CLI_DENIED` "`run` is not
  relayed: ... arm with the `arm` channel (the console's ARM) instead".
  Arming is the holder's 0→1 on `arm`, so `L`, `State.flags` `ARMED` and the
  robot agree.
- **While the robot runs**, only the status reads go, the lines the board's
  Wi-Fi CLI takes armed (`wcli::classify(line, armed=true)`,
  `firmware/components/wcli/policy.cpp`): `help`, `stat`, `ntp`, and the bare
  `wifi`, `batt`, `rec` (or `rec status`), `cal` (or `cal show`), `balance`,
  `wcli`. Anything else (`torque off`, `move`, `pose`, `track play`, `bench`,
  `tether`, ...) is `CLI_DENIED` "the robot is armed: only status reads ...",
  with `L` and the beacon's mode. The robot runs when bipedd holds `L==1` or
  the latest beacon's mode is anything but `BENCH`, the firmware's own
  "armed" for its Wi-Fi CLI (a `run` typed on the USB tether arms it with
  `L` 0). Bench it with the console's DISARM or a Stop.
- **Benched**, every other line goes as on the tether: `track play`,
  `cal set`, `pose`, `tether`, `bench` ... move or change the robot exactly
  as typed there. The robot's bench-only checks are the firmware's; bipedd
  adds none. Treat the relay as the tether: a person at the keyboard, the
  robot in view.

A `bench` typed on the USB tether while bipedd holds `L==1` still benches the
robot: bipedd sees `BENCH` and drops `L` ("The robot benches itself" under
[Bus → link](#bus--link)), with `BENCHED`, so the next 0→1 is a fresh edge.
The tether's own rules hold too (see "The tether's CLI" above): with bipedd
the board's commander, a `run` typed on the USB port is a run under bipedd's
frames; the holder's intents then go out with `ARM` low and `ENABLE` off
until a 0→1 on `arm` (a `run` request to a running robot), and its 1→0 then
benches it.

### Over UDP: the Wi-Fi CLI

With `board_host`, a line goes to the board's authenticated Wi-Fi CLI (UDP
4213, `--wcli-port`; [docs/wifi-cli.md](../../docs/wifi-cli.md)) over the
session protocol of `link/wcliproto.py`, with the firmware's own codec
(`firmware/components/wcli`) in `src/wcli_client.cpp`:

- **The key.** `wcli_key_file` in the conf file names a file holding the key
  the board was provisioned with, 64 hex digits (`tools/wcli.py --keygen`
  makes one), readable by the service's user and by nobody else (mode 600 or
  stricter; a file open to group or others is refused). With no key, or one
  that cannot be read, bipedd still runs, logs `CLI lines to the board are
  refused: ...` and refuses every line; `Info.limits` `cli` says why.
- **One client.** The board pairs one client at a time, the latest HELLO
  wins: a line through bipedd takes the session from a `tools/wcli.py` or
  `tools/wcli_bridge.py` open elsewhere, and theirs takes it back (a line of
  bipedd's in flight then ends `CLI_LOST`).
- **Each line runs at most once.** The session is opened for the first line
  (HELLO, CHALLENGE, a fresh session each time), a line is sent with the next
  seq and re-sent until the board has it, cancelled if it is not taken within
  3 s. One line runs at a time; up to 8 more wait behind it, a ninth is
  refused. The session stays open 30 s after the last line, so the board's
  asynchronous lines still come back; then it is let go.
- **Out.** The board's output comes back on `cli/out` in its order and is
  logged as `board (wifi): ...` (at most 20 lines per 10 s). Here the board
  says which command a chunk answers, so each line carries the sender and seq
  of the line it answers (asynchronous output: the line sent last).
- **What did not run.** `CLI_DENIED`: no session within 3 s (the board off
  the network, a different key, its Wi-Fi CLI off), not taken in time, or the
  board refused the line. The board's own refusals are the firmware's
  (`firmware/components/wcli/policy.cpp`): bench-only commands, the tether-only
  ones, and anything but status reads while armed; its reason comes back on
  `cli/out`. `CLI_LOST`: the session ended or the board stopped answering
  while a line was in flight; it may have run.

Over Wi-Fi the board applies the mode rule of
[A relayed line is a tether line](#a-relayed-line-is-a-tether-line) itself:
its CLI never takes `run`, and while the robot is armed only status reads (so
no `bench` either). Benched, `track play`, `pose`, `move` and the like move
the robot as on the tether.

Tested against `link/link_twin.py --pty`, whose CLI is a stand-in (it
answers `tether`, and every other line as unknown; its `run` control plays
a `run` typed on the USB tether), and over UDP against
`wcli_twin` (`firmware/host/wcli_twin.cpp`: the firmware's session code and
policy, a stand-in CLI that answers `ping`), built beside bipedd:
`tests/test_cli.py`.

## Flight records on the bus

The board's flight recorder (`firmware/main/flight_rec.h`,
[docs/flight-recorder.md](../../docs/flight-recorder.md)) sends one UDP datagram
per control tick, its events and a hello every second to the host its `rec <ip>`
names, port 4220. With the Pi's address there (`rec <the Pi's address>`, typed
over the tether or through the bus's `cli/in`), bipedd takes each datagram and
publishes it on `robot/<id>/flight` as a `FlightRecord` (robo-control
`docs/interfaces.md` section 13): `data` every byte, unparsed; the header's
source time this Pi's clock when it arrived (what `tools/flight_collector.py`
writes as the receive time); `sender` the address it came from. The lab's logger
records it with the session, and `tools/flight_export.py` turns a session back
into the collector's `.frec` files (below). bipedd decodes nothing: a datagram
of 1 to 576 bytes (the firmware's largest packet, `flightrec::kMaxPacket`) is
published as it came, whatever it holds; an empty or a longer one is dropped.

**Where.** UDP `flight_port` (default 4220; `--flight-port`), on `flight_bind`
(default every address, so the board's Wi-Fi reaches it; 127.0.0.1 when the
board is on a loopback address, a test). Off with `flight_port = off`, and with
no board configured. A port that cannot be opened (a flight collector running on
the same machine) leaves bipedd running without it; the log and `Info.limits`
`flight` say why.

**Whose.** No host on the network puts records into a session unseen:

- the board on UDP (`board_host`): only datagrams from the board's own address
  (its host resolved, again every 2 s while it does not resolve), any source
  port. Anyone else's are dropped and counted, and each new address is announced
  once with `FLIGHT_REFUSED`;
- the board on the UART (`board_uart`): bipedd does not know the board's Wi-Fi
  address, so datagrams from any address that reaches the socket are taken. Each
  carries its `sender`, and each sender not heard from before is announced with
  `FLIGHT_SENDER`: the first as info, a different one as a warning naming the
  last. `flight_bind` keeps it to one interface;
- `flight_from = <address>` (`--flight-from`) takes them from that address only,
  in either case.

At most 32 senders are remembered; past that one more `FLIGHT_SENDER` says so
and none is announced again.

**Counted** in `Info.limits` (every 2 s) and the 10 s log line:
`flight_received` (every datagram on the port), `flight_published`,
`flight_dropped_size` (empty or over 576 bytes), `flight_dropped_sender` (not
from the address taken), `flight_publish_failed` (the publish returned an error;
a drop on congestion is Zenoh's and not seen here, but every record carries the
board's own sequence number, so any loss shows as a hole in the export's
summary). `flight` says where they are taken from (`udp 0.0.0.0:4220 from
192.168.2.90 (the board)`, `... from anyone (the board is on the UART ...)`,
`off (...)`), `flight_port` the port, `flight_sender` the latest sender.

**Back to `.frec`.** On robo-control's interpreter, with its checkout at
`ROBO_CONTROL_DIR` (default the one beside this repo's main checkout):

```sh
$ROBO_PY tools/flight_export.py ~/robo-sessions/<session>     # -> <session>/frec/
```

writes, from the session's `bus.mcap`, the files `tools/flight_collector.py`
would have written for the same datagrams with the same receive times: it feeds
them to the collector's own writer, so the names, the `.frec` bytes and the
`summary.json` are the same, split by the same rules (a robot reboot, 30 s of
silence: `--split-gap`, `--no-split-on-boot`). The metadata's `host` is the
receiving host (the robot's `Info.hostname`: the Pi) and its `port` bipedd's
flight port; the creation stamp is the first record's receive time, as the
collector's. Only what the session holds is there: the logger records while there
is activity, with 5 s of pre-roll. `tools/flight_reader.py` reads the files
unchanged. `tests/test_flight.py` puts the same datagrams through the collector's
writer and through bipedd, the bus, robo-control's logger and the export, and
compares the files byte for byte.

The link twin sends flight records with `--flight HOST:PORT` (or `rec <ip>` on
its `--pty` stand-in CLI): a ctrl record every control tick while armed, an idle
one at 10 Hz benched, a hello every second, in the firmware's wire format
(`tools/flightrec.py`, which the firmware's encoder is tested against byte for
byte), carrying the twin's own state. The biped's sim launch (`robo/robot.json`
`launch.sim`) points it at this bipedd on loopback, on a port of the run's own
(`--flight-port {port:flight} --flight-bind 127.0.0.1`), so a console session
against the twin records flight data end to end. The tests' other sender is
`frec_sender` (`tests/frec_sender.cpp`, built beside bipedd), real packets from
the firmware's own encoder (`firmware/components/flightrec`), sending exactly
what a test names.

## Structure

| file | what |
|---|---|
| `src/link_rules.{hpp,cpp}` | pure logic, no I/O. Channels and clamping, the arm-edge rule, frame building, adoption, the registration rule, the stop and home sequencer, the home watch, beacon-change events, names |
| `src/bipedd.{hpp,cpp}` | the adapter, roverd's pattern. A poll loop on a self-pipe and the transport. Zenoh callbacks only push into a mutex-guarded inbox; all logic runs on the main thread |
| `src/transport.{hpp,cpp}` | `Transport` (fd / send / receive / describe, and pendingMs for a stream) and its UDP and serial implementations |
| `src/beacon_stream.{hpp,cpp}` | pure: the board's beacons out of a serial byte stream that also carries text |
| `src/cli_rules.{hpp,cpp}` | pure: which lines go to the board's CLI (and over the UART, in which mode), their bytes on UART0, the rate |
| `src/wcli_client.{hpp,cpp}` | the board's Wi-Fi CLI session, a state machine with no I/O (link/wcliproto.py's client rules) |
| `src/conf.{hpp,cpp}` | the conf file, `--board` and `--board-uart` parsing |
| `src/flight.{hpp,cpp}` | the board's flight records: where to listen and whose to take (`planFlight`), the senders heard, the socket |
| `src/instance_lock.{hpp,cpp}` | the one-commander lock |
| `tests/test_units.cpp` | the pure logic (`bipedd_units`) |
| `tests/test_bipedd.py` | the real binary against `link/link_twin.py` |
| `tests/test_serial.py` | the real binary over a pseudo-terminal against `link/link_twin.py --pty` |
| `tests/test_cli.py` | the board's command line on the bus, against the same |
| `tests/test_flight.py` | the board's flight records on the bus, from `frec_sender` and from the link twin (`--flight`), and a recorded session's export against the collector's files |
| `tests/test_description.py` | `robo/robot.json` against robo-control's schema, its segment lengths (`geometry`) against the keys the console reads, and its launch recipe run end to end |

`link/client.{h,cpp}` is not linked. It pulls in the observation layer's
generated headers, and its `Link`/`Intent` are shaped for a keyboard console
that sends every 50 ms. bipedd uses `linkproto` directly and mirrors
client.cpp's rules, as described below.

## Bus → link

The daemon keeps one link arm level `L` and one E-stop level. Every frame it
sends carries the current `L` and the request bits `POSE|ATT|PWR`. Sequence
numbers start from the wall clock in milliseconds, as `tools/estop.py` does.
The watchdog rejects a frame less than 1000 below the last seq it applied,
so a restarted bipedd must not start again from 1.

**Adoption.** `L` and the E-stop level are adopted from the beacon, once,
before the first frame bipedd sends, and never again: after that only the
rules below move them. Re-adopting later could re-arm the daemon from a stale
beacon. The rule is `Intent::adopt()`'s table (control-channel.md, "Taking
control must not drop the robot"):

| beacon says | adopted |
|---|---|
| any state but `BENCH` | armed |
| `ESTOP` | armed + E-stopped |
| `BENCH` | disarmed |
| no beacon in the last 1 s | disarmed |

| input | what goes on the wire |
|---|---|
| `cmd/intent` from the holder (`lease.accept_intent`), no Home pending | exactly one command frame, at once. Motion channels absent → 0; hold channels absent → their last value. Values are clamped to the description's ranges, then by the codec. 14 B while the extras are at their defaults, 24 B otherwise |
| the same, while a Home is pending | nothing; it counts as a heartbeat (counted as "dropped while homing") |
| `arm` channel | the first relayed intent after a granted take only records the value. After that, 0→1 sets `L=1` and 1→0 sets `L=0`; the frame carrying the intent carries the edge |
| `cmd/stop` (anyone; `lease.stop`) | `STOP|ESTOP` with `ARM` and `ENABLE` clear (plus the request bits), 100 frames at 100 Hz, like `tools/estop.py`. `L=0`. The lease latches the stop: intents are dropped until the next granted take |
| `cmd/home` (`lease.accept_home`) | `HOME` with `ARM` clear for 8 frames at 20 Hz (400 ms), then one frame with `HOME` low. `L=0`; a held E-stop level stays (client.cpp `requestHome`). A Home is denied (`HOME_DENIED`, "a stop is still being sent") while the stop burst is still going out, about 1 s after a Stop, even after the holder has taken control again |
| release, lease expiry (3000 ms without the holder's intent), pre-emption | one stand frame (`ENABLE` off, motion zero, extras at their defaults, current `L`), then silence. The firmware's watchdog (STAND at 250 ms, RELAX at 5 s) does the rest |
| no beacon for 2 s, with a board configured, `L==0` and no E-stop level held | one registration stand frame (`ENABLE` off, `ARM` low); see "Registration" below |
| no beacon, `L==1` | nothing |
| `L==1`, and neither a beacon nor a sent frame for 10 s | no frame: `L=0`, the E-stop level cleared, event `BENCHED` |
| SIGTERM/SIGINT while holding the lease | one stand frame at the current `L`, then exit |

**Spacing.** The stop burst's and the home hold's frames are spaced from
the time each was actually sent: a frame that went out late is followed by a
full period, never a catch-up. The firmware's control loop takes the latest
command frame from a one-deep mailbox once every 20 ms, so two frames close
together are one frame to it; a catch-up after a stall could leave it seeing
only the falling `HOME` frame, and no edge (`Sequencer` in
`src/link_rules.hpp` gives the firmware's lines).

**ENABLE.** `ENABLE` is set exactly when `L==1`, the E-stop level is low,
and some channel is off its wire default after clamping. That means a
motion channel non-zero, or an extra (`crouch` ≠ 1, `lift`, `foot_dx`,
`foot_dz`) off its default. This is client.cpp's `Intent::frame`: the
watchdog applies the extras only under `ENABLE`, so a crouch held at zero
velocity is a command, not a stand. Without `ENABLE` the frame carries no
channel values. While E-stopped, a frame carries `ESTOP` and nothing else.

**The robot benches itself.** Suppose `L==1` and the beacon shows `BENCH`
more than 1.5 s after `L` rose. The cause can be a refusal, a fall, a flail,
`HOME` or a stop. bipedd then drops `L` to 0 and clears its E-stop level, as
client.cpp's `Intent::syncToRobot` does, so the next 0→1 from the holder is
a real edge. It publishes `BENCHED` with the bench diagnostic's verdict and
reason.

**The holder's arm record is forgotten** on every granted take, release,
expiry, pre-emption and Home. The crouch hold returns to 1.0 at the same
points.

### Registration

The board beacons only to the sender of its last valid command frame
(`firmware/main/wifi_link.cpp:170-174`). A daemon that hears nothing must
therefore send a frame to be heard again: at start, or after the board
restarted. The rule (`link_rules.cpp`, `registrationDue`):

- **With the ARM level low** (`L==0`, no E-stop level held), there is a
  board address, and there has been no beacon and no frame for 2 s: one
  stand frame, `ENABLE` off, `ARM` low.
  - It goes out at most once every 2 s.
  - It is never sent during a stop burst or a home hold.
  - It is not sent in the first 2 s after start, so a board still beaconing
    to this address is heard and adopted first.
  - A holder's intents, which produce frames and so beacons, make it
    unnecessary.
- **With the ARM level high** (`L==1`), nothing is sent unprompted, however
  long the silence. A holder's intents still produce one frame each.
  - A stand frame every 2 s would pet the watchdog of a robot the daemon
    cannot hear, for ever, if the link failed one way (frames arrive, beacons
    do not). The robot would never reach RELAX, the limp state the firmware
    wants for an unattended robot.
  - A stand frame reaching a robot already in RELAX would put its torque back
    on. Either way the daemon would originate a command nobody sent.
- **Arm silence.** `L==1` with neither a beacon nor a sent frame for
  `kArmSilentMs` = 10 s, twice the firmware's `RELAX_MS`, computed from
  `linkproto::kRelaxMs`. By then a live robot has gone limp by its own
  watchdog.
  - The daemon takes the robot as limp: `L=0`, the E-stop level is cleared,
    and it publishes `BENCHED` ("no beacon and no command for N ms").
  - It sends no frame at that moment. Registration then applies on its own
    schedule, so the next frame is an `ARM`-low stand.
  - To a board that restarted, that frame is harmless.
  - To a robot still up in RELAX, it is the 1→0 edge: a bench, with torque
    already off. "Benching a robot you cannot see is the right answer" (the
    adopt table).

## bipedd is the only commander

Once a board address is configured, nothing else may send command frames to
that board. That rules out `bimo_gui`, `bimo_tui`, `link/commander.py`,
`link/arm_script.py` and `link/verify_udp.py`. The reasons are in the
firmware:

- **One arm latch for every sender.** `ctrl_task.cpp:57` (`g_arm`) is fed
  every decoded frame from anyone (`ctrl_task.cpp:506`). `ArmLatch::update`
  (`linkproto/watchdog.cpp:98-108`) keeps one level and no sender identity:
  only the first frame since boot makes no edge.
  - Another commander whose `ARM` bit differs from bipedd's therefore puts
    edges on the wire. Its frames and bipedd's alternate in the latest-wins
    mailbox (`wifi_link.cpp:167`).
  - Each edge is a `run` or `bench` request, the same `cmdMode` call as
    typing `run` or `bench` on the tether (`shared.h:44-52`,
    `cli.cpp:5395`). A robot armed by one can be benched by the other
    mid-stride.
- **The beacon goes to the last commander only.** Each valid frame replaces
  the commander snapshot: address and requested blocks (`wifi_link.cpp:170-174`).
  - Another commander's frame takes the beacon. bipedd then sees `NO_LINK`,
    and while its `L` is low it registers again within 2 s, taking it back.
  - The two flip the beacon between them.
- **At start with no beacon, the daemon's first frame carries `ARM` low.**
  The adopt table says "no fresh beacon → disarmed". If another commander
  armed the robot (latch level 1), that frame is a 1→0 edge and benches it.
- **`tools/estop.py` stays safe to use from anywhere.**
  - Its default stop is `STOP|ESTOP` with `ARM` clear. `takeOperatorStop`
    takes it out of band (`app_main.cpp:71-76`, `wifi_link.cpp:163`): it never
    reaches the arm latch, the home latch or the watchdog.
  - It does take the beacon (`wifi_link.cpp:172`). bipedd sees `NO_LINK`,
    then gets the beacon back as above. With `L==1` that happens by the
    holder's next intent or, with no holder, after the arm-silence time.
- **The tether's CLI.**
  - *Benched (bench work):* a frame reaches only the arm and home latches
    (`ctrl_task.cpp:525`). A stand frame with `ARM` and `HOME` low makes no
    edge unless the latch's level is 1; then it is a `bench` request to a
    robot already benched. Edges are applied only between CLI lines, never
    in the middle of a bench bus command (`shared.h:44-52`). A holder's 0→1
    edge does arm the robot, between lines.
  - *Running after a typed `run`:* the watchdog is re-created at every run
    (`ctrl_task.cpp:448`). Until a frame arrives it reports STAND for ever
    (`linkproto/watchdog.cpp:53-58`).
  - Any frame, `ENABLE` off included, starts its clock
    (`ctrl_task.cpp:526`): STAND at 250 ms, then RELAX at 5 s. In RELAX the
    loop goes limp (`ctrl_task.cpp:682-686`), and on a power-lite board the
    rail drops and the robot benches (`ctrl_task.cpp:695-705`).
  - So a tethered run is **not** unaffected. A registration frame from
    bipedd, sent because nobody commands the board, relaxes the robot 5 s
    later. Run bipedd with no board address (or stop it) while running the
    robot from the tether.
- **Power lite's rail guard.** On a power-lite board, a frame with `ENABLE`,
  `ARM` and `ESTOP` all clear is a "disabled command" (`ctrl_task.cpp:501`).
  It clears the rail guard's E-stop latch once the physical toggle is back at
  RUN (`railguard.cpp:148-150`). bipedd's stand and registration frames with
  `L==0` are such frames, as every console's stand is. Re-powering still
  needs a fresh arm.

## Link → bus

Keys: `<ns>/robot/<id>/{info,state,event,control/state,cli/out}` are published and
`{control/request,cmd/intent,cmd/stop,cmd/home,cli/in}` are subscribed.

**Info** goes out every 2 s and carries:

- `kind "biped"`, `robot_id`, `hostname`, `endpoints`, `simulated`,
  `description_commit`;
- `adapter_version` (`bipedd <git describe> (link vN)`);
- `firmware_version`: `link v2` once a beacon has arrived. The beacon carries
  the protocol version and no build id.

Its `limits` hold:

- `<channel>_min` and `<channel>_max` for every channel;
- `vx_fwd_min`, `vx_back_min`, `vy_abs_min` (the envelope's holes);
- `envelope_run`, `stale_ms`, `relax_ms`, `home_timeout_ms`, `arm_silent_ms`, `link_version`;
- `board` (`host:port`, the serial device's path, or `none`);
- `pi_halt` (`on`/`off`) and `halt_hold_ms`;
- `cli` (`uart`, or `none (...)`) and `cli_max_line` ([The board's command line on the bus](#the-boards-command-line-on-the-bus)).

**State** goes out once per decoded beacon (10 Hz). After 500 ms without a
beacon it goes out every 500 ms with mode `NO_LINK`. The header stamp is the
Pi's wall clock at receipt: the robot's `t_us` is 0 until its SNTP syncs.
`synced` is `robo::bus::clock_synced()`.

| field | from |
|---|---|
| `mode` | the link state: `LIVE`, `STAND`, `RELAX`, `ESTOP`, `VLAND`, `VSAFE`, `FALLEN`, `BENCH`; `NO_LINK` |
| `actuators` | the 17 joints of `robo/robot.json`, in wire order. `measured` in rad from the POSE block (`has_measured`). `commanded` and `applied` are unset: the link carries no joint commands. `active` is false for a joint whose `servo_err` bit is set |
| `sensors` | `up_x`, `up_y` (valid with the ATT block), `up_z`, `vbat` (servo-bus V), `pack` (INA219 V; valid when the power block came and `pack_mv` ≠ 0), `rail` (valid with `PWR_LITE` and `PWR_RAIL_VALID`), `batt_level` (0–3), `loop_late_pct` |
| `pack_v` | pack volts when valid, else `vbat` |
| `flags` | `NO_BOARD`. While `BENCH`, the diagnostic: `RUN`, `CAL_OK`/`NO_CAL`, and the verdict's name. The power block's `PWR_*` flags. `BATT_WARN`/`BATT_LANDING`/`BATT_SAFE`. `SERVO_ERR`. Then `ARMED` (`L==1`), `ESTOP`, `STOPPED` (a stop is latched), `HOMING` |
| `firmware_link_age_ms` | ms since the last beacon (-1: none yet) |
| `last_intent_seq` | the last relayed intent's header seq |
| `at_home` | the diagnostic says `DISARMED_HOME` |

**ControlState** goes out on every lease change and every 500 ms.

**Events** are published reliably:

| code | when |
|---|---|
| `READY`, `SHUTDOWN` | start (once a subscriber can hear it), SIGTERM/SIGINT |
| `NO_BOARD` | at start, no board address configured |
| `CONTROL_TAKEN`, `CONTROL_DENIED`, `CONTROL_RELEASED`, `CONTROL_EXPIRED` | the lease, as roverd |
| `STOP` | a stop latched |
| `HOME`, `HOME_DENIED` | a Home accepted / refused |
| `HOMED` | the diagnostic reports `DISARMED_HOME` after the request |
| `HOME_TIMEOUT` | another home verdict (`HOME_NOT_REACHED`, `RAIL_DOWN`, …); no `DISARMED_HOME` within 20 s (the text names the last verdict seen, or "no verdict"); a stop during the Home; or no board configured |
| `ARMED`, `BENCHED` | every change of `L`, with why (the holder's edge, a stop, a Home, the robot benching itself with its verdict, or arm silence) |
| `NO_LINK`, `LINK_OK` | 500 ms without a beacon; beacons again |
| `LINK_STATE` | every link-state change, `OLD -> NEW` |
| `BENCH_REASON` | every change of the bench diagnostic's verdict or calibration bit, with its reason |
| `BATT_WARN`, `BATT_LAND`, `BATT_SAFE` | a rising battery-guard level, with the pack voltage |
| `PI_HALT` (warning) | the battery guard has stood at LANDING or SAFE for 5 s: the Pi's halt is requested (once per process; see below) |
| `SERVO_ERR` | a change of the servo error mask, naming the joints |
| `BOARD_RESTART` | a beacon in `BENCH` with no verdict after the board had been seen running, or after a verdict |
| `CLI_DENIED` (warning) | a CLI line refused, with the sender, its seq and why ([The board's command line on the bus](#the-boards-command-line-on-the-bus)) |
| `FLIGHT_SENDER` | flight records from an address not heard from before: info for the first, warning for another ([Flight records on the bus](#flight-records-on-the-bus)) |
| `FLIGHT_REFUSED` (warning) | flight records from an address they are not taken from, once per address |

A verdict counts for a Home only when it is new. It must differ from the
verdict shown at the request, come after `HOME_PENDING`, or arrive once
1.5 s have passed (control-channel.md, "Reset the servos").

## The Pi's low-battery halt

The pack's guard (`battguard` on the board, levels 0 OK, 1 WARN, 2 LANDING,
3 SAFE, in the beacon's power block) ends with the BMS or the operator
cutting the power. The Pi must have halted cleanly before that, or its SD
card is at risk. So:

- When **fresh** beacons (each within 1 s of the last) show the guard at
  LANDING or SAFE on every beacon for `kHaltHoldMs` = 5000 ms, bipedd writes
  `$RUNTIME_DIRECTORY/halt-request` (temp file + rename), one line:
  `battery guard LANDING (level 2) for 5000 ms, pack 10.512 V, <UTC time>`,
  and publishes the event `PI_HALT` (warning) with that line.
- A beacon below LANDING, or without the power block, ends the hold; a gap of
  1 s or more starts it again. No beacon, a stale beacon or no board address
  never raises it. It is raised at most once per process.
- On the Pi, the root units [biped-halt.path](../biped-halt.path) and
  [biped-halt.service](../biped-halt.service) see
  `/run/bipedd/halt-request`, write its line to the journal
  (`journalctl -u biped-halt`) and run `systemctl poweroff`. bipedd itself
  has no privilege to halt anything.
- A stale request cannot halt the Pi again at boot: `/run/bipedd` is
  bipedd's `RuntimeDirectory`, which systemd removes, with the request, when
  bipedd stops or restarts (no `RuntimeDirectoryPreserve=`), and `/run` is a
  tmpfs, empty at every boot.
- Without `$RUNTIME_DIRECTORY` (a desk run, the suite) bipedd writes nothing:
  it logs and publishes the event, saying no request was written.
- `pi_halt = off` in `/etc/biped.conf` turns it off, for bench work on a
  supply that reads low: bipedd then only logs that the Pi would halt.

Nothing about it changes what bipedd sends on the link.

## Counters

Every 10 s, and at exit, bipedd logs one line to stderr (the journal):

- frames sent by kind (intent, stand, register, stop, home) and send errors;
- beacons received;
- bad datagrams by reason (length, magic, version, CRC, state, wrong sender);
- intents relayed, dropped, dropped while homing, and unknown channels;
- CLI lines relayed and denied, and `cli/out` lines published;
- flight records received, published, and dropped by reason (size, sender,
  publish failure; also in `Info.limits`);
- with a Wi-Fi CLI key, that session's datagrams dropped for a bad tag and
  output chunks the board no longer held.
