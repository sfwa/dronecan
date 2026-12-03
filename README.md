# sfwa-dronecan

One C11 core and one Python package implementing DroneCAN, with the wire format written
down once and tested against the specification. MIT licence.

Status: DSDL compiler, schema blob, interpreter, generated fast path with views, size-based codec
selection, dronecan_dsdlc compatibility mode, the transport (chapter 4.1, CAN FD, redundant
interfaces), built-in node services, a libcanard compatibility shim, a bootloader transport
profile, and the Python package (a pydronecan-compatible `dronecan` API on the C core).

## Generating the library

```bash
PYTHONPATH=python python3 -m sfwa_dronecan generate -o out path/to/DSDL/uavcan path/to/DSDL/dronecan
```

This writes `out/dronecan.h` and `out/dronecan.c`: the core, copied verbatim, plus structs,
macros (including each type's 16-bit `_CRC_SEED`), generated encoders and decoders, and in the
full profile the schema blob and interpreter. With no `-t` options every type is included in
every direction.

Name the types an application uses and the directions it needs, and everything else follows:
nested types inherit those directions, unused types are left out, and the generated header
switches off core features no remaining type needs.

```bash
PYTHONPATH=python python3 -m sfwa_dronecan generate -o out --frame classic \
    -t uavcan.protocol.NodeStatus=encode \
    -t uavcan.protocol.file.Read=request:encode,response:view \
    path/to/DSDL/uavcan
```

Directions are `encode`, `decode` and `view` (decode with byte arrays pointing into the payload
instead of copied), joined with `+`, or `both`/`all`. `--config file.json` takes the same
settings as JSON (see `python/sfwa_dronecan/config.py`). `--profile bootloader` drops the
interpreter and schema, adds the minimal transport (`dc_tiny_*`), and uses no C library. An
anonymous bootloader node takes no service frames, and a newer single-frame transfer from the
stream it is reassembling ends that reassembly. A CAN FD bootloader takes classic frames too, but
a frame over 8 bytes must be marked `DC_FRAME_FLAG_FD`, as in the full transport; a classic
bootloader refuses every frame marked `DC_FRAME_FLAG_FD`, and both refuse IDs wider than 29 bits.
`--no-reflective` leaves out the value-list API (`dc_encode_values`, `dc_decode_values`) and the
schema's data type ID index (`dc_type_find`), which firmware calling the generated per-type
functions does not need: 448 B less for 20 types on the interpreter (Cortex-M0). It is the default
with `--dsdlc`, whose API never uses them.

```c
#include "dronecan.h"

struct uavcan_protocol_NodeStatus msg = { .uptime_sec = 42 };
uint8_t buf[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];
int32_t len = dc_encode_uavcan_protocol_NodeStatus(&msg, buf, true /* TAO: classic CAN */);
```

### Generated code or the interpreter

Each configured type is implemented by generated code (the default) or by the table-driven
interpreter (`--codec NAME=interpreter`); the API is the same either way. `select` builds both
for your target and keeps the smaller:

```bash
PYTHONPATH=python python3 -m sfwa_dronecan select --cc arm-none-eabi-gcc \
    --cflags "-Os -mcpu=cortex-m0 -mthumb" -t ... -w resolved.json -o out path/to/DSDL/uavcan
```

It writes the resolved configuration (`-w`, for `generate -c`) and/or the library (`-o`), and the
generated banner records the measurement. Once the interpreter is linked, its schema and offset
tables cover every configured type and each function is an inline call, so the answer is all or
nothing. On Cortex-M0 (`tools/measure_size.py`: encode and decode every part):

| Types | Generated code | Interpreter | Interpreter, `--no-reflective` |
| --- | --- | --- | --- |
| 6 node types | 3,094 B | 4,043 B | 3,803 B |
| 20 peripheral types | 11,020 B | 6,773 B | 6,273 B |
| All 126 standard types with IDs | 49,110 B | 17,749 B | 16,613 B |

The interpreter's tables cost 16 B per type, 1 B per field plus 8 B per distinct field shape in
the blob (fields repeat a few shapes: 116 serve the 719 fields of the standard set), and 6 B per
field in the offset table; its code is about 3 KB. `--names` adds type signatures and type and field names to the
blob for tools; firmware has the signatures as `_SIGNATURE` macros.

### Drop-in replacement for dronecan_dsdlc

`--dsdlc` adds dsdlc's API on top: per-type headers and `dronecan_msgs.h`, `X_encode(msg, buffer
[, tao])` and `X_decode(const CanardRxTransfer*, msg)`, the `_ID`, `_SIGNATURE` and `_MAX_SIZE`
macros, and the libcanard C++ wrappers (`cxx_iface`, behind `DRONECAN_CXX_WRAPPERS`) used by
`Canard::Publisher`, `Subscriber`, `Server` and `Client`. Compile with libcanard's `canard.h` on the
include path. Differences from dsdlc:

- An array longer than its maximum, or a union with an invalid tag, makes `X_encode` return 0
  instead of silently truncating.
- Where dsdlc departs from the spec (see `conformance/REPORT.md`), this follows the spec and the
  receive policy: out-of-range saturated values clamp instead of wrapping, the last structure in
  a TAO array uses TAO, trailing bytes on classic CAN and a partial last TAO item are accepted,
  and an empty payload that is only a TAO array of structures decodes. For in-range values of
  every standard type the bytes are identical to dsdlc's.
- Selecting one part of a service (`-t uavcan.protocol.GetNodeInfo=request:decode`) still
  generates both halves, encoder and decoder, since dsdlc's API and C++ wrappers have them.

### Transport and node services

The full profile includes the transport (`dc_node_*`): a state machine that takes received frames
with timestamps and fills a transmit queue the application drains per interface. It does no I/O,
reads no clock and never allocates; everything lives in one arena sized from the subscriptions.
`--services node[,allocation]` adds NodeStatus publishing, a GetNodeInfo server and the dynamic node
ID allocation client; `allocator` adds the centralized allocator server. Its table can be seeded
from storage (`dc_allocator_seed`); a seeded binding is not trusted on its own: when a node
announces on that ID, the allocator asks it for its unique ID before granting the ID again.
`on_allocated` reports every binding change, with an all-zero unique ID when a node ID loses its
binding (its unique ID moved, or a node reporting no unique ID holds it); the ID a unique ID moves
away from stays occupied until `dc_allocator_clear` or a restart. A full table grants nothing, and
the allocation client takes only node IDs 1 to 125. An all-zero unique ID (none set) is
granted nothing, since no binding could be recorded for it. A node that restarts (its uptime goes
back) or returns after `OFFLINE_TIMEOUT_MS` is asked for its unique ID again before its ID's binding
is trusted, since another device may have taken the ID; when the node on an ID never answers, the
ID stays occupied and its binding is dropped, as it is when the allocator has no request slots
(`pending_requests` 0) to ask with. The allocator keeps a NodeStatus session for
every node ID (`DC_ALLOCATOR_STATUS_SENDERS`, 127), since a node it cannot see could be given an ID
in use. `tid_slots` holds the transfer ID of each stream the node sends; a slot is reused only after
its stream has been idle for the 2 s transfer ID timeout (4.1), so `dc_publish` and `dc_request`
return `DC_ERR_FULL` when every slot is busy. A reply to a waiting `dc_request` that finds every
session of its subscription busy takes over a finished one (never one mid-reassembly), so asking
several servers in turn does not wait out the 2 s each sender otherwise keeps its session.
A node takes up to `DC_MAX_IFACES` interfaces and never more than 8 (interface sets are 8-bit masks).
A received frame longer than 8 bytes must have a length a CAN FD DLC gives (12, 16, 20, 24, 32,
48 or 64) and be marked CAN FD (`DC_FRAME_FLAG_FD`): drivers that carry frames over UDP or MAVLink
could pass others, and a long frame marked classic is refused rather than read as CAN FD (the
libcanard shim built with `CANARD_ENABLE_CANFD` refuses it as an incompatible packet).
Reception follows chapter 4.1's transfer ID rule exactly: on one interface any start frame but a
repeat of the previous transfer ID starts a new transfer, so a sender that restarts its counter is
followed at once. The rule relies on CAN keeping one interface's frames in order; on a link that
reorders them (UDP multicast, a virtual bus with reordering) a late, older transfer is delivered.
The 2 s transfer ID timeout counts from a transfer's first frame, as in 4.1, libcanard and libuavcan,
so a multi-frame transfer whose frames span more than 2 s is dropped (on CAN that takes a bus
starved for seconds; over a slow MAVLink link it limits the longest transfer).

```c
static dc_services_t svc;                       /* fill svc.info: name, versions, unique ID */
static const dc_subscription_t subs[] = {
    DC_SERVICES_SUBSCRIPTIONS(&svc),
    {DC_TRANSFER_MESSAGE, UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_ID, UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_CRC_SEED,
     UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_MAX_SIZE, 1, on_raw_command, NULL},
};
dc_node_config_t cfg = {.subscriptions = subs, .subscription_count = 3, .tx_capacity = 32, .tid_slots = 8};
dc_node_init(&node, &cfg, arena, sizeof arena);     /* dc_node_arena_size(&cfg) says how big */
dc_services_init(&svc, &node, now_us);
/* per received frame: dc_rx_frame(&node, &frame, now_us);
 * every ~10 ms: dc_node_tick(&node, now_us); dc_services_tick(&svc, now_us);
 * per interface: while ((f = dc_tx_peek(&node, iface, now_us))) { send f; dc_tx_pop(&node, iface); } */
```

`--dsdlc --canard-shim` also provides libcanard's API (`canard.h`: `canardInit`, `canardBroadcastObj`,
`canardHandleRxFrame`, `canardPeekTxQueue` and the rest) on this transport, so code written for
libcanard, including its C++ wrappers, builds without libcanard. As in libcanard, `canardInit`'s
arena becomes one pool of blocks shared by the transmit queue, receive sessions and reassembly
(plus one delivery buffer of `DC_CANARD_BUFFER_SIZE` bytes), so the shim accepts whatever
`should_accept` admits, many senders at once, and frees idle sessions on `canardCleanupStaleTransfers`.
Received payloads are contiguous, and reception follows chapter 4.1 (a repeated single-frame
transfer is dropped, where libcanard delivers it twice). A transfer sent without a deadline (or
without `CANARD_ENABLE_DEADLINE`) never expires, as in libcanard. The block pool is compiled only
with the shim (`DC_FEATURE_DYNAMIC`); native builds keep their fixed, pre-sized subscriptions.

In ArduPilot's AP_Periph (MatekL431-Periph, classic CAN; CubeOrange-periph, CAN FD) the shim and
generated code replace libcanard and dronecan_dsdlc unchanged:

| Board | Stock flash / static RAM | sfwa-dronecan flash / static RAM | DroneCAN code, stock → sfwa |
| --- | --- | --- | --- |
| MatekL431-Periph | 207,816 / 30,668 B | 208,328 / 30,868 B | 10,042 → 10,361 B |
| CubeOrange-periph | 304,372 / 125,120 B | 306,512 / 125,380 B | 9,974 → 11,948 B |

On CAN FD only the types whose last field is a TAO-eligible array get a second, TAO-aware codec,
which is where most of the difference there comes from.

### Other tools

`python3 -m sfwa_dronecan compat --old OLD_DIRS --new NEW_DIRS` reports changed signatures,
IDs and maximum sizes between two DSDL trees.

## Python

```bash
python3 conformance/run.py     # once: fetches the standard DSDL (or set SFWA_DRONECAN_DSDL)
pip install .                  # builds the C core into the wheel; extras: [serial], [python-can], [mavlink]
```

A build without the standard DSDL fails rather than produce a package that cannot import. An
sdist (`python3 setup.py sdist`) carries the C core and the DSDL, so wheels build from it alone.

The package installs `dronecan`, with pydronecan's API, so existing tools and scripts run
unchanged:

```python
import dronecan
node = dronecan.make_node('mcast:0', node_id=100)          # or slcan:/dev/ttyACM0, can0, mavcan:..., vbus:name
node.add_handler(dronecan.uavcan.protocol.NodeStatus, lambda e: print(e.transfer.source_node_id, e.message))
node.request(dronecan.uavcan.protocol.GetNodeInfo.Request(), 42, lambda e: print(dronecan.to_yaml(e)))
node.spin()
```

There is no Python serializer: every encode, decode and cast runs in the C interpreter through
`ctypes` (the value-list API), and the node frames and reassembles transfers with the C transport,
so Python and firmware share one implementation of the wire format. DSDL is parsed by the same
frontend the generator uses; vendor DSDL loads at run time with `dronecan.load_dsdl(path)` and
nothing in a definition is evaluated as code. A wheel ships the library prebuilt (one binary for
every Python version); from a checkout it is compiled on first use with the system C compiler
(`$CC` if set, read with shell quoting) into a per-user cache. On Windows that is `cl.exe` from a
developer prompt, else Visual Studio as setuptools finds it (as a pip build does), else gcc or
clang; a `$CC` of `cl` or `clang-cl` is given MSVC options.

What changes against pydronecan:

- Values are cast exactly as in C (pydronecan saturates int64 to 2^63, for example), received
  transfers pass the chapter 4.1 checks (a repeated single-frame transfer is dropped), and a
  transfer mixing CAN FD and classic frames is accepted. Messages compare equal by content and
  so, being mutable, are not hashable (pydronecan hashed them by identity).
- The standard `mppt` namespace loads by default along with the others.
- A static array is sent only with exactly its size: one left short (by `del`, `clear()` and so
  on) is an encode error instead of being padded; assigning a shorter list to the field pads it
  visibly. Compound elements are copied when stored in an array.
- `msg._payload(tao, strict=True)` raises instead of saturating or truncating.
- Nodes accept `clock=` (simulated time) and report `transport_stats()`.
- SLCAN needs no pyserial on Linux and macOS (termios); `vbus:` and `sfwa_dronecan.vbus` give
  an in-process bus with a simulated clock, seeded frame loss, duplication, reordering and bus
  errors, and attach C nodes built as shared libraries (`CNodeLibrary`). `make_node('vbus:name')` runs its node
  on the bus's clock unless given `clock=`.
- `dronecan.app` adds `param_client` and `firmware_update` to pydronecan's node monitor,
  allocator, file server and collectors; `sfwa_dronecan.aio` wraps a node for asyncio.

- The multicast driver (`mcast:`) honours `SITL_MULTICAST_IF_ADDR` as ArduPilot SITL does.
- When nobody drains the receive queue of the multicast or MAVLink driver, new frames are
  dropped and counted in a logged warning; the I/O process keeps running (pydronecan's dies).
- SLCAN records whose length does not match their DLC are refused, not parsed short.
- The multicast and MAVLink drivers send a frame again after reconnecting when its send fails,
  instead of dropping it.
- Automatic service handlers reply in the request's frame format (CAN FD or classic), not the
  node's default.
- The allocator records a different node found on an ID it allocated (one configured
  statically, say), so the node it was allocated to is given a free ID when it next asks. Its
  `dynamic_node_id_range` must be ordered and within 1..125 (ValueError otherwise). A unique ID
  found on another node ID is bound there only: the ID it left stays occupied, bound to no unique
  ID, until the table is cleared (as in the C allocator).
- Nodes receive payloads up to 65,472 bytes (CAN FD padding takes the rest), so vendor types
  loaded later are delivered too. `load_dsdl(..., exclude_dist=True)` adds to the exported
  namespaces instead of replacing them.
- A compound value assigned to a field is deep-copied (pydronecan's shallow copy shared nested
  values); DSDL type objects are never copied. An anonymous `Transfer`'s chosen discriminator is
  kept in its frames. `periodic()` refuses a period that is not positive. Log levels 4..7 are
  logged as errors instead of raising.
- The multicast and MAVLink drivers raise DriverError from `receive()` once their I/O process
  has exited, drop multicast frames longer than their format allows, and the log reader refuses
  headers with unknown flags. A python-can backend failure in `receive()` raises DriverError
  instead of reading as a timeout.
- SocketCAN sends CAN FD frames without bit rate switching unless the driver is given
  `bitrate_switch=True` (pydronecan always set BRS, which fails on buses with no data bit rate).
- A load that gives a data type ID already held by another loaded type logs a warning naming
  both (the new type takes the ID over, as in pydronecan). A transfer mixing CAN FD and classic
  frames is decoded with TAO on and off, and refused when both readings decode and differ.
  `DroneCANSerial` takes replies only from its own serial device (any, with -1).
- SLCAN drops and counts frames when its receive queue is full, as the multicast and MAVLink
  drivers do; multicast packets with the RTR or error flag, or a standard ID past 11 bits, are
  dropped. The node monitor's update callbacks and driver I/O hooks dispatch over a snapshot.
  `max_adapter_clock_rate_error_ppm=0` is kept (it was replaced by the default).
- On Linux a plain interface name (`can0`) opens the native SocketCAN driver, which sends CAN FD,
  even with python-can installed (pydronecan gave every name to python-can, which refuses CAN FD
  frames); pass `bustype=` to use python-can. A failed SocketCAN open closes its socket. MAVCAN
  drops frames with the RTR or error flag, or a standard ID past 11 bits. The file server answers
  a path that is not UTF-8 with an error instead of raising before it replies.
- The node monitor announces a node first seen through a sniffed GetNodeInfo response as new
  (pydronecan reported only an info update, and its NodeStatus then announced nothing). C nodes
  on a virtual bus are not given standard (11-bit) frames.
- MAVCAN drops frames whose length is past their format (8, or 64 for CAN FD) instead of clipping
  them. An offline callback may look the node up (it is gone; pydronecan recursed). The node
  monitor and parameter client decode remote names and strings with replacement characters
  instead of raising, and `ArrayValue.decode()` takes `errors`. A type loaded again gives up the
  data type ID it no longer has, so that ID's traffic no longer decodes as the old definition.
- SocketCAN and python-can drop remote and error frames; MAVCAN closes the link it replaces on a
  reconnect. File playback takes a positive `speedup` or -1 (0 divided by zero). The POSIX serial
  fallback reports a port that is readable with no data (the device went away) as pyserial does,
  so SLCAN reopens it. The python-can and SocketCAN drivers run the outgoing I/O hook for every
  completed send and on close (one per call before). A union nothing was assigned to renders
  its first field in JSON and YAML, the field it encodes.
- Closing the python-can or SocketCAN driver sends the frames queued before it (waiting up to
  `CLOSE_TIMEOUT`, 1 s, on a bus that takes none, and logging what is left). The Python allocator
  grants nothing to an all-zero unique ID, as the C one. MAVCAN reconnects when the 1 Hz CAN
  forwarding request fails, as a failed send or receive does. The parameter client's
  `fetch_all()` stops at index 8191 (the request's 13-bit limit), and `get()` refuses indices
  outside 0..8191.
- Promiscuous reception refuses service frames addressed to node 0 (no service call produces
  one), so response sniffers never see them. A request refused because its transfer ID is still
  outstanding leaves the counter where it was, so the next request takes that ID once it is
  free. The timestamp estimator starts over when the local clock steps back (an NTP step, say)
  instead of failing an assertion and dropping the frame. The multicast and MAVLink drivers raise
  DriverError on a send once their I/O process has exited, instead of queueing frames that
  cannot go out and reporting them sent.
- The Python allocator does not grant a unique ID the node ID it is bound to while a node that
  never identified itself holds that ID: the ID stays occupied, bound to no unique ID, and the
  unique ID is given a free one. The firmware updater counts a node's update as done only after
  it reported software update mode or the file server answered a read of the image without an
  error (a request alone proved nothing); a read error followed by operational mode is a failure.
  The latest read decides: an error after good reads is a failure even after update mode was
  reported, and a good read after an error (a retry) clears it. Only reads addressed to the
  updater's own node count, not the node reading the same name from another file server.
  MAVCAN stops reconnecting once its parent process has gone. SLCAN pads a CAN FD record to the
  length its DLC gives (as SocketCAN does) and refuses frames longer than their format. A named
  `bustype` without python-can installed raises DriverError instead of opening native SocketCAN.
- `select` weighs the types the built-in services add (NodeStatus, GetNodeInfo, Allocation) along
  with the configured ones, so those can move to the interpreter too, and in dsdlc mode it
  measures both directions of every part (both halves of a service), as the final build has them.
  The libcanard shim refuses a frame whose `data_len` exceeds its own buffer (8 bytes without
  `CANARD_ENABLE_CANFD`, even in a library generated with CAN FD frames).
- The python-can driver no longer calls `flush_tx_buffer()` after each send: python-can defines it
  as discarding the frames still queued, which on a buffering backend dropped the frame just sent.
  A periodic event (NodeStatus, say) that missed deadlines while the process was suspended or the
  clock jumped runs once and resumes on its phase, instead of replaying every missed period.
- A service request with `timeout=0` times out on the next spin (pydronecan took 0 as "use the
  1 s default"). DSDL loading follows directory links but not one back to a directory on the
  path from the root, which pydronecan walked until the path grew too long.
- SLCAN's `close()` terminates the I/O process when its transmit queue is full (a worker stuck
  writing to an adapter that went away), instead of waiting forever to queue the stop command.
  A `max_phase_error_to_resync` (SLCAN: `max_estimated_rx_delay_to_resync`) or
  `source_clock_overflow_period` of 0 is refused rather than replaced by the default.
- Every driver (SocketCAN, python-can, SLCAN, multicast, MAVLink, log file, virtual bus) refuses
  a classic frame over 8 bytes and pads a CAN FD frame to a length a DLC gives (9 bytes go out as
  12) before queueing it: receivers and the log reader refuse both, so such a frame was lost
  after being reported sent (SocketCAN sent a classic one cut short). A CAN ID outside the
  frame's format (over 11 bits standard, 29 extended, or negative) is refused the same way.
  SLCAN discards input that passes 4096 bytes with no record end (a noisy or broken adapter),
  instead of holding it all.
- `Transport.close()` called from the transport's own accept callback frees the node when the
  `rx()` call it came from returns, not under it.
- python-can and SocketCAN `close()` wait at most `CLOSE_TIMEOUT` plus half a second for the
  writer: a send blocked in the backend (a stalled adapter with no room) is cut short by shutting
  the bus or socket down instead of holding `close()` forever. Once closed, they raise
  DriverError on a send instead of queueing a frame no writer will take.
- `make_node()` closes the driver it opened when the node cannot be built (a bad `node_id`, say).
  An SLCAN CLI command with `timeout=0` expires at once; only None takes the 1 s default.
- SLCAN terminates its I/O process and stops its logging thread when adapter initialisation fails
  or times out (the worker may be stuck retrying a port that went away). The multicast driver
  keeps retrying a reconnect that fails (an interface briefly down) and then sends the frame it
  was holding; only a failure of the first connection ends its I/O process. The firmware updater
  removes its hook, handler and timer when its first request raises. The serial tunnel
  (`DroneCANSerial`) takes only `Targetted` packets of its own protocol (2).
- Outgoing transfer hooks run once the driver has taken every frame of the transfer, so a send
  the driver refuses (a full queue, a closed driver) is never reported. A Scheduler whose last
  event has run reports no deadline instead of raising. MAVCAN refuses sends once its link turns
  out to be a MAVLink log (playback only), and `set_bus()`/`set_filter_list()` change its state
  only after the command is queued (a full queue raises TxQueueFullError). The node monitor
  counts a GetNodeInfo retry only once the request is queued. The serial tunnel's keepalive runs
  on the monotonic clock, so a wall clock step back does not suspend it.
- A log file opened for playback (`filein:`) raises DriverError on a send instead of reporting it
  sent, and a node on a playback driver sends no NodeStatus. Multicast and MAVCAN `close()` wait
  at most `CLOSE_TIMEOUT` for the I/O process, then terminate it (a worker stuck in a socket or
  pymavlink call). A transfer the driver refuses before taking its first frame leaves the
  transfer ID counter where it was (32 refusals wrapped it round onto the last ID sent, which a
  receiver drops as a repeat); one cut short after its first frame has used its ID. A request is
  registered before the outgoing hooks run, so a hook that spins the node gets the response.
- The multicast and MAVCAN constructors return once the I/O process has opened its link (at most
  `OPEN_TIMEOUT`, 10 s): a link that cannot be opened (a bad bus number or interface, a missing
  log) raises DriverError there instead of taking frames that are then lost, and a MAVCAN log
  refuses even the first send. MAVCAN delivers only `CAN_FRAME`s from its vehicle (the
  `mavlink_target_system`, or the first sender seen) on its bus, not every vehicle and bus on the
  link. An SLCAN CLI command waits at most its own timeout (1 s by default) for room in the
  transmit queue, then raises TxQueueFullError.
- MAVCAN refuses a `bus_number` outside 1..256 in its constructor, before the worker starts, as
  `set_bus()` does (bus 0 became index -1, so nothing was sent or received). The C and Python
  allocators never grant 126 or 127 from a restored binding (a seed, a stored table, a node seen
  there), since allocation clients refuse them: the ID stays occupied and the unique ID is given
  an allocatable one.
- MAVCAN applies `set_bus()` and filter changes while it plays a MAVLink log (they were dropped
  with the refused sends), and refuses a `mavlink_target_system` outside 0..255 before starting
  the worker. `OVERRIDE_SIGNATURE` is the whole wire signature in the pydronecan-compatible
  parser too, as in the generator and the C library (pydronecan extended it with nested types'
  signatures; no published type with the directive has a nested type). The SocketCAN ctypes
  fallback closes its descriptor once. Without the libcanard shim, a dsdlc `X_decode()` gathers
  the transfer on the stack in at most `DC_CANARD_DECODE_STACK` bytes (1024 by default, enough
  for every type in the DroneCAN DSDL set); `X_decode_scratch(transfer, msg, buffer, size)`
  takes the caller's buffer for longer ones, and a transfer longer than the buffer is refused
  rather than cut short. The compiler names each type whose transfers can exceed the bound.
- Multicast and MAVCAN `close()` detach the transmit queue's feeder however the worker stopped
  (it can take QUIT with frames still queued), so a feeder blocked on a full pipe no longer holds
  up interpreter exit. Decoding sizes its value array from the payload rather than the type's
  largest instance (one element of a `uint64[<=8000]` took half a million values). SocketCAN
  configures its socket before starting the writer thread, and closes it if that fails. The
  python-can driver compares python-can versions as numbers (as strings, 10.0 sorted before 4.0).
- SLCAN `close()` detaches its transmit queue's feeder too, however the worker stopped: one that
  exited on its own (after an adapter failure) left it blocked, holding up interpreter exit.
- A CAN FD bootloader build refuses a wholly classic transfer, single- or multi-frame: its codecs
  follow the CAN FD TAO rule, so a classic payload ending in a dynamic array was read with its
  first bytes as the length (a transfer mixing frame types is still taken, as CAN FD). The C allocator takes a GetNodeInfo
  response only through its pending discovery request (the response subscription has no
  handler): a late answer to an earlier, timed-out request, perhaps from the ID's previous
  holder, is dropped instead of being bound to the ID.

Checks:

- pydronecan's own tests: all pass except one that asserts pydronecan's int64 saturation.
- The conformance vectors (`conformance/REPORT.md`, column "sfwa-dronecan Python"): every case
  passes, where pydronecan fails 7 serialization and 2 transport cases.
- dronecan_dsdlc parsing DSDL with this package generates all 382 of ArduPilot's files
  byte-identical to its output on pydronecan.
- ArduPilot SITL (copter and AP_Periph built with this package in place of pydronecan):
  CANGPSCopterMission, TestLogDownloadMAVProxyCAN, BattCANReplaceRuntime and BattCANSplitAuxInfo
  pass. DroneCANCompass fails on the test machine (macOS) the same way with stock pydronecan.
- The DroneCAN GUI tool runs on it unchanged: over multicast it lists a node, fetches its
  GetNodeInfo, and its bus monitor decodes multi-frame transfers.

## Layout

| Path | Contents |
| --- | --- |
| `c/core/` | The hand-written core: public API, schema access, float16, interpreter, transport, node services, libcanard shim, bootloader transport |
| `python/sfwa_dronecan/` | DSDL frontend, schema blob and amalgamation emitters, value-list conversion, CLI; `runtime/` the ctypes binding (codec, transport), `vbus.py`, `aio.py` |
| `python/dronecan/` | The pydronecan-compatible package: `dsdl`, `transport`, `node`, `driver`, `app`, `introspect` |
| `tests/` | One module per component (see [Testing](#testing)); `support.py` holds the helpers they share |
| `tools/measure_size.py` | Cortex-M0/M4 flash: interpreter, fast path, and dsdlc + libcanard |
| `tools/measure_speed.py` | Host encode/decode time: interpreter, fast path, views, and dsdlc + libcanard |
| `tools/measure_node.py` | Cortex-M0/M4 flash of the transport (against libcanard) and of a node with the services |
| `tools/measure_bootloader.py` | Cortex-M0/M4 flash of the bootloader profile; fails if libc or soft-float links |
| `benchmarks/` | Measurements on hardware: speed, flash and RAM against libcanard and libuavcan on a Cortex-M0 |
| `conformance/` | Phase 0 conformance suite; now also runs the new library |

## Testing

```bash
python3 conformance/run.py
```

```bash
python3 -m unittest discover -s tests
```

The conformance run comes first: it fetches the pinned DSDL repository and upstream libraries
the tests use. The `Selection` tests need `arm-none-eabi-gcc` and skip without it.

| Module | Covers |
| --- | --- |
| `test_compiler` | DSDL frontend, configuration, feature switches, service parts, C names, the compat check |
| `test_roundtrip`, `test_schema_format` | Random round trips through the C value-list tier; schema format 4 |
| `test_fastpath` | Fast path configuration and pruning, against the interpreter; partial TAO items |
| `test_selection` | Size-based codec selection |
| `test_robustness` | Random payloads and blobs under sanitizers |
| `test_node` | The full-profile transport: vectors, scenarios, sessions, build limits, node services |
| `test_allocation` | Dynamic node ID allocation: the C client and server, and the Python server |
| `test_transport` | The bootloader profile: vectors, and what it accepts and refuses |
| `test_dsdlc_compat` | dsdlc compatibility: libcanard examples, the C++ loopback, byte compatibility, the shim |
| `test_runtime` | The ctypes runtime: transport, codec, native build |
| `test_python` | pydronecan's suite, conformance vectors, virtual-bus nodes, values and message objects |
| `test_python_node` | `dronecan.node` and `dronecan.transport` |
| `test_python_dsdl` | Loading DSDL into the Python package, and its parser |
| `test_apps` | `dronecan.app` and the serial tunnel |
| `test_drivers_slcan` | SLCAN and the POSIX serial port |
| `test_drivers_network` | UDP multicast and MAVLink CAN, which run an I/O process |
| `test_drivers_can` | SocketCAN and python-can |
| `test_drivers_file` | Log file playback and recording |
| `test_drivers_vbus` | The virtual bus as a driver |
| `test_drivers_common` | Frames and hooks every driver shares, `make_driver`, the timestamp estimator |
