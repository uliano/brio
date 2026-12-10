# USB: the device stack over an endpoint controller

This page decides the device side of USB: the contract a family's
endpoint controller meets, drawn at the packet and nowhere else; the
control endpoint and chapter 9's standard requests, written once above
it; what a class is; and CDC ACM, the serial port class that is also a
byte transport, so a console runs over the chip's own connector
unchanged. It is written for an embedded programmer who has used a
vendor's USB library as a black box and wants to know what is written
once and what each chip adds. Two stacks realize it. On the STM32F4 the
stack is an interrupt handler body:
`util/usb/device.hpp` (the setup packet and chapter 9's vocabulary, the
descriptors as `constexpr` bytes, the `UsbController` and `UsbClass`
contracts, `UsbDevice`, the control-endpoint machine) and
`util/usb/cdc.hpp` (CDC ACM), which every section of this page describes
but one. On the RP2040, the RP2350, the STM32H5 and the CH32V203's and
CH32V303's two controllers the device is an active object of the
program's kernel: `util/usb/usb_device.hpp` (`UsbEndpointController`,
`UsbDeviceClass`, `UsbControlPlane`) and `util/usb/cdc_port.hpp`
(`UsbCdcPort`), sharing the first stack's vocabulary and descriptor
builders, which "The device as an active object" below describes. The host
side of USB is not brio's and will not be.

The smallest use is a serial port on the chip's own connector. On the
families of the first stack, an excerpt of the program in
[the STM32F4's page](../stm32f4/usb.md) ("How to use it"); it assumes that
program's `P` (the platform), `clock` and `Descriptors` (the bytes the
host reads about the device):

```cpp
using Port = brio::UsbCdcAcm<brio::UsbFs, P>;                   // the serial port, over the family's controller
using Device = brio::UsbDevice<brio::UsbFs, Descriptors, Port>;  // the stack, with the port as its one class
extern "C" void OTG_FS_IRQHandler() { Device::isr(); }           // the controller's vector: the program binds it

// in main(), after the clock's init():
if (brio::UsbFs::init(clock)) {
    brio::enable_interrupts();
    Device::start();                                             // the pull-up: the host sees a device
    while (!Port::dtr()) {}                                      // the host configured the port and a program opened it
    brio::print(Port{}, "hello", brio::crlf);
}
```

(the active-object device's smallest use is [the RP2040's page](../rp2040/usb.md)'s,
[the STM32H5's](../stm32h5/usb.md)'s and [the CH32V203's](../ch32vx03/usb.md)'s).

**The prerequisite that decides correctness, on the families of the first
stack: the stack runs in the controller's interrupt handler, and the
program's side of a class runs in main context**, the loop or an active
object's dispatch. The handler
answers the host, fills the receive ring and empties the transmit ring;
the one thing of it that main context does itself is to arm an endpoint -
a write that finds nothing on its way to the host hands the controller the
first packet, a read that frees room arms the next reception - with
interrupts masked meanwhile ("Runs, and what the program's side masks").
The duties that follow are the program's:

- the controller's vector is bound to `Device::isr()` (unbound, the first
  bus event ends in the start-up file's endless loop);
- no function of the port is called from an interrupt handler, but the two
  edges the vector itself reads after `Device::isr()` (`take_rx_edge()`,
  `tx_drained()`);
- the port has one writer and one reader (a debug build panics on a
  second writer of a port that a `LineWriter` owns; nothing else checks
  this duty or the two before it);
- **`print` over the port waits until every byte is taken, for ever if no
  host takes them.** Before the host has configured the port the class
  refuses every byte; and configured is not opened: a host configures the
  port when the cable goes in and reads it only while a program has it
  open, so once the transmit ring is full a `print` waits again, for as
  long as nobody reads or the cable is out. It waits in main context,
  with the program's other active objects held. A program that must not
  wait writes with `write_bulk()`, which takes what fits and returns.

Words this page uses. A packet goes IN or OUT as the host sees it: IN is
from the device to the host. The host polls: it asks an IN endpoint for a
packet, and offers one to an OUT endpoint; a device not ready answers NAK
("not now") and the host tries again. An endpoint is *armed* when the
controller holds a packet for the host, or a free buffer for the host's
next one; a packet is *in flight* from the moment the controller has it
until the host has taken it. A *halted* endpoint answers STALL until the
host clears it. The *guard* is the platform's critical section:
interrupts masked. The *glue* is the program's own code in a vector.
*SET_CONFIGURATION* is the request with which the host turns a device's
classes on (value 1) or off (0), a deconfiguration.

## Why the cut is at the packet

Every USB device controller brio meets hands packets over
differently (a dual-port RAM with a control word per endpoint, a FIFO,
a table of buffers in main memory), and every one agrees on what the
host can see: endpoint zero takes eight-byte setup packets and answers
them in stages; the other endpoints move packets of at most their
maximum size; a bus reset puts the device at address zero. So the
controller contract is drawn at the packet and nowhere else:

- `submit_in(number, bytes)`: one packet to send, copied into the
  controller's own storage before the call returns, reported in
  `in_done` when the host took it;
- `submit_out(number, max)`: one packet's reception armed, reported in
  `out_done` with its bytes in `out_data(number)`. The bytes stand until
  the next `submit_out` on that endpoint or the controller's next report
  of a packet on it, whichever comes first; a class reads them in
  `out_done`, before it arms again. (A controller may keep them longer, as
  the STM32H5's does.)
- `out_slots`, for a controller that takes more than one reception at
  once: how many a class may hold armed, each a credit (a `submit_out()`
  not yet answered), a call past them refused; and `out_slots_shared`,
  the same where the endpoint's number carries an IN too - fewer on a
  controller whose second reception needs a buffer that IN takes (the
  CH32's host/device controller holds one there), so a credit the class
  counts is always one the host can fill;
- `stall` / `stalled`, the halt of one direction, and it loses no packet:
  what was armed when the host halted the endpoint, and what is submitted
  while the halt stands, goes out (or is received) once the host clears
  it, from data toggle DATA0 as USB 2.0 9.4.5 asks of every clear. The
  class is told of neither the halt nor the clear;
- `setup()`, `set_address`, `configure_endpoint` /
  `deconfigure_endpoints`, `connect` (the pull-up), and `take_events()`:
  the reset, the setup packet, suspend and resume, the completions,
  acknowledged.

Everything above the packet is written once: the control transfer's
stages, the descriptors, the address that takes effect only after its
own status stage (the status travels at the old address), the
configuration that claims the classes' endpoints before its status
stage and is reported configured only after it, the routing of a
class request to the interface it names, of a packet to the endpoint
that owns it. The stack is proven on the host first against a scripted
controller (`host/sim_usb.hpp`: the test plays the host one packet at
a time) and meets silicon afterwards; a new controller is a family
chapter that realizes the contract and nothing more.

Data PIDs and buffer ownership are the controller's, invisible above the
contract. Double-buffering reaches a class in two ways and no further:
the credits of `out_slots`, which a class that wants the second buffer
used keeps armed, and the endpoint numbering, since a controller may
double-buffer only an endpoint whose number has no other direction (the
STM32H5's, below), which is why the CDC class can put its bulk IN on a
number of its own. The stack never sends more than one packet per
endpoint at a time, which is what keeps the contract small and every
controller honest.

## Where it runs

The stack is an interrupt handler body: `UsbDevice::isr()` is what the
application's controller vector calls. Enumeration is a dialogue the host
paces in milliseconds, and every answer is a copy of `constexpr` bytes or
a one-line state change, so nothing is deferred to an active object (a
component of the program with its own event queue). A class with more to
do than moving bytes (the serial port's rings) does it in the same body
and hands the rest to the program through its own functions, which run in
main context and take the guard where they touch what the handler writes:
the two contexts and one boundary of every brio service.

One pass of the handler takes everything the controller reports and deals
with a bus reset first, then with a setup packet (endpoint zero's
completions taken with it settled before it, below), then with the
completed packets. When the reset or the setup packet releases the
endpoints (a reset, every SET_CONFIGURATION), the completions of endpoints
1 to 15 that came in the same pass belong to the endpoints that are gone,
and they are not given to the classes: after a SET_CONFIGURATION repeated
the class has armed fresh endpoints by then, and told that an old packet
went it would hand the next one over the packet just armed. A completion
still standing in the controller at the release is dropped there
(`deconfigure_endpoints()`), so it does not come back in the next pass
either (the packets in the STM32F4's receive FIFO excepted, "What a reset
may drop"). The host test plays both (`test/test_usb`).

Every completion the pass took is dealt with before the handler returns,
whatever the number of endpoints: served, or, in the two cases here,
dropped on purpose. The controller cleared their flags when it reported
them, so one left out would be lost and its endpoint would wait for ever.
The walk over the endpoint numbers stops at the last that reported. A
completion that arrives after the report is not in it and is not lost: its
flag still stands and raises the interrupt again. The host test plays two
endpoints in one pass, the lowest number and the highest, and endpoint
zero beside a bulk one.

Endpoint zero has a rule of its own when a setup packet is in the pass,
and it is settled before the request is answered:

- an IN completion is the request's before it, since nothing answers the new
  one until the handler has read it. The status that an address or a data
  request was waiting for is settled, because it is what makes the address
  take effect, and it sends nothing; any other is dropped, since the next
  packet of the old answer would go out over the new one's first;
- an empty OUT is the old request's status, and is dropped, or it would pass
  for the new one's data;
- an OUT with bytes is the new request's data and is kept. A controller
  whose setup packet leaves standing what the previous request had offered
  (the RP2040's and the RP2350's, which run the active-object device below)
  could take the next request's data into that buffer before the handler
  ran; the active-object device withdraws endpoint zero's offers in the
  entry that reports the setup packet ("Endpoint zero between a setup
  packet and its answer", below).

The rule is true only where nothing of the new request but its data bytes
can be in the pass. The STM32F4's controller, the one this stack still
serves, reports at most one completion of endpoint zero a pass. That a
flag still standing at the handler's return pends the interrupt again is
stated for the STM32H5 (RM0481 61.6.2). The host test plays each case of
the list on `SimUsb`, which can leave endpoint zero's offers standing as
the RP2040 and the RP2350 do (`keeps_offers`).

## The device as an active object (the RP2040, the RP2350, the STM32H5, the CH32V203 and the CH32V303)

On these the device's CONTROL PLANE - its lifecycle, chapter 9's
requests, the classes' requests and every decision about the device's
state - runs in the dispatch of an active object, `UsbControlPlane`, and
its DATA PLANE - the bus reset's urgent part, every packet copy, the
classes' bulk data - in the controller's interrupt handler,
`UsbControlPlane::isr()`, which the program binds to the vector. The
program lists the device in its kernel's pack, first (the pack's order is
the priority), and asks for the bus with an event:

```cpp
using Port = brio::UsbCdcPort<brio::Usb, P>;
using Device = brio::UsbControlPlane<brio::Usb, P, SysClock, Descriptors, Port>;
extern "C" void isr_usbctrl() {
    if (Device::isr().of<Port>().rx) { brio::post<SerialLines>(brio::RxActivity{}); }
}
(void)brio::post<Device>(brio::UsbAttach{brio::reply_to<Console, brio::UsbAttachReply>()});
brio::Tenuto<P, Device, Console, SerialLines>::run();
```

**USB's timing decides the split.** USB 2.0 gives a device these limits,
and the host enforces them by abandoning the request:

| what the host waits for | limit | USB 2.0 |
|---|---|---|
| the device answering at address zero after a bus reset | at least 10 ms of reset recovery, then the host may talk | 7.1.7.5, TRSTRCY |
| SET_ADDRESS: the request processed and its status stage done | 50 ms | 9.2.6.3 |
| the new address in use after SET_ADDRESS's status stage | 2 ms | 9.2.6.3 |
| a standard request with no data stage, its status stage done | 50 ms from the setup packet | 9.2.6.4 |
| the first data packet of a standard request; each next one | 500 ms from the setup packet; 500 ms after the previous | 9.2.6.4 |
| the status stage after the last data packet | 50 ms | 9.2.6.4 |

The bus reset is the vector's, so the device answers at address zero well
within the reset recovery whatever the program's dispatches do, and the
vector writes the new address at the moment the controller wants it.
Every other answer waits for the device's dispatch while the controller
answers the host NAK: under the cooperative kernel the rest of the
dispatch that is running, under the preemptive one the dispatches of every
object listed before the device. **So no dispatch of the program may
approach 50 ms.** The device keeps the longest wait it saw since the last
bus reset, in kernel ticks (`tallies().worst_answer_ticks`): from a setup
packet's arrival in the vector to its answer, and from a control write's
data arriving in the vector to the answer that releases its status stage.
It is zero at every bus reset and every attach, and the device's dispatch
is its one writer, so a reference suite judges the session it enumerated.

**The device owns its lifecycle.** `UsbAttach{reply}` brings the
controller up (`init<P>()`, in the dispatch) and raises the pull-up,
answered `attached` (or `refused`: the block did not come up, nothing
left on; `attaching` to a second attach while the first waits; `detached`
if a detach came first; and once, later, `dead` when the controller
failed). `UsbDetach{reply}` drops the pull-up, closes every port and puts
the block back in reset, answered `UsbDetached`. Every attach follows a
detach the host is sure to see: a hub calls a disconnect after 2.0 to
2.5 us of SE0 (USB 2.0 7.1.7.3, TDDIS) once the line has fallen, and a
pull-up dropped for less than about 2 us was measured missed
([the RP2350's page](../rp2350/usb.md)). The instant the pull-up last left
the wire is the CONTROLLER's, a fact of the silicon instance: the
controller stamps it, in the device's kernel ticks, where the line really
goes down - `connect(false)`, `release()`, `line_down()`, and the bring-up
of a block whose pull-up it cannot vouch for (on the RP2350, the lift of
an isolation that held the pad) - so two control planes over one
controller read one instant and neither raises inside the other's
minimum. The device raises the pull-up no sooner than the controller's
`min_detach_ms` (100 ms, a figure far above the floor) and one tick after
that instant (the kernel's minimum-wait rule, [kernel.md](kernel.md)), on
an ordinary time event that posts `UsbRaise` to the device, stamped so
that a firing a detach disarmed too late is dropped. The first raise
after a cold boot is made at once, since USB 2.0 7.1.7.3 gives a
bus-powered device under 100 ms from the supply to its attach (TSIGATT).
Cold is decided by one rule: only a reset record that proves the supply
went away, and that this boot followed it, reads cold
(`util/reset_cause.hpp`'s `cold()`, from the family's
`Reset::boot_cause()`, whose page maps every cause its silicon records);
anything the record does not prove - a switched-core power-down, a
glitch reset, a core reset after a program that left no trace - reads
warm, because a wrong warm reading only delays a first attach by the
minimum, and a wrong cold one skips the disconnect. Whether the pull-up
has risen since that boot is, like the drop instant, a fact of the wire,
so it is the controller's too (`cold_line()`, which also reads a block
found out of reset at boot as warm): a second control plane over the same
controller waits the minimum after the first one's drop. After any other
boot the pull-up may still be on the wire from before it - a block a core
reset left running, an isolation latch holding the pad - so the device's
`init()`, which the kernel runs before the first event, takes the line
down at once (`line_down()`: the block back in reset) and the first
attach waits the minimum from that instant: a restart is a disconnect
the host sees.
`state()` answers the device's view (`detached`, `attaching`, `powered`,
`defaulted`, `addressed`, `configured`, `dead`, and whether the bus is
suspended), updated at the device's dispatch; a bus reset, a detach and
the cable's supply lost end a suspend (a controller reports the idle bus
before the host's first reset as one). `configured` is read once the
host has taken SET_CONFIGURATION's status stage, not when the request is
answered: the vector reports that status stage as it reports the
others, and until then the device reads `addressed`. A setup packet
that follows with the configuration still pending decides it: a request
other than SET_CONFIGURATION or SET_ADDRESS means the host has moved on
- the status stage went and its handshake was lost on the way back - and
the configuration is reported; a repeated SET_CONFIGURATION, a
SET_ADDRESS or a bus reset drops it. A program acting on
`configured` - a detach, a test's next step - so acts on a request the
host has finished; one that acted on the answer could leave the bus
inside the request, and the host fails it (measured on the STM32H5,
[its USB page](../stm32h5/usb.md)). The device machine of
`util/usb/device.hpp` keeps the same rule in `configured()`.

**The vector tells the device with one event, and keeps the facts in
words.** A reset, a setup packet, a control data packet, a suspend or a
resume, the cable's supply, a fault: the vector moves a word it alone
writes (a count, a flag, the setup packet's eight bytes beside its
sequence number and the reset count it came under) and posts the device
one `UsbNews` when none is queued: a post that queued closes the doorbell,
and only the news event's own dispatch opens it again, before it reads the
words, so the queue holds one news event at most whatever other events the
device dispatches meanwhile. The device, at every dispatch, reads the
words in the hardware's order - a fault, a reset, the supply, the setup
packet, its data. A news event the queue refused loses nothing: the
refusal leaves the doorbell open, the events that filled the queue bring
dispatches that read the words, and the next word that moves rings again.
A setup packet a bus reset overtook is not answered. A control write's
data is named by the number of the setup packet it belongs to, and the
numbers are eight bits, round every 256 setup packets; so every setup
packet moves the data's number to the one farthest from its own, and a
write long finished never names a new request's data before that data
has come.

**The device answers, the vector carries the answer out.** The answer to
a setup packet - SEND, RECEIVE, ACK (with what the vector applies first:
the address, the configuration, an endpoint's halt) or STALL - is
published in words whose last store is a tag naming the setup packet and
the phase it answers, and the device pends the vector. The vector carries
it out only if that setup packet is still the newest and endpoint zero
still waits for that phase; any other is dropped and counted
(`stale_answers`). The vector takes a tag that differs from the last one
it took; the tag carries the publish's own count beside the number and
the phase, so it differs from the tags published before it although the
number comes round every 256 setup packets and some go unanswered. Every word and byte of the answer is stored before the
tag: the shared words in program order, the pointer to the bytes a SEND
lends and the bytes themselves before a compiler fence that precedes the
tag's store (the vector runs on the same core, which sees its own stores
in order). The vector applies a configuration (endpoints 1 to 15
released, each class's data side dropped and its endpoints claimed and
armed) before the status stage, so the classes' data words keep one
writer.

**Endpoint zero between a setup packet and its answer.** The answer now
waits for a dispatch, so endpoint zero must not keep offering what the
abandoned request left. On the RP2040 and the RP2350 a setup packet clears
only the stall and a bus reset nothing in the buffers; on the STM32H5 the
block itself sets both of endpoint zero's statuses to NAK as it takes a
setup packet and disables every endpoint at a bus reset (RM0481 61.5.2),
so there the controller's withdraw does nothing and its last look answers
false (the CH32V203's device controller is the same: RM 21.2.2 (4) sets
both statuses to NAK at a setup packet; the CH32's host/device controller
reaches the same end another way, its driver withdrawing both responses
in the setup packet's service while the block's automatic pause answers
every transaction NAK) - what remains is the race of its toggle-field store against a
setup packet landing between the read the store is computed from and the
store itself, which its second read closes when the hand-over, from its
first read to its corrective store, runs in less than the host's gap
below: a figure of the program's clock and of the DMA beside the core,
432 ns at 250 MHz and 9 us at the 12 MHz the block accepts with the core
alone on its buses, closed from 45 MHz up only so, and open at every
clock under the worst the GPDMA can bring (the controller computes it
from its clock type and the load it is told of, [the STM32H5's
page](../stm32h5/usb.md)). The vector
withdraws endpoint zero's offers and its stall in both directions
(`withdraw_control()`) first thing in the entry that reports the setup
packet or the bus reset, drops an address that waited for a status stage
that never went, and keeps the bytes of a data stage that arrived before
the answer; the controller answers the host NAK until the answer is
carried out. Between a newer setup packet's arrival and its report the
controller refuses every hand-over on endpoint zero - an offer or a stall
- reading its setup flag before the hand-over and again after it, and
taking it back when it rose (`UsbSubmit::overtaken`, counted with the
stale answers); and as the last thing of every pass while an offer stands
on endpoint zero the vector asks once more (`withdraw_if_overtaken()`).
None of this closes the window entirely. The host's next token is
acted on no sooner than 29 bit times after a setup packet's handshake
ends - the inter-packet gap measured from its end-of-packet's SE0-to-J
edge (USB 2.0 7.1.18.1) and the token's SYNC, PID, address, endpoint and
(8.4.1) - 2410 ns at the fastest data rate full speed allows (7.1.11;
`usb_host_gap_ns`, util/usb/device.hpp, the most conservative reading: to
the token's CRC it is 34, to its last SE0 36),
and an offer of the abandoned request still standing when the vector
reaches the new setup packet later than that - a long path to the next
look, another handler running, interrupts masked - can be taken by the
new request's first IN token. Each controller's page counts that path in
its listing; it matters only to a host that abandons a control transfer
and sends the next setup packet and its token within those microseconds,
a root port's host (behind a hub the transaction translator spaces them
by 125 us microframes). On the STM32H5 no offer outlives a setup packet,
the block withdrawing at its arrival; what is left there is the
hand-over's own window, absent above 45 MHz and below that the same kind
of residue as the RP pair's, met only by the same host. What the old stack had for free by answering
inside the vector, each kept or bounded: the abandoned request's packets
overwritten (now withdrawn, within the window above), its status buffer
not taking the next request's data (withdrawn, or the bytes kept as that
data), the address applied within 2 ms of its status stage and the
configuration before it (still the vector's), and no answer made for a
request the host had left (the tag, and the controller's refusal within
the window above).

**Each register has one context that writes it.** The block's registers
are the vector's, but for `init()`, `release()` and `connect()`, which the
device's dispatch calls: `init()` with the line disabled, enabling it
last; `release()` disabling it first; `connect()` inside the controller's
`LineGuard`, a scope inside which the controller's vector cannot run. Both
of its edges are exact: the vector is kept out from the scope's first
instruction, and at the scope's end a vector left pending runs before the
next instruction, unless interrupts are masked or another handler runs.
Where the core's interrupt controller disables one line exactly, the
scope disables the controller's line and lets every other interrupt run -
on the Cortex-M cores by the DSB and ISB the architecture asks after an
NVIC write that later code relies on, on Hazard3 by the CSR write itself.
Where it does not - the QingKe V4 of the CH32V203 and CH32V303, whose
line disable lets an interrupt already on its way through up to three
instructions later, a `fence.i` not stopping it (measured,
[the CH32's platform page](../ch32vx03/platform.md)) - the scope masks
every interrupt for its few register accesses, and its end is the
unmask and a `fence.i`, behind which a pending vector is taken at once -
inferred from two measurements there and judged first by the CH32 suites'
letter `v` (each controller's page). The program's
side of a port never calls the controller but `pend()`, the core's
set-pending bit for the line, legal in every state of the block: a write
that published bytes with no packet in flight pends the vector, and a read
that freed room for a reception the port would arm pends it once. One
hand-over: a detach (and a fault's end) puts the vector's half to rest
from the dispatch - endpoint zero's machine and every class's `reset()`,
as at a bus reset - after `release()` has disabled the line and put the
block in reset, so the vector cannot run meanwhile; a detached port has
nothing in flight and nothing armed, and its gap is marked at the detach.

**A port is closed** while the host has not configured it, while the bus
is suspended and while the device is detached, attaching or dead: a write
takes nothing and answers `closed`; on an open port with a full ring it
takes what fits and answers `full` (`util/stream.hpp`'s `PortState` and
`Taken`). Its drain is the host's, so `drain_bound()` answers none and
`print` over it never waits: it writes what fits, drops and counts the
rest and returns a `PrintOutcome`; on `closed` it stops at once. The
received stream's gaps - a session boundary when bytes had come in the
session that ended, a packet the controller reports lost, an overrun -
reach the reader as `after_gap` on the next run (`RxRun`) and as
`rx_skips()`'s epoch, which `LineReader` compares; the port arms no
reception while a gap stands unseen, so nothing received after the
reader's look is discarded by it. The port arms at most
min(`out_slots`, ring capacity / 64) receptions - `out_slots_shared` in
place of `out_slots` when its bulk IN has the OUT's number, as by
default - each only while a whole packet fits behind those armed.

**The controller's contract** (`UsbEndpointController`) is the first
stack's at the packet, with these differences: `submit_in` and
`submit_out` answer `offered`, `held` (the endpoint halted, recorded for
the clear), `refused` (a defect, counted) or, on endpoint zero,
`overtaken`, which `stall_control()` answers too; `take_events()` reports `more`, `out_lost`, the cable's
supply and a `fault` beside the events; `init<P>()`, `release<P>()`,
`connect<P>()`, `line_down<P>()` and `LineGuard` are the device's, each
lifecycle verb stamping the drop instant `dropped_at()` reads (and
`connect(true)` the raise, `raised_at()`) and `cold_line()` the
controller's; `withdraw_control()` the vector's at a setup packet and a
bus reset, `withdraw_if_overtaken()` at the end of a pass; `pend()` and `quiet()` (the
vector's own line off after a fault); a wait the controller makes on the
silicon is bounded on the family's microsecond timer; the
constants `in_slots` (one), `address_before_status`, `min_detach_ms`, the
two sleep ceilings the device's `sleep_ceiling()` answers from, and
`fits()`, which the device asserts on the configuration descriptor at
compile time. A class (`UsbDeviceClass`) has a control half the device's
dispatch calls (`control`, `control_data`, `control_reset`, `close`) and a
data half the vector calls (`configure`, `reset`, `suspend`, the
completions, `out_lost`, `serve`, `edges`). `serve` runs on every pass of
a session, the bulk path's included, so it costs a load and a compare
when the program asked for nothing: the class keeps an epoch its program
side alone moves, after publishing what it asks about and before it
pends the vector, and does the work only when the epoch moved since the
pass before - a pass that reads the old epoch is followed by the one the
pend raises, so no ask is lost (the host test runs the vector at every
shared-word access of a write, a read and a discard and between the
epoch's step and the pend, bound as `isr()` and as `isr_without_edges()`).
What the vector's
own events make due - a configuration, a resume, a completion - the data
half does at that event, never left for `serve`. `edges` is read by
`isr()` after the pass; a vector that posts no edge binds
`isr_without_edges()`, which reads none, and the edges stay latched in
the class.

**One device per controller.** Two control planes over one controller
compile, share the controller's drop instant and, with one detached while
the other is attached, work; nothing claims the controller for one of
them, so that discipline is the program's, and each lists class types of
its own (a class binds the panic drain of the device that lists it).

**Two cores.** On the RP pair each core has its own interrupt controller
and the controller's line is enabled on the core that runs `init()`, so
the device, its classes and the kernel that dispatches the device are on
one core: the device refuses at compile time a class typed on another
core's platform, its time event refuses to post across cores, and the
controller's `init()` panics in a debug build on the wrong core.

## The control transfer

A setup packet opens a transfer and closes any pending one. A request
answered with SEND goes out in packets of the control endpoint's size
and, when the data is shorter than the host asked and ends on a packet
boundary, a zero-length packet after it; the host's empty OUT is the
status stage. A request answered with RECEIVE arms the control
endpoint for the host's data (one packet at most: the class requests
brio carries fit in one), hands it to the class, and answers an empty
IN as the status. ACK answers the empty IN at once; STALL stalls both
directions of endpoint zero until the next setup packet. The standard
requests are chapter 9's: the three descriptors, the address, the
configuration (one, by decision: a second configuration is a program
nobody has written), the status and the endpoint halt, the interface
(alternate zero only), the device qualifier stalled because every
controller brio runs is full speed.

## A class

A type with static functions: the interfaces it owns, the descriptor
bytes the application glues after `usb_configuration_head`,
`configure()` when the host chooses the configuration (claim the
endpoints, arm them), `reset()` (the stack's side of the class dropped,
its endpoints gone), `control(setup)` for the class requests aimed at its
interfaces (an answer of SEND, RECEIVE, ACK or STALL), `control_data` for
the bytes a RECEIVE brought, `in_done` / `out_done` for its endpoints'
packets. `reset()` is called in the handler at a bus reset and a
deconfiguration, and from main context when the device starts and stops;
it writes no variable that the program's own calls write. A device lists
its classes as template arguments; the stack asks each whether an
interface or an endpoint is its.

CDC ACM is the first class and the reason for the stack: a serial port
the host needs no driver for, with `write_byte` and `write_bulk`,
`read_byte` and `read_span`/`consume`, and `tx_idle`, the surface of a
UART, so a console or a `LineReader` runs over the chip's own
connector unchanged. Its flow control is USB's own: the OUT endpoint
is re-armed only while a whole packet fits in the receive ring, and
the host is answered NAK meanwhile, losing no byte. The line coding and
the control line state are received and reported, not obeyed: a virtual
port has no baud rate. The coding's seven bytes are written by the
controller's vector, so `line_coding()` copies them between two reads of
the change count and copies again when a change landed between them:
never half of one coding and half of the next.

### What a reset may drop

The two rings are the program's, and nothing of the stack's empties them:
each ring's indices are written by one party each (util/ring.hpp), and a
clear from the handler would break that rule under a write or a read in
progress. So after a bus reset, a deconfiguration, a SET_CONFIGURATION
repeated, or `stop()` and `start()`, what was queued leaves when the host
configures the port again and what was received stays readable. Two things
follow. The next program to open the port, or the next host, receives the
old session's text first, with no mark between the two; and a program that
does not want that calls `discard()`, which empties both rings, main
context, with the device stopped and no write or read of the port in
progress. Called on a running device, it lets the packet already handed
to the controller go, and one packet more from the ring's head when the
completion of the one in flight is reported in the pass that honours the
discard; nothing past that packet leaves.

What those events may drop is what the controller holds, and nothing
counts it:

- **To send: one packet at most**, up to 64 bytes: the one handed over and
  not known to have been taken. A packet's bytes leave the ring when the
  controller has them, and not before.
- **Received: what the host was told had arrived and the handler had not
  served yet when the reset came.** How much depends on how many packets
  the controller takes on its own:

| controller | dropped, at most |
|---|---|
| STM32H5 | one packet, 64 bytes: the hardware holds one unserved completion at a time, double buffer or not |
| CH32V203's device controller | one packet: the service copies a packet out before it grants the next |
| CH32's host/device controller | two packets on an OUT with its number to itself (both halves of its slot), one otherwise |
| RP2040, RP2350 | two packets, 128 bytes: both halves of the double buffer |
| STM32F4 | every packet of the released endpoint still in the core's receive FIFO, up to the eight an armed transfer holds: the release pops them under the global OUT NAK and drops them, counted (`released_packets()`), so none comes out into the ring after the reset (read in the code; letter r of the suite stages a bus reset under a running echo, its runs owed) |

A host discards what it had sent before it reset the bus, so a protocol
that must know its bytes arrived acknowledges them itself.

The zero-length packet that closes a run of full packets is not owed
across any of them. A host's suspend drops nothing: the port stays
configured, a write fills the ring, and the host's resume goes on from
there.

### The transmit edge, and the room

The class has the transmit pair a UART has ([serial.md](serial.md), "The
transmit edge, and the room a writer asks"). `tx_room()` is the bytes
`write_bulk()` would take now: the transmit ring's free count while
the host has the port configured, none while it has not, since every
write is refused then. The ring's consumer is the packet the
controller takes, up to 64 bytes at once, so the room grows a packet at
a time. `tx_drained()` is the transmit edge, raised in the
controller's handler by an IN completion that finds nothing left to
send (the zero-length packet that may follow it then raises a spare
one) and by a configuration that finds the ring empty, the moment the
room goes from none to the whole ring; the glue reads it in the
controller's vector after `Device::isr()`, beside `take_rx_edge()`, the
receive edge: true once when a packet has filled an empty receive ring,
the moment to tell the reader that bytes wait.

### Runs, and what the program's side masks

Between the rings and the controller the class copies nothing a byte at a
time. A received packet is copied into the receive ring's free run and
published once, in two copies where that run stops at the end of the
ring's storage, each by the controller's `copy_out_data()` and never by a
`memcpy` of the class's: `out_data()` may hand back the controller's own
RAM, and on a core where an unaligned load of Device memory faults, the
Cortex-M33, a copy that reads its source at any offset faults on it. (The
controller's driver has made one copy before it, from the packet's
hardware storage, except where the controller writes the program's RAM
itself.) A packet
to send is handed to `submit_in()`
where it lies in the transmit ring, because the contract has the
controller copy it before the call returns. The one exception is the
packet that wraps around the end of the ring's storage, one at most each
time round: `submit_in()` takes one span, and two short packets in its
place would end the host's transfer in the middle of the stream, so that
packet is gathered into a buffer first, in two copies. A packet's bytes
leave the ring when `submit_in()` has taken it. No controller refuses a
packet on an endpoint it has claimed, halted or not, and the class hands
nothing over while the port is not configured.

The program's own bytes enter the transmit ring with interrupts open: a
run of 16 bytes or more through `memcpy`, a shorter one through a byte
loop ([serial.md](serial.md), "The copy into the ring has a crossover",
says how the figure was chosen).

**A write that finds no packet in flight masks interrupts for the
controller's copy of one packet.** That is the common case and the cost
to know: the write hands the first packet to `submit_in()` itself, inside
the guard, and the rest follow from the handler. A write that finds a
packet in flight takes the same guard for a few instructions. What is
kept out of it:

- **The gather of a packet that wraps.** The write first reserves the next
  packet under the guard (`claimed_` in the code), gathers it with
  interrupts open, and hands it over under a second guard. The reservation
  holds because the handler consumes the transmit ring in two places and
  neither can run over it: `in_done()`, which needs a packet in flight,
  while the reservation is made with none (a completion of released
  endpoints never reaches the class, "Where it runs"); and `configure()`,
  which leaves the ring alone while a reservation stands. The gather reads
  the ring and consumes nothing, and the second guard judges what the
  handler did meanwhile: after a bus reset or a deconfiguration the packet
  stays queued and the next configuration sends it; after a reset and a
  configuration, or a SET_CONFIGURATION repeated, the fresh endpoint has
  nothing in flight and takes the packet now. The host test plays the four
  between the two guards (`test/test_usb`), and runs the whole at random.

What stays inside it is `submit_in()` whole, because the contract has a
controller's packet functions called from the handler or under the guard:
the copy and the arming are one step against a bus reset, whose handler
gives the endpoint's buffer and its registers back, and, on the
controllers whose endpoint register is shared by two directions or written
by reading it first, against the handler's own writes of that register.
Shortening it further would split the function in two, a copy and an
arming, on every controller.

`read_byte()` and `consume()` run the re-arm of the OUT endpoint with
interrupts masked, whenever fewer receptions stand armed than the
controller takes: a comparison, and as many `submit_out()` as the freed
room and `out_slots` allow, up to eight on the STM32F4. It moves no byte.

Under a preemptive kernel the transmit ring's own producer functions take
the guard too, one short section each ([ring.md](ring.md)).

### What a packet costs, and how it is known

**Measured on the STM32F4.** The masked section of a launched packet
that lies in one run of the ring: 388 to 426 cycles on the STM32F411CE at
96 MHz. The
reference suite's letter v (a suite is a bench program for one driver; a
letter is one of its tests, run by that key) times the class's own guard
with the instrument `util/usb/cdc_meter.hpp`, and the vector's body with
the cycle counter too: one interrupt a packet on the IN side and 1.25 to
1.27 on the OUT side (its page, "The cost").

**Counted too**, the page's count beside its cycles.
What a count is:

- The instrument is an instruction-set emulator (Unicorn) that steps a
  small program, built with the release preset's compiler and flags from
  the same headers with the suite's ring sizes, through the driver, the
  stack and the class; the controller's registers are plain memory set up
  by hand for the event. A wait that reads a register finds it ready. The
  packet is 64 bytes from a word-aligned place in the ring, as in the
  suites' images. Where the emulator's own link put a ring two bytes off
  a word (the STM32F4's build), the rows were counted
  again with the ring's write position moved by two: only the copy of a
  received packet into the ring changes, on the STM32F4, and those rows
  carry the moved count. The wrapped packet is split in the middle by the
  storage's end.
- It is no judge of an access either: the emulator's memory takes a load
  of any width at any address, so an access the silicon refuses is
  counted like any other. The suites run the paths on the chip.
- It is neither the cycles nor a bound on them. The cycles add the
  flash's wait states or its cache's misses, the second cycle of a load,
  a store or a taken branch, and the peripheral bus; and a core may take
  some instructions in no cycle of their own. The masked section of a
  launched packet gives the size of the gap: 191 instructions and 388 to
  426 cycles on the STM32F411CE, 2.0 to 2.2 times as many.

The bus's own figure, to hold them against: a full-speed bus carries at
most 19 bulk packets of 64 bytes a millisecond, 1216 KB/s, one every 52.6
us, some 45 us of it the packet's data on the wire.

Device to host, the rate letter v measures moves, and not with the
device's code alone: 960 to 993 KB/s on the STM32F411CE, and the
active-object controllers' pages give theirs. The PC's pace is part of it: the same image changes rate
between sessions. The device's turnaround is likely part of it too:
every controller here sends from one IN packet in flight (the contract's
decision), so the endpoint answers NAK from a packet's end until the
vector has offered the next. Neither share is established ("Not covered
yet").

## Realizations

| stratum | controller | what decides a choice |
|---|---|---|
| ch32vx03 | `Usbd<pma_bytes>` (`ch32vx03/usb.hpp`), the CH32V203's device controller, and `Usbfs<numbers>` (`ch32vx03/usbfs.hpp`), the host/device controller of the CH32V303 and of five CH32V203 parts in device mode, each a `UsbEndpointController` under the active-object device | 48 MHz from the PLL; HCLK at 30 MHz or more for `Usbd`, 29 MHz for `Usbfs` (the bus's 24 and 12, raised by endpoint zero); no sleep while attached |
| stm32f4 | `UsbOtg<core>` (`stm32f4/usb.hpp`): `UsbFs`, and `UsbHs` through its own full-speed PHY | 48 MHz from the main PLL's Q output |
| stm32h5 | `Usb` (`stm32h5/usb.hpp`), a `UsbEndpointController` under the active-object device; `UsbOn<UsbKernel::pll3_q>` (or `pll1_q`) on a PLL | 48 MHz from the HSI48 trimmed by the host's frames on the STM32H562 and H563, or from a PLL on the crystal on every part RM0481 covers; both run on the STM32H562 alone |
| rp2040 | `Usb` (`rp2040/usb.hpp`), a `UsbEndpointController` under the active-object device | clk_sys above 48 MHz |
| rp2350 | `Usb` (`rp2350/usb.hpp`), a `UsbEndpointController` under the active-object device | clk_sys above 52.8 MHz |
| host | `SimUsb` (`host/sim_usb.hpp`) and `SimUsbController` (`host/sim_usb_controller.hpp`) | controllers made of RAM, for the host tests of the two stacks |

What each does beyond the contract, or differently from the others:

- **`Usbd` (ch32vx03)** is ST's F1/F0 device peripheral under WCH's
  names: 512 bytes of packet memory seen through a 32-bit window, one
  halfword every four bytes, whose top 128 the CAN's filter table takes,
  so the budget is a template parameter and `fits()` counts a
  configuration's buffers against it at compile time. Every endpoint
  register is written by XOR, its statuses touched only from a status no
  transaction moves; the register is the endpoint number, 1 to 7.
  COUNTn_RX is both the buffer size the program writes and the count the
  hardware writes back, so the service writes the size back before it
  clears the completion flag, while nothing can land in the buffer, and a
  packet-memory overflow is repaired, a reception completed over a wiped
  size reported lost (`out_lost`). A setup packet sets both of endpoint
  zero's statuses to NAK itself, so the withdraw verbs do nothing and the
  hand-over's window is the toggle-field race, closed above a clock the
  page states and below which `init()` refuses a clock type at compile
  time. The pull-up is EXTEN_CTR's, which every system reset clears; its
  line guard masks every interrupt (the QingKe's line disable has a
  shadow). Its floor on HCLK is the higher of the bus's measured 24 MHz
  and the window's, and it holds a bus-master
  count from the pull-up to the detach, because in a sleep of any depth
  here the controller cannot reach its packet memory.
- **`Usbfs` (ch32vx03)** is WCH's own block of ch. 23; the CH32V303's
  class has no device controller of ch. 21 (its clock gate is absent,
  measured). One status byte and one receive-length register serve every
  endpoint and are kept one transfer's by the automatic pause the driver
  sets, which also makes its withdraw of endpoint zero at a setup packet
  exact. A SETUP is taken as endpoint zero's whatever that status byte's
  endpoint field says (it held 6 at an enumeration's first SETUP,
  measured). The endpoint buffers are in the program's own RAM, reached
  by DMA, laid out once (64 bytes for endpoint zero, a 128-byte slot a
  number up to the template parameter), and an OUT with its number to
  itself takes two receptions by moving its buffer register to the other
  half of its slot, with no copy; a number that carries an IN too takes
  one (`out_slots_shared`). The silicon never changes a response, so
  every completion is answered by the driver before its flag is cleared,
  and the data toggle is the driver's. Endpoint zero's buffer is shared by
  its two directions, so an IN hand-over with bytes writes the first
  eight - where a setup packet lands - only after a look that finds no
  transfer in progress or finds another endpoint's flag standing (the
  automatic pause then holding the block); with the engine busy it holds
  the packet until the next start of frame, whose own flag makes the
  store safe, and an empty packet (every status stage) needs no look; the
  block keeps no CRC after a setup packet's bytes (measured), so the idle
  way rests on its reading of SIE_FREE and the clock floor. The pull-up and the device function
  are one field, and every event of a detached block is dropped. The floor
  on HCLK is the higher of the bus's measured 12 MHz and the look's (29), and
  the bus-master count is held too: with the core
  asleep this block sends IN packets full of zeros.
- **`UsbOtg` (stm32f4)** is the Synopsys DWC2 core through push and pop
  registers. There is no buffer to address: one shared receive FIFO for
  every OUT endpoint with a status entry per packet, and a slice of RAM
  per IN endpoint the program maps by hand. The address is written before
  the status stage of SET_ADDRESS, which is what RM0383 22.17.5 and not
  chapter 9 asks. An OUT transfer of several packets stands in for a
  double buffer, `out_slots` (eight) deep.
- **`Usb` (stm32h5)** is RM0481 ch. 61's full-speed block in device mode,
  the F1-line device peripheral's descendant and not its twin: a
  2048-byte packet memory of 32-bit words, the descriptor table at offset
  zero, 32-bit CHEPnR registers with a host half, the pull-up its own. It
  is refused by name on the parts whose manual was not read. Endpoint
  registers are handed out in claim order, any number 1..15, both
  directions of a number sharing one. A bulk OUT with its number to
  itself is double-buffered and armed again by the first store of its
  completion's service while the class holds a credit beyond the packet
  received, which is why the CDC class can put its bulk IN on another
  number (`ep_data_in`); a single-buffered OUT takes two credits too
  (`out_slots` 2 on every bulk OUT), the second granted by the service
  once the packet is in the driver's copy and never while a completion
  stands unserved. The packet memory is laid out once, two 64-byte
  buffers a register, so the budget is the eight registers, which
  `fits()` counts and the device asserts at compile time (`usb_fit`).
  Every status and toggle is written by inversion over a store that
  changes nothing else; the block withdraws endpoint zero's offers
  itself at a setup packet, and the hand-over that races it re-reads
  CHEP0R from SRAM. The pull-up follows its bit with no latch, and every
  system reset drops it with the block. An erratum's 800
  ns is waited on the cycle counter before a received packet is read
  (ES0565 2.20.1). The 48 MHz is the HSI48 trimmed to the host's frames
  by the CRS, whose tolerance limit is a data-sheet figure read for the
  STM32H562 and H563 alone, so SYSCLK owes the USB nothing; or PLL1's or
  PLL3's Q output at exactly 48 MHz from the crystal, which the program's
  `Clock` type runs. The transceivers' supply is lifted from isolation
  (PWR_USBSCR) before the block is used.
- **`Usb` (rp2040)** is the chip's own controller over its dual-port RAM:
  64-byte buffers handed out in the order the classes claim endpoints; a
  buffer's control word written in two steps, which the clock ratio
  demands; endpoint zero's stall armed in a second register; the data
  PIDs kept per endpoint and direction, endpoint zero's restarted at
  DATA1 by a setup packet; a halted endpoint's buffers, and endpoint
  zero's offers at a setup packet or a bus reset, withdrawn behind
  EP_ABORT, the wait bounded on the system timer; endpoint zero's
  hand-over between two reads of the setup flag run from SRAM; a packet
  copied in by words; the pull-up's drop stamped where it happens, holding the block in
  reset enough to drop it; clk_usb at 48 MHz from the USB PLL the
  converter shares.
- **`Usb` (rp2350)** is the same controller, and one new duty: the PHY
  comes up isolated from the switched core power domain and does nothing
  until that latch is lifted, which `init()` does last of all and
  `release()` puts back - after lifting it over the cleared pull-up, since
  the latch holds the pad as it was, so the drop is stamped where the pad
  lets go of the pull-up. Three reset values moved under it, which is why
  the registers are written whole. The two pads are bank 1's and could be
  GPIO, kept from it by two facts and never by a function. An erratum
  makes the system clock's rate part of the contract: at least a tenth
  above the USB clock, asserted at compile time.
- **`SimUsb` (host)** is the controller the stack's tests play the host
  against: one packet per endpoint and direction, NAKs and stalls
  counted, a controller that refuses to configure, and one that
  overwrites an IN the host has not taken, as the silicon's do.
- **`SimUsbController` (host)** is the active-object device's: a shape
  per type - one reception per endpoint, the address after the status
  stage and one completion a report, or eight receptions, the address
  before the status stage, endpoint zero's offers left standing over a
  setup packet and a bus reset as the RP silicon leaves them, and queued
  completions with `more`; and the STM32H5's, whose withdraw verbs do
  nothing because the block withdraws endpoint zero itself - endpoint
  zero's hand-overs in every shape as the controllers make them, step by
  step, so a test lands a setup packet inside the copy, between the first
  read and the store, or between the hand-over and the second read, with credits, the drop instant, the halt that holds
  what was submitted, a loss after the host was told, the cable's supply,
  a fault, and a count of every verb called from the wrong context
  (`test/test_usb_device`, which also runs the vector, or another
  object's dispatch, at every access of a shared word inside the
  program's operations, the device's dispatch and the vector's pass).

Other families have a controller and no driver here yet: the STM32G0B1 and
the STM32G4, and the CH32X035, whose full-speed controller is the
CH32V303's host/device block (so `Usbfs` becomes an IP stratum at its
second family) beside a USB PD controller. The ones without a controller
(the AVR DA, DB and EA, the SAM C21, the CH32V006 and the CH32V003) keep
their console on a probe's bridge.

## Not covered yet

Driver gaps:

- Isochronous endpoints and a double-buffered IN: no class here streams
  audio; the contract admits one IN packet in flight per endpoint by
  decision (an OUT's double buffer is a controller's `out_slots`), and a
  streaming class would be the reason to widen it.
- A second configuration, alternate interface settings other than
  zero, remote wakeup acted on: stalled or ignored by the rules (the
  host's SET_FEATURE(DEVICE_REMOTE_WAKEUP) acknowledged and not
  recorded, so a controller's resume verb leaves the program to know it
  was enabled); the first program that needs one brings it.
- Control transfers with an OUT data stage of more than one packet:
  every class request brio carries fits in one; a vendor class with a
  longer one would extend the machine by a stage.
- HID and a vendor bulk class: the next two classes over the same
  stack, the second the bench's fastest link; born with their first
  user.
- Under the active-object device (the RP pair, the STM32H5, the CH32s): a
  `LineWriter` over the port (refused at compile time: its waiting
  sources wait for room, which a closed port never gives - they post
  instead in the serial page's redesign); the device's queue fixed at
  four events (one news, one raise, two requests); the sleep ceiling read
  by no idle path yet (the power manager's list of holders is the power
  page's, not written); the cable's supply on no board (no VBUS pin wired
  on the RP boards, no VBUS input on the STM32H5's block or the CH32s').

Implemented but not bench-verified:

- The active-object device and its port on the RP2040 and the RP2350:
  host-tested over both simulated shapes, built for every preset, their
  reference suites' letters (the enumeration, the re-attach and re-init
  that wait the minimum detach, print onto a closed and an unread port,
  the device's worst answer against 50 ms, the interrupts a packet
  against the pends) not yet run on the boards.
- The active-object device and its port on the STM32H5: host-tested over
  the simulated shapes (the STM32H5's among them), built for every
  preset, its reference suite's letters (the enumeration, the re-attach
  judged on the pull-up's bit, print onto a closed and an unread port, the
  device's worst answer against 50 ms, the interrupts a packet against
  the pends) not yet run on the boards.
- What sets the device-to-host rate between 895 and 1081 KB/s, under
  the bus's 1216 ("What a packet costs, and how it is known"): the PC's
  pace and the turnaround of the single packet in flight each likely have
  a share, and neither is measured. The bulk IN endpoint's NAK latch read
  through letter v's pour, or a bus analyser's count of the IN tokens and
  NAKs a frame, would establish them.
