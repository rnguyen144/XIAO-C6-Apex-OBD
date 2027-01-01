# XIAO-C6-Apex-OBD

Reads values from a car's OBD port for the [Apex](https://github.com/rnguyen144/apex-timer) phone app: engine speed, throttle,
temperatures, wheel speeds, whatever the car answers. It joins the network of the GPS board
([XIAO-C6-Apex](https://github.com/rnguyen144/XIAO-C6-Apex), firmware 1.4 or newer) and sends the answers there; the GPS board stamps them
with its own clock and passes them to the phone together with speed and position.

It runs on the same hardware as XIAO-C6-OBD2, which stays as it is. To go back to the ELM327 / Mapache firmware, flash that project again.

## How it works

The board doesn't know what the values mean. The app sends it a list of questions; it keeps the list in flash and asks them by itself
from the next power-up on, as fast as the car answers. Until it has been given a list it reads rpm, speed, throttle, coolant and intake air.

1. Listen without sending at 500 and 250 kbit/s. Only if the bus shows no sign of life at all does it try a question anyway: newer cars keep the port quiet until asked.
2. Find the engine computer (`0100`, 11-bit and 29-bit addresses). With a list of nothing but BMW's own questions it tries those first: a 2016 328i GT stopped answering them after a standard question.
3. Ask, most overdue question first. BMW's computers are asked side by side, one question each at a time; with every other car it is one question after the other. An answer that comes too late is not taken for the next question's. What the car refuses or doesn't answer three times is tried again only every 20 s, or every second if it has worked before.
4. No answer for 5 s: ignition off, back to 1. No phone network and no USB for a minute: it goes silent, so that the car can sleep.

**It only reads.** Services 01, 02, 03, 07, 09, 0A, 1A, 21 and 22 are allowed. Clearing codes, starting diagnostic sessions, writing and
unlocking are refused by the board, whatever the app sends.

It draws power as long as the port has any, so unplug it when the car stands for days.

## Wiring

| XIAO | CAN transceiver |
|---|---|
| D2 / GPIO2 | CTX (TXD) |
| D10 / GPIO18 | CRX (RXD) |

LED: lit = values are coming in; fast blinking = linked to the GPS board, no car yet; a blip every 2 s = no GPS board.

## Build, flash, test

    pio run -t upload
    pio device monitor

    pio run -e sim -t upload                 # a make-believe car instead of the CAN bus
    python tools/usb_test.py COM3            # checks the sim build over USB
    pio run -t upload                        # and back

The first flash of 1.3 or newer is over USB. From then on the Apex app updates it over Wi-Fi (Setup, Firmware), by way of the GPS board's
network: `POST /update` at the address in `ip=`. A file for another kind of board is refused, and firmware that isn't on the network for 5 s
before it restarts goes away again: the old one comes back.

## Lines

To the board, over USB or as UDP packets on port 4210 from 192.168.77.1:

| | |
|---|---|
| `P<checksum>;tx,rx,request,ms;...` | The list. Addresses and request in hex, `0` = the engine computer; 3 digits = 11-bit, 8 = 29-bit, 5 = 11-bit plus the byte that starts every frame, as BMW does it (`6F112` asks computer 12, `612F1` is its answer); ms = pause between two times, 0 = as often as possible. A request has up to 24 bytes, sent in several frames when it is longer than 7 (BMW: 6); to everyone at once (`7DF`) 7 at most. The checksum is FNV-1a (32 bit) of everything after the first `;` |
| `Qtx,rx,request` | Ask once |
| `h` | Status now |

From the board:

    O,age_us,tx,request,answer,took
    # car fw=obd-1.3.0 state=ok bus=500/11 rate=46 items=6 cfg=ccbc1640 err=0 ecu=7E8 long=24 id=8A10 ip=192.168.77.11

`answer` is what the car said, starting with the service byte (`410C...`, or `7F...` for a refusal), empty when it said nothing.
`took` is the time from question to the end of the answer in tenths of a millisecond (from 1.2 on), `long` the longest request in bytes.
`rate` is answers per second, `cfg` the checksum of the list in use. A mode 01 request can hold up to six PIDs, which is the quickest way to read many.

**Checked:** 1.1.0 in a 2016 BMW 328i GT and a BMW Z4, over the GPS board's network. 1.2.0 (several computers at once, long requests) only with
`tools/usb_test.py` and the make-believe car, that code run on a PC; the real CAN chip and a real car are still to come.
