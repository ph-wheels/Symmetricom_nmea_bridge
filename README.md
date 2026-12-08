# nmea_bridge – GPS week-rollover date fix (ESP32-C3)

A small in-line NMEA 0183 bridge that brings an older Furuno GPS receiver past the
**GPS week-number rollover** problem. In this case the receiver sits inside a
10 MHz frequency/timing reference. At power-up it starts with the date
**2002-01-01**, which is outside the current 1024-week window, so it never gets
a valid fix and the reference stays in holdover.

The bridge sits between the GPS receiver and its host. It passes all NMEA traffic
through in both directions. **Once per boot**, it replaces the host's ZDA request
with a `$XXZDA` "set date/time" sentence that carries a date inside the current
week window. After that the receiver can get a fix, and the unit locks to GPS 1PPS.

```
            GPIO20 RXD0                 GPIO7 TXD1
 GPS TX  ───────────────►┌────────────┐───────────────►  Host RX
                         │  ESP32-C3  │
 GPS RX  ◄───────────────└────────────┘◄───────────────  Host TX
            GPIO21 TXD0                 GPIO6 RXD1
                               │
                         GPIO5 debug pulse (logic analyzer)
```

## Result

After the date fix, plus a replacement GPS antenna (the original one turned out to be dead):

```
Now ACTIVE STATUS ............ Master       (before: Master Holdover)
Current Select Reference ..... GPS 1PPS
Current Reference Status ..... Good Accuracy & Stable
PLL MODE ..................... NORMAL 2 MODE
```

## How it works

- **Two UARTs, interrupt driven.** The ESP-IDF UART driver ISR fills ring buffers
  and posts events to a queue. Each direction has its own FreeRTOS task.
- **Line sync.** Bytes are ignored until a `$` or `!` arrives, then collected until
  `\n`. A new `$`/`!` in the middle of a line restarts the line. Each line is sent
  on as a whole with `\r\n`. Lines can be up to 82 characters (85-byte buffer).
- **Date fix, once per boot.**
  1. Until the fix has been sent, the GPS→host task reads `hhmmss` from field 1
     of `$--GGA`, `$--ZDA` or `$--RMC` and stores it with a timestamp.
  2. The first host→GPS line that starts with `TRIGGER_PREFIX`
     (`$PFEC,GPint,ZDA00`) is **not** passed on. In its place the bridge sends
     `$XXZDA,hhmmss,DD,MM,YYYY,zh,zm`, using the stored time (advanced by the
     time elapsed since it was read) and a fixed date (default `01,12,2026`).
  3. The flag is set. From then on every line passes both ways unchanged.
- **Repeat after every reset.** The flag lives in normal RAM, so power-up,
  watchdog reset, panic, `esp_restart()` and brownout all clear it, and the date
  fix runs again.
- **Watchdogs.** Both tasks are registered with the task watchdog (5 s, panic
  and reboot). The interrupt watchdog is also on.
- **Wrong baud / bad line.** Frame, parity and break errors, FIFO overflows,
  non-printable bytes and too-long lines are counted. 25 errors within 10 s →
  `esp_restart()`.
- **Debug pulse.** GPIO5 goes high for 100 µs on every trigger match. The pulse
  comes about 10 ms after the line's `\n`, because of the UART RX idle timeout.

### `$XXZDA` format (Furuno)

```
$XXZDA,hhmmss,DD,MM,YYYY,zh,zm<CR><LF>
        |      |  |  |    |  +-- local zone minutes 00..59
        |      |  |  |    +----- local zone hours -13..+13
        |      |  |  +---------- year 2002..2079
        |      |  +------------- month
        |      +---------------- day
        +----------------------- UTC time
```

Note the sign convention: **local time = UTC − zone**. For CET (UTC+1) use
`-01`, and `-02` for CEST. The default `+00` keeps everything in UTC.
Date, time and zone must be set together.

## Hardware

| Signal            | ESP32-C3 pin | Notes                                   |
|-------------------|--------------|-----------------------------------------|
| GPS TX → bridge   | GPIO20 (RXD0)|                                         |
| bridge → GPS RX   | GPIO21 (TXD0)| receives the `$XXZDA` replacement       |
| Host TX → bridge  | GPIO6 (RXD1) | carries the trigger `$PFEC,GPint,ZDA00` |
| bridge → Host RX  | GPIO7 (TXD1) |                                         |
| Debug pulse       | GPIO5        | optional, for a logic analyzer          |
| Logs              | GPIO18/19    | native USB (USB-Serial-JTAG)            |

- The serial lines are **3.3 V TTL**, 9600 baud, 8N1. If your lines are 5 V
  or RS-232/RS-422, use a level shifter or transceiver.
- Avoid GPIO2/8/9 (strapping pins), GPIO12–17 (flash) and GPIO18/19 (USB).
- **Power:** if the board is powered from the instrument's internal 5 V,
  do **not** connect USB at the same time, because the two 5 V supplies would
  feed into each other. Either disconnect the internal 5 V before flashing, or
  put a Schottky diode (e.g. 1N5819 / SS14) in series with the internal 5 V
  feed:

  ```
  internal 5V ──►|── board 5V pin        (GND stays common)
  ```
## Howto make the needed mods

- Carefully remove the GT-8031F module, print traces are fragile ! Bent the pins 3 & 4
  sideways, make sure they don't touch anything, then solder wire to pin 3 & 4, route
  these wire through corner gaps of the tin can opposite site of the antenna cable.
- Place some small pieces of tape (capton) beside the 10 pin pcb connector.
- Mount the GT-8031F module in the pcb connect slightly higher than it originally
  was mounted, this assure enough clearance for the bent pin and solder it in place.
- Assure that the pins of the module shielding are also soldered, then cover the top of 
  the GT-8031F mdule with capton tape and dualside sticky tape on top of it, with that
  in place it's time the mount the ESP32-c3 on top of the sticky tape, orient the usb
  connect sideways so it can be used to flash the device.
- Attach two wires from the bottom side of the pcb from pin 3 & 4 toe be routed to
  pin 7 & 6 of the ESP32 - C3 (3 to 7 & 4 to 6)
- The wire from the GT-8031F module are attached pin 3 to Rx and pin 4 to Tx
- Attach wire from GND pin ESP32-C3 to GND of the system.
- Attach diode SS14 with cathode to VBus pin of ESP32-C3 and wire from anode to then
  +5V of the system (white fuse = +5V)
- Check in the src/main.cpp your time offset to UTC time and adjust value +x/-x 
- CHECK YOUR WORK and ASSURE is done correctly without any shorts !!
- Attach USB cable, compile / flash your ESP32-C3, remove the USB cable.
- Power up your GPSDO system and validate data to exist on all 4 uart pins.
- It may take quite some time, up to an hour before the GPSDO has all the satellites
  it need for proper fix, typically at least 4 are needed and the OSCX to be heated up.
- The the ACT/ALM led starts with a fast flash ritme neaming your GSPO is locked agian.

## Build & flash

PlatformIO, framework `espidf`, board `esp32-c3-devkitm-1` (change it in
`platformio.ini` for your board).

```
pio run                 # build
pio run -t upload       # flash
pio device monitor      # logs (native USB only)
```

`sdkconfig.defaults` sends **all** console output to the native USB port, so the
NMEA UARTs carry NMEA data only. ESP-IDF only reads `sdkconfig.defaults` when it
creates `sdkconfig.<env>`. If you change it, delete `sdkconfig.esp32-c3` and run
`pio run -t clean` before building.

## Configuration (`src/main.cpp`)

| Define                       | Default               | Meaning                                    |
|------------------------------|-----------------------|--------------------------------------------|
| `UART0_BAUD`, `UART1_BAUD`   | 9600                  | 8N1                                        |
| `LINE_MAX_LEN`               | 82                    | max characters per line (without CR/LF)    |
| `TRIGGER_RX_PORT`            | `UART_NUM_1`          | UART whose RX carries the trigger line     |
| `TRIGGER_PREFIX`             | `$PFEC,GPint,ZDA00`   | line that is replaced (prefix match)       |
| `FIX_DAY/MONTH/YEAR`         | 1 / 12 / 2026         | date sent in `$XXZDA`                      |
| `FIX_ZONE_HOUR/MIN`          | `+00` / `00`          | Furuno zone (local = UTC − zone)           |
| `REPL_ADD_CHECKSUM`          | 0                     | append `*hh` (this receiver sends none)    |
| `DBG_PULSE_PIN`, `_US`       | GPIO5, 100 µs         | debug pulse                                |
| `ERR_LIMIT`, `ERR_WINDOW_MS` | 25, 10000             | errors before restart                      |

## Lessons learned

- **Check the antenna first.** The date fix alone gave no fix. The external
  antenna was dead. With an active antenna, check the cable and the connector
  that carry its DC supply too.
- **The first fix is slow.** With old stored satellite data the receiver needs
  a clear view of the sky and at least about 12.5 minutes (a full almanac
  download). Watch `$GPGSV` (satellites, SNR) and the fix quality in `$GPGGA`
  (`0` → `1`).
- **The time comes from the receiver itself.** Without a fix, the receiver's
  clock starts at 00:00:00 at power-up, so `$XXZDA` carries that time, not real
  UTC. That's fine: the date selects the week window, and the receiver corrects
  the time once it has a fix. For real UTC, add an RTC module (e.g. DS3231) or
  SNTP over Wi-Fi.
- **Boot ROM output.** At every reset the ESP32-C3's ROM prints about 10 lines
  at 115200 baud on GPIO21 (TXD0). None of it starts with `$`, so NMEA parsers
  ignore it. It can only be switched off permanently with an eFuse
  (`CONFIG_BOOT_ROM_LOG_ALWAYS_OFF`), which cannot be undone.

## Limitations

- The fixed date works until the next GPS week rollover (November 2038). After
  that, set `FIX_YEAR` to a later year.
- No position or almanac is injected; only date and time.
- The receiver's protocol was confirmed with captured traffic from one Furuno
  receiver. Other receivers may use other sentences or trigger lines.


## Acknowledgements

The a solution for the NMEA based GT-8031F data stream was based on the Motorola solution found on github and created byte
https://github.com/tomverbeure/tomverbeure.github.io/blob/master/_posts/2024-08-18-Fixing-the-Symmetricom-S200-GPS-Week-Number-Rollover-Problem.md

This was made possible largely thanks with help of Claude) — a real game-changer for the codebase.

Have fun building!

## License

MIT – see [LICENSE](LICENSE).
