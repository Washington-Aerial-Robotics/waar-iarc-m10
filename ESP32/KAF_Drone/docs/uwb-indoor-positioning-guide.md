# UWB Indoor Positioning: Build Guide

Written for: a club member who will build this themselves. You know the Arduino IDE and have flashed the flight controller (FC) before. No UWB experience needed.

Status: untested plan. Parts marked **(write)** don't exist yet. Everything else is already in the repo.

## What you're building

A Makerfabs ESP32-UWB-DW3000 board on the drone (the **tag**) replaces the GPS module. The tag measures distance to 4 fixed boards (the **anchors**), works out its own x and y, and sends them to the FC over the GPS wires. The barometer still gives altitude.

```
Anchor 0, 1, 2, 3          fixed, surveyed, around the arena
        | UWB distance ranges
        v
TAG (on drone) --UART, 115200--> FC  (same pins the GPS used)
                                  FC: x, y from tag, z from barometer
```

## Decisions already made

Change these only with the lead.

| Decision | Choice | Why |
|---|---|---|
| Where the DW3000 lives | Its own Makerfabs board (tag), not the FC | The FC's DW3000 bring-up fails (`DW_NOT_IDLE`). The board works alone. |
| Ranging method | Single-sided TWR (from `tests/PNT`) | Sketches already exist |
| Anchors | 4 | 3 is the minimum. 4 gives redundancy. |
| Solve | 2D (x, y) on the tag. z from barometer. | Anchors on one floor can't resolve height. |
| Tag to FC link | UART1, 115200, 14-byte frame | Simpler than the GPS NMEA parser |
| Where it plugs in | The GPS slot, switched by `POSITION_SOURCE_UWB` | Smallest change. Set it to 0 to go back to GPS. |

## Before you start

**Parts:** 5 Makerfabs ESP32-UWB-DW3000 boards (4 anchors, 1 tag), a USB cable and power source for each, a tape measure, the FC, a battery, jumper wires.

**Rules:**
- Work on a new git branch. Never commit `wifi_credentials.h`.
- Keep `peripheral_dw3000Init()` commented out in `soft/firmware_full/firmware_full.ino`. Do not enable it on the FC.
- Props off for everything until step 6.
- Ask the lead before editing code below the `DO NOT MODIFY` line in `src/auxilary/estimation.cpp` (step 5 needs it).

**Arduino setup:** The README's `flashing_examples/` path doesn't exist in this repo. Open `soft/firmware_full/firmware_full.ino` directly. Install `KAF_Drone` as a library first (README step 2).

## Step 1: One tag, one anchor, correct distance

Files: `tests/PNT/range_rx/range_rx.ino` (initiator, becomes the tag) and `tests/PNT/range_tx/range_tx.ino` (responder, becomes the anchor).

1. Create two sketch folders: `uwb_tag/` and `uwb_anchor/`. Copy `range_rx.ino` to `uwb_tag/uwb_tag.ino` and `range_tx.ino` to `uwb_anchor/uwb_anchor.ino`.
2. Copy **every file** from `src/lib/Dw3000/` into both folders. The sketches include `dw3000.h` and won't compile without them.
3. Flash the anchor, then the tag. Open the serial monitor at 115200.
4. Place the boards 1 m, 3 m and 5 m apart (tape measure). Read the `DIST` lines.

**Done when:** the average of 20 readings is within 10 cm of the tape at all three distances.

**If it's off by a steady amount:** antenna delay. `TX_ANT_DLY` and `RX_ANT_DLY` are both `16385` (the default). Change both by the same step (try ±50), reflash, and check which way the average moves. Keep a log of the value that matches. Do this per board.

## Step 2: Give each anchor an ID

Right now every anchor answers every poll, so several anchors would collide. Fix it with an ID byte:
- Tag puts the target anchor ID in **poll byte 10**.
- Anchor puts its own ID in **response byte 18**. (Bytes 10–17 of the response already hold timestamps.)

Tag (`uwb_tag.ino`), **(write)**:
```cpp
uint8_t anchorId;                      // loop 0..3
// before dwt_starttx() in loop():
tx_poll_msg[10] = anchorId;
// after receiving the response, before using it:
if( rx_buffer[18] != anchorId ) { /* wrong anchor: skip this range */ }
```

Anchor (`uwb_anchor.ino`), **(write)**:
```cpp
#define MY_ANCHOR_ID 0                 // 0..3, different on every board, label the board
// change the poll check to:
if( memcmp(rx_buffer, rx_poll_msg, ALL_MSG_COMMON_LEN) == 0 && rx_buffer[10] == MY_ANCHOR_ID )
// when building the response:
tx_resp_msg[18] = MY_ANCHOR_ID;
```

Tag cycles through anchors 0, 1, 2, 3 and removes the `Sleep()` between readings.

**Done when:** all 4 anchors print a range each cycle, each within 10 cm of the tape. Unplugging an anchor gives no range for it, not a wrong one.

## Step 3: Solve x, y on the tag (write)

**Survey the anchors once per venue:**
- Anchor 0 is the origin (0, 0). Anchor 1 is on the x-axis. Anchors 2 and 3 sit off that line.
- Frame (matches the FC): x to the right, y 90° counter-clockwise from x viewed from above, z up.
- Measure to ±2 cm. Write the table in the team log and in the tag sketch as constants.

**Math:** subtracting anchor 0's circle equation from each other anchor's gives linear equations, so there's no iteration. For anchors i = 1..n-1:

- A_i = 2 · (a_i − a_0)
- b_i = r_0² − r_i² + |a_i|² − |a_0|²
- Solve (AᵀA) p = Aᵀb for p = (x, y).

```cpp
#include <math.h>
// ax[], ay[]: anchor positions (m). r[]: ranges (m). n = anchors used, n >= 3.
bool solve2D( const float* ax, const float* ay, const float* r, int n, float* x, float* y ) {
  if( n < 3 ) return false;
  double a11 = 0, a12 = 0, a22 = 0, b1 = 0, b2 = 0;
  for( int i = 1; i < n; i++ ) {
    double Ax = 2.0 * ( ax[i] - ax[0] );
    double Ay = 2.0 * ( ay[i] - ay[0] );
    double b  = (double)r[0]*r[0] - (double)r[i]*r[i]
              + (double)ax[i]*ax[i] + (double)ay[i]*ay[i]
              - (double)ax[0]*ax[0] - (double)ay[0]*ay[0];
    a11 += Ax*Ax;  a12 += Ax*Ay;  a22 += Ay*Ay;
    b1  += Ax*b;   b2  += Ay*b;
  }
  double det = a11*a22 - a12*a12;
  if( fabs( det ) < 1e-6 ) return false;      // anchors nearly in a line
  *x = (float)( ( a22*b1 - a12*b2 ) / det );
  *y = (float)( ( a11*b2 - a12*b1 ) / det );
  return true;
}
```

**Outlier check (recommended):** after solving, compute each residual `|p − a_i| − r_i`. If any is larger than about 0.3 m (tune it), drop that anchor and solve again. If fewer than 3 remain, set `valid = 0`.

**Done when:** with the tag at 3 known spots, printed x, y are within 10 cm of the tape.

## Step 4: Send position to the FC (write)

**Frame: 14 bytes, little-endian, packed:**

| Bytes | Field |
|---|---|
| 0–1 | Sync `0xA5 0x5A` |
| 2 | `seq`, counts up, wraps at 255 |
| 3 | `valid`, 1 = fresh solve |
| 4 | `anchors`, how many were used |
| 5–8 | `x`, float, metres |
| 9–12 | `y`, float, metres |
| 13 | Checksum: XOR of bytes 2–12 |

Put this struct in a shared header, `src/auxilary/uwb.h`, so both sides agree:
```cpp
#pragma pack(push, 1)
struct UwbFrame {
  uint8_t sync[2];   // 0xA5, 0x5A
  uint8_t seq;
  uint8_t valid;
  uint8_t anchors;
  float   x, y;
  uint8_t checksum;
};
#pragma pack(pop)
```

**Tag side:** fill the struct, compute the checksum over bytes 2–12, then send:
```cpp
const uint8_t* b = (const uint8_t*)&f;
uint8_t c = 0;
for( int i = 2; i < 13; i++ ) c ^= b[i];
f.checksum = c;
Serial1.write( (uint8_t*)&f, sizeof( f ) );   // sizeof = 14
```

**Pins:** pick two free GPIOs on the Makerfabs board from its pinout for `Serial1`. Avoid the DW3000 pins (4, 27, 34) and the SPI pins. `Serial` is the USB console, so don't use it for the FC link.

**Wiring:**
- Tag TX → FC GPIO16 (UART1 RX)
- Tag RX ← FC GPIO17 (UART1 TX)
- Common GND
- Tag gets its own regulated power. The DW3000 transmit spikes can brown out the FC.

**Test:** copy `soft/firmware_gpstest/` to `soft/firmware_uwbtest/`, replace its parser with the one in step 5, and print the frames. **Done when:** a minute of frames at about 10 Hz with no checksum errors.

## Step 5: FC receives the frame (write)

**New file `src/firmware/periph_uwb.cpp`** (next to `periph_samm10q.cpp`):

```cpp
#include "../auxilary/uwb.h"
#include "../auxilary/common_data.h"
#include "../auxilary/estimation.h"
#include <Arduino.h>
#include <string.h>

extern SENSOR_BUFFERTYPE;                //same declaration periph_samm10q.cpp uses

static uint8_t buf[14];
static uint8_t n = 0;

//Byte-by-byte parser. Drops a frame whose checksum fails.
static void parseByte( uint8_t c ) {
  if( n == 0 ) { if( c == 0xA5 ) buf[n++] = c; return; }
  if( n == 1 ) { if( c == 0x5A ) buf[n++] = c; else n = ( c == 0xA5 ) ? 1 : 0; return; }
  buf[n++] = c;
  if( n < 14 ) return;
  n = 0;
  uint8_t x = 0;
  for( int i = 2; i < 13; i++ ) x ^= buf[i];
  if( x != buf[13] ) return;
  UwbFrame f;
  memcpy( &f, buf, sizeof( f ) );
  if( f.valid ) {
    //Written into the GPS slot, so the existing estimator code uses it unchanged.
    //z is not used: estimate_position() takes the barometer when it is fresh.
    SENSOR_BUFFER.gps.position = { f.x, f.y, 0 };
    SENSOR_BUFFER.gps.update = true;
    SENSOR_BUFFER.gps.lastFixMillis = millis();
  }
}

void peripheral_uwbLoop() {
  SENSOR_BUFFER.gps.update = false;
  while( Serial1.available() > 0 ) parseByte( ( uint8_t )Serial1.read() );
}

void peripheral_uwbInit() {
  Serial1.begin( 115200, SERIAL_8N1, UART1RX, UART1TX );
  SENSOR_BUFFER.gps.originSet = true;    //UWB anchors define the frame, so no origin latch is needed
  SENSOR_BUFFER.gps.lastFixMillis = 0;
  n = 0;
}
```

**New file `src/auxilary/uwb.h`:**
```cpp
#define POSITION_SOURCE_UWB 1          //1 = UWB replaces GPS, 0 = GPS as before
#define UWB_STALE_MS 300UL             //no fresh frame this long = position invalid
void peripheral_uwbInit();
void peripheral_uwbLoop();
```
Put the `UwbFrame` struct from step 4 in this header too.

**Edit `src/auxilary/estimation.cpp`** (below the `DO NOT MODIFY` line, lead approval needed), **(write)**:
1. Top of file: change `extern` lines for `peripheral_samm10qInit/Loop` to `peripheral_uwbInit/Loop`, and `#include "uwb.h"`.
2. `estimation_reset()`: replace `peripheral_samm10qInit();` with `peripheral_uwbInit();`.
3. `estimation_step()`: replace `peripheral_samm10qLoop();` with `peripheral_uwbLoop();`.
4. `estimation_positionValid()`: use the UWB timeout when UWB is selected:
   ```cpp
   const unsigned long staleMs = POSITION_SOURCE_UWB ? UWB_STALE_MS : GPS_STALE_MS;
   return SENSOR_BUFFER.gps.originSet && SENSOR_BUFFER.gps.lastFixMillis != 0
       && ( millis() - SENSOR_BUFFER.gps.lastFixMillis ) <= staleMs;
   ```

Leave `periph_samm10q.cpp` in the build. The commander still calls `gps_setOrigin()` and `gps_isFixGood()` from it. Just don't call its init or loop.

**Done when:** the FC serial log prints a position that matches the tag's own print within 10 cm, and `estimation_positionValid` is true. Unplugging the tag makes it false within 300 ms.

## Step 6: Test ladder (props off, then tethered, then free flight)

1. **Still test:** tag held still for 60 s. Position spread should be under 10 cm peak to peak.
2. **Walk test:** walk the tag to 3 marked points. FC position should match the tape within 10 cm.
3. **Failsafe test:** unplug the tag during a flight-mode test. Check the serial log shows the position-invalid path. Read `commander.cpp` around line 747 to see what it does. Do this before any free flight.
4. **Tethered hover:** props on, tethered, low altitude. Hold for 2 minutes.
5. **Free flight:** only after 1–4 pass.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| `DIST` never prints | Anchor not powered, wrong ID, antenna unplugged |
| Ranges too long indoors | Reflections. Move anchors away from walls and metal. |
| Steady error on every range | Antenna delay not calibrated (step 1) |
| Position jumps | One anchor's range is bad (step 3 outlier check) |
| FC never shows valid | Baud mismatch, TX/RX swapped, GND not shared |
| Checksum errors | Wire too long, or tag power sagging |
| z drops to 0 | Barometer stale. `estimate_position()` falls back to `gps.z`, which is 0. |
| Tag works alone, not on FC | Tag browned out. Give it its own supply. |

## Open items for the lead

- An Aug 2026 design note on branch `qualification-uwb-relative-position` (`docs/qualification-uwb-positioning.md`) scoped UWB to Qualification Mode only, with the DW3000 on the FC. This guide follows the plan to replace GPS with a tag on its own board. Confirm the note is superseded.
- Approve the `estimation.cpp` edits in step 5.
- Confirm the field origin is Anchor 0 and the frame matches the mission waypoints.
