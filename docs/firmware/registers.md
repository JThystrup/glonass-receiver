# Registers and the binary protocol

The receiver answers a binary protocol on the same serial port as its NMEA text: one frame reads or writes a 32-bit register, and a few frames return a status block.

A host that sends nothing only sees NMEA. Replies are queued as whole frames between two NMEA sentences, so a viewer that reads text never sees a sentence cut by a frame. The reference codec is [glonass/host_proto.py](../../glonass/host_proto.py); the firmware side is [proto.c](../../firmware/gnss/proto.c) and [proto.h](../../firmware/gnss/proto.h). The receiver firmware on the FPGA's CPU answers every frame. On the primary image some registers belong to the position engine on the STM32: the firmware forwards those writes and answers reads from what the engine last reported ([below](#position-engine-on-the-stm32)).

> **Note:** **Verified on hardware** on the first board: reads and writes with `host_proto.py` over the STM32's USB port, among them `0x43`, `0x44`, `0x4F`, `0x59`, `0x73`, `0x74` and the reboot through `0x1F`, which returned to NMEA in 12 s ([carrier bring-up](../CARRIER_BRINGUP.md#7-the-rom-bios-self-test-soc-uart-max2769b-configuration), steps 7 and 10). Registers `0x75` to `0x78` have not been read on the board: **Not yet tested**. The values in the tables are read from the host model (**Simulation only**).

## Frame format

```
A5 5A | type u8 | length u16 LE | payload | CRC-16 u16 LE
```

The CRC is CRC-16/CCITT-FALSE (polynomial `0x1021`, start value `0xFFFF`) over type, length and payload. Bytes outside a frame are ignored. A frame that pauses for more than 10 ms between two bytes is dropped, a request payload over 16 bytes is dropped at the length field, and a bad CRC is counted and dropped. Numbers are little-endian.

| Type | Request | Reply |
|---|---|---|
| `0x01` | ID request | `0x81`: the text `GLONASS-L1 <board> fw v3.0 GNSS` plus ` harness` or ` live`. The board name comes from the SoC build: `carrier` on every carrier image, so `GLONASS-L1 carrier fw v3.0 GNSS live` |
| `0x02` | register write: address u8, value u32 | none |
| `0x03` | register read: address u8 | `0x83`: address u8, value u32 |
| `0x20` | scenario control: op u8 (0 status, 1 start = restart the playback and the cold start, 2 stop) | `0xA0`: 40 bytes of player state (harness; the live build has no player, so only the op and the sample counter mean anything) |
| `0x21` | receiver status | `0xA1`: 32 bytes: mode u8, tracked u8, used u8, valid u8, fixes u32, lat i32 (1e-7 deg), lon i32, alt MSL cm i32, health u32, cpu permille u32, uptime s u32 |
| `0x30` | flash update (the carrier's SDRAM images) | `0xB0`: op u8, seq u16, status u8, then the op's data. Ops INFO, OPEN, CLOSE, ERASE, WRITE (up to 256 bytes), CRC, READ, STATUS, COPY; every byte layout is in [update.h](../../firmware/gnss/update.h). Firmware without the service does not answer; a SoC without the flash master answers status 8 `NO_FLASH`. **Simulation only** ([Update the receiver over USB](../guides/updating-the-receiver.md)) |

The main loop answers between two of its passes, so a reply can wait for a search step, and on the fallback images for the solver: allow up to 3 s. Do not send registers back to back faster than the receive ring (256 bytes) is emptied: send a few, wait for the replies.

## Worked example: read PPS_STATE

You want to know whether the PPS output is on. `PPS_STATE` is register `0x5F`. This is real traffic from the host model running the carrier SDRAM image's options, with a held position and one satellite (**Simulation only**); a board would use the same bytes.

```bash
.venv/Scripts/python -c "from glonass import host_proto as HP; print(HP.encode_reg_read(0x5F).hex(' ').upper())"
```

```
A5 5A 03 01 00 5F 36 83          request: sync, type 03 read, length 1, address 5F, CRC
A5 5A 83 05 00 5F F2 00 00 00 83 7F   reply: type 83, length 5, address 5F, value, CRC
```

The value is `0x000000F2`. Bits 0 to 2 are 2: time **valid**. Bit 4: PPS core present. Bit 5: output on. Bit 6: armed. Bit 7: core running. Bits 8 to 31 are 0: the last accepted solution is from this second. The ID request is `A5 5A 01 00 00 AC FB`; its reply carries the text, here `GLONASS-L1 carrier fw v3.0 GNSS live` (`A5 5A 81 24 00 47 4C ...`, 36 bytes of text). Other tools that do this for you: [read registers](../guides/read-registers.md) and [tools](../software/tools.md).

## Registers

**Access:** r read-only, w write-only, rw both. Unknown addresses read 0 and ignore writes. **Where:** both builds unless noted; the *harness* is the build with a virtual front end. Values are as read from the host model at boot unless noted.

### Identity and control

| Addr | Name | Acc | Meaning | Where |
|---|---|---|---|---|
| `0x00` | ID | r | `0x474C0300`: `GL`, application v3.0 (the same as the ID text) | both |
| `0x07` | UPTIME_S | r | seconds since boot (1 kHz tick count / 1000) | both |
| `0x08` | MAX2769B_CONF1 | r | the front end's configuration words as programmed, 28 bits each: `0x08` CONF1, `0x09` CONF2, `0x0A` PLLCONF, `0x0B` DIV, `0x0C` FDIV. Live reads `0x0A29B80D` in CONF1 | live (0 in the host harness) |
| `0x1B` | UART_BAUD | r | the serial port's baud: `0x0001C200` = 115,200, the carrier SoC's own rate. On the STM32 link there is no baud rate and the value has no meaning | both |
| `0x1C` | BUILD_ID | r | CRC-32 of the SoC identifier string compiled in (0: none); the host model reads `0x484F5354` | both |
| `0x1D` | BUILD_FLAGS | r | bit 0 XIP (runs in place), bit 1 PARK, bit 3 GNSS, bit 4 HARNESS | both |
| `0x1E` | PARK | w | `0x5041524B` (`PARK`): the CPU answers `PARKED` on the serial port and stops, with no flash access afterwards. Handled in the UART interrupt. Only a reset ends it | both |
| `0x1F` | REBOOT | w | `0x5245424F` (`REBO`): drains the TX ring and resets the SoC; the BIOS starts again. Ignored while the update service holds resets: a region open, or the firmware slot written and not yet found valid ([update.h](../../firmware/gnss/update.h)) | both |

### Receiver state

| Addr | Name | Acc | Meaning | Where |
|---|---|---|---|---|
| `0x40` | MODE | r | 0 BOOT, 1 ACQ, 2 TRACK, 3 STOPPED, 4 FAULT ([receiver flow](receiver-flow.md)) | both |
| `0x41` | TRACKED | r | channels in TRACKING | both |
| `0x42` | FIXES | r | epochs with a valid fix (3D or height-aided) since the stream last started. A time-only epoch does not count. On the primary image, with the navigation filter on, it counts the filter's fixes | both |
| `0x43` | CPU_PERMILLE | r | interrupt plus main-loop work over the last second, per mille (1000 = 100 %). The background search is not in it | both |
| `0x44` | HEALTH | rw | sticky problem bits since boot (table below). Write: the bits set in the value are cleared | both |
| `0x45` | NMEA_CFG | rw | which sentences and talkers ([NMEA](nmea.md)); boot `0x0000057F` | both |
| `0x46` | SAMPLE_LO | r | low 32 bits of the 48-bit sample counter, read now | both |
| `0x47` | SAMPLE_HI | r | high bits of the same counter. It is a separate read: for an exact value read HI, LO, HI and retry if HI changed | both |
| `0x48` | SCN_STATE | rw | player state: 0 none, 1 ready, 2 primed, 3 running, 4 done, 5 stopped. Write 0 status, 1 start, 2 stop | harness |
| `0x49` | SCN_NEXT_RECORD | r | index of the next scenario record to play | harness |
| `0x4A` | ISR_MAX_US | rw | longest correlator service, us, since boot. Any write clears it | both |
| `0x4B` | TTFF_MS | r | ms from the stream start to the first fix; 0 = none yet. It is taken at the first epoch whose FIXES is not 0, so on the primary image it is right only for the first stream after the STM32 started | both |
| `0x4F` | BOOT_FLAGS | r | start-up checks (table below) | both |
| `0x50` | ACQ_CAND | r | bit k+7 set for each candidate of the last cold search (k = -7 to +6: bits 0 to 13) | both |
| `0x51` | SAMPLE_RATE_HZ | r | the measured sample rate; 0 until the check has run | both |
| `0x52` | STACK_PEAK | r | deepest stack use since boot, bytes (the painted stack is scanned on request); 0 on the host | target |
| `0x53` | STACK_SIZE | r | bytes from the end of `.bss` to the top of block RAM; 0 on the host | target |
| `0x54` | LED | rw | read: bit 0 the firmware drives the LED, bit 1 the LED is on, bit 8 a led-test hold is pending, bits 9 and 11 always 1. Write `0x4C54 << 16 | op << 8 | value`: a led-test hold ([led_status.h](../../firmware/gnss/led_status.h)); any other value is ignored | both |

### Last fix

| Addr | Name | Acc | Meaning | Where |
|---|---|---|---|---|
| `0x4C` | LAT_E7 | r | latitude of the last fix, 1e-7 deg, signed (0 before the first fix) | both |
| `0x4D` | LON_E7 | r | longitude, 1e-7 deg, signed | both |
| `0x4E` | ALT_MSL_CM | r | altitude above mean sea level, cm, signed | both |
| `0x59` | ALT_HOLD_CM | rw | held ellipsoidal height in cm, i32, for a height-aided fix before any 3D fix has given one. `0x80000000` = none (boot). Kept when the stream restarts. On the primary image the STM32 also keeps it in its flash, so it outlives a power cycle; elsewhere write it again after every start ([below](#position-engine-on-the-stm32)) | both |
| `0x5A` | FIXES_2D | r | how many of FIXES were height-aided (with the navigation filter: took fewer than 4 pseudoranges) | both |
| `0x5B` | CODE_LOSSES | r | channels the tracker's code-lock test gave up since boot | both |

### Front end and stream

| Addr | Name | Acc | Meaning | Where |
|---|---|---|---|---|
| `0x55` | STREAM_TIMEOUTS | r | correlator-bridge timeouts since FPGA configuration | target |
| `0x56` | STREAM_CDC_DROPS | r | clk96 clock-crossing drops since FPGA configuration | target |
| `0x57` | STREAM_LIVE_DROPS | r | live-ADC drops in the sample hub since FPGA configuration | target |
| `0x58` | STREAM_FAULTS_BASE | r | the sum of the three counters when the stream last started. HEALTH bit 10 means the sum has moved away from it | target |
| `0x72` | FE_WRITES | rw | MAX2769B configuration frames sent since FPGA configuration, 8 per sequence (8 = the FPGA's own at start-up; a CHIPEN cycle adds 16). Write `0x46455253` (`FERS`) to send the configuration again; other values are ignored | live (harness reads 0) |
| `0x77` | FE_CYCLES | rw | bits 0 to 15 MAX2769B CHIPEN cycles the firmware started since FPGA configuration (the gateware's count: the CPU reset that a cycle causes on the carrier does not clear it; 0 without the CLKOUT watchdog); bits 16 to 31 firings of the no-signal rule since boot (`GNSS_FE_RESEND_NOSIG_MS`, `GNSS_FE_CHIPEN_EVERY`). Write `0x43484950` (`CHIP`) to cycle CHIPEN now: on the carrier CLKOUT stops for about 14 ms and the receiver CPU boots again, so the write gets no reply; without the watchdog the configuration is sent instead. Ignored while the update service holds resets, as `0x1F` | live (harness reads 0) |
| `0x78` | FE_WDOG | r | the carrier's CLKOUT watchdog since FPGA configuration: bits 0 to 15 attempts made because CLKOUT was absent, bits 16 to 23 recoveries (saturating at 255), bits 24 to 31 attempts the last recovery needed (odd: re-writing the registers was enough, even: it took a CHIPEN cycle). 0 without the watchdog | carrier |

### Time and PPS

Details: [timing](timing.md).

| Addr | Name | Acc | Meaning | Where |
|---|---|---|---|---|
| `0x5C` | PPS_CFG | rw | bit 0 ENABLE (drive the pin while the time is good), bit 1 INVERT, bit 2 ALIGN (fix instants at the UTC second + 1 ms while the PPS runs). Boot `0x5` | both |
| `0x5D` | PPS_OFFSET_NS | rw | i32 ns added to every edge, positive = later (cable and front-end delay). Clamped to ±500,000. Boot 0 | both |
| `0x5E` | PPS_LIMIT_NS | rw | the pin is driven only while the predicted 1-sigma error at the edge is at or below this. Boot 10,000 | both |
| `0x5F` | PPS_STATE | r | bits 0 to 2 time state: 0 none, 1 initialising, 2 valid, 3 holdover, 4 stream fault, 5 expired; bit 4 PPS core present, bit 5 output on, bit 6 armed, bit 7 core running; bits 8 to 31 seconds since the last accepted solution (saturating) | both |
| `0x60` | PPS_EDGES | r | edges produced with the output on, since boot | both |
| `0x61` | PPS_LATES | r | arms the core refused as late, since boot | both |
| `0x62` | TIME_UNC_NS | r | predicted 1-sigma time error at the next edge (no core: at the last epoch), ns; `0xFFFFFFFF` = no valid time | both |
| `0x63` | TIME_REJECTS | r | solutions the clock filter's gate refused, since boot | both |

### Held position and time source

| Addr | Name | Acc | Meaning | Where |
|---|---|---|---|---|
| `0x64` | POS_LAT_E7 | rw | write: stage the latitude of a position to hold, 1e-7 deg WGS-84. Read: the held position's; `0x80000000` = none | both |
| `0x65` | POS_LON_E7 | rw | the same for the longitude | both |
| `0x66` | POS_HGT_CM | rw | the same for the ellipsoidal height, cm | both |
| `0x67` | POS_SIGMA_CM | rw | write `1` to `0xFFFFFFFE`: commit the staged position with this 1-sigma (cm, along any line); it replaces a survey. 0 is ignored. Read: the held position's 1-sigma, `0xFFFFFFFF` = none | both |
| `0x68` | POS_STATE | rw | read: bits 0 to 1 source (0 none, 1 survey-in, 2 register), bit 2 used for timing, bit 3 refused (`GNSS_HOLD_BAD_FIXES` fixes disagreed with a register position), bit 4 survey has no window yet, bit 5 survey enabled, bits 8 to 15 windows merged, bits 16 to 31 fixes in the open window. Write 0: forget the held position | both |
| `0x69` | TIME_SRC_CFG | rw | bit 0 TIME_ONLY (time from a usable held position), bit 1 SURVEY (survey-in while no register position is set), bit 2 PREFER (also when the PVT fix is weak). Boot `0x7` | both |
| `0x6A` | TIME_SRC | r | bits 0 to 2 the last epoch's time source (0 none, 1 3D fix, 2 height-aided, 3 held position with 2 or more satellites, 4 held position with 1); bits 4 to 7 satellites of the last time-only solution; bits 8 to 31 seconds since the last cross-check (`0xFFFFFF` = none yet) | both |
| `0x6B` | TIME_ONLY_COUNT | r | bits 0 to 15 time-only solutions given to the clock filter, bits 16 to 31 refused by the time-only rules; both since boot, saturating | both |

### Search statistics

All read-only, since boot. Builds without such a search read 0 (the harness images keep none).

| Addr | Name | Meaning | Where |
|---|---|---|---|
| `0x6C` | CH_DROPS | TRACKING channels stopped for a search (re-search rules, all-lost restart) | live |
| `0x6D` | RESEARCHES | bits 0 to 15 re-searches started by the no-fix and 2D rules; bits 16 to 31 the 2D rule's interval now, minutes. The rules are off on the SDRAM images, which search in the background, so this reads 0 there | live |
| `0x6E` | HANDBACKS | bits 0 to 15 satellites handed back from their saved state (needs `GNSS_REHANDOFF`); bits 16 to 31 channels started with a cached ephemeris (needs `GNSS_NAV_CACHE`) | live |
| `0x6F` | BG_CPU_PERMILLE | the background search's CPU over the last second, per mille (not in `0x43`) | live |
| `0x70` | BG_SEARCH | bits 0 to 7 the k being searched plus 7 (`0xFF` = resting, or no background search: the XIP fallback); bits 8 to 15 detections handed on; bits 16 to 31 k searches finished | live |
| `0x71` | BG_LATE | background steps that ended after the fix epoch they had to end before; should stay 0 | live |

### Position engine on the STM32

These exist on the primary image and on a shadow build (`GNSS_ENGINE` 1 or 2). With the engine on the FPGA's CPU they read 0.

| Addr | Name | Acc | Meaning | Where |
|---|---|---|---|---|
| `0x73` | ENGINE | r | bit 0 the engine answers: its HELLO, or its answer to an epoch, was the last thing heard from it (0 after an epoch it did not answer, until it answers again); bits 1 to 2 the epoch in flight (0 none, 1 waiting for its measurement, 2 for its summary); bits 8 to 15 epochs it did not answer, saturating; bits 16 to 31 messages received | carrier `_mcu` |
| `0x74` | ENGINE_SHADOW | r | `GNSS_ENGINE` 2 (both engines, compared): bits 0 to 15 epochs compared; bits 16 to 23 epochs whose clock-filter measurement differed, bits 24 to 31 those whose summary differed (saturating at 255; both should stay 0) | carrier `_mcu` |
| `0x75` | NAV_MODEL | rw | the STM32 engine's navigation filter (Kalman filter, [nav_kf.h](../../firmware/lib/nav/nav_kf.h)): 0 the snapshot solver's fixes alone, 1 static (the default: the antenna does not move), 2 walking, 3 vehicle; other values ignored. A change restarts the filter. `GNSS_ENGINE` 2 forwards it but the STM32 then runs the snapshot path only | carrier `_mcu` |
| `0x76` | KF_STATUS | r | the filter's last epoch: bits 0 to 15 its horizontal 1-sigma in dm (0xFFFF none), bits 16 to 23 restarts (saturating), bits 24 to 27 its GGA quality (0 none, 1 fix, 6 coasting without satellites), bits 28 to 31 NAV_MODEL | carrier `_mcu` |

On the primary image the engine also owns the settings behind `0x45` NMEA_CFG, `0x59`, `0x64` to `0x69` and `0x75`. The receiver firmware forwards each write on the link's engine channel. It answers reads of `0x64` to `0x68`, `0x6A`, `0x6B` and `0x76` from the engine's report of the last epoch, and reads of `0x45`, `0x59`, `0x69` and `0x75` from its own copy of what was written.

> **Note:** The two processors restart apart, and the settings outlive either restart alone. When the FPGA's CPU restarts by itself (register `0x1F`, SW1, a CHIPEN cycle), the receiver firmware says HELLO, the engine answers with the settings it holds, and `0x45`, `0x59`, `0x69` and `0x75` read them again within a few milliseconds. A register you write in that moment keeps your value. The held position stays in the engine and shows in `0x64` to `0x68` from the next epoch. When the STM32 restarts by itself, the receiver firmware sends it the settings again, with a position written since the receiver firmware's own start, and the engine surveys a position it had surveyed anew. A power cycle restarts both: the STM32 keeps `0x45`, `0x59`, `0x69`, `0x75` and a position you wrote (not one it surveyed, and not one it refused) in its flash once they have stood unchanged for 30 s, starts with them, and answers the starting receiver firmware with them as above. An STM32 firmware that doesn't know this exchange (engine protocol version 1) answers with its HELLO alone: with it, an FPGA-only restart sets the engine back to the boot values the registers read. **Simulation only**: both restarts and the power cycle run in the host co-simulation (`tests/test_engine_cosim.py`, `tests/test_stm32_settings.py`), not yet on the board. An STM32 firmware that doesn't keep them starts with nothing after a power cycle: by a window, the first board once went 9 days without a fix until its held height was written again.

### Bit fields

| Register | Bits |
|---|---|
| `0x44` HEALTH | 0 DUMP_OVERRUN (a record completed before the last was read; per-record mode only), 1 SAMPLE_DROP (lost samples; also stops the PPS), 2 SEQ_GAP (a correlator record was lost), 3 VFE_LATE, 4 VFE_SYM_OVF, 5 VFE_UNDERFLOW (harness only), 6 STRQ_DROP (string queue overflow), 7 UART_DROP (a message did not fit the TX ring), 8 COMMIT_SKIP (an NCO commit was skipped), 9 REC_LEAD (harness record lead too small), 10 SOC_STREAM (stream fault counters moved), 11 LATE_LOAD (a channel load was late) |
| `0x45` NMEA_CFG | 0 GGA, 1 RMC, 2 GSA, 3 GSV, 4 VTG, 5 ZDA, 6 `$PGLNS` T / S / C, 8 talker `GN` for the fix sentences (else `GL`), 9 talker `GN` for GSV (else `GL`), 10 debug sentences. Write `0x7F` to get every sentence with talker `GL` and no debug lines |
| `0x4F` BOOT_FLAGS | 0 correlator found, 1 virtual front end found, 2 scenario found (harness), 3 MAX2769B words match, 4 CLKOUT present and 19.18 to 19.22 MHz (live), 5 sample clock within 0.1 %, 6 sample-clock check finished |

## Next

* [NMEA output](nmea.md): the text side
* [Timing](timing.md) for registers `0x5C` to `0x6B`
* [Read registers](../guides/read-registers.md), [held position](../guides/held-position.md), [PPS timing](../guides/pps-timing.md)

Source of truth: [proto.h](../../firmware/gnss/proto.h), [proto.c](../../firmware/gnss/proto.c), [fix.c](../../firmware/gnss/fix.c) (the engine's registers), [gnss.h](../../firmware/gnss/gnss.h), [nmea_out.h](../../firmware/gnss/nmea_out.h), and boot values read from the host model. `tests/test_docs.py` checks that every `PR_` register in `proto.h` appears here.
