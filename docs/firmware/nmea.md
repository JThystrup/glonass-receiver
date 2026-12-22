# NMEA output

Every second the receiver sends one epoch of NMEA 0183 sentences on its serial port, together with its own `$PGLNS` status lines; this page lists every sentence and what this receiver puts in each field.

Any GNSS viewer can read the standard sentences from the USB serial port of the STM32 (115,200 baud 8N1 on the test-point UART images). Each sentence ends with `*CS` (the XOR checksum of the characters between `$` and `*`) and CRLF, and is at most 82 characters. A sentence is queued whole or not at all, so one is never cut by a binary reply or by another sentence.

> **Note:** **Verified on hardware** on the first board: this stream comes out of the STM32's USB port once a second ([carrier bring-up](../CARRIER_BRINGUP.md#10-the-position-engine-on-the-stm32), step 10), with position fixes and time-only epochs in it ([Status](../STATUS.md)). The example lines below are **Simulation only**: they come from the host model running the live build with the carrier SDRAM image's options on the Wettzell, Germany test scenario.

## One epoch, in order

| Sentence | Talker | Sent | Written by (primary image) |
|---|---|---|---|
| `$GNZDA` | GN | when the time is known (and not held back by the PPS, below) | the STM32 |
| `$GNGGA` | GN | every epoch | the STM32 |
| `$GNRMC` | GN | every epoch | the STM32 |
| `$GNGSA` | GN | every epoch | the STM32 |
| `$GLGSV` | GL | every epoch, 1 to 4 sentences of up to 4 satellites | the STM32 |
| `$GNVTG` | GN | every epoch | the STM32 |
| `$PGLNS,T`, `$PGLNS,S`, `$PGLNS,C` | | every epoch ([below](#pglns-status-sentences)) | the FPGA's CPU |

The talker is `GN` (combined GNSS) for the fix sentences and `GL` (GLONASS) for GSV. Satellite IDs are 64 + slot: slots 1 to 24 are IDs 65 to 88. Before the position sentences the debug lines `$PGLNS,Q`, `R`, `O`, `U`, `K` come out; after the epoch `$PGLNS,P`; `A`, `H`, `D` appear when a search result, a hand-off or a sampled record exists. Epochs come every second of sample time in modes ACQ and TRACK; with no stream only `$PGLNS,S` goes out ([receiver flow](receiver-flow.md)).

On the primary image the position engine on the STM32 writes the position sentences and its own debug lines (`Q`, `R`, `O`, `U`, `K`), and the receiver firmware on the FPGA's CPU writes the rest. The STM32 merges the two streams line by line, so each group keeps its order but the two can swap places within a second. On the fallback images one program writes everything, in the order of the table.

## Standard sentences

### GGA: position

`$GNGGA,hhmmss.ss,ddmm.mmmmmm,N,dddmm.mmmmmm,E,q,nn,h.h,alt,M,sep,M,,*CS`

| Field | This receiver |
|---|---|
| time | UTC, 10 ms resolution. Empty until the time is known |
| latitude, N/S; longitude, E/W | WGS-84, minutes with 6 decimals. Empty without a position |
| `q` quality | **0** no fix. **1** a fix, 3D or height-aided (on the carrier's STM32 engine: the navigation filter's fix, also from one or two satellites). **6** estimated: the navigation filter coasting without satellites, for up to 30 s. **7** a *time-only epoch*: the receiver has no position fix but took its time from a held position, and prints that position (manual input) |
| `nn` | satellites used in the fix (2 digits); with quality 7 the satellites of the time solution |
| HDOP | 1 decimal; empty for no fix and for quality 7 |
| altitude, `M` | above mean sea level (EGM96), m |
| separation, `M` | geoid separation, m |
| last two fields | age of differential data, station: always empty |

```
$GNGGA,181008.20,4908.652540,N,01252.732326,E,1,06,1.3,628.3,M,45.4,M,,*7E      3D fix, 6 satellites
$GNGGA,181012.00,4908.652000,N,01252.734000,E,7,01,,620.6,M,45.4,M,,*57         time-only epoch
$GNGGA,,,,,,0,00,,,M,,M,,*78                                                        no fix
```

### RMC: position, speed, date

`$GNRMC,hhmmss.ss,A,lat,N,lon,E,spd,crs,ddmmyy,,,mode*CS`. Status `A` for a fix and for a time-only epoch, `V` for none. Speed is in knots (empty without velocity and for a time-only epoch). Course is empty below 0.1 m/s, where it is only solver noise. The date is empty until known. Mode: `A` autonomous, `N` none, `M` manual input (time-only), `E` estimated (GGA quality 6).

```
$GNRMC,181010.20,A,4908.651364,N,01252.733694,E,0.03,,200926,,,A*57
$GNRMC,181012.00,A,4908.652000,N,01252.734000,E,,,200926,,,M*48
$GNRMC,,V,,,,,,,,,,N*4D
```

### GSA: satellites used and DOP

`$GNGSA,A,t,id x12,pdop,hdop,vdop*CS`. Type `t`: **3** 3D, **2** height-aided (a held height in place of a fourth satellite; with the navigation filter, any fix that took fewer than 4 pseudoranges), **1** no fix *or* a time-only epoch (the satellites used are still listed, the DOPs are empty).

```
$GNGSA,A,3,74,84,65,75,83,72,,,,,,,3.1,1.3,2.8*26        3D, six satellites
$GNGSA,A,2,74,84,75,,,,,,,,,,3.8,3.7,1.0*2E              height-aided, three satellites
$GNGSA,A,1,74,,,,,,,,,,,,,,*03                           time-only, one satellite
```

### GSV: satellites in view

`$GLGSV,total,index,inview,{id,el,az,cn0} x up to 4*CS`. The list holds every satellite whose slot is known: tracked ones, and ones the solver knows. Elevation and azimuth (degrees) are empty until a solution gives the geometry. C/N0 (dB-Hz) is empty for a satellite that is not tracked.

```
$GLGSV,2,1,06,74,63,049,45,84,41,111,43,65,36,282,42,75,46,299,44*6F
$GLGSV,2,2,06,83,31,042,40,72,20,226,37*6D
$GLGSV,1,1,03,74,,,46,84,,,42,75,,,42*69   no solution yet: no elevation or azimuth
$GLGSV,1,1,00*65                        nothing known yet
```

### VTG: course and speed

`$GNVTG,crs,T,,M,spd,N,kmh,K,mode*CS`. Mode `A` for a fix, `N` otherwise (also for a time-only epoch). Empty speed and course follow the RMC rules.

```
$GNVTG,,T,,M,0.03,N,0.1,K,A*0F
```

### ZDA: time and date

`$GNZDA,hhmmss.ss,dd,mm,yyyy,00,00*CS`; the last two fields (local zone) are always `00,00`. The first fix may print the time with an empty date, because the date comes from a string that arrives later. While the PPS runs, ZDA is held back for an epoch whose second the last PPS edge did not mark, so a client that pairs an edge with the time it read last (gpsd) stays in step.

```
$GNZDA,181010.20,20,09,2026,00,00*7E
```

### What a viewer sees in a time-only epoch

Quality 7 and RMC mode `M` mean "time, at a position you gave me". gpsd treats that as time-only: it counts it as a fix for its PPS and NTP use and reads the time from ZDA and RMC, while GSA keeps its mode at "no fix". See [timing](timing.md) and [held position](../guides/held-position.md).

## $PGLNS status sentences

`$PGLNS` is this receiver's own sentence family. The first three go out every epoch (switch them with `NMEA_CFG` bit 6); the rest are debug lines (bit 10), on by default in both builds and queued only while the TX ring has room to spare, so they never push out a fix sentence. `A`, `H`, `D` and `P` need 384 bytes free beyond their own line; `Q`, `R`, `O`, `U` and `K` need room for the whole epoch's output.

### `$PGLNS,T`: time and PPS

`$PGLNS,T,state,unc,bias,drift,holdover,pps,edges,lates,offset,rejects,src*CS`

| Field | Meaning |
|---|---|
| `state` | `N` none, `I` initialising, `V` valid (measured this epoch), `H` holdover (valid, no accepted solution for `holdover` s), `E` expired (1-sigma over 100 us), `F` stream fault until the stream restarts ([timing](timing.md)) |
| `unc` | predicted 1-sigma time error at the next PPS edge (no core: at the epoch), ns; only in V, H, E |
| `bias` | where the UTC second falls in the sample counter's nominal second, ns, (-5e8, 5e8] |
| `drift` | the sample clock's rate error, 1e-12 s/s (419569 = +0.42 ppm) |
| `holdover` | seconds since the last accepted solution (refusals count) |
| `pps` | `-` no PPS core, `O` output on, `A` valid time, output not (yet) on: waiting between pulses, or `unc` over `PPS_LIMIT_NS`, `D` disabled by `PPS_CFG`, `X` off (no valid time, stream fault, core not running) |
| `edges`, `lates`, `offset`, `rejects` | edges with the output on (mod 10^6), arms found late, `PPS_OFFSET_NS`, solutions the clock filter refused (capped at 9999) |
| `src` | the epoch's time measurement: `F` 3D fix, `A` height-aided fix, `P1`, `P2`... a time-only solution from that many satellites, `-` none |

```
$PGLNS,T,V,34,-199995032,419569,0,A,0,0,0,0,F*6A
$PGLNS,T,H,36,-199995032,419569,2,O,2,0,0,0,-*13
$PGLNS,T,V,20,-199992944,419689,0,O,5,0,0,0,P1*41
```

### `$PGLNS,S`: receiver status

`$PGLNS,S,uptime,mode,cpu,isr,tracked,used,health,scenario*CS`

| Field | Meaning |
|---|---|
| `uptime` | seconds since boot |
| `mode` | `B` boot, `A` acquiring (followed by the k being searched, `A-7` to `A+6`), `T` tracking with no fix, `F` fix, `X` stopped, `E` fault |
| `cpu` | CPU load, percent |
| `isr` | longest correlator service, us (register `0x4A`); 0 in the host model |
| `tracked`, `used` | channels in TRACKING; satellites in the fix (0 with no fix): the `nn` of GGA, also when the fix is the navigation filter's |
| `health` | the HEALTH register in hex ([registers](registers.md)) |
| `scenario` | harness: a player letter (`N` none, `R` ready, `P` primed, `G` running, `D` done, `S` stopped) and seconds played; live: `-` |

```
$PGLNS,S,2,T,0,0,3,0,0,-*41        2 seconds up, 3 tracked, no fix
$PGLNS,S,14,F,0,0,3,3,0,-*67       a height-aided fix from 3 satellites
$PGLNS,S,10,F,0,0,6,6,0,-*63       a 3D fix from 6 (cpu and isr are 0 in the host model)
$PGLNS,S,1,A-7,99,5,0,0,0,-*7B        acquiring k = -7; 99 % CPU, 5 us longest service (a model of the SoC, which times the CPU)
```

### `$PGLNS,C`: channels

`$PGLNS,C,first,ch,ch,ch,ch,ch*CS`: five correlator channels per sentence, `first` the number of the first (0, then 5). Each `ch` is `k`, state letter, C/N0, flags; a lone `-` is an unused channel.

* **k**: the frequency channel with sign, `-7` to `+6`.
* **State**: `I` idle, `H` hand-off, `P` pull-in, `X` false-lock probe, `T` tracking, `L` lost.
* **C/N0**: dB-Hz, rounded; `-99` means no signal power was measured in the last 100 ms block.
* **Flags**: `E` ephemeris decoded, `A` anchored (the channel knows satellite time), `S` slot known.

```
$PGLNS,C,0,-7T46EAS,+2T43EAS,+1T43EAS,+0T43EAS,+3T40EAS*01
$PGLNS,C,0,-7T46EAS,+2T44EAS,+0T43EAS,-,-*07                    three channels in use
$PGLNS,C,0,-7T47EAS,+2P23EAS,+1P-99EAS,+0P-99EAS,+3P30EAS*01   host model, after five satellites were blocked
```

### Debug sentences

| Sentence | Fields | When |
|---|---|---|
| `$PGLNS,A` | `ms,k,det,doppler Hz,code phase (chips x 65536, hex),ref sample (hex),ptm x256,C/N0 x10`. `det` is a sum: 1 found by the peak-to-mean rule, 2 found by peak-to-second, 4 a hand-off verification, 8 verification failed (rejected), 16 verification retried, 32 from the background search | one per searched k, and per verification |
| `$PGLNS,H` | `ms,channel,k,start sample,now,code chip,code fraction,carrier word,ref sample`; start sample, now, code fraction, carrier word and ref sample are hex. `now` is the counter right after the `LOAD`: it must be below `start sample` | one per channel (re)start |
| `$PGLNS,D` | `channel,seq,epoch sample (hex),code fraction (hex),prompt I,prompt Q,early and late magnitude (abs I + abs Q),carrier word (hex),state` | sampled records in a channel's first 4 s |
| `$PGLNS,P` | `ms,meas us,pvt us,report us,nmea us,epoch us,epoch isr us,iterations,observations`: wall time of the parts of the last epoch. On the primary image `pvt` and `report` are the STM32's times, which it measures with its own clock and sends in microseconds | after each epoch |
| `$PGLNS,Q` | `ms,status,iterations,used,obs,error slot,error value x1000,t_rx s,t_rx ns,pdop x10,height-aided`. `status`: 0 OK, 1 too few satellites, 2 singular geometry, 3 no convergence, 4 ephemeris age, 5 residuals, 6 implausible, 7 bad input | every PVT attempt |
| `$PGLNS,R` | `ms,x,y,z (m),lat e7,lon e7,height m,clock bias us` | when the solver filled a position |
| `$PGLNS,O` | `ms,slot,k,transmit s,transmit ns,C/N0 x10,Doppler x10`: one per observation | with Q or U |
| `$PGLNS,U` | `ms,status,rules ok,used,obs,excluded slot,clock bias ns,sigma ns,t_rx s,t_rx ns` | every time-only attempt |
| `$PGLNS,K` | `ms,NAV_MODEL,quality,pseudoranges taken,range rates taken,refused,sigma_h dm,sigma_v dm,bias states,restarts,why it stopped,held height taken`. Quality 0 none, 1 fix, 6 coasting; sigma 65535 none; why it stopped this epoch: 0 it did not, 1 clock, 2 refusals, 3 a disagreeing snapshot fix | every epoch of the STM32 engine's navigation filter (`GNSS_KF`) |

```
$PGLNS,A,359,+0,3,1596,D18489,5C9400,3003,403*03
$PGLNS,H,16063,4,+3,12628B00,1261F500,349,43E8773F,1679DD4B,126176BD*57
$PGLNS,D,0,100,F09340,44DB976,-12144,2580,11220,8708,CB7A26E7,P*1F
$PGLNS,P,16803,0,0,0,0,0,0,0,1*2B                                    the host has no CPU timing: the times are 0
$PGLNS,Q,10002,0,8,6,6,0,0,76208,201826840,31,0*16
$PGLNS,R,10002,4075585,931852,4801575,491442090,128788721,674,1831*3A
$PGLNS,O,10002,10,-7,76208,133826840,459,-17184*05
$PGLNS,U,13803,0,1,1,1,0,1576,38,76212,001001612*3C
$PGLNS,K,11002,1,1,6,6,0,272,222,6,0,0,0*20                          the host model run together with the STM32's engine
```

In the `H` line above, `start sample` minus `now` is `0x9600` = 38,400 samples: the 2 ms load margin. The `K` line says: static model, a fix, 6 pseudoranges and 6 range rates taken, none refused, 27.2 m horizontal and 22.2 m vertical 1-sigma, 6 bias states.

## Control the output

Register `0x45` NMEA_CFG ([registers](registers.md)): bits 0 to 5 GGA, RMC, GSA, GSV, VTG, ZDA; bit 6 the `$PGLNS` T, S, C lines; bit 8 talker `GN` for the fix sentences (else `GL`); bit 9 talker `GN` for GSV; bit 10 the debug lines. Boot value `0x57F`. To switch the debug lines off and keep the rest, write `0x17F`:

```
A5 5A 02 05 00 45 7F 01 00 00 AB 54
```

The build-time defaults are `GNSS_NMEA_GN_TALKER` and `GNSS_DEBUG_NMEA` ([configuration](configuration.md)).

## Next

* [Registers](registers.md) and [timing](timing.md)
* [Map viewer](../guides/map-viewer.md) and [Raspberry Pi logger](../guides/raspberry-pi-logger.md) to look at the stream
* [Troubleshooting](../troubleshooting.md)

Source of truth: [nmea.c](../../firmware/lib/nav/nmea.c), [nmea.h](../../firmware/lib/nav/nmea.h), [nmea_out.c](../../firmware/gnss/nmea_out.c), [nav_report.c](../../firmware/lib/nav/nav_report.c), [engine.c](../../firmware/lib/engine/engine.c) (the position sentences and the `Q`, `R`, `O`, `U`, `K` lines); example lines from host-model runs of the Wettzell scenario with the carrier SDRAM image's options.
