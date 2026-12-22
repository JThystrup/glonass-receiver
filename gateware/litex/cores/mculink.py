"""FPGA side of the carrier's FPGA <-> STM32 SPI link (docs/MCU_LINK.md; reference model glonass/mcu_link.py).

soc.py --host-link mcu_spi builds MCULink as the SoC's "uart" (same CSR location, same
interrupt), in place of the test-point UART: the LiteX BIOS console and firmware/gnss/hal_litex.c's UART driver
run over it unchanged, and the STM32 forwards the byte stream to the PC's USB CDC port.

CSRs, in the LiteX UART's order and with its semantics (litex/soc/cores/uart.py UART: rxtx, txfull, rxempty,
ev_status / ev_pending / ev_enable with level events tx = TX FIFO not full and rx = RX FIFO not empty, the RX
byte popped by writing ev_pending bit 1, txempty, rxfull), on the link's OWN FIFOs, so that
  * txempty means "every byte has left the FPGA" (TX FIFO empty and no payload in the frame on the wire): the
    firmware's drain-before-reboot / PARK logic stays right without knowing about frames;
  * RXRDY is computed from the FIFO the CPU reads: RXRDY = 1 when 2 x 59 = 118 bytes are free (a frame may
    already be on its way on the previous RXRDY; docs/MCU_LINK.md);
followed by the link's counters (32 bit, wrapping): frames_tx, frames_rx (good), bad_magic, bad_crc (a wrong
CRC or a length above 59), seq_gaps, tx_nolink (payload bytes sent while the link was down) and rx_overrun
(payload bytes dropped for want of room: the MCU broke flow control), and status (link_up, peer_rxrdy,
peer_usb_up, rxrdy).

The engine channel (link v2, docs/MCU_LINK.md "Two channels"; engine=True): the position engine's messages on FIFOs
of their own -- eng_rxtx (write: one byte to send; read: the oldest byte received), eng_rxpop (write: drop that
byte), eng_status (txfull, rxempty, peer_erxrdy, erxrdy) -- after the registers above, so the UART-compatible
layout stays.  A frame carries one channel's payload (flag ENGINE); the engine channel has its own flow control
(flag ERXRDY, the same 118-byte rule on its RX FIFO) and the same link-down rule; with both channels waiting and
allowed, the frames alternate.  engine=False builds the v1 link (flags bits 2-3 never set).

Frame engine: SPI master, mode 0, MSB first, SCK = sys / sck_div (4: 12 MHz -- FW-9: x133 = 1596.0 and x134 =
1608.0 MHz, clear of the occupied channels, where 4 MHz would put x400 / x401 on 1600 / 1604 MHz; soc.py hands
the frequency to the FW-9 gate as GLONASS_MCU_SPI_SCK_HZ), NSS low for the 64 bytes, NSS high
for at least gap_us between frames.  A frame starts when the gap has passed and either poll_us have passed since
the last frame started (1 ms: collects the MCU's bytes) or TX bytes are waiting and may be sent (the MCU's last
good RXRDY, or the link is down: link_timeout frames in a row without a good frame -- then the FPGA sends without
flow control, like a UART with nothing on the line, so the CPU never stalls on a missing MCU).  N = min(59, TX
FIFO level) is fixed at the frame start; MOSI changes on SCK falling edges, MISO (through a 2-FF synchronizer)
is sampled at the end of the SCK high phase, a full half period after the MCU set it.  The CRC-8 (0x07) runs
bit-serially over what goes out (bytes 0..62; byte 63 is its value) and over all 64 bytes that come in (a good
frame leaves 0).  The received bytes go to a 64-byte buffer and reach the RX FIFO only after the CRC check: a
bad frame is dropped whole.

Reset request (docs/MCU_LINK.md "Reset request"): a GOOD frame from the MCU with flag RESET (0x10), no
payload and "BOOT" in bytes 4..7 pulses ``reset_req`` for one clock (registered); soc.py hands it to LiteX as a SoC
reset request, the same reset the firmware's REBOOT and the BIOS's 'reboot' give (cores/crg.py: the sys domain
through `locked`, the PLL keeps running).  The STM32 sends that frame when its USB host sends a break, so the host can
always get back to the BIOS (and its serialboot) whatever the receiver firmware is doing.  A frame with the flag and
anything else in it resets nothing.
"""

from __future__ import annotations

from math import ceil

from migen import Cat, If, Memory, Mux, Signal
from migen.genlib.cdc import MultiReg
from migen.genlib.fsm import FSM, NextState, NextValue

from litex.gen import LiteXModule
from litex.soc.interconnect import stream
from litex.soc.interconnect.csr import CSR, CSRField, CSRStatus
from litex.soc.interconnect.csr_eventmanager import EventManager, EventSourceLevel

FRAME_LEN = 64
PAYLOAD_MAX = 59
MAGIC_TX = 0xA5  # FPGA -> MCU
MAGIC_RX = 0x5A  # MCU -> FPGA
FLAG_RXRDY = 0x01
FLAG_USB_UP = 0x02
FLAG_ENGINE = 0x04  # v2: the payload is the engine channel's
FLAG_ERXRDY = 0x08  # v2: the engine channel's RXRDY
FLAG_RESET = 0x10  # MCU -> FPGA: reset the SoC (with no payload and RESET_MAGIC in bytes 4..7)
RESET_MAGIC = int.from_bytes(b"BOOT", "little")  # bytes 4..7 as they arrive, first byte lowest
RXRDY_ROOM = 2 * PAYLOAD_MAX


def _crc8_step(crc, bit):
    """One MSB-first step of CRC-8, polynomial x^8 + x^2 + x + 1: (crc << 1) ^ (0x07 if crc[7] ^ bit)."""
    fb = crc[7] ^ bit
    return Cat(fb, crc[0] ^ fb, crc[1] ^ fb, crc[2], crc[3], crc[4], crc[5], crc[6])


class MCULink(LiteXModule):
    def __init__(self, pads, sys_clk_freq, sck_div: int = 4, gap_us: float = 20, poll_us: float = 1000,
                 link_timeout: int = 16, tx_depth: int = 64, rx_depth: int = 128, engine: bool = True,
                 etx_depth: int = 128, erx_depth: int = 256):
        if sck_div % 2 or sck_div < 4:
            raise ValueError("sck_div: even, >= 4 (MISO is sampled through a 2-FF synchronizer)")
        if rx_depth < RXRDY_ROOM or (engine and erx_depth < RXRDY_ROOM):
            raise ValueError(f"rx_depth {rx_depth} / erx_depth {erx_depth}: RXRDY needs room for {RXRDY_ROOM} bytes")
        half = sck_div // 2
        gap = max(1, ceil(gap_us * sys_clk_freq / 1e6))
        poll = max(1, ceil(poll_us * sys_clk_freq / 1e6))
        self.sck_hz = sys_clk_freq / sck_div
        self.gap_cycles, self.poll_cycles = gap, poll

        # UART-compatible CSRs (order and semantics of LiteX's UART) ------------------------------------
        self._rxtx = CSR(8, name="rxtx")
        self._txfull = CSRStatus(description="TX FIFO Full.", name="txfull")
        self._rxempty = CSRStatus(description="RX FIFO Empty.", name="rxempty")
        self.ev = EventManager()
        self.ev.tx = EventSourceLevel()
        self.ev.rx = EventSourceLevel()
        self.ev.finalize()
        self._txempty = CSRStatus(description="TX FIFO empty and no payload on the wire.", name="txempty")
        self._rxfull = CSRStatus(description="RX FIFO Full.", name="rxfull")
        # link counters and state
        counters = ("frames_tx", "frames_rx", "bad_magic", "bad_crc", "seq_gaps", "tx_nolink", "rx_overrun")
        for name in counters:
            setattr(self, "_" + name, CSRStatus(32, name=name))
        self._status = CSRStatus(name="status", fields=[
            CSRField("link_up", size=1, description="a good frame within the last link_timeout frames"),
            CSRField("peer_rxrdy", size=1, description="RXRDY of the MCU's last good frame"),
            CSRField("peer_usb_up", size=1, description="USB_UP of the MCU's last good frame"),
            CSRField("rxrdy", size=1, description="RXRDY this side sends: 118 bytes free in the RX FIFO"),
        ])
        if engine:
            self._eng_rxtx = CSR(8, name="eng_rxtx")
            self._eng_rxpop = CSR(1, name="eng_rxpop")
            self._eng_status = CSRStatus(name="eng_status", fields=[
                CSRField("txfull", size=1, description="engine TX FIFO full"),
                CSRField("rxempty", size=1, description="engine RX FIFO empty"),
                CSRField("peer_erxrdy", size=1, description="ERXRDY of the MCU's last good frame"),
                CSRField("erxrdy", size=1, description="ERXRDY this side sends: 118 bytes free in the engine RX FIFO"),
            ])

        # # #

        self.tx_fifo = tx_fifo = stream.SyncFIFO([("data", 8)], tx_depth)
        self.rx_fifo = rx_fifo = stream.SyncFIFO([("data", 8)], rx_depth)
        self.start = start = Signal()  # a frame starts (gateware/litex/sim_mculink.py checks its decisions)
        self.reset_req = Signal()  # one-clock pulse: the MCU asked for a SoC reset (soc.py add_soc_reset_request)
        self.may_send = may_send = Signal()
        self.may_send_e = may_send_e = Signal()
        # the engine channel's FIFOs (engine=False: a constant-empty stand-in, so the frame logic stays one)
        if engine:
            self.etx_fifo = etx_fifo = stream.SyncFIFO([("data", 8)], etx_depth)
            self.erx_fifo = erx_fifo = stream.SyncFIFO([("data", 8)], erx_depth)
        else:
            etx_fifo = erx_fifo = None
        etx_level = Signal(max=max(etx_depth, 1) + 1)
        etx_data = Signal(8)
        etx_pop = Signal()
        erx_push, erx_ready = Signal(), Signal()
        erxrdy = Signal()
        if engine:
            self.comb += [
                etx_fifo.sink.valid.eq(self._eng_rxtx.wr_stb),
                etx_fifo.sink.data.eq(self._eng_rxtx.wr_data),
                self._eng_rxtx.rd_data.eq(erx_fifo.source.data),
                erx_fifo.source.ready.eq(self._eng_rxpop.wr_stb),
                etx_level.eq(etx_fifo.level),
                etx_data.eq(etx_fifo.source.data),
                etx_fifo.source.ready.eq(etx_pop),
                erx_fifo.sink.valid.eq(erx_push),
                erx_ready.eq(erx_fifo.sink.ready),
                erxrdy.eq(erx_depth - erx_fifo.level >= RXRDY_ROOM),
                self._eng_status.fields.txfull.eq(~etx_fifo.sink.ready),
                self._eng_status.fields.rxempty.eq(~erx_fifo.source.valid),
                self._eng_status.fields.erxrdy.eq(erxrdy),
            ]
        self.comb += [
            tx_fifo.sink.valid.eq(self._rxtx.wr_stb),
            tx_fifo.sink.data.eq(self._rxtx.wr_data),
            self._txfull.status.eq(~tx_fifo.sink.ready),
            self.ev.tx.trigger.eq(tx_fifo.sink.ready),
            self._rxtx.rd_data.eq(rx_fifo.source.data),
            rx_fifo.source.ready.eq(self.ev.rx.clear),
            self._rxempty.status.eq(~rx_fifo.source.valid),
            self._rxfull.status.eq(~rx_fifo.sink.ready),
            self.ev.rx.trigger.eq(rx_fifo.source.valid),
        ]

        # pins: NSS / SCK / MOSI from registers, MISO through a synchronizer
        nss, sck, mosi = Signal(reset=1), Signal(), Signal()
        miso = Signal()
        self.comb += [pads.nss.eq(nss), pads.sck.eq(sck), pads.mosi.eq(mosi)]
        self.specials += MultiReg(pads.miso, miso)

        # link state
        cnt = {name: Signal(32, name=name) for name in counters}
        for name in counters:
            self.comb += getattr(self, "_" + name).status.eq(cnt[name])
        seq = Signal(8)  # sequence number of the next frame sent
        peer_rxrdy, peer_usb_up, peer_erxrdy = Signal(), Signal(), Signal()
        since_good = Signal(max=link_timeout + 1)  # frames since the last good one (saturating)
        last_seq, have_seq = Signal(8), Signal()
        link_down = Signal()
        rx_free = Signal(max=rx_depth + 1)
        rxrdy = Signal()
        self.comb += [
            link_down.eq(since_good == link_timeout),
            may_send.eq(peer_rxrdy | link_down),
            may_send_e.eq((peer_erxrdy | link_down) if engine else 0),
            rx_free.eq(rx_depth - rx_fifo.level),
            rxrdy.eq(rx_free >= RXRDY_ROOM),
            self._status.fields.link_up.eq(~link_down),
            self._status.fields.peer_rxrdy.eq(peer_rxrdy),
            self._status.fields.peer_usb_up.eq(peer_usb_up),
            self._status.fields.rxrdy.eq(rxrdy),
        ]
        if engine:
            self.comb += self._eng_status.fields.peer_erxrdy.eq(peer_erxrdy)

        # timers: poll since the last frame start, gap since NSS went high
        poll_cnt = Signal(max=poll + 1)
        gap_cnt = Signal(max=gap + 1)
        poll_due, gap_ok = Signal(), Signal()
        self.comb += [poll_due.eq(poll_cnt >= poll - 1), gap_ok.eq(gap_cnt == gap)]
        self.sync += [
            If(start, poll_cnt.eq(0)).Elif(~poll_due, poll_cnt.eq(poll_cnt + 1)),
            If(nss & ~gap_ok, gap_cnt.eq(gap_cnt + 1)).Elif(~nss, gap_cnt.eq(0)),
        ]

        # frame engine
        tick = Signal(max=half)
        bit = Signal(9)  # 0..511
        byte, bitpos = Signal(6), Signal(3)
        self.comb += [byte.eq(bit[3:]), bitpos.eq(bit[:3])]
        n = Signal(max=PAYLOAD_MAX + 1)  # payload bytes in the frame being sent
        flags = Signal(8)
        # the channel of the next frame: the engine's when it may send and the console may not, or it is its turn
        console_ok, engine_ok, use_e = Signal(), Signal(), Signal()
        cur_e, last_engine = Signal(), Signal()  # the frame on the wire carries engine payload; the last one did
        n_next = Signal(max=PAYLOAD_MAX + 1)
        self.comb += [
            console_ok.eq((tx_fifo.level != 0) & may_send),
            engine_ok.eq((etx_level != 0) & may_send_e),
            use_e.eq(engine_ok & (~console_ok | ~last_engine)),
            n_next.eq(Mux(use_e, Mux(etx_level > PAYLOAD_MAX, PAYLOAD_MAX, etx_level),
                          Mux(console_ok, Mux(tx_fifo.level > PAYLOAD_MAX, PAYLOAD_MAX, tx_fifo.level), 0))),
        ]
        txsr, rxsr = Signal(8), Signal(8)
        tx_crc, rx_crc = Signal(8), Signal(8)
        tx_crc_next, rx_crc_next, rxsr_next = Signal(8), Signal(8), Signal(8)
        self.comb += [
            tx_crc_next.eq(Mux(byte < FRAME_LEN - 1, _crc8_step(tx_crc, txsr[7]), tx_crc)),
            rx_crc_next.eq(_crc8_step(rx_crc, miso)),
            rxsr_next.eq(Cat(miso, rxsr[:7])),
        ]
        rx_magic, rx_len, rx_seq, rx_flags = Signal(8), Signal(8), Signal(8), Signal(8)
        rx_word = Signal(32)  # bytes 4..7 of the frame coming in (the reset request's magic)
        payload_on_wire = Signal()  # popped TX bytes not yet sent
        self.comb += self._txempty.status.eq(~tx_fifo.source.valid & ~payload_on_wire)

        buf = Memory(8, FRAME_LEN)
        wport = buf.get_port(write_capable=True)
        rport = buf.get_port(async_read=True)
        self.specials += buf, wport, rport

        # the byte sent at index k + 1 (loaded at the end of byte k)
        nxt = Signal(6)
        nxt_val = Signal(8)
        in_payload = Signal()
        self.comb += [
            nxt.eq(byte + 1),
            in_payload.eq((nxt >= 4) & (nxt < 4 + n)),
            nxt_val.eq(Mux(nxt == 1, n, Mux(nxt == 2, seq, Mux(nxt == 3, flags,
                           Mux(in_payload, Mux(cur_e, etx_data, tx_fifo.source.data),
                               Mux(nxt == FRAME_LEN - 1, tx_crc_next, 0)))))),
        ]

        copy_idx = Signal(max=PAYLOAD_MAX + 1)
        good = Signal()
        self.comb += [
            good.eq((rx_magic == MAGIC_RX) & (rx_crc == 0) & (rx_len <= PAYLOAD_MAX)),
            wport.adr.eq(byte),
            wport.dat_w.eq(rxsr_next),
            rport.adr.eq(4 + copy_idx),
            rx_fifo.sink.data.eq(rport.dat_r),
        ]
        if engine:
            self.comb += erx_fifo.sink.data.eq(rport.dat_r)
        to_engine = Signal()  # the good frame being copied is the engine channel's

        def bump(name, by=1):
            return NextValue(cnt[name], cnt[name] + by)

        self.fsm = fsm = FSM(reset_state="IDLE")
        fsm.act("IDLE",
            start.eq(gap_ok & (poll_due | console_ok | engine_ok)),
            If(start,
                NextValue(n, n_next),
                NextValue(cur_e, use_e),
                If(n_next != 0, NextValue(last_engine, use_e)),
                NextValue(flags, Mux(rxrdy, FLAG_RXRDY, 0) | Mux(erxrdy, FLAG_ERXRDY, 0) |
                          Mux(use_e & (n_next != 0), FLAG_ENGINE, 0)),
                If(link_down,  # sent without flow control: nobody may be listening
                    bump("tx_nolink", n_next)),
                bump("frames_tx"),
                NextValue(nss, 0),
                NextValue(mosi, MAGIC_TX >> 7),
                NextValue(txsr, MAGIC_TX),
                NextValue(bit, 0),
                NextValue(tick, 0),
                NextValue(tx_crc, 0),
                NextValue(rx_crc, 0),
                NextState("LOW"),
            )
        )
        # SCK low: MOSI holds the current bit (set at the falling edge / frame start)
        fsm.act("LOW",
            NextValue(tick, tick + 1),
            If(tick == half - 1,
                NextValue(tick, 0),
                NextValue(sck, 1),
                NextState("HIGH"),
            )
        )
        # SCK high: the MCU sampled MOSI at the rising edge; at the end, sample MISO and move on
        fsm.act("HIGH",
            NextValue(tick, tick + 1),
            If(tick == half - 1,
                NextValue(tick, 0),
                NextValue(sck, 0),
                NextValue(rxsr, rxsr_next),
                NextValue(rx_crc, rx_crc_next),
                NextValue(tx_crc, tx_crc_next),
                NextValue(bit, bit + 1),
                If(bitpos == 7,
                    # byte complete: keep it, pick up the header, load the next byte
                    wport.we.eq(1),
                    If(byte == 0, NextValue(rx_magic, rxsr_next)),
                    If(byte == 1, NextValue(rx_len, rxsr_next)),
                    If(byte == 2, NextValue(rx_seq, rxsr_next)),
                    If(byte == 3, NextValue(rx_flags, rxsr_next)),
                    If((byte >= 4) & (byte <= 7), NextValue(rx_word, Cat(rx_word[8:], rxsr_next))),
                    If(byte == FRAME_LEN - 1,
                        NextValue(payload_on_wire, 0),
                        NextState("TAIL"),
                    ).Else(
                        NextValue(txsr, nxt_val),
                        NextValue(mosi, nxt_val[7]),
                        If(in_payload,
                            If(cur_e,
                                etx_pop.eq(1),
                            ).Else(
                                tx_fifo.source.ready.eq(1),
                                NextValue(payload_on_wire, 1),
                            ),
                        ),
                        NextState("LOW"),
                    )
                ).Else(
                    NextValue(txsr, txsr << 1),
                    NextValue(mosi, txsr[6]),
                    NextState("LOW"),
                )
            )
        )
        # half a period after the last falling edge: NSS up, then judge the frame
        fsm.act("TAIL",
            NextValue(tick, tick + 1),
            If(tick == half - 1,
                NextValue(tick, 0),
                NextValue(nss, 1),
                NextValue(mosi, 0),
                NextValue(seq, seq + 1),
                NextState("JUDGE"),
            )
        )
        fsm.act("JUDGE",
            NextValue(copy_idx, 0),
            If(rx_magic != MAGIC_RX,
                bump("bad_magic"),
            ).Elif(~good,
                bump("bad_crc"),
            ),
            If(~good,
                NextValue(peer_rxrdy, 0),  # unknown until the next good frame
                NextValue(peer_erxrdy, 0),
                If(~link_down, NextValue(since_good, since_good + 1)),
                NextState("IDLE"),
            ).Else(
                bump("frames_rx"),
                NextValue(since_good, 0),
                If(have_seq & (rx_seq != (last_seq + 1)[:8]),
                    bump("seq_gaps"),
                ),
                NextValue(last_seq, rx_seq),
                NextValue(have_seq, 1),
                NextValue(peer_rxrdy, rx_flags[0]),
                NextValue(peer_usb_up, rx_flags[1]),
                NextValue(peer_erxrdy, rx_flags[3] if engine else 0),
                NextValue(to_engine, rx_flags[2] if engine else 0),
                NextState("COPY"),
            )
        )
        # the reset request: judged with the frame (JUDGE lasts one clock), registered so the reset is a clean pulse
        reset_hit = Signal()
        self.comb += reset_hit.eq(fsm.ongoing("JUDGE") & good & rx_flags[4] & (rx_len == 0) & (rx_word == RESET_MAGIC))
        self.sync += self.reset_req.eq(reset_hit)
        # the good frame's payload into the RX FIFO, one byte per clock (room is what RXRDY promised)
        fsm.act("COPY",
            If(copy_idx == rx_len[:6],
                NextState("IDLE"),
            ).Elif(to_engine,
                erx_push.eq(1),
                If(~erx_ready, bump("rx_overrun")),
                NextValue(copy_idx, copy_idx + 1),
            ).Else(
                rx_fifo.sink.valid.eq(1),
                If(~rx_fifo.sink.ready, bump("rx_overrun")),
                NextValue(copy_idx, copy_idx + 1),
            )
        )
