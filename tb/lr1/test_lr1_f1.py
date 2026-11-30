"""test_lr1_f1 -- pcie_rc_top against the LR1 far end: Recovery that starts just after a SKP Ordered Set

Author: Kourosh Ghahramani
Silicon Systems Research Lab, University of Washington

Purpose
    FL's F1 (2026-11-24, on the ZCU102): during a long blackout the 8b/10b
    codec flags set and Symbol errors were counted at both ends. Cause:
    os_generator latched the LTSSM's request (the Symbols and gen_os_ctrl_i)
    in ST_IDLE and built the K mask one clock later, in ST_BUILD, from the
    live gen_os_ctrl_i. In L0 the FSM passes ST_IDLE -> ST_BUILD once after
    each SKP Ordered Set. When the LTSSM left L0 for Recovery.RcvrLock on
    exactly that clock, the Logical Idle block latched in L0 went out with
    the K mask of a TS1: a K flag on Symbol 0, which is 00h.

    f1_k_after_skp   the far end directs Recovery (an upstream port may,
                     §4.2.6.5 p.248) so that the RC's LTSSM changes its
                     request on that clock, and on the two clocks either side
                     of it: five Recoveries, one per offset.

    Asserted at the RC's transmit pins (D3), on every clock the RC transmits
    (phy_txelecidle 0, P0) from the far end's second clock after reset: a
    Symbol with its K flag set is one of the twelve special characters of
    8b/10b (PCIe Base Spec r2.1, Appendix B, Table B-2). The table is written
    out here; nothing is taken from the RTL's own illegal-K flag (HANDSHAKE
    §22.96).

    The read inside u_rc is passive and serves non-vacuity only (OsWatch; the
    LR1 rows' second such read, after test_lr1_inject's os_end_limb): it
    finds the ST_BUILD clocks after a SKP beat in which the live request
    differs from the one latched a clock earlier.

References
    PCIe Base Spec r2.1, §4.2.2 p.195, §4.2.4.1 p.201, §4.2.6.5 p.248,
    §4.2.7.1 p.261, Appendix B Table B-2 p.695
"""
import cocotb

from lr1_inject import InjKnobs
from test_lr1_inject import run_row, enumerated, flags_only, recovery_flags_registered

# The twelve 8b/10b special characters (Table B-2 p.695): K28.0 to K28.7,
# K23.7, K27.7, K29.7, K30.7. No other byte has a code group with its K flag
# set.
LEGAL_K = frozenset((0x1C, 0x3C, 0x5C, 0x7C, 0x9C, 0xBC, 0xDC, 0xFC, 0xF7, 0xFB, 0xFD, 0xFE))

# os_generator's SKP beat on its internal stream: COM and three SKP, lane 0.
SKP_BEAT = 0x1C1C1CBC
# gen_os_struct_t (pcie_phy_pkg): valid is bit 0, gen_ts1 bit 1, gen_idle bit 7.
REQ_VALID, REQ_TS1, REQ_IDLE = 0x01, 0x02, 0x80
L0, RECOVERY = 0x05, 0x04          # ltssm_debug_state[4:0], a pin

# Measured on this bench (the MEASURE lines report all three again on every
# run): in L0 the RC sends a SKP Ordered Set every SKP_PERIOD clocks; the far
# end samples its COM at the pins SKP_TO_PINS clocks after os_generator's SKP
# beat; the RC's LTSSM changes its request DIRECT_TO_REQ clocks after the far
# end directs Recovery. os_generator is in ST_IDLE one clock after its SKP
# beat and in ST_BUILD two clocks after it, so the far end directs HIT clocks
# after a COM at the pins.
SKP_PERIOD = 682
SKP_TO_PINS = 27
DIRECT_TO_REQ = 17
HIT = SKP_PERIOD + 2 - DIRECT_TO_REQ - SKP_TO_PINS
OFFSETS = (-2, -1, 0, 1, 2)


class PinK:
    """Every K-flagged Symbol at the RC's transmit pins, against LEGAL_K."""

    def __init__(self, dut):
        self.dut = dut
        self.n_k = 0
        self.bad = []                # (cycle, byte lane, byte, ltssm_debug_state)

    def sample(self, cyc):
        d = self.dut
        if int(d.phy_txelecidle.value) or int(d.phy_powerdown.value):
            return
        w, kk = int(d.phy_txdata.value), int(d.phy_txdatak.value)
        for lane in (0, 1):
            if (kk >> lane) & 1:
                self.n_k += 1
                b = (w >> (8 * lane)) & 0xFF
                if b not in LEGAL_K:
                    self.bad.append((cyc, lane, b, int(d.ltssm_debug_state.value) & 0xFFFFF))


class OsWatch:
    """Passive, non-vacuity only: os_generator's SKP beats and, two clocks
    after each, whether ST_BUILD saw a request other than the one ST_IDLE
    latched. A read straight after RisingEdge returns the value the edge
    sampled (HANDSHAKE §5)."""

    def __init__(self, dut):
        self.os = dut.u_rc.u_phy.phy_transmit_inst.os_generator_inst
        self.skp_beats = []
        self.builds = 0
        self.skews = []              # (cycle, latched request, live request)
        self.req_changes = []        # (cycle, request)
        self._req = None
        self._skp_at = None
        self._latched = 0

    def sample(self, cyc):
        o = self.os
        req = int(o.gen_os_ctrl_i.value) & 0xFF
        if req != self._req:
            self._req = req
            self.req_changes.append((cyc, req))
        if self._skp_at == cyc - 1:
            self._latched = req                       # the ST_IDLE clock
        elif self._skp_at == cyc - 2 and self._latched & REQ_VALID:
            self.builds += 1                          # the ST_BUILD clock
            if req != self._latched:
                self.skews.append((cyc, self._latched, req))
        if (int(o.ltssm_axis_tvalid.value) and int(o.ltssm_axis_tready.value)
                and int(o.ltssm_axis_tdata.value) & 0xFFFFFFFF == SKP_BEAT):
            self._skp_at = cyc
            self.skp_beats.append(cyc)


@cocotb.test()
async def f1_k_after_skp(dut):
    """Recovery directed so that the RC's LTSSM leaves L0 on the clock between
    os_generator's ST_IDLE latch and its ST_BUILD, directly after a SKP
    Ordered Set, and on the two clocks either side.

    Asserts: every K-flagged Symbol at the RC's transmit pins is one of the
    twelve special characters (Table B-2). Then the conforming outcome of a
    Recovery row: enumeration done, no level fell, no far-end flag.
    Non-vacuity: five Recoveries, each entered within 100 clocks of its
    direction and each back to L0; exactly one ST_BUILD clock after a SKP beat
    had a Logical Idle request latched and a TS1 request live; K-flagged
    Symbols were checked.
    Red on 5be9ff2: one Symbol, K on 00h, in Recovery.RcvrLock."""
    row = 'f1_k_after_skp'
    res = {'direct': [], 'entered': [], 'l0': [], 'pin_skp': [], 'hooked_at': None}
    pins, watch = PinK(dut), OsWatch(dut)
    log = dut._log.info

    def enum_ended(fe, rise):
        # run_row builds the far end and calls this after the far end's
        # first clock (asserted below); that call hangs the two samplers on
        # the far end's clock loop.
        if res['hooked_at'] is None:
            res['hooked_at'] = fe.cycle
            orig = fe.step

            def step():
                orig()
                pins.sample(fe.cycle)
                watch.sample(fe.cycle)
            fe.step = step
            fe.rx.on(lambda ev: res['pin_skp'].append(ev['t'] // 2) if ev['kind'] == 'SKP' else None)
        return 'enum_done_o' in rise.at or 'enum_error_o' in rise.at

    async def sweep(fe, rise):
        for off in OFFSETS:
            # the RC's next SKP Ordered Set at the pins, then HIT + off clocks
            n0 = len(res['pin_skp'])
            seen = await fe.run(4 * SKP_PERIOD, until=lambda: len(res['pin_skp']) > n0, every=1)
            assert seen, 'no SKP Ordered Set from the RC in %d clocks' % (4 * SKP_PERIOD)
            await fe.run(res['pin_skp'][-1] + HIT + off - fe.cycle)
            assert (int(dut.ltssm_debug_state.value) & 0x1F) == L0, 'the RC is not in L0 before the direction'
            # direct() does nothing unless the far end is in L0
            assert fe.ltssm.state == 'L0', 'the far end is in %s, not L0, before the direction' % fe.ltssm.state
            res['direct'].append(fe.cycle)
            fe.ltssm.direct('REC_LOCK', fe.cycle)
            entered = await fe.run(100, until=lambda: (int(dut.ltssm_debug_state.value) & 0x1F) == RECOVERY, every=1)
            res['entered'].append(fe.cycle if entered else None)
            back = await fe.run(30000, until=lambda: (int(dut.ltssm_debug_state.value) & 0x1F) == L0, every=1)
            res['l0'].append(fe.cycle if back else None)
            await fe.run(SKP_PERIOD)

    fe = await run_row(dut, InjKnobs(), row, until=enum_ended, after=sweep)

    beats = watch.skp_beats
    periods = sorted(set(b - a for a, b in zip(beats, beats[1:])))
    to_pins = sorted(set(p - b for p in res['pin_skp'] for b in beats if 0 <= p - b < 40))
    to_req = [next((c - t for c, r in watch.req_changes if c > t and r & REQ_TS1), None) for t in res['direct']]
    hits = [(c, a, b) for c, a, b in watch.skews if a & REQ_IDLE and b & REQ_TS1 and not b & REQ_IDLE]
    log('MEASURE|%s|directed at %s; in Recovery at %s; back in L0 at %s; SKP beat periods %s; SKP beat to COM at '
        'the pins %s clocks; direction to the request change %s clocks'
        % (row, res['direct'], res['entered'], res['l0'], periods, to_pins, to_req))
    log('MEASURE|%s|ST_BUILD clocks after a SKP beat %d, with a request other than the latched one %s '
        '(cycle, latched, live); of them Logical Idle latched with TS1 live: %d'
        % (row, watch.builds, [(c, '%02x' % a, '%02x' % b) for c, a, b in watch.skews], len(hits)))
    log('MEASURE|%s|K-flagged Symbols checked %d; not a special character %d: %s (cycle, byte lane, byte, state)'
        % (row, pins.n_k, len(pins.bad), [(c, l, '%02x' % b, '%05x' % s) for c, l, b, s in pins.bad[:8]]))

    # non-vacuity
    assert res['hooked_at'] == 1, 'the samplers started at the far end\'s clock %s, not its first' % res['hooked_at']
    assert len(res['entered']) == len(OFFSETS) and all(res['entered']), \
        'the RC did not enter Recovery within 100 clocks of a direction: %s' % res['entered']
    assert len(res['l0']) == len(OFFSETS) and all(res['l0']), 'a Recovery did not return to L0: %s' % res['l0']
    assert len(hits) == 1, 'Logical Idle latched with TS1 live at ST_BUILD %d times, not once: %s' % (
        len(hits), watch.skews)
    assert pins.n_k > 0, 'no K-flagged Symbol was checked'
    # the assertion (R2)
    assert not pins.bad, 'a K flag on a byte that is no special character: %s (cycle, byte lane, byte, state)' % [
        (c, l, '%02x' % b, '%05x' % s) for c, l, b, s in pins.bad[:8]]
    # the conforming outcome of a Recovery row
    enumerated(dut, fe)
    flags_only(fe, recovery_flags_registered(fe))
