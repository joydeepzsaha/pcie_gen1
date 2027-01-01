# pcie_gen1

A PCI Express Gen1 (2.5 GT/s) **Root Complex and Endpoint** in synthesizable SystemVerilog, built in
soft logic from the Transaction Layer down to the PIPE interface. It uses no AMD integrated block for
PCI Express: the Transaction Layer, Data Link Layer, LTSSM and logical Physical Layer are all in this
repository.

| | What | Result |
|---|---|---|
| **Simulation** | 119 Verilator / cocotb targets, 737 tests | 0 failed; 16 are `expect_fail` tests that record known gaps |
| **Hardware, fabric link** | Root Complex and Endpoint joined inside the FPGA on a ZCU102, 125 MHz | Trains to L0, initializes flow control and enumerates; 100 of 100 resets clean |
| **Hardware, transceiver only** | AMD IBERT test of the GTH lane at 2.5 Gb/s, without this repository's RTL | 0 errors in 9.0 × 10¹² bits |
| **Hardware, Root Complex through the GTH** | Test build on a ZCU102 in near-end PMA loopback at 2.5 GT/s, with receiver detect answered by test logic and electrical-idle detection off | The Root Complex trains with itself to L0 and initializes flow control; 21 of 21 resets clean |
| **Hardware, external PCIe device** | | Not yet run |

Developed at the Silicon Systems Research Lab, University of Washington.

## Architecture

The Root Complex and the Endpoint share one Transaction Layer, one Data Link Layer, one LTSSM and one
logical PHY. The Root Complex has two board designs: one reaches a GTH transceiver, the other is
joined to the Endpoint in fabric.

```mermaid
flowchart TB
    HOST["Host logic"]

    subgraph RC["Root Complex: pcie_rc_top"]
        ENUM["Enumeration engine"]
        TL["Transaction Layer"]
        DLL["Data Link Layer"]
        PHY["LTSSM and logical PHY"]
        ENUM <--> TL
        TL <--> DLL
        DLL <--> PHY
    end

    PG239["AMD PHY IP, PG239<br/>8b/10b, elastic buffer"]
    GTH["GTH transceiver<br/>one lane, 2.5 GT/s"]
    LINK["Fabric link<br/>8b/10b"]
    EP["Endpoint<br/>pcie_endpoint_top"]

    HOST <-->|"RQ / RC / CQ / CC"| TL
    PHY <-->|"PIPE, in pcie_rc_gth_zcu102"| PG239
    PHY <-->|"PIPE, in pcie_fl_zcu102"| LINK
    PG239 <--> GTH
    LINK <--> EP
```

- **Enumeration engine.** Scans the bus, assigns bus numbers behind a bridge, and sizes and programs
  memory BARs without host software.
- **Host interface.** Requester and completer traffic use PG213-style RQ / RC / CQ / CC AXI4-Stream
  interfaces, with width converters.
- **Transaction Layer.** Tag allocation, Completion matching by Tag and Requester ID, Completion
  Timeout, and credit-gated transmission.
- **Data Link Layer.** LCRC, sequence numbers, Ack / Nak, replay buffer and timer, flow-control
  initialization and updates, and link recovery when replay is exhausted.
- **Endpoint.** `pcie_endpoint_top` adds the LTSSM and a Gen1 logical PHY with 8b/10b coding when its
  parameter `INTEGRATED_GEN1_PHY` is 1.

## Status

### Hardware

**Fabric link, ZCU102.** The Root Complex and the Endpoint run in one FPGA at 125 MHz, driven over
JTAG.

| Test | Result |
|---|---|
| Bring-up | Both ends reach L0, flow-control initialization completes, and the Root Complex enumerates the Endpoint (Vendor and Device ID `1234:00FF`) |
| Repeated reset | 100 of 100 resets clean, with identical event times |
| Forced Recovery | 11,753 Recovery entries at each end, 0 Symbol errors, no link-down |

The fabric link has no transceiver, no elastic buffer and a single clock, and its receiver detection
always succeeds. It shows that the two stacks work against each other in hardware. It does not
exercise the serial link.

**Transceiver, ZCU102.** AMD's IBERT core ran PRBS-7 at 2.5 Gb/s in near-end PMA loopback. This tests
the transceiver without this repository's RTL, and the signal does not leave the chip.

| Test | Result |
|---|---|
| Four lanes, 60 s each | 0 errors in about 1.5 × 10¹¹ bits per lane |
| The lane used by the board design, one hour | 0 errors in 9.0 × 10¹² bits |

**Root Complex through the GTH, ZCU102.** The Root Complex ran through the PG239 IP and the GTH at
2.5 GT/s in near-end PMA loopback, so it received its own transmit signal inside the transceiver.

This was a test build, not the board design in this repository. Apart from the loopback itself and the
source of the reference clock, two things were changed for it:

- **Receiver detect was answered by test logic.** With nothing attached, the transceiver reported no
  receiver on every attempt.
- **Electrical-idle detection was off.** With it on, the receiver reported electrical idle throughout
  and training stopped in Polling.

| Test | Result |
|---|---|
| Training | Reaches L0, and flow-control initialization completes |
| Hold | 38 min 48 s in L0 with no LTSSM state change, no loss of symbol lock and no receive error reported by the PHY |
| Repeated reset | 21 of 21 resets clean |

It shows that the logical PHY, the LTSSM and flow-control initialization work through a real
transceiver. It does not exercise the FPGA's serial pins, a link partner, real receiver detection or
electrical idle, and no TLP was sent.

**Not yet run on hardware:** any external PCIe device.

### Simulation

| Setup | Bench | Result |
|---|---|---|
| Root Complex to Endpoint | `tb/fullstack/`, `tb/rc_ep/` | Joined at the PIPE and at the Data Link Layer |
| Fabric-link board top | `tb/fl/` | The board design itself, with stand-ins for the debug cores |
| Independent link partner | `tb/lr1/` | Trains to L0, initializes flow control and enumerates |
| Through PG239 and the GTH | `tb/gth/` | Trains to L0 and initializes flow control with the serial pins looped back; also enumerates AMD's PCIe Endpoint IP (PG213) |

The **independent link partner** is an upstream port written from the PCIe specification. It shares no
code with the design and checks everything the Root Complex transmits.

- **Errors it injects:** bad LCRC; out-of-sequence, duplicate and END-less TLPs; Naks; lost and
  corrupt Acks; receive errors; entries to Recovery.
- **Defects it found, now fixed:** Reserved fields, flow-control initialization, infinite credit, the
  receive demultiplexer and the retry buffer in the Data Link Layer; scrambling after a SKP Ordered
  Set, SKP scheduling, and packets sent during training or Recovery in the logical PHY.
- **Still open:** one test reproduces a known defect in the handling of receive errors.

### Timing and area

Both board designs are placed and routed for `xczu9eg-ffvb1156-2-e` and meet timing at 125 MHz.
Debug cores are included.

| Design | Setup slack | Hold slack | LUTs | Flip-flops | Block RAMs |
|---|---|---|---|---|---|
| Root Complex with GTH, `pcie_rc_gth_zcu102` | +1.377 ns | +0.010 ns | 33,940 | 40,023 | 32 |
| Fabric link, `pcie_fl_zcu102` | +1.154 ns | +0.010 ns | 43,861 | 53,013 | 44 |

## Repository layout

**Design**

| Path | Contents |
|---|---|
| `src/rc/` | Root Complex: enumeration engine, host interfaces, and the tops `pcie_rc_top` (ends on PIPE) and `pcie_rc_gth_top` (adds the PG239 IP) |
| `src/pcie_endpoint/` | Endpoint top, `pcie_endpoint_top` |
| `src/tlp/` | Transaction Layer for VC0, `tlp_layer` |
| `src/dllp/`, `src/crc/` | Data Link Layer for VC0, `pcie_datalink_layer`, and its CRC generators |
| `src/ltssm/` | Link Training and Status State Machine, `pcie_ltssm_downstream` |
| `src/pcie_phy_core/`, `src/scrambler/` | Logical PHY, Gen1 scrambler, 8b/10b encoder and decoder |
| `src/pcie_cfg/` | Configuration space, generated from `pcie_config.rdl` by `update_rdl.sh`, then edited by hand. Regenerating overwrites the edits |
| `src/packages/`, `src/bram/`, `src/converters/` | Shared packages, memories and converters |
| `src/async_fifo/`, `src/verilog-axis/`, `src/verilog-pcie/` | Git submodules |

**Board, verification and tools**

| Path | Contents |
|---|---|
| `fpga/zcu102/` | Board tops `pcie_rc_gth_zcu102` and `pcie_fl_zcu102`, constraints, and Tcl procedures that create the IP. No generated IP is committed |
| `tb/tlp/`, `tb/dllp/`, `tb/ltssm/`, `tb/phy_*/`, ... | Module and layer benches |
| `tb/rc/`, `tb/endpoint/` | Root Complex and Endpoint benches |
| `tb/rc_ep/`, `tb/fullstack/`, `tb/fl/` | Root Complex and Endpoint together; `tb/fl/` runs the fabric-link board top |
| `tb/lr1/` | Root Complex against the independent link partner |
| `tb/gth/` | Transceiver-level benches for the Vivado simulator |
| `lint/` | Verilator waiver file and its checker |
| `synth/` | Vivado out-of-context synthesis and place-and-route flows |

`src/dllp/`, `src/tlp/` and `src/pcie_endpoint/` each have a README of their own.

## Getting started

### Requirements

- Python 3.12 with the packages pinned in `requirements.txt` (FuseSoC 2.4.6, edalize 0.6.8,
  cocotb 1.9.2, among others)
- Verilator 5.050
- Vivado 2023.2, for synthesis, the board designs and the `tb/gth/` benches

### Run a bench

```bash
git submodule update --init
pip install -r requirements.txt
fusesoc --cores-root . run --target verilate_tlp_parser fusesoc:pcie:tb_tlp:1.0.0
```

To run the fabric-link board design in simulation:

```bash
fusesoc --cores-root . run --target verilate_fl fusesoc:pcie:tb_fl:1.0.0
```

Target and core names are in the `.core` files under `src/` and `tb/`. Most bench targets are named
`verilate_*`.

### Read the result

- **Do not rely on the exit status.** `fusesoc run` returns 0 when the simulation ends, whatever the
  tests did. Read cocotb's summary line, `TESTS=<n> PASS=<n> FAIL=<n> SKIP=<n>`, or `results.xml` in
  `build/<core>/<target>/`. A run that prints no summary line has no result.
- **`expect_fail=True`** marks a test of behaviour the design is known to lack. It counts as passed
  while that behaviour is absent.
- **Stale files.** FuseSoC keeps a target's work root between runs; `fusesoc run --clean` empties it
  first. FuseSoC also reads a `fusesoc.conf` in the current directory, and one copied from another
  checkout can point at that checkout's cores.

### Lint

```bash
fusesoc --cores-root . run --build --target=lint ::rc_top_core
```

This elaborates `pcie_rc_top` with Verilator in lint-only mode, using `lint/waiver.vlt`. Pass
`--build`: lint-only mode has nothing to run, so a bare `run` fails after a clean lint.

### Synthesis

The drivers in `synth/` run Vivado out-of-context flows; the header of each gives its usage. For the
board designs, these files in `fpga/zcu102/` define Tcl procedures that create the IP in a Vivado
2023.2 project for `xczu9eg-ffvb1156-2-e`:

| File | Creates |
|---|---|
| `ip_pg239.tcl` | The PG239 PHY IP |
| `ip_debug.tcl` | The debug cores of `pcie_rc_gth_zcu102` |
| `ip_debug_fl.tcl` | The debug cores of `pcie_fl_zcu102` |

## Limitations

- Gen1 (2.5 GT/s) only, one lane on the board, Virtual Channel 0 only.
- On hardware, the Root Complex has run only against this repository's Endpoint, over the fabric link,
  and against itself, in near-end PMA loopback. It has not run with an external device.
- Receiver detection of a real link partner, and electrical idle, have not been tested on hardware.
- The Endpoint has no board design that connects it to a transceiver.
- The Endpoint's configuration space writes 0 for every Type 0 Configuration Write.
- In `pcie_rc_top`, enumeration behind a bridge needs `bar_enable_i` low, and the host interface then
  never receives the requester socket.
- Known deviations from the specification are kept visible as `expect_fail` tests.

## Roadmap

1. An external device on the ZCU102, through the GTH and its serial pins: link training with receiver
   detection and electrical-idle detection in use, then enumeration of an NVMe SSD.
2. Four lanes.
3. Gen2, then Gen3.

## References

- *PCI Express Base Specification, Revision 2.1*
- *PCI Local Bus Specification, Revision 3.0*
- *PCI Express PHY LogiCORE IP Product Guide* (PG239, v1.0)
- *UltraScale+ Devices Integrated Block for PCI Express Product Guide* (PG213, v1.3)
- *UltraScale Architecture GTH Transceivers User Guide* (UG576, v1.7.1)
- *ZCU102 Evaluation Board User Guide* (UG1182, v1.7)

## Origin and licence

This repository began as a fork of
[isomoye-msu/pcie_datalink_layer](https://github.com/isomoye-msu/pcie_datalink_layer), whose README ends with this License section:

> This project is licensed under the MIT License. See the LICENSE file for details.

Neither this repository nor the upstream repository has a LICENSE file at its root. Third-party
code, with its licence and notice, is listed in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
