# AXI4-Lite Peripheral Verification using SystemVerilog/UVM (2026)

**Key Technologies:** SystemVerilog | UVM 1.2 | AXI4-Lite | SVA (SystemVerilog Assertions) | Functional Coverage  
**Reference EDA Playground:** [https://edaplayground.com/x/Kxja](https://edaplayground.com/x/Kxja)

---

## 1. Project Overview

This project implements a complete, industrial-grade, object-oriented SystemVerilog/UVM testbench environment to verify an **AXI4-Lite Peripheral Register Bank**. The verification environment covers read, write, byte-strobe masking, reset recovery, and invalid-access scenarios with comprehensive protocol assertions (SVA) and functional coverage.

### Key Architecture Highlights
- **Object-Oriented UVM Architecture:** Built with clean class hierarchies leveraging inheritance and polymorphism (`uvm_sequence`, `uvm_driver`, `uvm_monitor`, `uvm_scoreboard`, `uvm_subscriber`).
- **Comprehensive Scenarios:**
  - Standard aligned Read & Write transactions across all registers.
  - Byte-strobe granularity testing (single byte, half-word, full word).
  - Out-of-range memory access error handling (`RESP_SLVERR`).
  - Read-only register write protection (`STATUS` and `VERSION` registers return `RESP_SLVERR`).
  - Unaligned address rejection (`ADDR[1:0] != 2'b00` returns `RESP_SLVERR`).
  - Mid-traffic asynchronous reset pulse assertion and clean recovery.
  - Constrained-random regression sequence with weighted distributions.
- **Protocol Assertions (SVA):** Implemented in the interface clocking domain to enforce AXI4-Lite handshake rules, signal stability during wait states, valid response encoding, and reset deassertion.
- **Functional Coverage:** 100% covergroup model tracking register hit map, access kinds, address alignment, response types, strobe patterns, and 3-way cross coverage (`kind x reg x resp`).

---

## 2. Block Diagram

```mermaid
flowchart TB
    subgraph UVM_ENV ["UVM Environment (axi4_lite_env)"]
        subgraph AGENT ["AXI4-Lite Agent (axi4_lite_agent)"]
            SEQ["Sequences\n(axi4_lite_sequences)"] --> SQR["Sequencer\n(axi4_lite_sequencer)"]
            SQR --> DRV["Driver\n(axi4_lite_driver)"]
            MON["Monitor\n(axi4_lite_monitor)"]
        end

        SCB["Scoreboard\n(axi4_lite_scoreboard)"]
        COV["Coverage Collector\n(axi4_lite_coverage)"]

        MON -->|Analysis Port (axi4_lite_txn)| SCB
        MON -->|Analysis Port (axi4_lite_txn)| COV
    end

    subgraph HW_DOMAIN ["Hardware Domain"]
        IF["AXI4-Lite Interface + SVA\n(axi4_lite_if)"]
        DUT["AXI4-Lite Register Bank\n(axi4_lite_regbank)"]
    end

    DRV -->|drv_cb| IF
    IF -->|mon_cb| MON
    IF <-->|axi_if.SLAVE| DUT
```

---

## 3. Peripheral Specification (DUT)

The DUT is an 8-register 32-bit word-addressable peripheral (`NUM_REGS = 8`, `ADDR_WIDTH = 7`, `DATA_WIDTH = 32`):

| Offset | Register Name | Access Type | Description |
|:------:|:-------------:|:-----------:|:------------|
| `0x00` | `REG0` | R/W | General Purpose Data Register 0 (Byte strobe enabled) |
| `0x04` | `REG1` | R/W | General Purpose Data Register 1 (Byte strobe enabled) |
| `0x08` | `REG2` | R/W | General Purpose Data Register 2 (Byte strobe enabled) |
| `0x0C` | `REG3` | R/W | General Purpose Data Register 3 (Byte strobe enabled) |
| `0x10` | `REG4` | R/W | General Purpose Data Register 4 (Byte strobe enabled) |
| `0x14` | `REG5` | R/W | General Purpose Data Register 5 (Byte strobe enabled) |
| `0x18` | `REG6` (`STATUS`) | Read-Only | Free-running hardware status counter |
| `0x1C` | `REG7` (`VERSION`)| Read-Only | Static revision constant (`32'h0000_0100`) |
| `>= 0x20` | Out of Range | Error | Returns `RESP_SLVERR` (2'b10) on reads & writes |

### Protocol Rules Enforced
1. **Byte Strobes:** Writes honor `WSTRB[3:0]`. Only enabled bytes update internal register slices.
2. **Access Alignment:** Word accesses must be 4-byte aligned (`AWADDR[1:0] == 2'b00` and `ARADDR[1:0] == 2'b00`). Unaligned accesses produce `RESP_SLVERR`.
3. **Write Protection:** Any write targeted at `STATUS` or `VERSION` is blocked without altering register content and responds with `RESP_SLVERR`.
4. **Independent Handshakes:** Concurrent or staggered write address (`AW`) and write data (`W`) phases operate correctly in any arrival sequence.

---

## 4. Testbench Architecture

### 4.1 Interface & Assertions (`axi4_lite_if.sv`)
- **Signal Bundle:** Complete AXI4-Lite channels (`AW*`, `W*`, `B*`, `AR*`, `R*`).
- **Clocking Blocks:**
  - `drv_cb`: Synchronous driving with `#1step` setup and hold.
  - `mon_cb`: Input sampling for glitch-free monitoring.
- **SVA Assertions:**
  - `a_awvalid_stable`: `AWVALID` cannot drop until `AWREADY` is asserted.
  - `a_awaddr_stable`: `AWADDR` must remain stable during wait states.
  - `a_wvalid_stable` / `a_wdata_stable`: `WVALID` and `{WDATA, WSTRB}` stability checks.
  - `a_bvalid_stable` / `a_bresp_stable`: `BVALID` and `BRESP` stability checks.
  - `a_arvalid_stable` / `a_araddr_stable`: `ARVALID` and `ARADDR` stability checks.
  - `a_rvalid_stable` / `a_rdata_stable`: `RVALID` and `{RDATA, RRESP}` stability checks.
  - `a_bresp_legal` / `a_rresp_legal`: Disallow non-Lite responses (`EXOKAY`).
  - `a_reset_clears_valids`: Enforces that `AWVALID`, `WVALID`, `ARVALID` remain deasserted during reset.

### 4.2 Sequence Item (`axi4_lite_txn.sv`)
Defines the transaction model with fields:
- `rand axi4_lite_kind_e kind`: `AXI_READ` or `AXI_WRITE`
- `rand bit [ADDR_WIDTH-1:0] addr`: Target address
- `rand bit [DATA_WIDTH-1:0] wdata`: Write payload
- `rand bit [DATA_WIDTH/8-1:0] wstrb`: Byte enable strobes
- `bit [DATA_WIDTH-1:0] rdata`: Read response data
- `axi4_lite_resp_e resp`: `RESP_OKAY` (2'b00) or `RESP_SLVERR` (2'b10)
- Soft constraints (`soft addr[1:0] == 2'b00; soft wstrb == '1;`) allowing flexible inline overrides.

### 4.3 Driver (`axi4_lite_driver.sv`)
- Drives transactions onto the virtual interface using `drv_cb`.
- Forks independent AW and W channel handshakes concurrently.
- Monitors `negedge ARESETn` to immediately drop valid signals and abort in-flight requests during reset.

### 4.4 Monitor (`axi4_lite_monitor.sv`)
- Passively watches interface handshakes (`AWVALID & AWREADY`, `WVALID & WREADY`, `BVALID & BREADY`, `ARVALID & ARREADY`, `RVALID & RREADY`).
- Reconstructs complete write and read transaction objects and broadcasts them via `uvm_analysis_port #(axi4_lite_txn)`.
- Automatically clears queued state if an asynchronous reset event occurs.

### 4.5 Scoreboard (`axi4_lite_scoreboard.sv`)
- Maintains a reference register model `ref_regs[NUM_REGS]`.
- Implements byte-strobe masking rules matching hardware behavior.
- Verifies response status (`OKAY` vs `SLVERR`) on every read and write.
- Verifies readback data against expected register values or fixed constants (`VERSION`).
- Tracks pass/fail tallies (`match_cnt`, `mismatch_cnt`) and reports status in `report_phase`.

### 4.6 Functional Coverage (`axi4_lite_coverage.sv`)
Contains covergroup `cg_axi`:
- `cp_kind`: Covers both `AXI_READ` and `AXI_WRITE`.
- `cp_reg_idx`: Tracks access to all valid registers `[0:7]` and out-of-bounds addresses.
- `cp_unaligned`: Tracks aligned (`2'b00`) and unaligned offsets (`[1:3]`).
- `cp_resp`: Tracks `RESP_OKAY` and `RESP_SLVERR`.
- `cp_wstrb`: Covers `full_word`, `byte0_only`, `byte1_only`, `byte2_only`, `byte3_only`, `lower_half`, `upper_half`.
- `cx_reg_x_kind_x_resp`: 3-way cross coverage between register index, transaction kind, and response code.

---

## 5. Verification Test Suite

| Test Name | File | Description |
|:----------|:-----|:------------|
| `axi4_lite_smoke_test` | [`axi4_lite_test.sv`](file:///Users/charanyabysani/Downloads/axi4_lite_uvm/axi4_lite_test.sv) | Writes and reads back across all R/W registers, then exercises all byte strobe combinations. |
| `axi4_lite_invalid_access_test` | [`axi4_lite_test.sv`](file:///Users/charanyabysani/Downloads/axi4_lite_uvm/axi4_lite_test.sv) | Targets read-only registers (`VERSION`, `STATUS`), unaligned addresses, and out-of-range addresses to verify `RESP_SLVERR`. |
| `axi4_lite_reset_test` | [`axi4_lite_test.sv`](file:///Users/charanyabysani/Downloads/axi4_lite_uvm/axi4_lite_test.sv) | Issues traffic, pulses `ARESETn` low mid-transfer, checks assertion stability, and resumes post-reset traffic. |
| `axi4_lite_random_test` | [`axi4_lite_test.sv`](file:///Users/charanyabysani/Downloads/axi4_lite_uvm/axi4_lite_test.sv) | Constrained-random regression with weighted address distribution across valid and out-of-bounds space. |

---

## 6. How to Run

### Option A: On EDA Playground (Browser)
1. Open [https://edaplayground.com/x/Kxja](https://edaplayground.com/x/Kxja).
2. Set **Methodology:** `UVM 1.2`.
3. Set **Tools & Simulators:** `Aldec Riviera Pro 2025.04` or `Synopsys VCS` or `Siemens QuestaSim`.
4. In **Run options**, specify the desired test:
   ```text
   +UVM_TESTNAME=axi4_lite_smoke_test
   ```
   *(or `+UVM_TESTNAME=axi4_lite_invalid_access_test`, `axi4_lite_reset_test`, `axi4_lite_random_test`)*
5. Click **Run** (Ctrl+Enter).

### Option B: Local Simulation via Makefile
Run any test using QuestaSim, VCS, or Riviera-PRO:

```bash
# Run default smoke test using QuestaSim
make test_smoke

# Run invalid access test
make test_invalid

# Run reset recovery test
make test_reset

# Run constrained random test
make test_random

# Run all tests sequentially
make all_tests

# Run using Synopsys VCS
make run SIMULATOR=vcs TEST=axi4_lite_smoke_test

# Run using Aldec Riviera-PRO
make run SIMULATOR=riviera TEST=axi4_lite_random_test
```
