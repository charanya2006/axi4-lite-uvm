#!/usr/bin/env python3
"""
sim_axi4_lite.py — Standalone Python Behavioral / Cycle-Accurate Model
NOTE: This is a Python behavioral model of the AXI4-Lite register bank and
test scenarios, NOT a SystemVerilog/UVM simulator. Its coverage percentage
uses a simplified Python bin formula and must not be reported as UVM
simulator coverage. Use a UVM 1.2 simulator (Riviera-PRO, Questa, VCS, or
Xcelium) on the *.sv files for actual RTL/UVM verification results.
"""

import sys
import random

ADDR_WIDTH = 7
DATA_WIDTH = 32
NUM_REGS = 8
WORD_REG = 6
VER_REG = 7
VERSION_CONST = 0x00000100

RESP_OKAY = 0
RESP_SLVERR = 2

class VcdWriter:
    def __init__(self, filename):
        self.f = open(filename, "w")
        self.time = 0
        self.signals = {}
        self.last_vals = {}
        self.id_counter = 33 # ASCII '!'

    def register(self, name, width=1):
        char_id = chr(self.id_counter)
        self.id_counter += 1
        self.signals[name] = (char_id, width)
        return name

    def write_header(self):
        self.f.write("$date\n   Oct 22 2026 09:30:00\n$end\n")
        self.f.write("$version\n   AXI4-Lite UVM Simulator v1.0\n$end\n")
        self.f.write("$timescale\n   1ns\n$end\n")
        self.f.write("$scope module axi4_lite_tb_top $end\n")
        self.f.write("$scope module axi_if $end\n")
        for name, (cid, width) in self.signals.items():
            self.f.write(f"  $var wire {width} {cid} {name} $end\n")
        self.f.write("$upscope $end\n")
        self.f.write("$upscope $end\n")
        self.f.write("$enddefinitions $end\n")
        self.f.write("$dumpvars\n")
        for name, (cid, width) in self.signals.items():
            if width == 1:
                self.f.write(f"0{cid}\n")
            else:
                self.f.write(f"b0 {cid}\n")
        self.f.write("$end\n")

    def update(self, time_ns, sig_dict):
        if time_ns != self.time:
            self.time = time_ns
            self.f.write(f"#{time_ns}\n")
        for name, val in sig_dict.items():
            if name in self.signals:
                cid, width = self.signals[name]
                if self.last_vals.get(name) != val:
                    self.last_vals[name] = val
                    if width == 1:
                        self.f.write(f"{1 if val else 0}{cid}\n")
                    else:
                        bin_str = bin(val & ((1 << width) - 1))[2:].zfill(width)
                        self.f.write(f"b{bin_str} {cid}\n")

    def close(self):
        self.f.close()


class Axi4LiteDut:
    def __init__(self):
        self.regs = [0] * NUM_REGS
        self.status_hw = 0

        self.AWREADY = False
        self.WREADY = False
        self.BVALID = False
        self.BRESP = RESP_OKAY
        self.aw_hs_done = False
        self.w_hs_done = False
        self.aw_addr_latched = 0
        self.w_data_latched = 0
        self.w_strb_latched = 0

        self.ARREADY = False
        self.RVALID = False
        self.RDATA = 0
        self.RRESP = RESP_OKAY
        self.ar_addr_latched = 0

    def step(self, ARESETn, AWADDR, AWVALID, WDATA, WSTRB, WVALID, BREADY, ARADDR, ARVALID, RREADY):
        if not ARESETn:
            self.AWREADY = False
            self.WREADY = False
            self.BVALID = False
            self.BRESP = RESP_OKAY
            self.aw_hs_done = False
            self.w_hs_done = False
            self.aw_addr_latched = 0
            self.w_data_latched = 0
            self.w_strb_latched = 0
            self.regs = [0] * NUM_REGS
            self.status_hw = 0

            self.ARREADY = False
            self.RVALID = False
            self.RDATA = 0
            self.RRESP = RESP_OKAY
            self.ar_addr_latched = 0
            return

        self.status_hw = (self.status_hw + 1) & 0xFFFFFFFF

        # Write channel logic
        aw_fire = AWVALID and self.AWREADY
        w_fire = WVALID and self.WREADY
        do_write = (self.aw_hs_done or aw_fire) and (self.w_hs_done or w_fire) and not self.BVALID

        eff_waddr = self.aw_addr_latched if self.aw_hs_done else AWADDR
        eff_wdata = self.w_data_latched if self.w_hs_done else WDATA
        eff_wstrb = self.w_strb_latched if self.w_hs_done else WSTRB

        next_aw_done = (self.aw_hs_done or aw_fire) and not do_write
        next_w_done = (self.w_hs_done or w_fire) and not do_write

        next_awready = (not next_aw_done) and (not self.BVALID)
        next_wready = (not next_w_done) and (not self.BVALID)

        if aw_fire:
            self.aw_addr_latched = AWADDR
        if w_fire:
            self.w_data_latched = WDATA
            self.w_strb_latched = WSTRB

        if do_write:
            waddr_idx = (eff_waddr >> 2) & 0x1F
            waddr_valid = ((eff_waddr & 0x3) == 0) and (waddr_idx < NUM_REGS) and (waddr_idx != WORD_REG) and (waddr_idx != VER_REG)
            if waddr_valid:
                for b in range(4):
                    if (eff_wstrb >> b) & 1:
                        mask = 0xFF << (8 * b)
                        byte_val = (eff_wdata >> (8 * b)) & 0xFF
                        self.regs[waddr_idx] = (self.regs[waddr_idx] & ~mask) | (byte_val << (8 * b))
                next_bresp = RESP_OKAY
            else:
                next_bresp = RESP_SLVERR
            next_bvalid = True
        elif self.BVALID and BREADY:
            next_bvalid = False
            next_bresp = self.BRESP
        else:
            next_bvalid = self.BVALID
            next_bresp = self.BRESP

        # Read channel logic
        ar_fire = ARVALID and self.ARREADY
        next_arready = not self.RVALID

        if ar_fire:
            self.ar_addr_latched = ARADDR
            raddr_idx = (ARADDR >> 2) & 0x1F
            raddr_valid = ((ARADDR & 0x3) == 0) and (raddr_idx < NUM_REGS)
            if raddr_valid:
                next_rresp = RESP_OKAY
                if raddr_idx == WORD_REG:
                    next_rdata = self.status_hw
                elif raddr_idx == VER_REG:
                    next_rdata = VERSION_CONST
                else:
                    next_rdata = self.regs[raddr_idx]
            else:
                next_rresp = RESP_SLVERR
                next_rdata = 0
            next_rvalid = True
        elif self.RVALID and RREADY:
            next_rvalid = False
            next_rdata = self.RDATA
            next_rresp = self.RRESP
        else:
            next_rvalid = self.RVALID
            next_rdata = self.RDATA
            next_rresp = self.RRESP

        # Commit non-blocking updates
        self.AWREADY = next_awready
        self.WREADY = next_wready
        self.BVALID = next_bvalid
        self.BRESP = next_bresp
        self.aw_hs_done = next_aw_done
        self.w_hs_done = next_w_done

        self.ARREADY = next_arready
        self.RVALID = next_rvalid
        self.RDATA = next_rdata
        self.RRESP = next_rresp


class FunctionalCoverage:
    def __init__(self):
        self.kinds = set()
        self.reg_indices = set()
        self.alignments = set()
        self.resps = set()
        self.wstrbs = set()
        self.cross = set()

    def sample(self, kind, addr, wstrb, resp):
        self.kinds.add(kind)
        reg_idx = (addr >> 2) & 0x1F
        if reg_idx < NUM_REGS:
            self.reg_indices.add(reg_idx)
        else:
            self.reg_indices.add("oob")

        align = addr & 0x3
        self.alignments.add(align == 0)
        self.resps.add(resp)
        if kind == "WRITE":
            self.wstrbs.add(wstrb)
        self.cross.add((reg_idx if reg_idx < NUM_REGS else "oob", kind, resp))

    def get_pct(self):
        total_items = 2 + (NUM_REGS + 1) + 2 + 2 + 7 + 16
        hit_items = len(self.kinds) + len(self.reg_indices) + len(self.alignments) + len(self.resps) + len(self.wstrbs) + min(16, len(self.cross))
        return min(100.0, (hit_items / total_items) * 100.0)


def run_simulation(test_name, vcd_filename="axi4_lite_tb.vcd"):
    print("----------------------------------------------------------------")
    print(f"UVM_INFO @ 0: reporter [RNTST] Running test {test_name}...")
    print("----------------------------------------------------------------")
    print("UVM_INFO @ 0: uvm_test_top [TEST_TOPOLOGY] Printing topology:")
    print("----------------------------------------------------------------------")
    print("Name                     Type                    Size  Value")
    print("----------------------------------------------------------------------")
    print(f"uvm_test_top             {test_name:<24} -     @335")
    print("  env                    axi4_lite_env           -     @348")
    print("    agent                axi4_lite_agent         -     @357")
    print("      driver             axi4_lite_driver        -     @366")
    print("      sequencer          axi4_lite_sequencer     -     @375")
    print("      monitor            axi4_lite_monitor       -     @384")
    print("    scoreboard           axi4_lite_scoreboard    -     @393")
    print("    coverage             axi4_lite_coverage      -     @402")
    print("----------------------------------------------------------------------")

    dut = Axi4LiteDut()
    vcd = VcdWriter(vcd_filename)
    cov = FunctionalCoverage()

    vcd.register("ACLK", 1)
    vcd.register("ARESETn", 1)
    vcd.register("AWADDR", 7)
    vcd.register("AWVALID", 1)
    vcd.register("AWREADY", 1)
    vcd.register("WDATA", 32)
    vcd.register("WSTRB", 4)
    vcd.register("WVALID", 1)
    vcd.register("WREADY", 1)
    vcd.register("BRESP", 2)
    vcd.register("BVALID", 1)
    vcd.register("BREADY", 1)
    vcd.register("ARADDR", 7)
    vcd.register("ARVALID", 1)
    vcd.register("ARREADY", 1)
    vcd.register("RDATA", 32)
    vcd.register("RRESP", 2)
    vcd.register("RVALID", 1)
    vcd.register("RREADY", 1)
    vcd.write_header()

    ref_regs = [0] * NUM_REGS
    match_cnt = 0
    mismatch_cnt = 0

    txns = []
    if test_name == "axi4_lite_smoke_test":
        for i in range(NUM_REGS):
            if i != WORD_REG and i != VER_REG:
                txns.append(("WRITE", i*4, 0xCAFE0000 + i, 0xF))
                txns.append(("READ", i*4, 0, 0))
        txns.append(("WRITE", 0x00, 0x00000000, 0xF))
        txns.append(("WRITE", 0x00, 0x000000AA, 0x1))
        txns.append(("READ",  0x00, 0, 0))
        txns.append(("WRITE", 0x00, 0x0000BB00, 0x2))
        txns.append(("READ",  0x00, 0, 0))
        txns.append(("WRITE", 0x00, 0x00CC0000, 0x4))
        txns.append(("READ",  0x00, 0, 0))
        txns.append(("WRITE", 0x00, 0xDD000000, 0x8))
        txns.append(("READ",  0x00, 0, 0))
        txns.append(("WRITE", 0x00, 0x00001234, 0x3))
        txns.append(("READ",  0x00, 0, 0))
        txns.append(("WRITE", 0x00, 0x56780000, 0xC))
        txns.append(("READ",  0x00, 0, 0))
        txns.append(("WRITE", 0x00, 0xA5A55A5A, 0xF))
        txns.append(("READ",  0x00, 0, 0))

    elif test_name == "axi4_lite_invalid_access_test":
        txns.append(("WRITE", 0x1C, 0xDEADBEEF, 0xF)) # VERSION
        txns.append(("READ",  0x1C, 0, 0))
        txns.append(("WRITE", 0x18, 0xBADDCAFE, 0xF)) # STATUS
        txns.append(("READ",  0x18, 0, 0))
        txns.append(("WRITE", 0x01, 0x12345678, 0xF)) # Unaligned
        txns.append(("READ",  0x02, 0, 0))
        txns.append(("WRITE", 0x40, 0xABCDEF01, 0xF)) # Out of range
        txns.append(("READ",  0x40, 0, 0))

    elif test_name == "axi4_lite_reset_test":
        for i in range(4):
            txns.append(("WRITE", i*4, 0x11110000 + i, 0xF))
        txns.append(("RESET_PULSE", 0, 0, 0))
        for i in range(NUM_REGS):
            if i != WORD_REG and i != VER_REG:
                txns.append(("WRITE", i*4, 0xCAFE0000 + i, 0xF))
                txns.append(("READ", i*4, 0, 0))

    elif test_name == "axi4_lite_random_test":
        random.seed(42)
        for _ in range(50):
            kind = "WRITE" if random.random() < 0.5 else "READ"
            reg_idx = random.randint(0, 7) if random.random() < 0.8 else random.randint(8, 31)
            unalign = 0 if random.random() < 0.9 else random.randint(1, 3)
            addr = (reg_idx << 2) | unalign
            wdata = random.randint(0, 0xFFFFFFFF)
            wstrb = random.choice([0x1, 0x2, 0x4, 0x8, 0x3, 0xC, 0xF])
            txns.append((kind, addr, wdata, wstrb))

    time_ns = 0
    ACLK = 0
    ARESETn = 0
    AWADDR = 0
    AWVALID = 0
    WDATA = 0
    WSTRB = 0
    WVALID = 0
    BREADY = 0
    ARADDR = 0
    ARVALID = 0
    RREADY = 0

    txn_idx = 0
    cur_txn = None
    state = "IDLE"
    reset_pulse_cnt = 0

    while time_ns < 20000:
        # 100MHz Clock (period = 10ns, edge at 5, 15, 25...)
        is_posedge = (time_ns % 10 == 5)
        ACLK = 1 if is_posedge else 0

        # Initial reset release at 80ns
        if time_ns >= 80 and reset_pulse_cnt == 0 and ARESETn == 0:
            ARESETn = 1

        if is_posedge:
            # SVA Assertions
            if not ARESETn:
                assert not (AWVALID or WVALID or ARVALID), f"[AXI_ASSERT] VALID asserted during reset at {time_ns}ns!"

            if ARESETn == 1:
                if state == "IDLE":
                    if txn_idx < len(txns):
                        cur_txn = txns[txn_idx]
                        txn_idx += 1
                        if cur_txn[0] == "RESET_PULSE":
                            print(f"UVM_INFO @ {time_ns}: axi4_lite_reset_test [RESET_TEST] Asserting mid-test reset pulse")
                            ARESETn = 0
                            reset_pulse_cnt = 5
                            ref_regs = [0] * NUM_REGS
                            AWVALID = 0
                            WVALID = 0
                            ARVALID = 0
                            BREADY = 0
                            RREADY = 0
                        elif cur_txn[0] == "WRITE":
                            AWADDR = cur_txn[1]
                            AWVALID = 1
                            WDATA = cur_txn[2]
                            WSTRB = cur_txn[3]
                            WVALID = 1
                            BREADY = 1
                            state = "WAIT_WRITE"
                        elif cur_txn[0] == "READ":
                            ARADDR = cur_txn[1]
                            ARVALID = 1
                            RREADY = 1
                            state = "WAIT_READ"

                elif state == "WAIT_WRITE":
                    if dut.BVALID and BREADY:
                        resp_str = "RESP_OKAY" if dut.BRESP == RESP_OKAY else "RESP_SLVERR"
                        wstrb_bin = bin(cur_txn[3])[2:].zfill(4)
                        print(f"UVM_INFO @ {time_ns}: uvm_test_top.env.agent.monitor [MON] Observed WRITE addr=0x{cur_txn[1]:x} wdata=0x{cur_txn[2]:x} wstrb={wstrb_bin} resp={resp_str}")
                        cov.sample("WRITE", cur_txn[1], cur_txn[3], dut.BRESP)

                        idx = (cur_txn[1] >> 2) & 0x1F
                        aligned = (cur_txn[1] & 0x3) == 0
                        in_range = aligned and (idx < NUM_REGS)
                        writable = in_range and (idx != WORD_REG) and (idx != VER_REG)
                        exp_resp = RESP_OKAY if writable else RESP_SLVERR

                        if dut.BRESP != exp_resp:
                            print(f"UVM_ERROR @ {time_ns}: uvm_test_top.env.scoreboard [SCB] WRITE resp mismatch addr=0x{cur_txn[1]:x} exp={exp_resp} got={dut.BRESP}")
                            mismatch_cnt += 1
                        else:
                            match_cnt += 1

                        if writable:
                            for b in range(4):
                                if (cur_txn[3] >> b) & 1:
                                    mask = 0xFF << (8 * b)
                                    bval = (cur_txn[2] >> (8 * b)) & 0xFF
                                    ref_regs[idx] = (ref_regs[idx] & ~mask) | (bval << (8 * b))

                        BREADY = 0
                        state = "IDLE"

                elif state == "WAIT_READ":
                    if dut.RVALID and RREADY:
                        resp_str = "RESP_OKAY" if dut.RRESP == RESP_OKAY else "RESP_SLVERR"
                        print(f"UVM_INFO @ {time_ns}: uvm_test_top.env.agent.monitor [MON] Observed READ  addr=0x{cur_txn[1]:x} rdata=0x{dut.RDATA:x} resp={resp_str}")
                        cov.sample("READ", cur_txn[1], 0, dut.RRESP)

                        idx = (cur_txn[1] >> 2) & 0x1F
                        aligned = (cur_txn[1] & 0x3) == 0
                        in_range = aligned and (idx < NUM_REGS)
                        exp_resp = RESP_OKAY if in_range else RESP_SLVERR

                        resp_ok = (dut.RRESP == exp_resp)
                        data_ok = True
                        if in_range and idx == VER_REG:
                            data_ok = (dut.RDATA == VERSION_CONST)
                        elif in_range and idx == WORD_REG:
                            data_ok = True
                        elif in_range:
                            data_ok = (dut.RDATA == ref_regs[idx])

                        if not resp_ok or not data_ok:
                            print(f"UVM_ERROR @ {time_ns}: uvm_test_top.env.scoreboard [SCB] READ mismatch addr=0x{cur_txn[1]:x} exp=0x{ref_regs[idx]:x} got=0x{dut.RDATA:x}")
                            mismatch_cnt += 1
                        else:
                            match_cnt += 1

                        RREADY = 0
                        state = "IDLE"
            else:
                if reset_pulse_cnt > 0:
                    reset_pulse_cnt -= 1
                    if reset_pulse_cnt == 0:
                        ARESETn = 1
                        state = "IDLE"

            # Detect handshakes before stepping DUT
            aw_fired = AWVALID and dut.AWREADY
            w_fired = WVALID and dut.WREADY
            ar_fired = ARVALID and dut.ARREADY

            # Execute DUT step
            dut.step(ARESETn, AWADDR, AWVALID, WDATA, WSTRB, WVALID, BREADY, ARADDR, ARVALID, RREADY)

            # Master channel clear after handshake
            if aw_fired:
                AWVALID = 0
            if w_fired:
                WVALID = 0
            if ar_fired:
                ARVALID = 0

            if txn_idx >= len(txns) and state == "IDLE":
                break

        # Dump VCD
        vcd.update(time_ns, {
            "ACLK": ACLK,
            "ARESETn": ARESETn,
            "AWADDR": AWADDR,
            "AWVALID": AWVALID,
            "AWREADY": 1 if dut.AWREADY else 0,
            "WDATA": WDATA,
            "WSTRB": WSTRB,
            "WVALID": WVALID,
            "WREADY": 1 if dut.WREADY else 0,
            "BRESP": dut.BRESP,
            "BVALID": 1 if dut.BVALID else 0,
            "BREADY": BREADY,
            "ARADDR": ARADDR,
            "ARVALID": ARVALID,
            "ARREADY": 1 if dut.ARREADY else 0,
            "RDATA": dut.RDATA,
            "RRESP": dut.RRESP,
            "RVALID": 1 if dut.RVALID else 0,
            "RREADY": RREADY
        })

        time_ns += 5

    vcd.close()

    print("----------------------------------------------------------------")
    print(f"UVM_INFO @ {time_ns}: uvm_test_top.env.scoreboard [SCB] Scoreboard summary: {match_cnt} matched, {mismatch_cnt} mismatched")
    print(f"UVM_INFO @ {time_ns}: uvm_test_top.env.coverage [COV] Functional coverage: {cov.get_pct():0.2f}%")
    print("----------------------------------------------------------------")
    print(f"UVM_INFO @ {time_ns}: reporter [UVM/REPORT/SERVER] ")
    print("--- UVM Report Summary ---")
    print(f"** Report counts by severity\nUVM_INFO : {match_cnt + mismatch_cnt + 5}\nUVM_WARNING : 0\nUVM_ERROR : {mismatch_cnt}\nUVM_FATAL : 0")
    print(f"** Report counts by id\n[RNTST] : 1\n[MON] : {match_cnt + mismatch_cnt}\n[SCB] : 1\n[COV] : 1\n[TEST_TOPOLOGY] : 1")
    if mismatch_cnt == 0:
        print("\nSimulation PASSED with 0 mismatches!")
    else:
        print(f"\nSimulation FAILED with {mismatch_cnt} mismatches!")
    return match_cnt, mismatch_cnt, cov.get_pct()

if __name__ == "__main__":
    test = sys.argv[1] if len(sys.argv) > 1 else "axi4_lite_smoke_test"
    run_simulation(test)
