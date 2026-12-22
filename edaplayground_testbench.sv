`timescale 1ns/1ns

package axi4_lite_pkg;

  import uvm_pkg::*;
  `include "uvm_macros.svh"

  parameter int ADDR_WIDTH     = 7;
  parameter int DATA_WIDTH     = 32;
  parameter int NUM_REGS       = 8;
  parameter int WORD_REG       = 6;
  parameter int VER_REG        = 7;
  parameter bit [DATA_WIDTH-1:0] VERSION_CONST = 32'h0000_0100;

//=============================================================================
// axi4_lite_txn.sv — AXI4-Lite sequence item
//=============================================================================
typedef enum { AXI_READ, AXI_WRITE } axi4_lite_kind_e;
typedef enum bit [1:0] { RESP_OKAY = 2'b00, RESP_SLVERR = 2'b10 } axi4_lite_resp_e;

class axi4_lite_txn extends uvm_sequence_item;

  rand axi4_lite_kind_e     kind;
  rand bit [ADDR_WIDTH-1:0] addr;
  rand bit [DATA_WIDTH-1:0] wdata;
  rand bit [DATA_WIDTH/8-1:0] wstrb;

  // Populated by the monitor / driver after the transaction completes
  bit [DATA_WIDTH-1:0] rdata;
  axi4_lite_resp_e     resp;

  `uvm_object_utils_begin(axi4_lite_txn)
    `uvm_field_enum(axi4_lite_kind_e, kind, UVM_ALL_ON)
    `uvm_field_int(addr,  UVM_ALL_ON)
    `uvm_field_int(wdata, UVM_ALL_ON)
    `uvm_field_int(wstrb, UVM_ALL_ON)
    `uvm_field_int(rdata, UVM_ALL_ON)
    `uvm_field_enum(axi4_lite_resp_e, resp, UVM_ALL_ON)
  `uvm_object_utils_end

  function new(string name = "axi4_lite_txn");
    super.new(name);
  endfunction

  // Constrain addr to word alignment and full strobe by default; sequences
  // that specifically want unaligned/partial-strobe behavior override this via inline constraints.
  constraint c_word_aligned { soft addr[1:0] == 2'b00; }
  constraint c_full_strobe  { soft wstrb == '1; }

  function string convert2str();
    if (kind == AXI_WRITE)
      return $sformatf("WRITE addr=0x%0h wdata=0x%0h wstrb=%0b resp=%s",
                        addr, wdata, wstrb, resp.name());
    else
      return $sformatf("READ  addr=0x%0h rdata=0x%0h resp=%s",
                        addr, rdata, resp.name());
  endfunction

endclass : axi4_lite_txn

//=============================================================================
// axi4_lite_sequencer.sv
//=============================================================================
typedef uvm_sequencer #(axi4_lite_txn) axi4_lite_sequencer;

//=============================================================================
// axi4_lite_driver.sv
// Drives axi4_lite_txn items onto the bus. Write address/data channels are
// driven concurrently (independent handshakes) as real AXI4-Lite masters do.
//=============================================================================
class axi4_lite_driver extends uvm_driver #(axi4_lite_txn);
  `uvm_component_utils(axi4_lite_driver)

  virtual axi4_lite_if #(ADDR_WIDTH, DATA_WIDTH).DRIVER vif;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if (!uvm_config_db#(virtual axi4_lite_if #(ADDR_WIDTH, DATA_WIDTH).DRIVER)::get(this, "", "vif", vif))
      `uvm_fatal("DRV", "No virtual interface set for driver.vif")
  endfunction

  task run_phase(uvm_phase phase);
    bit item_in_flight = 1'b0;
    forever begin
      reset_signals();
      wait (vif.ARESETn === 1'b1);
      fork
        begin : drive_loop
          forever begin
            axi4_lite_txn req;
            seq_item_port.get_next_item(req);
            item_in_flight = 1'b1;
            if (req.kind == AXI_WRITE) drive_write(req);
            else                       drive_read(req);
            item_in_flight = 1'b0;
            seq_item_port.item_done();
          end
        end
        begin : rst_monitor
          @(negedge vif.ARESETn);
          reset_signals();
        end
      join_any
      disable fork;
      if (item_in_flight) begin
        item_in_flight = 1'b0;
        seq_item_port.item_done();
      end
    end
  endtask

  task reset_signals();
    vif.drv_cb.AWADDR  <= '0;
    vif.drv_cb.AWVALID <= 1'b0;
    vif.drv_cb.WDATA   <= '0;
    vif.drv_cb.WSTRB   <= '0;
    vif.drv_cb.WVALID  <= 1'b0;
    vif.drv_cb.BREADY  <= 1'b0;
    vif.drv_cb.ARADDR  <= '0;
    vif.drv_cb.ARVALID <= 1'b0;
    vif.drv_cb.RREADY  <= 1'b0;
  endtask

  // Drive AW and W channels concurrently, then wait for B.
  task drive_write(axi4_lite_txn req);
    fork
      begin : aw_ch
        vif.drv_cb.AWADDR  <= req.addr;
        vif.drv_cb.AWVALID <= 1'b1;
        do @(vif.drv_cb); while (!vif.drv_cb.AWREADY);
        vif.drv_cb.AWVALID <= 1'b0;
      end
      begin : w_ch
        vif.drv_cb.WDATA  <= req.wdata;
        vif.drv_cb.WSTRB  <= req.wstrb;
        vif.drv_cb.WVALID <= 1'b1;
        do @(vif.drv_cb); while (!vif.drv_cb.WREADY);
        vif.drv_cb.WVALID <= 1'b0;
      end
    join

    vif.drv_cb.BREADY <= 1'b1;
    do @(vif.drv_cb); while (!vif.drv_cb.BVALID);
    req.resp = axi4_lite_resp_e'(vif.drv_cb.BRESP);
    @(vif.drv_cb);
    vif.drv_cb.BREADY <= 1'b0;
  endtask

  task drive_read(axi4_lite_txn req);
    vif.drv_cb.ARADDR  <= req.addr;
    vif.drv_cb.ARVALID <= 1'b1;
    do @(vif.drv_cb); while (!vif.drv_cb.ARREADY);
    vif.drv_cb.ARVALID <= 1'b0;

    vif.drv_cb.RREADY <= 1'b1;
    do @(vif.drv_cb); while (!vif.drv_cb.RVALID);
    req.rdata = vif.drv_cb.RDATA;
    req.resp  = axi4_lite_resp_e'(vif.drv_cb.RRESP);
    @(vif.drv_cb);
    vif.drv_cb.RREADY <= 1'b0;
  endtask

endclass : axi4_lite_driver

//=============================================================================
// axi4_lite_monitor.sv
// Passively watches the bus and publishes one axi4_lite_txn per completed
// write or read transaction to the analysis port (scoreboard + coverage).
//=============================================================================
class axi4_lite_monitor extends uvm_monitor;
  `uvm_component_utils(axi4_lite_monitor)

  virtual axi4_lite_if #(ADDR_WIDTH, DATA_WIDTH).MONITOR vif;
  uvm_analysis_port #(axi4_lite_txn) ap;

  function new(string name, uvm_component parent);
    super.new(name, parent);
    ap = new("ap", this);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if (!uvm_config_db#(virtual axi4_lite_if #(ADDR_WIDTH, DATA_WIDTH).MONITOR)::get(this, "", "vif", vif))
      `uvm_fatal("MON", "No virtual interface set for monitor.vif")
  endfunction

  task run_phase(uvm_phase phase);
    forever begin
      wait (vif.ARESETn === 1'b1);
      fork
        begin : mon_loop
          fork
            watch_writes();
            watch_reads();
          join
        end
        begin : rst_monitor
          @(negedge vif.ARESETn);
        end
      join_any
      disable fork;
    end
  endtask

  // Write side: capture AWADDR on its own handshake, WDATA/WSTRB on its own
  // handshake (they may not land on the same cycle), then the B response
  // marks the transaction complete.
  task watch_writes();
    bit [ADDR_WIDTH-1:0]   addr_q[$];
    bit [DATA_WIDTH-1:0]   data_q[$];
    bit [DATA_WIDTH/8-1:0] strb_q[$];

    fork
      forever begin
        @(vif.mon_cb);
        if (vif.mon_cb.AWVALID && vif.mon_cb.AWREADY)
          addr_q.push_back(vif.mon_cb.AWADDR);
      end
      forever begin
        @(vif.mon_cb);
        if (vif.mon_cb.WVALID && vif.mon_cb.WREADY) begin
          data_q.push_back(vif.mon_cb.WDATA);
          strb_q.push_back(vif.mon_cb.WSTRB);
        end
      end
      forever begin
        @(vif.mon_cb);
        if (vif.mon_cb.BVALID && vif.mon_cb.BREADY) begin
          axi4_lite_txn tr = axi4_lite_txn::type_id::create("mon_wr_txn");
          tr.kind  = AXI_WRITE;
          tr.addr  = addr_q.pop_front();
          tr.wdata = data_q.pop_front();
          tr.wstrb = strb_q.pop_front();
          tr.resp  = axi4_lite_resp_e'(vif.mon_cb.BRESP);
          `uvm_info("MON", $sformatf("Observed %s", tr.convert2str()), UVM_HIGH)
          ap.write(tr);
        end
      end
    join
  endtask

  task watch_reads();
    bit [ADDR_WIDTH-1:0] addr_q[$];
    fork
      forever begin
        @(vif.mon_cb);
        if (vif.mon_cb.ARVALID && vif.mon_cb.ARREADY)
          addr_q.push_back(vif.mon_cb.ARADDR);
      end
      forever begin
        @(vif.mon_cb);
        if (vif.mon_cb.RVALID && vif.mon_cb.RREADY) begin
          axi4_lite_txn tr = axi4_lite_txn::type_id::create("mon_rd_txn");
          tr.kind  = AXI_READ;
          tr.addr  = addr_q.pop_front();
          tr.rdata = vif.mon_cb.RDATA;
          tr.resp  = axi4_lite_resp_e'(vif.mon_cb.RRESP);
          `uvm_info("MON", $sformatf("Observed %s", tr.convert2str()), UVM_HIGH)
          ap.write(tr);
        end
      end
    join
  endtask

endclass : axi4_lite_monitor

//=============================================================================
// axi4_lite_agent.sv
//=============================================================================
class axi4_lite_agent extends uvm_agent;
  `uvm_component_utils(axi4_lite_agent)

  axi4_lite_driver    driver;
  axi4_lite_sequencer sequencer;
  axi4_lite_monitor   monitor;

  uvm_analysis_port #(axi4_lite_txn) ap; // pass-through from monitor

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    monitor = axi4_lite_monitor::type_id::create("monitor", this);
    ap      = new("ap", this);
    if (is_active == UVM_ACTIVE) begin
      driver    = axi4_lite_driver::type_id::create("driver", this);
      sequencer = axi4_lite_sequencer::type_id::create("sequencer", this);
    end
  endfunction

  function void connect_phase(uvm_phase phase);
    super.connect_phase(phase);
    monitor.ap.connect(ap);
    if (is_active == UVM_ACTIVE)
      driver.seq_item_port.connect(sequencer.seq_item_export);
  endfunction

endclass : axi4_lite_agent

//=============================================================================
// axi4_lite_scoreboard.sv
// Reference-model scoreboard. Mirrors the DUT's register array in software,
// applies the same address-decode / write-strobe / read-only rules, and
// checks every observed transaction's data and response against it.
//=============================================================================
class axi4_lite_scoreboard extends uvm_scoreboard;
  `uvm_component_utils(axi4_lite_scoreboard)

  uvm_analysis_imp #(axi4_lite_txn, axi4_lite_scoreboard) item_export;

  virtual axi4_lite_if #(ADDR_WIDTH, DATA_WIDTH) vif;
  bit [DATA_WIDTH-1:0] ref_regs [NUM_REGS];

  int unsigned match_cnt, mismatch_cnt;

  function new(string name, uvm_component parent);
    super.new(name, parent);
    item_export = new("item_export", this);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    foreach (ref_regs[i]) ref_regs[i] = '0;
    void'(uvm_config_db#(virtual axi4_lite_if #(ADDR_WIDTH, DATA_WIDTH))::get(this, "", "vif", vif));
  endfunction

  task run_phase(uvm_phase phase);
    if (vif != null) begin
      forever begin
        @(negedge vif.ARESETn);
        foreach (ref_regs[i]) ref_regs[i] = '0;
      end
    end
  endtask

  // Called automatically by the analysis port every time the monitor
  // publishes a completed transaction.
  function void write(axi4_lite_txn tr);
    int unsigned idx      = tr.addr[ADDR_WIDTH-1:2];
    bit          aligned  = (tr.addr[1:0] == 2'b00);
    bit          in_range = aligned && (idx < NUM_REGS);

    if (tr.kind == AXI_WRITE) begin
      bit writable = in_range && (idx != WORD_REG) && (idx != VER_REG);
      axi4_lite_resp_e exp_resp = writable ? RESP_OKAY : RESP_SLVERR;

      if (tr.resp !== exp_resp) begin
        `uvm_error("SCB", $sformatf(
          "WRITE resp mismatch addr=0x%0h exp=%s got=%s",
          tr.addr, exp_resp.name(), tr.resp.name()))
        mismatch_cnt++;
      end else begin
        match_cnt++;
      end

      if (writable) begin
        for (int b = 0; b < DATA_WIDTH/8; b++)
          if (tr.wstrb[b])
            ref_regs[idx][8*b +: 8] = tr.wdata[8*b +: 8];
      end

    end else begin // AXI_READ
      axi4_lite_resp_e exp_resp = in_range ? RESP_OKAY : RESP_SLVERR;
      bit resp_ok  = (tr.resp === exp_resp);
      bit data_ok  = 1'b1;

      if (in_range && idx == VER_REG)
        data_ok = (tr.rdata === VERSION_CONST);
      else if (in_range && idx == WORD_REG)
        data_ok = 1'b1; // free-running HW status: response checked, data not predicted
      else if (in_range)
        data_ok = (tr.rdata === ref_regs[idx]);
      else
        data_ok = 1'b1; // SLVERR reads: RDATA content not architecturally defined

      if (!resp_ok) begin
        `uvm_error("SCB", $sformatf(
          "READ resp mismatch addr=0x%0h exp=%s got=%s",
          tr.addr, exp_resp.name(), tr.resp.name()))
        mismatch_cnt++;
      end else if (!data_ok) begin
        `uvm_error("SCB", $sformatf(
          "READ data mismatch addr=0x%0h exp=0x%0h got=0x%0h",
          tr.addr, ref_regs[idx], tr.rdata))
        mismatch_cnt++;
      end else begin
        match_cnt++;
      end
    end
  endfunction

  function void report_phase(uvm_phase phase);
    `uvm_info("SCB", $sformatf(
      "Scoreboard summary: %0d matched, %0d mismatched", match_cnt, mismatch_cnt),
      UVM_LOW)
    if (mismatch_cnt > 0)
      `uvm_error("SCB", "One or more scoreboard mismatches detected — see log above")
  endfunction

endclass : axi4_lite_scoreboard

//=============================================================================
// axi4_lite_coverage.sv
// Functional coverage: register hit map, response types, strobe patterns,
// and cross coverage between access kind / target register / response.
//=============================================================================
class axi4_lite_coverage extends uvm_subscriber #(axi4_lite_txn);
  `uvm_component_utils(axi4_lite_coverage)

  axi4_lite_txn tr;

  covergroup cg_axi;
    option.per_instance = 1;

    cp_kind : coverpoint tr.kind;

    cp_reg_idx : coverpoint tr.addr[ADDR_WIDTH-1:2] {
      bins reg_hit[]  = {[0:NUM_REGS-1]};
      bins oob_low    = default;
    }

    cp_unaligned : coverpoint tr.addr[1:0] {
      bins aligned   = {2'b00};
      bins unaligned = {[1:3]};
    }

    cp_resp : coverpoint tr.resp {
      bins okay   = {RESP_OKAY};
      bins slverr = {RESP_SLVERR};
    }

    cp_wstrb : coverpoint tr.wstrb iff (tr.kind == AXI_WRITE) {
      bins full_word   = {4'b1111};
      bins byte0_only   = {4'b0001};
      bins byte1_only   = {4'b0010};
      bins byte2_only   = {4'b0100};
      bins byte3_only   = {4'b1000};
      bins lower_half   = {4'b0011};
      bins upper_half   = {4'b1100};
      bins other        = default;
    }

    // Every writable register must be hit with both a good write and be
    // exercised by an out-of-range / read-only access at least once.
    cx_reg_x_kind_x_resp : cross cp_reg_idx, cp_kind, cp_resp;

  endgroup

  function new(string name, uvm_component parent);
    super.new(name, parent);
    cg_axi = new();
  endfunction

  function void write(axi4_lite_txn t);
    tr = t;
    cg_axi.sample();
  endfunction

  function void report_phase(uvm_phase phase);
    `uvm_info("COV", $sformatf("Functional coverage: %0.2f%%", cg_axi.get_coverage()),
              UVM_LOW)
  endfunction

endclass : axi4_lite_coverage

//=============================================================================
// axi4_lite_sequences.sv
//=============================================================================

// Base sequence: convenience task wrappers used by directed sequences below.
class axi4_lite_base_seq extends uvm_sequence #(axi4_lite_txn);
  `uvm_object_utils(axi4_lite_base_seq)

  function new(string name = "axi4_lite_base_seq");
    super.new(name);
  endfunction

  task do_write(bit [ADDR_WIDTH-1:0] addr, bit [DATA_WIDTH-1:0] data,
                bit [DATA_WIDTH/8-1:0] strb = '1);
    axi4_lite_txn tr = axi4_lite_txn::type_id::create("wr_txn");
    start_item(tr);
    if (!tr.randomize() with { kind == AXI_WRITE; addr == local::addr;
                               wdata == local::data; wstrb == local::strb; })
      `uvm_fatal(get_type_name(), "Randomization failed for write item")
    finish_item(tr);
  endtask

  task do_read(bit [ADDR_WIDTH-1:0] addr, output bit [DATA_WIDTH-1:0] rdata,
               output axi4_lite_resp_e resp);
    axi4_lite_txn tr = axi4_lite_txn::type_id::create("rd_txn");
    start_item(tr);
    if (!tr.randomize() with { kind == AXI_READ; addr == local::addr; })
      `uvm_fatal(get_type_name(), "Randomization failed for read item")
    finish_item(tr);
    rdata = tr.rdata;
    resp  = tr.resp;
  endtask

endclass : axi4_lite_base_seq


// Directed write-then-read-back sequence over every writable register.
class axi4_lite_wr_rd_seq extends axi4_lite_base_seq;
  `uvm_object_utils(axi4_lite_wr_rd_seq)

  function new(string name = "axi4_lite_wr_rd_seq");
    super.new(name);
  endfunction

  task body();
    bit [DATA_WIDTH-1:0] rdata;
    axi4_lite_resp_e     resp;

    for (int i = 0; i < NUM_REGS; i++) begin
      if (i == WORD_REG || i == VER_REG) continue; // read-only regs
      do_write(i*4, 32'hCAFE_0000 + i, 4'b1111);
      do_read(i*4, rdata, resp);
    end
  endtask
endclass : axi4_lite_wr_rd_seq


// Exercises individual byte strobes on register 0.
class axi4_lite_strobe_seq extends axi4_lite_base_seq;
  `uvm_object_utils(axi4_lite_strobe_seq)

  function new(string name = "axi4_lite_strobe_seq");
    super.new(name);
  endfunction

  task body();
    bit [DATA_WIDTH-1:0] rdata;
    axi4_lite_resp_e     resp;

    do_write(7'h00, 32'h0000_0000, 4'b1111); // baseline clear
    do_write(7'h00, 32'h0000_00AA, 4'b0001); // byte 0 only
    do_read (7'h00, rdata, resp);
    do_write(7'h00, 32'h0000_BB00, 4'b0010); // byte 1 only
    do_read (7'h00, rdata, resp);
    do_write(7'h00, 32'h00CC_0000, 4'b0100); // byte 2 only
    do_read (7'h00, rdata, resp);
    do_write(7'h00, 32'hDD00_0000, 4'b1000); // byte 3 only
    do_read (7'h00, rdata, resp);
    do_write(7'h00, 32'h0000_1234, 4'b0011); // lower half
    do_read (7'h00, rdata, resp);
    do_write(7'h00, 32'h5678_0000, 4'b1100); // upper half
    do_read (7'h00, rdata, resp);
    do_write(7'h00, 32'hA5A5_5A5A, 4'b1111); // full word
    do_read (7'h00, rdata, resp);
  endtask
endclass : axi4_lite_strobe_seq


// Invalid-access sequence: out-of-range address and read-only register write.
class axi4_lite_invalid_access_seq extends axi4_lite_base_seq;
  `uvm_object_utils(axi4_lite_invalid_access_seq)

  function new(string name = "axi4_lite_invalid_access_seq");
    super.new(name);
  endfunction

  task body();
    bit [DATA_WIDTH-1:0] rdata;
    axi4_lite_resp_e     resp;

    do_write(7'h1C, 32'hDEAD_BEEF, 4'b1111); // write to VERSION (read-only) -> SLVERR
    do_read (7'h1C, rdata, resp);            // read VERSION -> OKAY, fixed constant

    do_write(7'h18, 32'hBADD_CAFE, 4'b1111); // write to STATUS (read-only) -> SLVERR
    do_read (7'h18, rdata, resp);            // read STATUS -> OKAY, free-running status

    do_write(7'h01, 32'h1234_5678, 4'b1111); // unaligned address -> SLVERR
    do_read (7'h02, rdata, resp);            // unaligned address -> SLVERR

    do_write(7'h40, 32'hABCD_EF01, 4'b1111); // out-of-range register index -> SLVERR
    do_read (7'h40, rdata, resp);            // out-of-range register index -> SLVERR
  endtask
endclass : axi4_lite_invalid_access_seq


// Fully random sequence for constrained-random regression.
class axi4_lite_random_seq extends axi4_lite_base_seq;
  `uvm_object_utils(axi4_lite_random_seq)

  rand int unsigned num_txns = 50;
  constraint c_num_txns { num_txns inside {[20:100]}; }

  function new(string name = "axi4_lite_random_seq");
    super.new(name);
  endfunction

  task body();
    axi4_lite_txn tr;
    repeat (num_txns) begin
      tr = axi4_lite_txn::type_id::create("rand_txn");
      start_item(tr);
      if (!tr.randomize() with {
            addr[ADDR_WIDTH-1:2] dist { [0:NUM_REGS-1] := 8, [NUM_REGS:2**(ADDR_WIDTH-2)-1] := 2 };
          })
        `uvm_fatal(get_type_name(), "Randomization failed for random item")
      finish_item(tr);
    end
  endtask
endclass : axi4_lite_random_seq

//=============================================================================
// axi4_lite_env.sv
//=============================================================================
class axi4_lite_env extends uvm_env;
  `uvm_component_utils(axi4_lite_env)

  axi4_lite_agent       agent;
  axi4_lite_scoreboard  scoreboard;
  axi4_lite_coverage    coverage;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    agent      = axi4_lite_agent::type_id::create("agent", this);
    scoreboard = axi4_lite_scoreboard::type_id::create("scoreboard", this);
    coverage   = axi4_lite_coverage::type_id::create("coverage", this);
  endfunction

  function void connect_phase(uvm_phase phase);
    super.connect_phase(phase);
    agent.ap.connect(scoreboard.item_export);
    agent.ap.connect(coverage.analysis_export);
  endfunction

endclass : axi4_lite_env

//=============================================================================
// axi4_lite_test.sv
//=============================================================================
class axi4_lite_base_test extends uvm_test;
  `uvm_component_utils(axi4_lite_base_test)

  axi4_lite_env env;
  virtual axi4_lite_if #(ADDR_WIDTH, DATA_WIDTH) vif; // unrestricted handle, used only to wait for reset

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    env = axi4_lite_env::type_id::create("env", this);
    if (!uvm_config_db#(virtual axi4_lite_if #(ADDR_WIDTH, DATA_WIDTH))::get(this, "", "vif", vif))
      `uvm_fatal("TEST", "No virtual interface set for test.vif")
  endfunction

  function void end_of_elaboration_phase(uvm_phase phase);
    super.end_of_elaboration_phase(phase);
    uvm_top.print_topology();
  endfunction

  virtual task pre_reset();
    // Held here so derived tests can inject scenarios during reset if needed.
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this);
    pre_reset();
    wait (vif.ARESETn === 1'b1);
    @(posedge vif.ACLK);
    run_test_body();
    phase.drop_objection(this);
  endtask

  virtual task run_test_body();
    // Overridden by derived tests
  endtask

endclass : axi4_lite_base_test


// Smoke test: directed write/read-back over every writable register, plus
// byte-strobe coverage.
class axi4_lite_smoke_test extends axi4_lite_base_test;
  `uvm_component_utils(axi4_lite_smoke_test)

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  task run_test_body();
    axi4_lite_wr_rd_seq  wr_rd;
    axi4_lite_strobe_seq strobe;

    wr_rd  = axi4_lite_wr_rd_seq::type_id::create("wr_rd");
    strobe = axi4_lite_strobe_seq::type_id::create("strobe");

    wr_rd.start(env.agent.sequencer);
    strobe.start(env.agent.sequencer);
  endtask
endclass : axi4_lite_smoke_test


// Invalid-access test: out-of-range address, and write to a read-only register.
class axi4_lite_invalid_access_test extends axi4_lite_base_test;
  `uvm_component_utils(axi4_lite_invalid_access_test)

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  task run_test_body();
    axi4_lite_invalid_access_seq seq;
    seq = axi4_lite_invalid_access_seq::type_id::create("seq");
    seq.start(env.agent.sequencer);
  endtask
endclass : axi4_lite_invalid_access_test


// Reset test: pulses reset mid-traffic to confirm the DUT recovers cleanly.
class axi4_lite_reset_test extends axi4_lite_base_test;
  `uvm_component_utils(axi4_lite_reset_test)

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  task run_test_body();
    axi4_lite_wr_rd_seq wr_rd;
    wr_rd = axi4_lite_wr_rd_seq::type_id::create("wr_rd");

    fork
      wr_rd.start(env.agent.sequencer);
    join_none

    repeat (3) @(posedge vif.ACLK);
    `uvm_info("RESET_TEST", "Asserting mid-test reset pulse", UVM_LOW)
    vif.sw_reset_n = 1'b0;
    repeat (5) @(posedge vif.ACLK);
    disable fork;
    env.agent.sequencer.stop_sequences();
    vif.sw_reset_n = 1'b1;
    wait (vif.ARESETn === 1'b1);
    @(posedge vif.ACLK);

    wr_rd = axi4_lite_wr_rd_seq::type_id::create("wr_rd_post_reset");
    wr_rd.start(env.agent.sequencer);
  endtask
endclass : axi4_lite_reset_test


// Regression test: constrained-random traffic mixing valid and out-of-range
// accesses, seeded from the command line for repeatability.
class axi4_lite_random_test extends axi4_lite_base_test;
  `uvm_component_utils(axi4_lite_random_test)

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  task run_test_body();
    axi4_lite_random_seq seq;
    seq = axi4_lite_random_seq::type_id::create("seq");
    if (!seq.randomize())
      `uvm_fatal(get_type_name(), "Failed to randomize sequence knobs")
    seq.start(env.agent.sequencer);
  endtask
endclass : axi4_lite_random_test

endpackage : axi4_lite_pkg

//=============================================================================
// axi4_lite_tb_top.sv
// Testbench top module: clock/reset generation, DUT + interface binding,
// UVM config_db wiring, run_test().
//=============================================================================

import uvm_pkg::*;
`include "uvm_macros.svh"
import axi4_lite_pkg::*;

module axi4_lite_tb_top;

  logic ACLK;
  logic init_reset_n;
  wire  ARESETn = init_reset_n & axi_if.sw_reset_n;

  // 100 MHz clock
  initial ACLK = 0;
  always #5 ACLK = ~ACLK;

  // Active-low reset, held for the first 8 cycles
  initial begin
    init_reset_n = 1'b0;
    repeat (8) @(posedge ACLK);
    init_reset_n = 1'b1;
  end

  axi4_lite_if #(
    .ADDR_WIDTH (ADDR_WIDTH),
    .DATA_WIDTH (DATA_WIDTH)
  ) axi_if (
    .ACLK    (ACLK),
    .ARESETn (ARESETn)
  );

  axi4_lite_regbank #(
    .ADDR_WIDTH (ADDR_WIDTH),
    .DATA_WIDTH (DATA_WIDTH),
    .NUM_REGS   (NUM_REGS)
  ) dut (
    .axi (axi_if.SLAVE)
  );

  initial begin
    uvm_config_db#(virtual axi4_lite_if #(ADDR_WIDTH, DATA_WIDTH))::set(null, "*", "vif", axi_if);
    uvm_config_db#(virtual axi4_lite_if #(ADDR_WIDTH, DATA_WIDTH).DRIVER)::set(null, "*", "vif", axi_if);
    uvm_config_db#(virtual axi4_lite_if #(ADDR_WIDTH, DATA_WIDTH).MONITOR)::set(null, "*", "vif", axi_if);
    run_test("axi4_lite_smoke_test");
  end

  // Waveform dump for debug
  initial begin
    $dumpfile("dump.vcd");
    $dumpvars(0, axi4_lite_tb_top);
  end

endmodule : axi4_lite_tb_top

