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
