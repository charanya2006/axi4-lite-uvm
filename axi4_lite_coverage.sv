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
      bins oob_low     = {default};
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
