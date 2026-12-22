//=============================================================================
// axi4_lite_tb_top.sv
// Testbench top module: clock/reset generation, DUT + interface binding,
// UVM config_db wiring, run_test().
//=============================================================================
`timescale 1ns/1ps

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
