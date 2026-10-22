//=============================================================================
// axi4_lite_pkg.sv
// Top-level UVM package for the AXI4-Lite register-bank verification env.
//=============================================================================
package axi4_lite_pkg;

  import uvm_pkg::*;
  `include "uvm_macros.svh"

  // Shared bus/DUT parameters — must match the RTL instantiation in tb_top.
  parameter int ADDR_WIDTH     = 7; // 128-byte address space; only 0x00-0x1C is populated
  parameter int DATA_WIDTH     = 32;
  parameter int NUM_REGS       = 8;
  parameter int WORD_REG       = 6;  // STATUS register index
  parameter int VER_REG        = 7;  // VERSION register index
  parameter bit [DATA_WIDTH-1:0] VERSION_CONST = 32'h0000_0100;

  `include "axi4_lite_txn.sv"
  `include "axi4_lite_sequencer.sv"
  `include "axi4_lite_driver.sv"
  `include "axi4_lite_monitor.sv"
  `include "axi4_lite_agent.sv"
  `include "axi4_lite_scoreboard.sv"
  `include "axi4_lite_coverage.sv"
  `include "axi4_lite_sequences.sv"
  `include "axi4_lite_env.sv"
  `include "axi4_lite_test.sv"

endpackage : axi4_lite_pkg
