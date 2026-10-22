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
