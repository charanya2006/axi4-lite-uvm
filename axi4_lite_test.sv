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
