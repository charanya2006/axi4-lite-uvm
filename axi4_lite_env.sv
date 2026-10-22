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
