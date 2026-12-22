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
