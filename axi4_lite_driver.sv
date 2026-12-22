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
