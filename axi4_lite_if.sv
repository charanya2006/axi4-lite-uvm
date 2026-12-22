//=============================================================================
// axi4_lite_if.sv
// AXI4-Lite interface: signal bundle + clocking blocks + protocol assertions
//=============================================================================
interface axi4_lite_if #(
  parameter int ADDR_WIDTH = 7,
  parameter int DATA_WIDTH = 32
)(
  input logic ACLK,
  input logic ARESETn
);

  // Write address channel
  logic [ADDR_WIDTH-1:0]   AWADDR;
  logic                    AWVALID = 1'b0;
  logic                    AWREADY;

  // Write data channel
  logic [DATA_WIDTH-1:0]   WDATA;
  logic [DATA_WIDTH/8-1:0] WSTRB;
  logic                    WVALID = 1'b0;
  logic                    WREADY;

  // Write response channel
  logic [1:0]              BRESP;
  logic                    BVALID;
  logic                    BREADY = 1'b0;

  // Read address channel
  logic [ADDR_WIDTH-1:0]   ARADDR;
  logic                    ARVALID = 1'b0;
  logic                    ARREADY;

  // Read data channel
  logic [DATA_WIDTH-1:0]   RDATA;
  logic [1:0]              RRESP;
  logic                    RVALID;
  logic                    RREADY = 1'b0;

  // Testbench mid-simulation reset request (active-low)
  logic                    sw_reset_n = 1'b1;

  // AXI response encodings (AXI4-Lite only ever uses OKAY / SLVERR)
  localparam logic [1:0] RESP_OKAY   = 2'b00;
  localparam logic [1:0] RESP_SLVERR = 2'b10;

  //---------------------------------------------------------------------
  // Clocking blocks
  //---------------------------------------------------------------------
  clocking drv_cb @(posedge ACLK);
    default input #1step output #1step;
    output AWADDR, AWVALID, WDATA, WSTRB, WVALID, BREADY;
    output ARADDR, ARVALID, RREADY;
    input  AWREADY, WREADY, BRESP, BVALID;
    input  ARREADY, RDATA, RRESP, RVALID;
  endclocking

  clocking mon_cb @(posedge ACLK);
    default input #1step;
    input AWADDR, AWVALID, AWREADY;
    input WDATA, WSTRB, WVALID, WREADY;
    input BRESP, BVALID, BREADY;
    input ARADDR, ARVALID, ARREADY;
    input RDATA, RRESP, RVALID, RREADY;
  endclocking

  modport DRIVER  (clocking drv_cb, input ACLK, ARESETn);
  modport MONITOR (clocking mon_cb, input ACLK, ARESETn);

  modport SLAVE (
    input  ACLK, ARESETn,
    input  AWADDR, AWVALID, output AWREADY,
    input  WDATA, WSTRB, WVALID, output WREADY,
    output BRESP, BVALID, input BREADY,
    input  ARADDR, ARVALID, output ARREADY,
    output RDATA, RRESP, RVALID, input RREADY
  );

  //---------------------------------------------------------------------
  // Protocol assertions (SVA) — AXI4-Lite handshake stability rules
  //---------------------------------------------------------------------
  // Rule: once VALID is asserted it must stay asserted, and the payload
  // must stay stable, until the corresponding READY handshake completes.
  property p_valid_stable(valid, ready);
    @(posedge ACLK) disable iff (!ARESETn)
      (valid && !ready) |=> valid;
  endproperty

  property p_payload_stable(valid, ready, payload);
    @(posedge ACLK) disable iff (!ARESETn)
      (valid && !ready) |=> $stable(payload);
  endproperty

  a_awvalid_stable : assert property (p_valid_stable(AWVALID, AWREADY))
    else $error("[AXI_ASSERT] AWVALID deasserted before AWREADY handshake");
  a_awaddr_stable  : assert property (p_payload_stable(AWVALID, AWREADY, AWADDR))
    else $error("[AXI_ASSERT] AWADDR changed while AWVALID pending");

  a_wvalid_stable  : assert property (p_valid_stable(WVALID, WREADY))
    else $error("[AXI_ASSERT] WVALID deasserted before WREADY handshake");
  a_wdata_stable   : assert property (p_payload_stable(WVALID, WREADY, {WDATA, WSTRB}))
    else $error("[AXI_ASSERT] WDATA/WSTRB changed while WVALID pending");

  a_bvalid_stable  : assert property (p_valid_stable(BVALID, BREADY))
    else $error("[AXI_ASSERT] BVALID deasserted before BREADY handshake");
  a_bresp_stable   : assert property (p_payload_stable(BVALID, BREADY, BRESP))
    else $error("[AXI_ASSERT] BRESP changed while BVALID pending");

  a_arvalid_stable : assert property (p_valid_stable(ARVALID, ARREADY))
    else $error("[AXI_ASSERT] ARVALID deasserted before ARREADY handshake");
  a_araddr_stable  : assert property (p_payload_stable(ARVALID, ARREADY, ARADDR))
    else $error("[AXI_ASSERT] ARADDR changed while ARVALID pending");

  a_rvalid_stable  : assert property (p_valid_stable(RVALID, RREADY))
    else $error("[AXI_ASSERT] RVALID deasserted before RREADY handshake");
  a_rdata_stable   : assert property (p_payload_stable(RVALID, RREADY, {RDATA, RRESP}))
    else $error("[AXI_ASSERT] RDATA/RRESP changed while RVALID pending");

  // Rule: response encodings must be legal for AXI4-Lite (no EXOKAY)
  a_bresp_legal : assert property (
    @(posedge ACLK) disable iff (!ARESETn) BVALID |-> (BRESP == RESP_OKAY || BRESP == RESP_SLVERR)
  ) else $error("[AXI_ASSERT] Illegal BRESP for AXI4-Lite");

  a_rresp_legal : assert property (
    @(posedge ACLK) disable iff (!ARESETn) RVALID |-> (RRESP == RESP_OKAY || RRESP == RESP_SLVERR)
  ) else $error("[AXI_ASSERT] Illegal RRESP for AXI4-Lite");

  // Rule: no unknown values on control signals once out of reset
  a_no_x_awvalid : assert property (@(posedge ACLK) disable iff (!ARESETn) !$isunknown(AWVALID));
  a_no_x_wvalid  : assert property (@(posedge ACLK) disable iff (!ARESETn) !$isunknown(WVALID));
  a_no_x_arvalid : assert property (@(posedge ACLK) disable iff (!ARESETn) !$isunknown(ARVALID));

  // Rule: reset must deassert all VALID outputs from both master and slave sides
  a_reset_clears_valids : assert property (
    @(posedge ACLK) !ARESETn |-> (!AWVALID && !WVALID && !ARVALID && !BVALID && !RVALID)
  ) else $error("[AXI_ASSERT] VALID asserted during reset");

endinterface : axi4_lite_if
