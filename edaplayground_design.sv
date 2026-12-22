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

//=============================================================================
// axi4_lite_regbank.sv
// AXI4-Lite slave register bank
//
// 8 x 32-bit word-addressable registers at byte offsets 0x00 .. 0x1C
//   REG0..REG5 (0x00-0x14) : read/write, byte-strobe accurate
//   REG6 STATUS (0x18)     : read-only, hardware status field
//   REG7 VERSION (0x1C)    : read-only, fixed constant
// Any address outside 0x00-0x1C returns SLVERR on both read and write,
// and writes to STATUS/VERSION return SLVERR without modifying storage.
//=============================================================================
module axi4_lite_regbank #(
  parameter int ADDR_WIDTH = 7,
  parameter int DATA_WIDTH = 32,
  parameter int NUM_REGS   = 8
)(
  axi4_lite_if.SLAVE axi
);

  localparam int STROBE_W = DATA_WIDTH/8;
  localparam int WORD_REG = 6;   // index of STATUS register
  localparam int VER_REG  = 7;   // index of VERSION register
  localparam logic [DATA_WIDTH-1:0] VERSION_CONST = 32'h0000_0100;

  logic [DATA_WIDTH-1:0] regs [NUM_REGS];
  logic [DATA_WIDTH-1:0] status_hw; // free-running "hardware" status field

  //---------------------------------------------------------------------
  // Toy hardware status generator, just so STATUS is a real read-only
  // field driven by logic rather than a static constant.
  //---------------------------------------------------------------------
  always_ff @(posedge axi.ACLK or negedge axi.ARESETn) begin
    if (!axi.ARESETn) status_hw <= '0;
    else              status_hw <= status_hw + 1'b1;
  end

  //---------------------------------------------------------------------
  // Write channel: independent AW / W handshakes, merged into one write
  //---------------------------------------------------------------------
  logic aw_hs_done, w_hs_done;
  logic [ADDR_WIDTH-1:0]   aw_addr_latched;
  logic [DATA_WIDTH-1:0]   w_data_latched;
  logic [STROBE_W-1:0]     w_strb_latched;

  wire aw_fire = axi.AWVALID && axi.AWREADY;
  wire w_fire  = axi.WVALID  && axi.WREADY;
  wire do_write = (aw_hs_done || aw_fire) && (w_hs_done || w_fire) && !axi.BVALID;

  wire [ADDR_WIDTH-1:0] effective_waddr = aw_hs_done ? aw_addr_latched : axi.AWADDR;
  wire [DATA_WIDTH-1:0] effective_wdata = w_hs_done  ? w_data_latched  : axi.WDATA;
  wire [STROBE_W-1:0]   effective_wstrb = w_hs_done  ? w_strb_latched  : axi.WSTRB;

  int unsigned waddr_idx;
  logic        waddr_valid;

  always_comb begin
    waddr_idx   = effective_waddr[ADDR_WIDTH-1:2];
    waddr_valid = (effective_waddr[1:0] == 2'b00) &&
                  (waddr_idx < NUM_REGS) &&
                  (waddr_idx != WORD_REG) && (waddr_idx != VER_REG);
  end

  always_ff @(posedge axi.ACLK or negedge axi.ARESETn) begin
    if (!axi.ARESETn) begin
      axi.AWREADY   <= 1'b0;
      axi.WREADY    <= 1'b0;
      axi.BVALID    <= 1'b0;
      axi.BRESP     <= 2'b00;
      aw_hs_done    <= 1'b0;
      w_hs_done     <= 1'b0;
      aw_addr_latched <= '0;
      w_data_latched  <= '0;
      w_strb_latched  <= '0;
      for (int i = 0; i < NUM_REGS; i++) regs[i] <= '0;
    end else begin
      // Accept a new address as long as no write is currently pending response
      axi.AWREADY <= !aw_hs_done && !axi.BVALID;
      axi.WREADY  <= !w_hs_done  && !axi.BVALID;

      if (aw_fire) begin
        aw_addr_latched <= axi.AWADDR;
        aw_hs_done      <= 1'b1;
      end
      if (w_fire) begin
        w_data_latched <= axi.WDATA;
        w_strb_latched <= axi.WSTRB;
        w_hs_done      <= 1'b1;
      end

      if (do_write) begin
        if (waddr_valid) begin
          for (int b = 0; b < STROBE_W; b++)
            if (effective_wstrb[b])
              regs[waddr_idx][8*b +: 8] <= effective_wdata[8*b +: 8];
          axi.BRESP <= 2'b00; // OKAY
        end else begin
          axi.BRESP <= 2'b10; // SLVERR — out of range or read-only target
        end
        axi.BVALID <= 1'b1;
        aw_hs_done <= 1'b0;
        w_hs_done  <= 1'b0;
      end

      if (axi.BVALID && axi.BREADY)
        axi.BVALID <= 1'b0;
    end
  end

  //---------------------------------------------------------------------
  // Read channel
  //---------------------------------------------------------------------
  logic [ADDR_WIDTH-1:0] ar_addr_latched;
  int unsigned raddr_idx;
  logic        raddr_valid;

  always_comb begin
    raddr_idx   = axi.ARADDR[ADDR_WIDTH-1:2];
    raddr_valid = (axi.ARADDR[1:0] == 2'b00) && (raddr_idx < NUM_REGS);
  end

  wire ar_fire = axi.ARVALID && axi.ARREADY;

  always_ff @(posedge axi.ACLK or negedge axi.ARESETn) begin
    if (!axi.ARESETn) begin
      axi.ARREADY     <= 1'b0;
      axi.RVALID      <= 1'b0;
      axi.RDATA       <= '0;
      axi.RRESP       <= 2'b00;
      ar_addr_latched <= '0;
    end else begin
      axi.ARREADY <= !axi.RVALID;

      if (ar_fire) begin
        ar_addr_latched <= axi.ARADDR;
        axi.RVALID      <= 1'b1;
        if (raddr_valid) begin
          axi.RRESP <= 2'b00; // OKAY
          unique case (raddr_idx)
            WORD_REG : axi.RDATA <= status_hw;
            VER_REG  : axi.RDATA <= VERSION_CONST;
            default  : axi.RDATA <= regs[raddr_idx];
          endcase
        end else begin
          axi.RRESP <= 2'b10; // SLVERR
          axi.RDATA <= '0;
        end
      end

      if (axi.RVALID && axi.RREADY)
        axi.RVALID <= 1'b0;
    end
  end

endmodule : axi4_lite_regbank

