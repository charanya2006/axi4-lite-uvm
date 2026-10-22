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
  parameter int ADDR_WIDTH = 5,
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
