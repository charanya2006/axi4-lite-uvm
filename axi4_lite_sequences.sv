//=============================================================================
// axi4_lite_sequences.sv
//=============================================================================

// Base sequence: convenience task wrappers used by directed sequences below.
class axi4_lite_base_seq extends uvm_sequence #(axi4_lite_txn);
  `uvm_object_utils(axi4_lite_base_seq)

  function new(string name = "axi4_lite_base_seq");
    super.new(name);
  endfunction

  task do_write(bit [ADDR_WIDTH-1:0] addr, bit [DATA_WIDTH-1:0] data,
                bit [DATA_WIDTH/8-1:0] strb = '1);
    axi4_lite_txn tr = axi4_lite_txn::type_id::create("wr_txn");
    start_item(tr);
    if (!tr.randomize() with { kind == AXI_WRITE; addr == local::addr;
                               wdata == local::data; wstrb == local::strb; })
      `uvm_fatal(get_type_name(), "Randomization failed for write item")
    finish_item(tr);
  endtask

  task do_read(bit [ADDR_WIDTH-1:0] addr, output bit [DATA_WIDTH-1:0] rdata,
               output axi4_lite_resp_e resp);
    axi4_lite_txn tr = axi4_lite_txn::type_id::create("rd_txn");
    start_item(tr);
    if (!tr.randomize() with { kind == AXI_READ; addr == local::addr; })
      `uvm_fatal(get_type_name(), "Randomization failed for read item")
    finish_item(tr);
    rdata = tr.rdata;
    resp  = tr.resp;
  endtask

endclass : axi4_lite_base_seq


// Directed write-then-read-back sequence over every writable register.
class axi4_lite_wr_rd_seq extends axi4_lite_base_seq;
  `uvm_object_utils(axi4_lite_wr_rd_seq)

  function new(string name = "axi4_lite_wr_rd_seq");
    super.new(name);
  endfunction

  task body();
    bit [DATA_WIDTH-1:0] rdata;
    axi4_lite_resp_e     resp;

    for (int i = 0; i < NUM_REGS; i++) begin
      if (i == WORD_REG || i == VER_REG) continue; // read-only regs
      do_write(i*4, 32'hCAFE_0000 + i, 4'b1111);
      do_read(i*4, rdata, resp);
    end
  endtask
endclass : axi4_lite_wr_rd_seq


// Exercises individual byte strobes on register 0.
class axi4_lite_strobe_seq extends axi4_lite_base_seq;
  `uvm_object_utils(axi4_lite_strobe_seq)

  function new(string name = "axi4_lite_strobe_seq");
    super.new(name);
  endfunction

  task body();
    bit [DATA_WIDTH-1:0] rdata;
    axi4_lite_resp_e     resp;

    do_write(7'h00, 32'h0000_0000, 4'b1111); // baseline clear
    do_write(7'h00, 32'h0000_00AA, 4'b0001); // byte 0 only
    do_read (7'h00, rdata, resp);
    do_write(7'h00, 32'h0000_BB00, 4'b0010); // byte 1 only
    do_read (7'h00, rdata, resp);
    do_write(7'h00, 32'h00CC_0000, 4'b0100); // byte 2 only
    do_read (7'h00, rdata, resp);
    do_write(7'h00, 32'hDD00_0000, 4'b1000); // byte 3 only
    do_read (7'h00, rdata, resp);
    do_write(7'h00, 32'h0000_1234, 4'b0011); // lower half
    do_read (7'h00, rdata, resp);
    do_write(7'h00, 32'h5678_0000, 4'b1100); // upper half
    do_read (7'h00, rdata, resp);
    do_write(7'h00, 32'hA5A5_5A5A, 4'b1111); // full word
    do_read (7'h00, rdata, resp);
  endtask
endclass : axi4_lite_strobe_seq


// Invalid-access sequence: out-of-range address and read-only register write.
class axi4_lite_invalid_access_seq extends axi4_lite_base_seq;
  `uvm_object_utils(axi4_lite_invalid_access_seq)

  function new(string name = "axi4_lite_invalid_access_seq");
    super.new(name);
  endfunction

  task body();
    bit [DATA_WIDTH-1:0] rdata;
    axi4_lite_resp_e     resp;

    do_write(7'h1C, 32'hDEAD_BEEF, 4'b1111); // write to VERSION (read-only) -> SLVERR
    do_read (7'h1C, rdata, resp);            // read VERSION -> OKAY, fixed constant

    do_write(7'h18, 32'hBADD_CAFE, 4'b1111); // write to STATUS (read-only) -> SLVERR
    do_read (7'h18, rdata, resp);            // read STATUS -> OKAY, free-running status

    do_write(7'h01, 32'h1234_5678, 4'b1111); // unaligned address -> SLVERR
    do_read (7'h02, rdata, resp);            // unaligned address -> SLVERR

    do_write(7'h40, 32'hABCD_EF01, 4'b1111); // out-of-range register index -> SLVERR
    do_read (7'h40, rdata, resp);            // out-of-range register index -> SLVERR
  endtask
endclass : axi4_lite_invalid_access_seq


// Fully random sequence for constrained-random regression.
class axi4_lite_random_seq extends axi4_lite_base_seq;
  `uvm_object_utils(axi4_lite_random_seq)

  rand int unsigned num_txns = 50;
  constraint c_num_txns { num_txns inside {[20:100]}; }

  function new(string name = "axi4_lite_random_seq");
    super.new(name);
  endfunction

  task body();
    axi4_lite_txn tr;
    repeat (num_txns) begin
      tr = axi4_lite_txn::type_id::create("rand_txn");
      start_item(tr);
      if (!tr.randomize() with {
            addr[ADDR_WIDTH-1:2] dist { [0:NUM_REGS-1] := 8, [NUM_REGS:2**(ADDR_WIDTH-2)-1] := 2 };
          })
        `uvm_fatal(get_type_name(), "Randomization failed for random item")
      finish_item(tr);
    end
  endtask
endclass : axi4_lite_random_seq
