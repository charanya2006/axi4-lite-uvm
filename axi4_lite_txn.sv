//=============================================================================
// axi4_lite_txn.sv — AXI4-Lite sequence item
//=============================================================================
typedef enum { AXI_READ, AXI_WRITE } axi4_lite_kind_e;
typedef enum bit [1:0] { RESP_OKAY = 2'b00, RESP_SLVERR = 2'b10 } axi4_lite_resp_e;

class axi4_lite_txn extends uvm_sequence_item;

  rand axi4_lite_kind_e     kind;
  rand bit [ADDR_WIDTH-1:0] addr;
  rand bit [DATA_WIDTH-1:0] wdata;
  rand bit [DATA_WIDTH/8-1:0] wstrb;

  // Populated by the monitor / driver after the transaction completes
  bit [DATA_WIDTH-1:0] rdata;
  axi4_lite_resp_e     resp;

  `uvm_object_utils_begin(axi4_lite_txn)
    `uvm_field_enum(axi4_lite_kind_e, kind, UVM_ALL_ON)
    `uvm_field_int(addr,  UVM_ALL_ON)
    `uvm_field_int(wdata, UVM_ALL_ON)
    `uvm_field_int(wstrb, UVM_ALL_ON)
    `uvm_field_int(rdata, UVM_ALL_ON)
    `uvm_field_enum(axi4_lite_resp_e, resp, UVM_ALL_ON)
  `uvm_object_utils_end

  function new(string name = "axi4_lite_txn");
    super.new(name);
  endfunction

  // Constrain addr to word alignment and full strobe by default; sequences
  // that specifically want unaligned/partial-strobe behavior override this via inline constraints.
  constraint c_word_aligned { soft addr[1:0] == 2'b00; }
  constraint c_full_strobe  { soft wstrb == '1; }

  function string convert2str();
    if (kind == AXI_WRITE)
      return $sformatf("WRITE addr=0x%0h wdata=0x%0h wstrb=%0b resp=%s",
                        addr, wdata, wstrb, resp.name());
    else
      return $sformatf("READ  addr=0x%0h rdata=0x%0h resp=%s",
                        addr, rdata, resp.name());
  endfunction

endclass : axi4_lite_txn
