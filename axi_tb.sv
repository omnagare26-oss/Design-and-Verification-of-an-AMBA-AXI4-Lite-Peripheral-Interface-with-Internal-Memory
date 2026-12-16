`timescale 1ns/1ps

//----------------------------------------------------------------------
// axi_if : AXI4-Lite interface between the AXI master (UVM driver) and the DUT
//----------------------------------------------------------------------
interface axi_if #(
  parameter DATA_WIDTH = 32,
  parameter ADDR_WIDTH = 8
)(
  input logic ACLK,
  input logic ARESETn
);

  // Write address channel
  logic [ADDR_WIDTH-1:0]   AWADDR;
  logic [2:0]              AWPROT;
  logic                    AWVALID;
  logic                    AWREADY;

  // Write data channel
  logic [DATA_WIDTH-1:0]   WDATA;
  logic [DATA_WIDTH/8-1:0] WSTRB;
  logic                    WVALID;
  logic                    WREADY;

  // Write response channel
  logic [1:0]              BRESP;
  logic                    BVALID;
  logic                    BREADY;

  // Read address channel
  logic [ADDR_WIDTH-1:0]   ARADDR;
  logic [2:0]              ARPROT;
  logic                    ARVALID;
  logic                    ARREADY;

  // Read data channel
  logic [DATA_WIDTH-1:0]   RDATA;
  logic [1:0]              RRESP;
  logic                    RVALID;
  logic                    RREADY;

  // Driver (AXI master) clocking block
  clocking drv_cb @(posedge ACLK);
    default input #1step output #1;
    input  ARESETn;
    output AWADDR, AWPROT, AWVALID;
    output WDATA, WSTRB, WVALID;
    output BREADY;
    output ARADDR, ARPROT, ARVALID;
    output RREADY;
    input  AWREADY, WREADY, BRESP, BVALID, ARREADY, RDATA, RRESP, RVALID;
  endclocking

  // Monitor clocking block (all inputs)

  clocking mon_cb @(posedge ACLK);
    default input #1step;
    input ARESETn;
    input AWADDR, AWPROT, AWVALID, AWREADY;
    input WDATA, WSTRB, WVALID, WREADY;
    input BRESP, BVALID, BREADY;
    input ARADDR, ARPROT, ARVALID, ARREADY;
    input RDATA, RRESP, RVALID, RREADY;
  endclocking

endinterface


//----------------------------------------------------------------------
// axi_sva : SystemVerilog Assertions for the AXI4-Lite slave
//   WR_LAT_MAX / RD_LAT_MAX : latency limits (adjust to your DUT)
//   Every assertion failure is reported and increments sva_fail_cnt.
//----------------------------------------------------------------------


module axi_sva #(
  parameter DATA_WIDTH   = 32,
  parameter ADDR_WIDTH   = 8,
  parameter WR_LAT_MAX   = 3,
  parameter RD_LAT_MAX   = 4,
  parameter SERIAL_READS = 1
)(
  input logic                    ACLK,
  input logic                    ARESETn,
  input logic [ADDR_WIDTH-1:0]   AWADDR,
  input logic [2:0]              AWPROT,
  input logic                    AWVALID,
  input logic                    AWREADY,
  input logic [DATA_WIDTH-1:0]   WDATA,
  input logic [DATA_WIDTH/8-1:0] WSTRB,
  input logic                    WVALID,
  input logic                    WREADY,
  input logic [1:0]              BRESP,
  input logic                    BVALID,
  input logic                    BREADY,
  input logic [ADDR_WIDTH-1:0]   ARADDR,
  input logic [2:0]              ARPROT,
  input logic                    ARVALID,
  input logic                    ARREADY,
  input logic [DATA_WIDTH-1:0]   RDATA,
  input logic [1:0]              RRESP,
  input logic                    RVALID,
  input logic                    RREADY
);

  // Assertion failure counter (used in the final summary)
  integer sva_fail_cnt = 0;

  // Handshake counters for the five channels (synchronous reset)

  integer aw_cnt = 0, w_cnt = 0, b_cnt = 0, ar_cnt = 0, r_cnt = 0;

  always @(posedge ACLK) begin
    if (!ARESETn) begin
      aw_cnt <= 0; w_cnt <= 0; b_cnt <= 0; ar_cnt <= 0; r_cnt <= 0;
    end else begin
      if (AWVALID && AWREADY) aw_cnt <= aw_cnt + 1;
      if (WVALID  && WREADY ) w_cnt  <= w_cnt  + 1;
      if (BVALID  && BREADY ) b_cnt  <= b_cnt  + 1;
      if (ARVALID && ARREADY) ar_cnt <= ar_cnt + 1;
      if (RVALID  && RREADY ) r_cnt  <= r_cnt  + 1;
    end
  end

  // A1 : reset behaviour
  // Checked from the 2nd reset cycle on: a synchronous-reset DUT is still X in the first one
  A1_reset_valids_low : assert property (
    @(posedge ACLK) (!ARESETn && ($past(ARESETn) === 1'b0)) |-> (!BVALID && !RVALID)
  ) else begin
    sva_fail_cnt++;
    $error("A1: BVALID/RVALID not low during reset");
  end

  // A2..A6 : VALID must stay high, and the payload stable, until READY
  A2_awvalid_stable : assert property (
    @(posedge ACLK) disable iff (!ARESETn)
    (AWVALID && !AWREADY) |=> (AWVALID && $stable(AWADDR) && $stable(AWPROT))
  ) else begin
    sva_fail_cnt++;
    $error("A2: AWVALID dropped or AWADDR/AWPROT changed before AWREADY");
  end

  A3_wvalid_stable : assert property (
    @(posedge ACLK) disable iff (!ARESETn)
    (WVALID && !WREADY) |=> (WVALID && $stable(WDATA) && $stable(WSTRB))
  ) else begin
    sva_fail_cnt++;
    $error("A3: WVALID dropped or WDATA/WSTRB changed before WREADY");
  end

  A4_arvalid_stable : assert property (
    @(posedge ACLK) disable iff (!ARESETn)
    (ARVALID && !ARREADY) |=> (ARVALID && $stable(ARADDR) && $stable(ARPROT))
  ) else begin
    sva_fail_cnt++;
    $error("A4: ARVALID dropped or ARADDR/ARPROT changed before ARREADY");
  end

  A5_bvalid_stable : assert property (
    @(posedge ACLK) disable iff (!ARESETn)
    (BVALID && !BREADY) |=> (BVALID && $stable(BRESP))
  ) else begin
    sva_fail_cnt++;
    $error("A5: BVALID dropped or BRESP changed before BREADY");
  end

  A6_rvalid_stable : assert property (
    @(posedge ACLK) disable iff (!ARESETn)
    (RVALID && !RREADY) |=> (RVALID && $stable(RDATA) && $stable(RRESP))
  ) else begin
    sva_fail_cnt++;
    $error("A6: RVALID dropped or RDATA/RRESP changed before RREADY");
  end

  // A7, A8 : a response may only follow a completed request
  A7_bvalid_after_aw_w : assert property (
    @(posedge ACLK) disable iff (!ARESETn)
    BVALID |-> (aw_cnt > b_cnt) && (w_cnt > b_cnt)
  ) else begin
    sva_fail_cnt++;
    $error("A7: BVALID without a completed AW and W handshake");
  end

  A8_rvalid_after_ar : assert property (
    @(posedge ACLK) disable iff (!ARESETn)
    RVALID |-> (ar_cnt > r_cnt)
  ) else begin
    sva_fail_cnt++;
    $error("A8: RVALID without a completed AR handshake");
  end

  // A9, A10 : response code must be OKAY
  A9_bresp_okay : assert property (
    @(posedge ACLK) disable iff (!ARESETn)
    BVALID |-> (BRESP == 2'b00)
  ) else begin
    sva_fail_cnt++;
    $error("A9: BRESP is not OKAY");
  end

  A10_rresp_okay : assert property (
    @(posedge ACLK) disable iff (!ARESETn)
    RVALID |-> (RRESP == 2'b00)
  ) else begin
    sva_fail_cnt++;
    $error("A10: RRESP is not OKAY");
  end

  // A11 : no X/Z on slave outputs
  A11_no_x : assert property (
    @(posedge ACLK) disable iff (!ARESETn)
    !$isunknown({AWREADY, WREADY, BVALID, ARREADY, RVALID})
  ) else begin
    sva_fail_cnt++;
    $error("A11: X/Z on slave control outputs");
  end

  A11b_no_x_payload : assert property (
    @(posedge ACLK) disable iff (!ARESETn)
    (BVALID |-> !$isunknown(BRESP)) and (RVALID |-> !$isunknown({RDATA, RRESP}))
  ) else begin
    sva_fail_cnt++;
    $error("A11b: X/Z on BRESP/RDATA/RRESP while valid");
  end

  // A12 : read latency is bounded

  A12_read_latency : assert property (
    @(posedge ACLK) disable iff (!ARESETn)
    (ARVALID && ARREADY) |-> ##[0:RD_LAT_MAX] RVALID
  ) else begin
    sva_fail_cnt++;
    $error("A12: RVALID did not follow AR handshake in time");
  end

  // A13 : write latency is bounded
  A13_write_latency : assert property (
    @(posedge ACLK) disable iff (!ARESETn)
    ((aw_cnt > b_cnt) && (w_cnt > b_cnt)) |-> ##[0:WR_LAT_MAX] BVALID
  ) else begin
    sva_fail_cnt++;
    $error("A13: BVALID did not follow AW+W handshakes in time");
  end


  // A14 : design choice (not an AXI rule) - no new AR while a read response is pending

  generate
    if (SERIAL_READS) begin : g_a14
      A14_no_ar_while_r_pending : assert property (
        @(posedge ACLK) disable iff (!ARESETn)
        RVALID |-> !ARREADY
      ) else begin
        sva_fail_cnt++;
        $error("A14: ARREADY high while a read response is pending");
      end
    end
  endgenerate


  // Cover properties: handshakes and stalls on every channel

  C1_aw_handshake : cover property (@(posedge ACLK) disable iff (!ARESETn) AWVALID && AWREADY);
  C2_w_handshake  : cover property (@(posedge ACLK) disable iff (!ARESETn) WVALID  && WREADY);
  C3_b_handshake  : cover property (@(posedge ACLK) disable iff (!ARESETn) BVALID  && BREADY);
  C4_ar_handshake : cover property (@(posedge ACLK) disable iff (!ARESETn) ARVALID && ARREADY);
  C5_r_handshake  : cover property (@(posedge ACLK) disable iff (!ARESETn) RVALID  && RREADY);
  C6_b_stall      : cover property (@(posedge ACLK) disable iff (!ARESETn) BVALID  && !BREADY);
  C7_r_stall      : cover property (@(posedge ACLK) disable iff (!ARESETn) RVALID  && !RREADY);
  C8_aw_stall     : cover property (@(posedge ACLK) disable iff (!ARESETn) AWVALID && !AWREADY);
  C9_w_stall      : cover property (@(posedge ACLK) disable iff (!ARESETn) WVALID  && !WREADY);
  C10_ar_stall    : cover property (@(posedge ACLK) disable iff (!ARESETn) ARVALID && !ARREADY);


  // Final assertion summary

  final begin
    if (sva_fail_cnt == 0)
      $display("[SVA] Status: PASS - all assertions held.");
    else
      $display("[SVA] Status: FAIL - %0d assertion failure(s).", sva_fail_cnt);
  end

endmodule


//----------------------------------------------------------------------
// UVM package: item, sequences, driver, monitor, agent, scoreboard,
//              coverage, env, tests
//----------------------------------------------------------------------

package axi_pkg;
  import uvm_pkg::*;
  `include "uvm_macros.svh"

  localparam int AXI_ADDR_W = 8;     // byte address, 256 bytes of memory
  localparam int AXI_DATA_W = 32;    // 32-bit word

//----------------------------------------------------------------------
// axi_item : AXI4-Lite transaction (one read or one write)
//----------------------------------------------------------------------

class axi_item extends uvm_sequence_item;

  rand bit                    write;     // 1 = write, 0 = read
  rand bit [AXI_ADDR_W-1:0]   addr;
  rand bit [AXI_DATA_W-1:0]   data;      // write data, or read data returned
  rand bit [AXI_DATA_W/8-1:0] strb;      // write strobes (valid byte lanes)
  rand bit [2:0]              prot;      // AWPROT / ARPROT (ignored by the slave)

  // Idle cycles before each handshake (the driver uses these to create stalls)

  rand int unsigned aw_delay;
  rand int unsigned w_delay;
  rand int unsigned b_delay;
  rand int unsigned ar_delay;
  rand int unsigned r_delay;

  bit [1:0]         resp;                // BRESP or RRESP (filled by driver / monitor)

  // Word aligned address (AXI4-Lite 32-bit access)

  constraint c_align { addr[1:0] == 2'b00; }

  // 55% no delay (0-1), 35% medium (2-6), 10% long (7-12)

  constraint c_delay {
    aw_delay dist { [0:1] :/ 55, [2:6] :/ 35, [7:12] :/ 10 };
    w_delay  dist { [0:1] :/ 55, [2:6] :/ 35, [7:12] :/ 10 };
    b_delay  dist { [0:1] :/ 55, [2:6] :/ 35, [7:12] :/ 10 };
    ar_delay dist { [0:1] :/ 55, [2:6] :/ 35, [7:12] :/ 10 };
    r_delay  dist { [0:1] :/ 55, [2:6] :/ 35, [7:12] :/ 10 };
  }

  `uvm_object_utils(axi_item)

  function new(string name = "axi_item");
    super.new(name);
  endfunction

  function string convert2string();
    return $sformatf("%s addr=0x%02h data=0x%08h strb=%04b resp=%0d",
                     write ? "WRITE" : "READ ", addr, data, strb, resp);
  endfunction

endclass


//======================================================================
// Sequences
//======================================================================

// Base sequence: helper tasks for write, read, delay-controlled write/read, random

class axi_base_seq extends uvm_sequence #(axi_item);
  `uvm_object_utils(axi_base_seq)

  function new(string name = "axi_base_seq");
    super.new(name);
  endfunction

  // One write with the given fields

  task do_write(bit [7:0] a, bit [31:0] d, bit [3:0] s);
    axi_item t;
    t = axi_item::type_id::create("t");
    start_item(t);
    if (!t.randomize() with { write == 1; addr == local::a; data == local::d; strb == local::s; })
      `uvm_error("SEQ", "randomize failed (write)")
    finish_item(t);
  endtask

  // One write with fixed channel delays (used for stall / pipelining tests)

  task do_write_dly(bit [7:0] a, bit [31:0] d, bit [3:0] s,
                    int unsigned awd, int unsigned wd, int unsigned bd);
    axi_item t;
    t = axi_item::type_id::create("t");
    start_item(t);
    if (!t.randomize() with { write == 1; addr == local::a; data == local::d; strb == local::s;
                              aw_delay == local::awd; w_delay == local::wd; b_delay == local::bd; })
      `uvm_error("SEQ", "randomize failed (write_dly)")
    finish_item(t);
  endtask

  // One read of the given address

  task do_read(bit [7:0] a);
    axi_item t;
    t = axi_item::type_id::create("t");
    start_item(t);
    if (!t.randomize() with { write == 0; addr == local::a; })
      `uvm_error("SEQ", "randomize failed (read)")
    finish_item(t);
  endtask

  // One read with fixed channel delays

  task do_read_dly(bit [7:0] a, int unsigned ard, int unsigned rd);
    axi_item t;
    t = axi_item::type_id::create("t");
    start_item(t);
    if (!t.randomize() with { write == 0; addr == local::a;
                              ar_delay == local::ard; r_delay == local::rd; })
      `uvm_error("SEQ", "randomize failed (read_dly)")
    finish_item(t);
  endtask

  // One fully random transaction (50% read, 50% write)

  task do_random();
    axi_item t;
    t = axi_item::type_id::create("t");
    start_item(t);
    if (!t.randomize() with { write dist { 1 := 50, 0 := 50 }; })
      `uvm_error("SEQ", "randomize failed (random)")
    finish_item(t);
  endtask
endclass


// Directed: fixed addresses and data - boundary, pattern, byte-strobe, overwrite

class axi_directed_seq extends axi_base_seq;
  `uvm_object_utils(axi_directed_seq)

  function new(string name = "axi_directed_seq");
    super.new(name);
  endfunction

  task body();
    `uvm_info("SEQ", "Directed sequence started", UVM_LOW)

    // First and last word

    do_write(8'h00, 32'hDEADBEEF, 4'hF);
    do_read (8'h00);
    do_write(8'hFC, 32'hCAFEF00D, 4'hF);
    do_read (8'hFC);

    // All-zeros / all-ones / alternating patterns

    do_write(8'h10, 32'h00000000, 4'hF);  do_read(8'h10);
    do_write(8'h14, 32'hFFFFFFFF, 4'hF);  do_read(8'h14);
    do_write(8'h18, 32'hAAAAAAAA, 4'hF);  do_read(8'h18);
    do_write(8'h1C, 32'h55555555, 4'hF);  do_read(8'h1C);

    // Byte-strobe tests on one word (only the strobed bytes may change)

    do_write(8'h20, 32'h00000000, 4'hF);
    do_write(8'h20, 32'h11223344, 4'b0001); do_read(8'h20);
    do_write(8'h20, 32'h55667788, 4'b0010); do_read(8'h20);
    do_write(8'h20, 32'h99AABBCC, 4'b0100); do_read(8'h20);
    do_write(8'h20, 32'hDDEEFF00, 4'b1000); do_read(8'h20);
    do_write(8'h20, 32'h12345678, 4'b0000); do_read(8'h20);   // no byte written, data unchanged
    do_write(8'h20, 32'hA1B2C3D4, 4'b0110); do_read(8'h20);

    // Read of a never-written location (memory resets to 0)

    do_read(8'h80);

    // Overwrite: the last value must win

    do_write(8'h30, 32'h1111_1111, 4'hF);
    do_write(8'h30, 32'h2222_2222, 4'hF);
    do_read (8'h30);

    `uvm_info("SEQ", "Directed sequence finished", UVM_LOW)
  endtask
endclass


// Coverage closure:
// Walks all 16 strobe patterns on one word of EVERY address bin of cp_addr
// (first, low, mid, high, last) and reads each one back. This closes
// x_addr_strb (5 x 16 bins) and x_type_addr (read/write x 5 bins).

class axi_cov_seq extends axi_base_seq;
  `uvm_object_utils(axi_cov_seq)

  function new(string name = "axi_cov_seq");
    super.new(name);
  endfunction

  task body();
    int unsigned words [5] = '{0, 8, 24, 50, 63};   // one word per cp_addr bin
    bit [7:0]    a;
    bit [3:0]    s;
    `uvm_info("SEQ", "Coverage-closure sequence started", UVM_LOW)

    foreach (words[k]) begin
      a = words[k] * 4;                 // word index -> byte address
      for (int i = 0; i < 16; i++) begin
        s = i;
        do_write(a, $urandom, s);
        do_read (a);
      end
    end


    // Reads from many different words

    for (int k = 0; k < 64; k += 3)
      do_read(k * 4);

    // Data-pattern bins on a mid and a high word

    do_write(8'h60, 32'h00000000, 4'hF);  do_read(8'h60);
    do_write(8'h60, 32'hFFFFFFFF, 4'hF);  do_read(8'h60);
    do_write(8'hC8, 32'hAAAAAAAA, 4'hF);  do_read(8'hC8);
    do_write(8'hC8, 32'h55555555, 4'hF);  do_read(8'hC8);

    `uvm_info("SEQ", "Coverage-closure sequence finished", UVM_LOW)
  endtask
endclass


// Pipelined / stall:
// Back-to-back requests with a slow BREADY/RREADY so that the NEXT request is
// issued while the previous response is still pending. The slave must then
// hold AWREADY/WREADY/ARREADY low, which exercises the "VALID must stay
// stable until READY" assertions (A2, A3, A4) and the stall cover points.


class axi_pipe_seq extends axi_base_seq;
  `uvm_object_utils(axi_pipe_seq)

  function new(string name = "axi_pipe_seq");
    super.new(name);
  endfunction

  task body();
    bit [7:0] a;
    `uvm_info("SEQ", "Pipelined / stall sequence started", UVM_LOW)

    // Back-to-back writes, slow B response

    for (int i = 0; i < 12; i++) begin
      a = 8'h40 + (i * 4);
      do_write_dly(a, $urandom, 4'hF, 0, 0, 10);
    end
    // Back-to-back reads, slow R response

    for (int i = 0; i < 12; i++) begin
      a = 8'h40 + (i * 4);
      do_read_dly(a, 0, 10);
    end

    // AW arrives much later than W

    for (int i = 0; i < 6; i++) begin
      a = 8'h70 + (i * 4);
      do_write_dly(a, $urandom, 4'hF, 6, 0, 8);
    end
    for (int i = 0; i < 6; i++) begin
      a = 8'h70 + (i * 4);
      do_read_dly(a, 3, 9);
    end

    // W arrives much later than AW

    for (int i = 0; i < 6; i++) begin
      a = 8'h90 + (i * 4);
      do_write_dly(a, $urandom, 4'hF, 0, 6, 8);
    end
    for (int i = 0; i < 6; i++) begin
      a = 8'h90 + (i * 4);
      do_read_dly(a, 0, 12);
    end

    // AW and W in the same cycle, no stalls at all

    for (int i = 0; i < 6; i++) begin
      a = 8'hB0 + (i * 4);
      do_write_dly(a, $urandom, 4'hF, 0, 0, 0);
    end
    for (int i = 0; i < 6; i++) begin
      a = 8'hB0 + (i * 4);
      do_read_dly(a, 0, 0);
    end

    `uvm_info("SEQ", "Pipelined / stall sequence finished", UVM_LOW)
  endtask
endclass


// Write then read back: every random write is followed by a read of the same address

class axi_write_read_seq extends axi_base_seq;
  `uvm_object_utils(axi_write_read_seq)

  int unsigned num = 50;   // iterations (can be overridden by the test)

  function new(string name = "axi_write_read_seq");
    super.new(name);
  endfunction

  task body();
    axi_item t;
    `uvm_info("SEQ", $sformatf("Write/read-back sequence: %0d iterations", num), UVM_LOW)
    repeat (num) begin
      t = axi_item::type_id::create("t");
      start_item(t);
      if (!t.randomize() with { write == 1; })
        `uvm_error("SEQ", "randomize failed")
      finish_item(t);
      do_read(t.addr);
    end
  endtask
endclass


// Random: fully random mix of reads and writes

class axi_random_seq extends axi_base_seq;
  `uvm_object_utils(axi_random_seq)

  int unsigned num = 300;   // number of transactions

  function new(string name = "axi_random_seq");
    super.new(name);
  endfunction

  task body();
    `uvm_info("SEQ", $sformatf("Random sequence: %0d transactions", num), UVM_LOW)
    repeat (num) do_random();
  endtask
endclass


// Stress: repeated hits on the same word plus bursts of writes/reads to a few words

class axi_stress_seq extends axi_base_seq;
  `uvm_object_utils(axi_stress_seq)

  function new(string name = "axi_stress_seq");
    super.new(name);
  endfunction

  task body();
    // Back-to-back writes and reads on the same address
    repeat (20) begin
      do_write(8'h00, 32'hA5A5_0001, 4'hF);
      do_read(8'h00);
    end

    // Write burst then read burst on the first 4 words
    repeat (10) begin
      for (int i = 0; i < 4; i++) do_write(i * 4, $urandom, 4'hF);
      for (int i = 0; i < 4; i++) do_read (i * 4);
    end
  endtask
endclass


// axi_driver : AXI4-Lite master driver
//   Each channel has its own thread, so several requests of the SAME kind

class axi_driver extends uvm_driver #(axi_item);
  `uvm_component_utils(axi_driver)

  virtual axi_if vif;

  localparam int unsigned MAX_OUT = 4;   // max outstanding requests

  // One mailbox per channel: hands each item over to the channel thread

  mailbox #(axi_item) aw_mb, w_mb, b_mb, ar_mb, r_mb;
  int unsigned wr_out = 0;      // writes issued but B not yet received
  int unsigned rd_out = 0;      // reads  issued but R not yet received

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if (!uvm_config_db#(virtual axi_if)::get(this, "", "vif", vif))
      `uvm_fatal("NOVIF", "Virtual interface 'vif' not set for driver")
    aw_mb = new();  w_mb = new();  b_mb = new();
    ar_mb = new();  r_mb = new();
  endfunction

  task run_phase(uvm_phase phase);
    init_signals();
    @(posedge vif.ARESETn);
    @(vif.drv_cb);

    fork
      aw_thread();
      w_thread();
      b_thread();
      ar_thread();
      r_thread();
    join_none

    forever begin
      seq_item_port.get_next_item(req);
      if (req.write) begin
        wait (rd_out == 0);          // no read in flight (keeps the scoreboard exact)
        wait (wr_out < MAX_OUT);
        wr_out++;
        aw_mb.put(req);
        w_mb.put(req);
        b_mb.put(req);
      end else begin
        wait (wr_out == 0);          // no write in flight
        wait (rd_out < MAX_OUT);
        rd_out++;
        ar_mb.put(req);
        r_mb.put(req);
      end
      seq_item_port.item_done();
    end
  endtask

  // Tests call this before dropping the objection

  task wait_idle();
    wait (wr_out == 0 && rd_out == 0);
  endtask

  task init_signals();
    vif.AWADDR  <= '0;  vif.AWPROT <= '0;  vif.AWVALID <= 1'b0;
    vif.WDATA   <= '0;  vif.WSTRB  <= '0;  vif.WVALID  <= 1'b0;
    vif.BREADY  <= 1'b0;
    vif.ARADDR  <= '0;  vif.ARPROT <= '0;  vif.ARVALID <= 1'b0;
    vif.RREADY  <= 1'b0;
  endtask

  // AW channel: keep AWVALID high until AWREADY (AXI handshake rule)

  task aw_thread();
    axi_item t;
    forever begin
      aw_mb.get(t);
      repeat (t.aw_delay) @(vif.drv_cb);
      vif.drv_cb.AWADDR  <= t.addr;
      vif.drv_cb.AWPROT  <= t.prot;
      vif.drv_cb.AWVALID <= 1'b1;
      @(vif.drv_cb);
      while (!vif.drv_cb.AWREADY) @(vif.drv_cb);
      vif.drv_cb.AWVALID <= 1'b0;
    end
  endtask

  // W channel: runs independently of AW

  task w_thread();
    axi_item t;
    forever begin
      w_mb.get(t);
      repeat (t.w_delay) @(vif.drv_cb);
      vif.drv_cb.WDATA  <= t.data;
      vif.drv_cb.WSTRB  <= t.strb;
      vif.drv_cb.WVALID <= 1'b1;
      @(vif.drv_cb);
      while (!vif.drv_cb.WREADY) @(vif.drv_cb);
      vif.drv_cb.WVALID <= 1'b0;
    end
  endtask

  // B channel: accept the write response

  task b_thread();
    axi_item t;
    forever begin
      b_mb.get(t);
      repeat (t.b_delay) @(vif.drv_cb);
      vif.drv_cb.BREADY <= 1'b1;
      @(vif.drv_cb);
      while (!vif.drv_cb.BVALID) @(vif.drv_cb);
      t.resp = vif.drv_cb.BRESP;
      vif.drv_cb.BREADY <= 1'b0;
      wr_out--;
    end
  endtask

  // AR channel: send the read address

  task ar_thread();
    axi_item t;
    forever begin
      ar_mb.get(t);
      repeat (t.ar_delay) @(vif.drv_cb);
      vif.drv_cb.ARADDR  <= t.addr;
      vif.drv_cb.ARPROT  <= t.prot;
      vif.drv_cb.ARVALID <= 1'b1;
      @(vif.drv_cb);
      while (!vif.drv_cb.ARREADY) @(vif.drv_cb);
      vif.drv_cb.ARVALID <= 1'b0;
    end
  endtask

  // R channel: accept the read data and response

  task r_thread();
    axi_item t;
    forever begin
      r_mb.get(t);
      repeat (t.r_delay) @(vif.drv_cb);
      vif.drv_cb.RREADY <= 1'b1;
      @(vif.drv_cb);
      while (!vif.drv_cb.RVALID) @(vif.drv_cb);
      t.data = vif.drv_cb.RDATA;
      t.resp = vif.drv_cb.RRESP;
      vif.drv_cb.RREADY <= 1'b0;
      rd_out--;
    end
  endtask

endclass


// axi_monitor : passive monitor; rebuilds write/read transactions from

class axi_monitor extends uvm_monitor;
  `uvm_component_utils(axi_monitor)

  virtual axi_if vif;
  uvm_analysis_port #(axi_item) ap;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    ap = new("ap", this);
    if (!uvm_config_db#(virtual axi_if)::get(this, "", "vif", vif))
      `uvm_fatal("NOVIF", "Virtual interface 'vif' not set for monitor")
  endfunction

  task run_phase(uvm_phase phase);
    fork
      collect_writes();
      collect_reads();
    join
  endtask

  // AW, W and B handshakes can arrive at different times, so they are queued and matched

  task collect_writes();
    bit [AXI_ADDR_W-1:0]   a_q[$];
    bit [AXI_DATA_W-1:0]   d_q[$];
    bit [AXI_DATA_W/8-1:0] s_q[$];
    axi_item               t;
    forever begin
      @(vif.mon_cb);
      if (vif.mon_cb.ARESETn === 1'b1) begin
        if (vif.mon_cb.AWVALID && vif.mon_cb.AWREADY)
          a_q.push_back(vif.mon_cb.AWADDR);
        if (vif.mon_cb.WVALID && vif.mon_cb.WREADY) begin
          d_q.push_back(vif.mon_cb.WDATA);
          s_q.push_back(vif.mon_cb.WSTRB);
        end
        if (vif.mon_cb.BVALID && vif.mon_cb.BREADY) begin
          if (a_q.size() == 0 || d_q.size() == 0) begin
            `uvm_error("MON", "B handshake without a matching AW/W handshake")
          end else begin
            t = axi_item::type_id::create("mon_wr");
            t.write = 1'b1;
            t.addr  = a_q.pop_front();
            t.data  = d_q.pop_front();
            t.strb  = s_q.pop_front();
            t.resp  = vif.mon_cb.BRESP;
            `uvm_info("MON", {"Observed ", t.convert2string()}, UVM_HIGH)
            ap.write(t);
          end
        end
      end else begin
        // Reset: forget partial handshakes
        a_q.delete();  d_q.delete();  s_q.delete();
      end
    end
  endtask

  // AR handshake queues the address; R handshake completes the transaction

  task collect_reads();
    bit [AXI_ADDR_W-1:0] a_q[$];
    axi_item             t;
    forever begin
      @(vif.mon_cb);
      if (vif.mon_cb.ARESETn === 1'b1) begin
        if (vif.mon_cb.ARVALID && vif.mon_cb.ARREADY)
          a_q.push_back(vif.mon_cb.ARADDR);
        if (vif.mon_cb.RVALID && vif.mon_cb.RREADY) begin
          if (a_q.size() == 0) begin
            `uvm_error("MON", "R handshake without a matching AR handshake")
          end else begin
            t = axi_item::type_id::create("mon_rd");
            t.write = 1'b0;
            t.addr  = a_q.pop_front();
            t.data  = vif.mon_cb.RDATA;
            t.strb  = '0;
            t.resp  = vif.mon_cb.RRESP;
            `uvm_info("MON", {"Observed ", t.convert2string()}, UVM_HIGH)
            ap.write(t);
          end
        end
      end else begin
        a_q.delete();
      end
    end
  endtask

endclass


//========================
// axi_agent : sequencer + driver + monitor
//===============================
typedef uvm_sequencer #(axi_item) axi_sequencer;

class axi_agent extends uvm_agent;
  `uvm_component_utils(axi_agent)

  axi_sequencer sqr;
  axi_driver    drv;
  axi_monitor   mon;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    mon = axi_monitor::type_id::create("mon", this);
    if (get_is_active() == UVM_ACTIVE) begin
      sqr = axi_sequencer::type_id::create("sqr", this);
      drv = axi_driver::type_id::create("drv", this);
    end
  endfunction

  function void connect_phase(uvm_phase phase);
    super.connect_phase(phase);
    if (get_is_active() == UVM_ACTIVE)
      drv.seq_item_port.connect(sqr.seq_item_export);
  endfunction

endclass


//======================================================================
// axi_scoreboard : reference memory model; checks every read and response
//   Mismatches and bad responses are reported as errors,
//   final verdict: TEST PASSED / TEST FAILED
//======================================================================

class axi_scoreboard extends uvm_scoreboard;
  `uvm_component_utils(axi_scoreboard)

  uvm_analysis_imp #(axi_item, axi_scoreboard) imp;

  bit [31:0] ref_mem [64];     // 256 bytes, initialised to 0 (same as the DUT)

  int unsigned wr_cnt;
  int unsigned rd_cnt;
  int unsigned pass_cnt;       // reads that matched the model
  int unsigned err_cnt;        // mismatches + bad responses

  function new(string name, uvm_component parent);
    super.new(name, parent);
    imp = new("imp", this);
    foreach (ref_mem[i]) ref_mem[i] = '0;
  endfunction

  function void write(axi_item t);
    int unsigned idx;
    idx = t.addr[7:2];     // byte address -> word index

    if (t.resp !== 2'b00) begin
      err_cnt++;
      `uvm_error("SCB",
                 $sformatf("Unexpected response %0d for %s", t.resp, t.convert2string()))
    end

    if (t.write) begin
      wr_cnt++;
      // Only the strobed bytes are updated in the model

      for (int b = 0; b < 4; b++)
        if (t.strb[b]) ref_mem[idx][8*b +: 8] = t.data[8*b +: 8];
      `uvm_info("SCB", $sformatf("WRITE addr=0x%02h strb=%04b data=0x%08h -> model=0x%08h",
                                 t.addr, t.strb, t.data, ref_mem[idx]), UVM_MEDIUM)
    end else begin
      rd_cnt++;
      // === also catches X/Z in the DUT read data

      if (t.data === ref_mem[idx]) begin
        pass_cnt++;
        `uvm_info("SCB",
                  $sformatf("READ  addr=0x%02h data=0x%08h MATCH", t.addr, t.data),
                  UVM_MEDIUM)
      end else begin
        err_cnt++;
        `uvm_error("SCB",
                   $sformatf("READ  addr=0x%02h MISMATCH got=0x%08h expected=0x%08h",
                             t.addr, t.data, ref_mem[idx]))
      end
    end
  endfunction

  function void report_phase(uvm_phase phase);
    super.report_phase(phase);
    `uvm_info("SCB", "================ SCOREBOARD SUMMARY ================", UVM_NONE)
    `uvm_info("SCB", $sformatf("Writes=%0d  Reads=%0d  Read matches=%0d  Errors=%0d",
                               wr_cnt, rd_cnt, pass_cnt, err_cnt), UVM_NONE)
    // PASS only if at least one read happened and there were no errors
    if (err_cnt == 0 && rd_cnt > 0)
      `uvm_info("SCB", "*** TEST PASSED ***", UVM_NONE)
    else
      `uvm_error("SCB", "*** TEST FAILED ***")
  endfunction

endclass


//======================================================================
// axi_coverage : functional coverage collector (UVM subscriber)
//======================================================================

class axi_coverage extends uvm_subscriber #(axi_item);
  `uvm_component_utils(axi_coverage)

  // Variables sampled by the covergroup

  bit        write_f;
  bit [5:0]  word_f;     // word index (0..63)
  bit [3:0]  strb_f;
  bit [31:0] data_f;
  bit [1:0]  resp_f;

  covergroup cg;
    option.per_instance = 1;

    cp_type : coverpoint write_f {
      bins read_op  = {0};
      bins write_op = {1};
    }

    // Address split into 5 regions: first, low, mid, high, last word

    cp_addr : coverpoint word_f {
      bins first_word = {0};
      bins low        = {[1:15]};
      bins mid        = {[16:47]};
      bins high       = {[48:62]};
      bins last_word  = {63};
    }

    // Strobe patterns: single, pair, triple, full, none (writes only)

    cp_strb : coverpoint strb_f iff (write_f) {
      bins single[] = {4'b0001, 4'b0010, 4'b0100, 4'b1000};
      bins pairs[]  = {4'b0011, 4'b0101, 4'b0110, 4'b1001, 4'b1010, 4'b1100};
      bins triples[]= {4'b0111, 4'b1011, 4'b1101, 4'b1110};
      bins full     = {4'b1111};
      bins none     = {4'b0000};
    }

    cp_data : coverpoint data_f iff (write_f) {
      bins zeros    = {32'h00000000};
      bins ones     = {32'hFFFFFFFF};
      bins alt_aa   = {32'hAAAAAAAA};
      bins alt_55   = {32'h55555555};
      bins others   = default;
    }

    cp_resp : coverpoint resp_f {
      bins okay        = {2'b00};
      illegal_bins err = {[2'b01:2'b11]};   // DUT is expected to answer OKAY only
    }

    x_type_addr : cross cp_type, cp_addr;
    x_addr_strb : cross cp_addr, cp_strb;
  endgroup

  function new(string name, uvm_component parent);
    super.new(name, parent);
    cg = new();
  endfunction

  function void write(axi_item t);
    write_f = t.write;
    word_f  = t.addr[7:2];
    strb_f  = t.strb;
    data_f  = t.data;
    resp_f  = t.resp;
    cg.sample();
  endfunction

  function void report_phase(uvm_phase phase);
    real c;
    super.report_phase(phase);
    c = cg.get_inst_coverage();
    `uvm_info("COV", $sformatf("Functional coverage (cg) = %0.2f %%", c), UVM_NONE)
  endfunction

endclass


//======================================================================
// axi_env : agent + scoreboard + coverage collector
//======================================================================


class axi_env extends uvm_env;
  `uvm_component_utils(axi_env)

  axi_agent      agent;
  axi_scoreboard scb;
  axi_coverage   cov;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    agent = axi_agent::type_id::create("agent", this);
    scb   = axi_scoreboard::type_id::create("scb", this);
    cov   = axi_coverage::type_id::create("cov", this);
  endfunction

  // One monitor feeds both the scoreboard and the coverage collector

  function void connect_phase(uvm_phase phase);
    super.connect_phase(phase);
    agent.mon.ap.connect(scb.imp);
    agent.mon.ap.connect(cov.analysis_export);
  endfunction

endclass


//======================================================================
// Tests
//======================================================================

// Base test: builds the env and prints the topology

class axi_base_test extends uvm_test;
  `uvm_component_utils(axi_base_test)

  axi_env env;

  function new(string name = "axi_base_test", uvm_component parent = null);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    env = axi_env::type_id::create("env", this);
  endfunction

  function void end_of_elaboration_phase(uvm_phase phase);
    super.end_of_elaboration_phase(phase);
    uvm_root::get().print_topology();
  endfunction

  // Wait until every issued transaction has completed on the bus,
  // then give the last signals time to settle
  
task drain();
    env.agent.drv.wait_idle();
    #200ns;
  endtask

endclass


// Directed test: directed + coverage-closure sequences, so that even this test
// alone closes the functional coverage (all bins of cg)

class axi_directed_test extends axi_base_test;
  `uvm_component_utils(axi_directed_test)

  function new(string name = "axi_directed_test", uvm_component parent = null);
    super.new(name, parent);
  endfunction

  task run_phase(uvm_phase phase);
    axi_directed_seq seq;
    axi_cov_seq      cseq;
    phase.raise_objection(this);
    seq = axi_directed_seq::type_id::create("seq");
    seq.start(env.agent.sqr);
    cseq = axi_cov_seq::type_id::create("cseq");
    cseq.start(env.agent.sqr);
    drain();
    phase.drop_objection(this);
  endtask

endclass


// Random test: directed + coverage + write/read + pipe + random sequences

class axi_random_test extends axi_base_test;
  `uvm_component_utils(axi_random_test)

  function new(string name = "axi_random_test", uvm_component parent = null);
    super.new(name, parent);
  endfunction

  task run_phase(uvm_phase phase);
    axi_directed_seq   dseq;
    axi_cov_seq        cseq;
    axi_write_read_seq wrseq;
    axi_pipe_seq       pseq;
    axi_random_seq     rseq;
    phase.raise_objection(this);

    dseq  = axi_directed_seq::type_id::create("dseq");
    dseq.start(env.agent.sqr);

    cseq  = axi_cov_seq::type_id::create("cseq");
    cseq.start(env.agent.sqr);

    wrseq = axi_write_read_seq::type_id::create("wrseq");
    wrseq.num = 60;
    wrseq.start(env.agent.sqr);

    pseq  = axi_pipe_seq::type_id::create("pseq");
    pseq.start(env.agent.sqr);

    rseq  = axi_random_seq::type_id::create("rseq");
    rseq.num = 400;
    rseq.start(env.agent.sqr);

    drain();
    phase.drop_objection(this);
  endtask

endclass


// Stress test: same-address and burst hits

class axi_stress_test extends axi_base_test;
  `uvm_component_utils(axi_stress_test)

  function new(string name = "axi_stress_test", uvm_component parent = null);
    super.new(name, parent);
  endfunction

  task run_phase(uvm_phase phase);
    axi_stress_seq sseq;
    phase.raise_objection(this);

    sseq = axi_stress_seq::type_id::create("sseq");
    sseq.start(env.agent.sqr);

    drain();
    phase.drop_objection(this);
  endtask
endclass


// Full test: one simulation that runs everything, so the coverage of all
// sequences is merged automatically in a single run (no UCDB merge needed)

class axi_full_test extends axi_base_test;
  `uvm_component_utils(axi_full_test)

  function new(string name = "axi_full_test", uvm_component parent = null);
    super.new(name, parent);
  endfunction

  task run_phase(uvm_phase phase);
    axi_directed_seq   dseq;
    axi_cov_seq        cseq;
    axi_write_read_seq wrseq;
    axi_pipe_seq       pseq;
    axi_stress_seq     sseq;
    axi_random_seq     rseq;
    phase.raise_objection(this);

    dseq = axi_directed_seq::type_id::create("dseq");
    dseq.start(env.agent.sqr);

    cseq = axi_cov_seq::type_id::create("cseq");
    cseq.start(env.agent.sqr);

    wrseq = axi_write_read_seq::type_id::create("wrseq");
    wrseq.num = 60;
    wrseq.start(env.agent.sqr);

    pseq = axi_pipe_seq::type_id::create("pseq");
    pseq.start(env.agent.sqr);

    sseq = axi_stress_seq::type_id::create("sseq");
    sseq.start(env.agent.sqr);

    rseq = axi_random_seq::type_id::create("rseq");
    rseq.num = 500;
    rseq.start(env.agent.sqr);

    drain();
    phase.drop_objection(this);
  endtask
endclass

endpackage


//======================================================================
// tb_top : clock, reset, interface, DUT, bind, run_test()
//======================================================================

module tb_top;
  import uvm_pkg::*;
  `include "uvm_macros.svh"
  import axi_pkg::*;

  localparam DATA_WIDTH = AXI_DATA_W;
  localparam ADDR_WIDTH = AXI_ADDR_W;

  logic ACLK    = 1'b0;
  logic ARESETn = 1'b0;

  // 100 MHz clock
  always #5 ACLK = ~ACLK;

  // Reset: low for 5 clocks
  initial begin
    ARESETn = 1'b0;
    repeat (5) @(posedge ACLK);
    #2 ARESETn = 1'b1;
  end

  axi_if #(DATA_WIDTH, ADDR_WIDTH) axi_vif (.ACLK(ACLK), .ARESETn(ARESETn));

  // Attach the assertion module to the DUT without touching the DUT code
  // (port names must match the DUT's)

  bind axi4lite_slave axi_sva #(.DATA_WIDTH(DATA_WIDTH), .ADDR_WIDTH(ADDR_WIDTH)) u_axi_sva (.*);

  axi4lite_slave #(.DATA_WIDTH(DATA_WIDTH), .ADDR_WIDTH(ADDR_WIDTH)) dut (
    .ACLK    (ACLK),
    .ARESETn (ARESETn),
    .AWADDR  (axi_vif.AWADDR),
    .AWPROT  (axi_vif.AWPROT),
    .AWVALID (axi_vif.AWVALID),
    .AWREADY (axi_vif.AWREADY),
    .WDATA   (axi_vif.WDATA),
    .WSTRB   (axi_vif.WSTRB),
    .WVALID  (axi_vif.WVALID),
    .WREADY  (axi_vif.WREADY),
    .BRESP   (axi_vif.BRESP),
    .BVALID  (axi_vif.BVALID),
    .BREADY  (axi_vif.BREADY),
    .ARADDR  (axi_vif.ARADDR),
    .ARPROT  (axi_vif.ARPROT),
    .ARVALID (axi_vif.ARVALID),
    .ARREADY (axi_vif.ARREADY),
    .RDATA   (axi_vif.RDATA),
    .RRESP   (axi_vif.RRESP),
    .RVALID  (axi_vif.RVALID),
    .RREADY  (axi_vif.RREADY)
  );

  initial begin
    uvm_config_db#(virtual axi_if #(DATA_WIDTH, ADDR_WIDTH))::set(null, "*", "vif", axi_vif);

    // +UVM_TESTNAME=<test> on the command line overrides this default
    run_test("axi_full_test");
  end

  // Global watchdog: a hung handshake ends the run instead of spinning forever

  initial begin
    #5ms;
    `uvm_fatal("TIMEOUT", "Simulation watchdog expired (handshake hang?)")
  end
endmodule
