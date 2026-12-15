// =============================================================================
// ahb_tasks.vh   (testbench only)
//
// `include this INSIDE a testbench module, AFTER these signals are declared:
//     reg  HCLK, HRESETn, HSEL, HWRITE;
//     reg  [31:0] HADDR, HWDATA;   reg [1:0] HTRANS;   reg [2:0] HSIZE;
//     wire [31:0] HRDATA;          wire HREADY, HREADYOUT, HRESP;
// (HREADY must be connected to HREADYOUT - one slave on the bus.)
//
// Timing convention used by every task:
//   * the master DRIVES its signals 1 ns after a rising clock edge
//   * the master SAMPLES slave outputs at the falling clock edge
//     (the value seen at the falling edge is what the DUT sees at the next
//      rising edge, so there are no race conditions)
//
// Provided:
//   do_reset                      apply reset
//   ahb_write(addr, data)         single write  (results: last_resp)
//   ahb_read (addr)               single read   (results: last_rdata, last_resp)
//   ahb_pipe_writes(n)            n back-to-back pipelined writes  (uses pa[], pd[])
//   ahb_pipe_reads (n)            n back-to-back pipelined reads   (uses pa[], returns prd[])
//   drive_raw(sel, trans)         hold HSEL/HTRANS for a few cycles (negative tests)
//   check(name, got, exp)         compare and count errors
//   wr_ok / rd_chk                write / read with OKAY-response check
//   finish_tests                  print the final PASS/FAIL line and $finish
// =============================================================================

// ---------------- shared bookkeeping ----------------
integer errors     = 0;     // number of failed checks
integer ahb_wr_cnt = 0;     // AHB writes issued by the master tasks
integer err1_cnt   = 0;     // cycles seen with HRESP=1 and HREADYOUT=0
integer err2_cnt   = 0;     // cycles seen with HRESP=1 and HREADYOUT=1

reg         last_resp;      // HRESP of the last single transfer (1 = ERROR)
reg  [31:0] last_rdata;     // HRDATA of the last single read

reg  [31:0] pa  [0:15];     // pipelined transfer addresses
reg  [31:0] pd  [0:15];     // pipelined write data
reg  [31:0] prd [0:15];     // pipelined read results

// Count the two cycles of an AHB ERROR response
always @(negedge HCLK) begin
    if (HRESETn) begin
        if (HRESP && !HREADYOUT) err1_cnt = err1_cnt + 1;
        if (HRESP &&  HREADYOUT) err2_cnt = err2_cnt + 1;
    end
end

// ---------------- reset ----------------
task do_reset;
begin
    @(posedge HCLK); #1;
    HRESETn = 1'b0;
    HSEL    = 1'b0;
    HTRANS  = 2'b00;
    HWRITE  = 1'b0;
    HADDR   = 32'd0;
    HWDATA  = 32'd0;
    repeat (3) @(posedge HCLK);
    #1 HRESETn = 1'b1;
    repeat (2) @(posedge HCLK);
    #1;
end
endtask

// ---------------- single write ----------------
task ahb_write(input [31:0] addr, input [31:0] data);
begin
    ahb_wr_cnt = ahb_wr_cnt + 1;

    // address phase
    @(posedge HCLK); #1;
    HSEL = 1'b1; HTRANS = 2'b10; HADDR = addr; HWRITE = 1'b1; HSIZE = 3'b010;
    @(negedge HCLK);
    while (!HREADY) @(negedge HCLK);          // accepted at the next rising edge

    // data phase
    @(posedge HCLK); #1;
    HSEL = 1'b0; HTRANS = 2'b00; HWRITE = 1'b0;   // no following transfer
    HWDATA = data;
    @(negedge HCLK);
    while (!HREADY) @(negedge HCLK);          // wait until the slave finishes
    last_resp = HRESP;
    @(posedge HCLK); #1;
end
endtask

// ---------------- single read ----------------
task ahb_read(input [31:0] addr);
begin
    // address phase
    @(posedge HCLK); #1;
    HSEL = 1'b1; HTRANS = 2'b10; HADDR = addr; HWRITE = 1'b0; HSIZE = 3'b010;
    @(negedge HCLK);
    while (!HREADY) @(negedge HCLK);

    // data phase
    @(posedge HCLK); #1;
    HSEL = 1'b0; HTRANS = 2'b00;
    @(negedge HCLK);
    while (!HREADY) @(negedge HCLK);
    last_rdata = HRDATA;
    last_resp  = HRESP;
    @(posedge HCLK); #1;
end
endtask

// ---------------- pipelined writes: pa[i] <- pd[i], i = 0..n-1 ----------------
// The next address is placed on the bus while the current data phase is still
// running (this is real AHB pipelining).
task ahb_pipe_writes(input [31:0] n);
    integer i;
begin
    ahb_wr_cnt = ahb_wr_cnt + n;
    @(posedge HCLK); #1;
    HSEL = 1'b1; HTRANS = 2'b10; HADDR = pa[0]; HWRITE = 1'b1; HSIZE = 3'b010;
    for (i = 0; i < n; i = i + 1) begin
        @(negedge HCLK);
        while (!HREADY) @(negedge HCLK);      // address i accepted at next edge
        @(posedge HCLK); #1;
        HWDATA = pd[i];                       // data phase of transfer i
        if (i < n - 1) begin
            HADDR = pa[i+1]; HTRANS = 2'b10;  // address phase of transfer i+1
        end else begin
            HSEL = 1'b0; HTRANS = 2'b00; HWRITE = 1'b0;
        end
    end
    @(negedge HCLK);
    while (!HREADY) @(negedge HCLK);          // last data phase finishes
    @(posedge HCLK); #1;
end
endtask

// ---------------- pipelined reads: prd[i] <- read(pa[i]) ----------------
task ahb_pipe_reads(input [31:0] n);
    integer i;
begin
    @(posedge HCLK); #1;
    HSEL = 1'b1; HTRANS = 2'b10; HADDR = pa[0]; HWRITE = 1'b0; HSIZE = 3'b010;
    for (i = 0; i < n; i = i + 1) begin
        @(negedge HCLK);
        while (!HREADY) @(negedge HCLK);
        if (i > 0) prd[i-1] = HRDATA;         // read i-1 completes in this cycle
        @(posedge HCLK); #1;
        if (i < n - 1) begin
            HADDR = pa[i+1];
        end else begin
            HSEL = 1'b0; HTRANS = 2'b00;
        end
    end
    @(negedge HCLK);
    while (!HREADY) @(negedge HCLK);
    prd[n-1] = HRDATA;
    @(posedge HCLK); #1;
end
endtask

// ---------------- negative test: drive control signals that must be ignored ----------------
task drive_raw(input sel, input [1:0] trans);
begin
    @(posedge HCLK); #1;
    HSEL = sel; HTRANS = trans; HADDR = 32'h04; HWRITE = 1'b1; HWDATA = 32'hBAD0BAD0;
    repeat (6) @(posedge HCLK);
    #1;
    HSEL = 1'b0; HTRANS = 2'b00; HWRITE = 1'b0;
end
endtask

// ---------------- checking helpers ----------------
task check(input [8*40-1:0] name, input [31:0] got, input [31:0] exp);
begin
    if (got !== exp) begin
        $display("FAIL: %0s  got=%h  expected=%h  (t=%0t)", name, got, exp, $time);
        errors = errors + 1;
    end else begin
        $display("PASS: %0s = %h", name, got);
    end
end
endtask

// write that must get an OKAY response
task wr_ok(input [31:0] addr, input [31:0] data);
begin
    ahb_write(addr, data);
    if (last_resp !== 1'b0) begin
        $display("FAIL: write %h <- %h got ERROR response (t=%0t)", addr, data, $time);
        errors = errors + 1;
    end
end
endtask

// read that must get an OKAY response and the expected data
task rd_chk(input [31:0] addr, input [31:0] exp, input [8*40-1:0] name);
begin
    ahb_read(addr);
    if (last_resp !== 1'b0) begin
        $display("FAIL: %0s  read %h got ERROR response (t=%0t)", name, addr, $time);
        errors = errors + 1;
    end
    check(name, last_rdata, exp);
end
endtask

task finish_tests;
begin
    $display("------------------------------------------------");
    if (errors == 0)
        $display("ALL TESTS PASSED");
    else
        $display("TESTS FAILED: %0d error(s)", errors);
    $display("------------------------------------------------");
    $finish;
end
endtask
