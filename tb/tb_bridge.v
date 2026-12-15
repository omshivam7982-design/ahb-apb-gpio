// =============================================================================
// tb_bridge.v   (Person A)
// Self-checking testbench for ahb_apb_bridge using apb_slave_model.
//
// Tests
//   B0  reset state
//   B1  write, 0 wait states        B2  read, 0 wait states
//   B3  write, 3 wait states        B4  read, 3 wait states
//   B5  pipelined back-to-back writes then reads (0 and 3 wait states)
//   B6  write with PSLVERR -> two-cycle AHB ERROR, no side effect, recovery
//   B7  read  with PSLVERR -> two-cycle AHB ERROR, recovery
//   B8  unselected / IDLE / BUSY transfers must not start an APB transfer
//   B9  8 AHB writes with 3 wait states -> exactly 8 APB writes (each once)
//
// Run (from the project root, Windows PowerShell):
//   iverilog -g2012 -I tb -o sim\bridge.vvp rtl\ahb_apb_bridge.v tb\apb_slave_model.v tb\tb_bridge.v
//   vvp sim\bridge.vvp
// =============================================================================
`timescale 1ns/1ps
module tb_bridge;

    // ---------------- AHB master side signals ----------------
    reg         HCLK    = 1'b0;
    reg         HRESETn = 1'b0;
    reg         HSEL    = 1'b0;
    reg  [31:0] HADDR   = 32'd0;
    reg  [1:0]  HTRANS  = 2'b00;
    reg         HWRITE  = 1'b0;
    reg  [2:0]  HSIZE   = 3'b010;
    reg  [31:0] HWDATA  = 32'd0;
    wire [31:0] HRDATA;
    wire        HREADYOUT;
    wire        HRESP;
    wire        HREADY  = HREADYOUT;      // single slave on the bus

    // ---------------- APB side signals ----------------
    wire [31:0] PADDR, PWDATA, PRDATA;
    wire        PSEL, PENABLE, PWRITE, PREADY, PSLVERR;

    // ---------------- test hooks / model outputs ----------------
    reg  [1:0]  wait_cfg   = 2'd0;
    reg         err_inject = 1'b0;
    wire [31:0] write_count, read_count;
    wire [3:0]  last_waits;
    wire        proto_err;

    // ---------------- clock ----------------
    always #5 HCLK = ~HCLK;               // 100 MHz

    // ---------------- DUT + APB slave model ----------------
    ahb_apb_bridge dut (
        .HCLK(HCLK), .HRESETn(HRESETn),
        .HSEL(HSEL), .HADDR(HADDR), .HTRANS(HTRANS), .HWRITE(HWRITE),
        .HSIZE(HSIZE), .HWDATA(HWDATA), .HREADY(HREADY),
        .HRDATA(HRDATA), .HREADYOUT(HREADYOUT), .HRESP(HRESP),
        .PADDR(PADDR), .PSEL(PSEL), .PENABLE(PENABLE), .PWRITE(PWRITE),
        .PWDATA(PWDATA), .PRDATA(PRDATA), .PREADY(PREADY), .PSLVERR(PSLVERR)
    );

    apb_slave_model slv (
        .PCLK(HCLK), .PRESETn(HRESETn),
        .PSEL(PSEL), .PENABLE(PENABLE), .PWRITE(PWRITE),
        .PADDR(PADDR), .PWDATA(PWDATA), .PRDATA(PRDATA),
        .PREADY(PREADY), .PSLVERR(PSLVERR),
        .wait_cfg(wait_cfg), .err_inject(err_inject),
        .write_count(write_count), .read_count(read_count),
        .last_waits(last_waits), .proto_err(proto_err)
    );

    // ---------------- shared tasks (needs the signals above) ----------------
    `include "ahb_tasks.vh"

    // =========================================================================
    // Test groups
    // =========================================================================
    integer base_w, base_a, base_x, i;

    // B5: pipelined back-to-back transfers
    task b5(input [1:0] w);
    begin
        $display("--- B5: pipelined writes/reads, wait_cfg=%0d", w);
        wait_cfg = w;
        pa[0] = 32'h00; pa[1] = 32'h04; pa[2] = 32'h08; pa[3] = 32'h0C;
        pd[0] = 32'h11111111; pd[1] = 32'h22222222;
        pd[2] = 32'h33333333; pd[3] = 32'h44444444;

        base_w = write_count;
        ahb_pipe_writes(4);
        check("B5 APB write count += 4", write_count - base_w, 4);
        for (i = 0; i < 4; i = i + 1)
            check("B5 mem after pipelined write", slv.mem[i], pd[i]);

        ahb_pipe_reads(4);
        for (i = 0; i < 4; i = i + 1)
            check("B5 pipelined read data", prd[i], pd[i]);
    end
    endtask

    // B6 + B7: error responses
    task b67(input [1:0] w);
    begin
        $display("--- B6/B7: PSLVERR handling, wait_cfg=%0d", w);
        wait_cfg = w;

        // B6: write that errors
        err1_cnt = 0; err2_cnt = 0;
        base_w   = write_count;
        err_inject = 1'b1;
        ahb_write(32'h0C, 32'hAAAAAAAA);
        err_inject = 1'b0;
        check("B6 HRESP = ERROR",            last_resp, 1);
        check("B6 error cycle 1 (HREADY=0)", err1_cnt,  1);
        check("B6 error cycle 2 (HREADY=1)", err2_cnt,  1);
        check("B6 APB write ran once",       write_count - base_w, 1);
        check("B6 no side effect in memory", slv.mem[3], 32'h44444444);

        // recovery: next normal write must work
        wr_ok(32'h0C, 32'h55555555);
        check("B6 recovery write",           slv.mem[3], 32'h55555555);
        wr_ok(32'h0C, 32'h44444444);          // restore for later tests

        // B7: read that errors
        err1_cnt = 0; err2_cnt = 0;
        err_inject = 1'b1;
        ahb_read(32'h04);
        err_inject = 1'b0;
        check("B7 HRESP = ERROR",            last_resp, 1);
        check("B7 error cycle 1 (HREADY=0)", err1_cnt,  1);
        check("B7 error cycle 2 (HREADY=1)", err2_cnt,  1);

        // recovery
        rd_chk(32'h04, slv.mem[1], "B7 recovery read");
    end
    endtask

    // =========================================================================
    // Main sequence
    // =========================================================================
    initial begin
        $dumpfile("traces/bridge.vcd");
        $dumpvars(0, tb_bridge);

        do_reset;

        // ---------- B0: reset state ----------
        $display("--- B0: reset state");
        check("B0 HREADYOUT = 1", HREADYOUT, 1);
        check("B0 HRESP = 0",     HRESP,     0);
        check("B0 PSEL = 0",      PSEL,      0);
        check("B0 PENABLE = 0",   PENABLE,   0);

        // ---------- B1 / B2: zero wait states ----------
        $display("--- B1/B2: zero wait states");
        wait_cfg = 2'd0;
        base_w = write_count;
        ahb_write(32'h04, 32'hDEADBEEF);
        check("B1 HRESP = OKAY",          last_resp, 0);
        check("B1 mem[1] written",        slv.mem[1], 32'hDEADBEEF);
        check("B1 APB write count += 1",  write_count - base_w, 1);
        check("B1 wait states",           last_waits, 0);

        ahb_read(32'h04);
        check("B2 HRESP = OKAY",          last_resp, 0);
        check("B2 read data",             last_rdata, 32'hDEADBEEF);
        check("B2 wait states",           last_waits, 0);

        // ---------- B3 / B4: three wait states ----------
        $display("--- B3/B4: three wait states");
        wait_cfg = 2'd3;
        base_w = write_count;
        ahb_write(32'h08, 32'h12345678);
        check("B3 HRESP = OKAY",          last_resp, 0);
        check("B3 mem[2] written",        slv.mem[2], 32'h12345678);
        check("B3 APB write count += 1",  write_count - base_w, 1);
        check("B3 wait states",           last_waits, 3);

        ahb_read(32'h08);
        check("B4 HRESP = OKAY",          last_resp, 0);
        check("B4 read data",             last_rdata, 32'h12345678);
        check("B4 wait states",           last_waits, 3);

        // ---------- B5 ----------
        b5(2'd0);
        b5(2'd3);

        // ---------- B6 / B7 ----------
        b67(2'd0);
        b67(2'd3);

        // ---------- B8: transfers that must be ignored ----------
        $display("--- B8: unselected / IDLE / BUSY transfers ignored");
        wait_cfg = 2'd0;
        base_x = write_count + read_count;
        drive_raw(1'b0, 2'b10);               // HSEL=0, NONSEQ
        drive_raw(1'b1, 2'b00);               // HSEL=1, IDLE
        drive_raw(1'b1, 2'b01);               // HSEL=1, BUSY
        check("B8 no APB transfer started", write_count + read_count - base_x, 0);
        check("B8 HREADYOUT stays 1",       HREADYOUT, 1);
        check("B8 PSEL stays 0",            PSEL,      0);
        check("B8 memory untouched",        slv.mem[1], 32'h22222222);

        // ---------- B9: each write exactly once ----------
        $display("--- B9: each AHB write -> exactly one APB write");
        wait_cfg = 2'd3;
        base_w = write_count;
        base_a = ahb_wr_cnt;
        for (i = 0; i < 8; i = i + 1)
            wr_ok(i * 4, 32'hA0000000 + i);
        check("B9 AHB writes issued",       ahb_wr_cnt  - base_a, 8);
        check("B9 APB writes completed",    write_count - base_w, 8);
        for (i = 0; i < 8; i = i + 1)
            check("B9 mem content", slv.mem[i], 32'hA0000000 + i);

        // ---------- APB protocol rules ----------
        check("APB protocol violations (must be 0)", proto_err, 0);

        finish_tests;
    end

    // ---------------- watchdog ----------------
    initial begin
        #2000000;
        $display("FAIL: simulation timeout");
        $display("TESTS FAILED: timeout");
        $finish;
    end

endmodule
