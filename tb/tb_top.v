// =============================================================================
// tb_top.v   (both teammates)
// System-level self-checking testbench: AHB master -> bridge -> APB GPIO.
//
// Groups (each is run with 0 and with 3 APB wait states):
//   run_acceptance : the official acceptance test from the problem statement
//        DIR=0x0F, OUT=0x05 -> pins[3:0]=0101 ; external upper inputs 0xA0 ->
//        IN=0xA5 ; SET=0x02 then CLEAR=0x01 -> OUT=0x06 ; each write counted once
//   run_regs       : register behaviour, upper bits, SET/CLEAR, TOGGLE (bonus)
//   run_errors     : PSLVERR -> two-cycle AHB ERROR (read-only IN, bad address,
//                    injected error), no side effects, recovery afterwards
//   run_pipelined  : back-to-back pipelined AHB transfers through the full chain
//
// Run (from the project root, Windows PowerShell):
//   iverilog -g2012 -I tb -o sim\top.vvp rtl\ahb_apb_bridge.v rtl\gpio_apb.v rtl\ahb_apb_gpio_top.v tb\tb_top.v
//   vvp sim\top.vvp
// =============================================================================
`timescale 1ns/1ps
module tb_top;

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

    // ---------------- GPIO side ----------------
    reg  [7:0]  ext_in     = 8'h00;       // value driven by the outside world
    wire [7:0]  gpio_out, gpio_oe;
    reg  [1:0]  wait_cfg   = 2'd0;
    reg         err_inject = 1'b0;

    // Resolved pin value (what a real pad would show)
    wire [7:0]  pins = (gpio_oe & gpio_out) | (~gpio_oe & ext_in);

    // ---------------- clock ----------------
    always #5 HCLK = ~HCLK;               // 100 MHz

    // ---------------- DUT ----------------
    ahb_apb_gpio_top dut (
        .HCLK(HCLK), .HRESETn(HRESETn),
        .HSEL(HSEL), .HADDR(HADDR), .HTRANS(HTRANS), .HWRITE(HWRITE),
        .HSIZE(HSIZE), .HWDATA(HWDATA), .HREADY(HREADY),
        .HRDATA(HRDATA), .HREADYOUT(HREADYOUT), .HRESP(HRESP),
        .gpio_in(ext_in), .gpio_out(gpio_out), .gpio_oe(gpio_oe),
        .wait_cfg(wait_cfg), .err_inject(err_inject)
    );

    // ---------------- shared tasks ----------------
    `include "ahb_tasks.vh"

    // ---------------- count completed APB writes (probe inside the DUT) ----------------
    integer apb_wr_cnt = 0;
    always @(posedge HCLK) begin
        if (HRESETn && dut.psel && dut.penable && dut.pready && dut.pwrite)
            apb_wr_cnt = apb_wr_cnt + 1;
    end

    // =========================================================================
    // Test groups
    // =========================================================================

    // ---------- official acceptance test ----------
    task run_acceptance(input [1:0] w);
        integer base_apb, base_ahb;
    begin
        $display("=== ACCEPTANCE TEST, wait_cfg=%0d ===", w);
        do_reset;
        wait_cfg = w; err_inject = 1'b0; ext_in = 8'h00;
        base_apb = apb_wr_cnt;
        base_ahb = ahb_wr_cnt;

        rd_chk(32'h00, 32'h0, "A reset: DIR = 0");
        rd_chk(32'h04, 32'h0, "A reset: OUT = 0");
        check ("A reset: no output enabled", gpio_oe, 8'h00);

        wr_ok (32'h00, 32'h0000000F);                     // DIR = 0x0F
        wr_ok (32'h04, 32'h00000005);                     // OUT = 0x05
        check ("A gpio_oe = 0x0F",          gpio_oe,  8'h0F);
        check ("A gpio_out = 0x05",         gpio_out, 8'h05);
        check ("A lower pins drive 0101",   pins[3:0], 4'b0101);

        ext_in = 8'hA0;                                   // external upper inputs
        rd_chk(32'h08, 32'h000000A5, "A IN reads 0xA5");

        wr_ok (32'h0C, 32'h00000002);                     // SET   0x02
        rd_chk(32'h04, 32'h00000007, "A OUT after SET = 0x07");
        wr_ok (32'h10, 32'h00000001);                     // CLEAR 0x01
        rd_chk(32'h04, 32'h00000006, "A OUT after CLEAR = 0x06");
        check ("A gpio_out = 0x06",         gpio_out, 8'h06);

        rd_chk(32'h0C, 32'h0, "A SET reads as 0");
        rd_chk(32'h10, 32'h0, "A CLEAR reads as 0");

        check ("A each write counted once (APB=AHB)",
               apb_wr_cnt - base_apb, ahb_wr_cnt - base_ahb);
        check ("A 4 writes -> 4 APB writes", apb_wr_cnt - base_apb, 4);
    end
    endtask

    // ---------- register behaviour, SET / CLEAR / TOGGLE ----------
    task run_regs(input [1:0] w);
    begin
        $display("=== REGISTER TESTS, wait_cfg=%0d ===", w);
        do_reset;
        wait_cfg = w; err_inject = 1'b0; ext_in = 8'h00;

        // only bits [7:0] exist, upper read bits are zero
        wr_ok (32'h00, 32'hFFFFFFFF);
        rd_chk(32'h00, 32'h000000FF, "R DIR upper bits read 0");
        wr_ok (32'h04, 32'hDEADBEEF);
        rd_chk(32'h04, 32'h000000EF, "R OUT upper bits read 0");
        wr_ok (32'h00, 32'h00);                           // all pins inputs again
        check ("R gpio_oe = 0", gpio_oe, 8'h00);

        // SET / CLEAR are atomic read-modify-write on OUT
        wr_ok (32'h04, 32'h000000F0);
        wr_ok (32'h0C, 32'h0000000F);                     // SET 0x0F
        rd_chk(32'h04, 32'h000000FF, "R SET 0x0F on F0 = FF");
        wr_ok (32'h10, 32'h000000AA);                     // CLEAR 0xAA
        rd_chk(32'h04, 32'h00000055, "R CLEAR 0xAA on FF = 55");
        wr_ok (32'h0C, 32'h00000000);                     // SET 0 changes nothing
        wr_ok (32'h10, 32'h00000000);                     // CLEAR 0 changes nothing
        rd_chk(32'h04, 32'h00000055, "R SET/CLEAR 0 no change");

        // TOGGLE (bonus): sequence of output patterns
        wr_ok (32'h00, 32'h000000FF);                     // all outputs
        wr_ok (32'h04, 32'h00000000);
        wr_ok (32'h14, 32'h00000001);
        rd_chk(32'h04, 32'h00000001, "R TOGGLE 01 -> 01");
        check ("R pins = 01", pins, 8'h01);
        wr_ok (32'h14, 32'h00000003);
        rd_chk(32'h04, 32'h00000002, "R TOGGLE 03 -> 02");
        wr_ok (32'h14, 32'h00000081);
        rd_chk(32'h04, 32'h00000083, "R TOGGLE 81 -> 83");
        wr_ok (32'h14, 32'h000000FF);
        rd_chk(32'h04, 32'h0000007C, "R TOGGLE FF -> 7C");
        check ("R pins = 7C", pins, 8'h7C);
        wr_ok (32'h14, 32'h00000000);
        rd_chk(32'h04, 32'h0000007C, "R TOGGLE 0 no change");
        rd_chk(32'h14, 32'h00000000, "R TOGGLE reads as 0");

        // pins only driven where DIR = 1 ; IN shows driven bits and inputs
        wr_ok (32'h04, 32'h000000FF);
        wr_ok (32'h00, 32'h000000F0);                     // upper nibble outputs
        ext_in = 8'h0A;
        rd_chk(32'h08, 32'h000000FA, "R IN = F0 driven | 0A input");
        check ("R gpio_oe = F0", gpio_oe, 8'hF0);
    end
    endtask

    // ---------- error responses ----------
    task run_errors(input [1:0] w);
    begin
        $display("=== ERROR TESTS, wait_cfg=%0d ===", w);
        do_reset;
        wait_cfg = w; err_inject = 1'b0; ext_in = 8'h00;
        err1_cnt = 0; err2_cnt = 0;

        wr_ok (32'h04, 32'h0000005A);                     // OUT = 0x5A

        ahb_write(32'h08, 32'h000000FF);                  // write to read-only IN
        check ("E write to IN -> ERROR", last_resp, 1);
        rd_chk(32'h04, 32'h0000005A, "E OUT unchanged after IN write");

        ahb_read(32'h18);                                 // unmapped register
        check ("E read  0x18 -> ERROR", last_resp, 1);

        ahb_write(32'h20, 32'h00000001);                  // outside GPIO range
        check ("E write 0x20 -> ERROR", last_resp, 1);

        err_inject = 1'b1;                                // injected peripheral error
        ahb_write(32'h04, 32'h000000FF);
        check ("E injected write -> ERROR", last_resp, 1);
        ahb_read(32'h04);
        check ("E injected read  -> ERROR", last_resp, 1);
        err_inject = 1'b0;
        rd_chk(32'h04, 32'h0000005A, "E OUT unchanged after injected err");

        check ("E error cycle 1 count (HREADY=0)", err1_cnt, 5);
        check ("E error cycle 2 count (HREADY=1)", err2_cnt, 5);

        // bus must work normally after errors
        wr_ok (32'h04, 32'h0000003C);
        rd_chk(32'h04, 32'h0000003C, "E recovery write/read");
    end
    endtask

    // ---------- pipelined traffic through the whole chain ----------
    task run_pipelined(input [1:0] w);
        integer base_apb, base_ahb;
    begin
        $display("=== PIPELINED TESTS, wait_cfg=%0d ===", w);
        do_reset;
        wait_cfg = w; err_inject = 1'b0; ext_in = 8'h00;
        base_apb = apb_wr_cnt;
        base_ahb = ahb_wr_cnt;

        pa[0] = 32'h00; pd[0] = 32'hFF;                   // DIR   = FF
        pa[1] = 32'h04; pd[1] = 32'h3C;                   // OUT   = 3C
        pa[2] = 32'h0C; pd[2] = 32'h03;                   // SET   03 -> 3F
        pa[3] = 32'h10; pd[3] = 32'h0F;                   // CLEAR 0F -> 30
        ahb_pipe_writes(4);

        pa[0] = 32'h00; pa[1] = 32'h04; pa[2] = 32'h08;
        ahb_pipe_reads(3);
        check ("P pipelined read DIR", prd[0], 32'h000000FF);
        check ("P pipelined read OUT", prd[1], 32'h00000030);
        check ("P pipelined read IN",  prd[2], 32'h00000030);
        check ("P gpio_out = 0x30",    gpio_out, 8'h30);
        check ("P APB writes = AHB writes", apb_wr_cnt - base_apb, ahb_wr_cnt - base_ahb);
    end
    endtask

    // =========================================================================
    // Main sequence
    // =========================================================================
    initial begin
        $dumpfile("traces/top.vcd");
        $dumpvars(0, tb_top);

        run_acceptance(2'd0);
        run_acceptance(2'd3);

        run_regs(2'd0);
        run_regs(2'd3);

        run_errors(2'd0);
        run_errors(2'd3);

        run_pipelined(2'd0);
        run_pipelined(2'd3);

        finish_tests;
    end

    // ---------------- watchdog ----------------
    initial begin
        #5000000;
        $display("FAIL: simulation timeout");
        $display("TESTS FAILED: timeout");
        $finish;
    end

endmodule