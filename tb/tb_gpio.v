// =============================================================================
// tb_gpio.v   (Person B)
// Self-checking unit testbench for gpio_apb. An APB master is modelled with
// tasks, so the GPIO block is tested WITHOUT the AHB bridge.
//
// Tests
//   G1  reset values                      G2  write/read DIR and OUT
//   G3  DIR=0x0F, OUT=0x05 -> pins 0101   G4  upper inputs 0xA0 -> IN = 0xA5
//   G5  SET 0x02, CLEAR 0x01 -> OUT=0x06  G6  SET/CLEAR/TOGGLE read 0, upper bits 0
//   G7  PSLVERR cases, no side effects    G8  wait states 0..3: write acts once
//   G9  TOGGLE sequence (bonus)
//
// Run (from the project root, Windows PowerShell):
//   iverilog -g2012 -o sim\gpio.vvp rtl\gpio_apb.v tb\tb_gpio.v
//   vvp sim\gpio.vvp
// =============================================================================
`timescale 1ns/1ps
module tb_gpio;

    // ---------------- APB master signals ----------------
    reg         PCLK    = 1'b0;
    reg         PRESETn = 1'b0;
    reg         PSEL    = 1'b0;
    reg         PENABLE = 1'b0;
    reg         PWRITE  = 1'b0;
    reg  [31:0] PADDR   = 32'd0;
    reg  [31:0] PWDATA  = 32'd0;
    wire [31:0] PRDATA;
    wire        PREADY;
    wire        PSLVERR;

    // ---------------- GPIO side / test hooks ----------------
    reg  [7:0]  ext_in     = 8'h00;
    wire [7:0]  gpio_out, gpio_oe;
    reg  [1:0]  wait_cfg   = 2'd0;
    reg         err_inject = 1'b0;

    wire [7:0]  pins = (gpio_oe & gpio_out) | (~gpio_oe & ext_in);

    always #5 PCLK = ~PCLK;               // 100 MHz

    gpio_apb dut (
        .PCLK(PCLK), .PRESETn(PRESETn),
        .PSEL(PSEL), .PENABLE(PENABLE), .PWRITE(PWRITE),
        .PADDR(PADDR), .PWDATA(PWDATA), .PRDATA(PRDATA),
        .PREADY(PREADY), .PSLVERR(PSLVERR),
        .gpio_in(ext_in), .gpio_out(gpio_out), .gpio_oe(gpio_oe),
        .wait_cfg(wait_cfg), .err_inject(err_inject)
    );

    // ---------------- bookkeeping ----------------
    integer errors    = 0;
    integer wr_en_cnt = 0;       // cycles in which the register-write strobe fired
    integer last_waits;          // wait states seen in the last transfer
    reg         last_err;        // PSLVERR of the last transfer
    reg  [31:0] last_rdata;      // PRDATA of the last read

    always @(posedge PCLK) begin
        if (PRESETn && dut.wr_en)
            wr_en_cnt = wr_en_cnt + 1;
    end

    // ---------------- helpers ----------------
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

    task do_reset;
    begin
        @(posedge PCLK); #1;
        PRESETn = 1'b0; PSEL = 1'b0; PENABLE = 1'b0; PWRITE = 1'b0;
        repeat (3) @(posedge PCLK);
        #1 PRESETn = 1'b1;
        repeat (2) @(posedge PCLK);
        #1;
    end
    endtask

    // ---------------- APB master tasks ----------------
    // SETUP cycle, then ACCESS cycles until PREADY; sampled at the falling edge.
    task apb_write(input [31:0] addr, input [31:0] data);
    begin
        last_waits = 0;
        @(posedge PCLK); #1;
        PSEL = 1'b1; PENABLE = 1'b0; PWRITE = 1'b1; PADDR = addr; PWDATA = data;
        @(posedge PCLK); #1;
        PENABLE = 1'b1;
        @(negedge PCLK);
        while (!PREADY) begin
            last_waits = last_waits + 1;
            @(negedge PCLK);
        end
        last_err = PSLVERR;
        @(posedge PCLK); #1;
        PSEL = 1'b0; PENABLE = 1'b0; PWRITE = 1'b0;
    end
    endtask

    task apb_read(input [31:0] addr);
    begin
        last_waits = 0;
        @(posedge PCLK); #1;
        PSEL = 1'b1; PENABLE = 1'b0; PWRITE = 1'b0; PADDR = addr;
        @(posedge PCLK); #1;
        PENABLE = 1'b1;
        @(negedge PCLK);
        while (!PREADY) begin
            last_waits = last_waits + 1;
            @(negedge PCLK);
        end
        last_rdata = PRDATA;
        last_err   = PSLVERR;
        @(posedge PCLK); #1;
        PSEL = 1'b0; PENABLE = 1'b0;
    end
    endtask

    // write that must succeed (no PSLVERR)
    task wr_ok(input [31:0] addr, input [31:0] data);
    begin
        apb_write(addr, data);
        if (last_err !== 1'b0) begin
            $display("FAIL: write %h <- %h gave PSLVERR (t=%0t)", addr, data, $time);
            errors = errors + 1;
        end
    end
    endtask

    // read that must succeed and return the expected value
    task rd_chk(input [31:0] addr, input [31:0] exp, input [8*40-1:0] name);
    begin
        apb_read(addr);
        if (last_err !== 1'b0) begin
            $display("FAIL: %0s read %h gave PSLVERR (t=%0t)", name, addr, $time);
            errors = errors + 1;
        end
        check(name, last_rdata, exp);
    end
    endtask

    // =========================================================================
    // Main sequence
    // =========================================================================
    integer j, base_en;

    initial begin
        $dumpfile("traces/gpio.vcd");
        $dumpvars(0, tb_gpio);

        do_reset;

        // ---------- G1: reset values ----------
        $display("--- G1: reset values");
        rd_chk(32'h00, 32'h0, "G1 DIR resets to 0");
        rd_chk(32'h04, 32'h0, "G1 OUT resets to 0");
        check ("G1 gpio_oe = 0",  gpio_oe,  8'h00);
        check ("G1 gpio_out = 0", gpio_out, 8'h00);

        // ---------- G2: write / read back ----------
        $display("--- G2: DIR and OUT write/read");
        wr_ok (32'h00, 32'h000000A5);
        rd_chk(32'h00, 32'h000000A5, "G2 DIR readback");
        wr_ok (32'h04, 32'h0000005A);
        rd_chk(32'h04, 32'h0000005A, "G2 OUT readback");
        do_reset;

        // ---------- G3: lower pins drive 0101 ----------
        $display("--- G3: DIR=0x0F, OUT=0x05");
        wr_ok (32'h00, 32'h0000000F);
        wr_ok (32'h04, 32'h00000005);
        check ("G3 gpio_oe = 0x0F",       gpio_oe,   8'h0F);
        check ("G3 gpio_out = 0x05",      gpio_out,  8'h05);
        check ("G3 lower pins drive 0101", pins[3:0], 4'b0101);

        // ---------- G4: IN sample ----------
        $display("--- G4: external upper inputs 0xA0");
        ext_in = 8'hA0;
        rd_chk(32'h08, 32'h000000A5, "G4 IN reads 0xA5");

        // ---------- G5: SET then CLEAR ----------
        $display("--- G5: SET 0x02, CLEAR 0x01");
        wr_ok (32'h0C, 32'h00000002);
        rd_chk(32'h04, 32'h00000007, "G5 OUT after SET");
        wr_ok (32'h10, 32'h00000001);
        rd_chk(32'h04, 32'h00000006, "G5 OUT after CLEAR");
        check ("G5 gpio_out = 0x06", gpio_out, 8'h06);

        // ---------- G6: write-one registers read 0, upper bits 0 ----------
        $display("--- G6: read-as-zero and upper bits");
        rd_chk(32'h0C, 32'h0, "G6 SET reads 0");
        rd_chk(32'h10, 32'h0, "G6 CLEAR reads 0");
        rd_chk(32'h14, 32'h0, "G6 TOGGLE reads 0");
        wr_ok (32'h00, 32'hFFFFFFFF);
        rd_chk(32'h00, 32'h000000FF, "G6 DIR upper bits read 0");
        wr_ok (32'h04, 32'hDEADBEEF);
        rd_chk(32'h04, 32'h000000EF, "G6 OUT upper bits read 0");
        do_reset;

        // ---------- G7: PSLVERR cases, no side effects ----------
        $display("--- G7: PSLVERR");
        wr_ok (32'h04, 32'h0000005A);                       // OUT = 0x5A

        apb_write(32'h08, 32'h000000FF);                    // write to read-only IN
        check ("G7 write to IN -> PSLVERR", last_err, 1);
        apb_read (32'h18);                                  // unmapped register
        check ("G7 read 0x18 -> PSLVERR",   last_err, 1);
        apb_write(32'h20, 32'h00000001);                    // outside GPIO range
        check ("G7 write 0x20 -> PSLVERR",  last_err, 1);
        apb_write(32'h05, 32'h00000001);                    // not word aligned
        check ("G7 misaligned -> PSLVERR",  last_err, 1);

        err_inject = 1'b1;                                  // injected error
        apb_write(32'h04, 32'h000000FF);
        check ("G7 injected write -> PSLVERR", last_err, 1);
        apb_read (32'h04);
        check ("G7 injected read  -> PSLVERR", last_err, 1);
        err_inject = 1'b0;

        rd_chk(32'h04, 32'h0000005A, "G7 OUT unchanged after errors");
        wr_ok (32'h04, 32'h0000003C);
        rd_chk(32'h04, 32'h0000003C, "G7 normal write works again");
        do_reset;

        // ---------- G8: wait states, each write acts exactly once ----------
        $display("--- G8: wait states 0..3");
        wr_ok (32'h00, 32'h000000FF);                       // all outputs
        wr_ok (32'h04, 32'h00000000);
        for (j = 0; j < 4; j = j + 1) begin
            wait_cfg = j;
            base_en  = wr_en_cnt;
            wr_ok(32'h14, 32'h00000001);                    // TOGGLE bit 0
            check ("G8 wait states inserted",       last_waits, j);
            check ("G8 write strobe fired once",    wr_en_cnt - base_en, 1);
            rd_chk(32'h04, (j + 1) & 1, "G8 OUT toggled exactly once");
        end
        wait_cfg = 2'd0;
        do_reset;

        // ---------- G9: TOGGLE sequence (bonus) ----------
        $display("--- G9: TOGGLE sequence");
        wr_ok (32'h00, 32'h000000FF);
        wr_ok (32'h04, 32'h00000000);
        wr_ok (32'h14, 32'h00000001);
        rd_chk(32'h04, 32'h00000001, "G9 toggle 01 -> 01");
        check ("G9 pins = 01", pins, 8'h01);
        wr_ok (32'h14, 32'h00000003);
        rd_chk(32'h04, 32'h00000002, "G9 toggle 03 -> 02");
        wr_ok (32'h14, 32'h00000081);
        rd_chk(32'h04, 32'h00000083, "G9 toggle 81 -> 83");
        wr_ok (32'h14, 32'h000000FF);
        rd_chk(32'h04, 32'h0000007C, "G9 toggle FF -> 7C");
        check ("G9 pins = 7C", pins, 8'h7C);
        wr_ok (32'h14, 32'h00000000);
        rd_chk(32'h04, 32'h0000007C, "G9 toggle 0 changes nothing");

        // ---------- summary ----------
        $display("------------------------------------------------");
        if (errors == 0)
            $display("ALL TESTS PASSED");
        else
            $display("TESTS FAILED: %0d error(s)", errors);
        $display("------------------------------------------------");
        $finish;
    end

    // ---------------- watchdog ----------------
    initial begin
        #2000000;
        $display("FAIL: simulation timeout");
        $display("TESTS FAILED: timeout");
        $finish;
    end

endmodule