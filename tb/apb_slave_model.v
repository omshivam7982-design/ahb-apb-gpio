// =============================================================================
// apb_slave_model.v   (testbench only - not synthesizable)
//
// Simple APB3 slave used to test the bridge on its own (before the GPIO exists).
//   - 8 words of memory, indexed by PADDR[4:2]
//   - wait_cfg   : 0..3 wait states in the ACCESS phase
//   - err_inject : PSLVERR is returned (and the write is NOT stored)
//   - counters   : write_count / read_count count COMPLETED APB transfers
//   - last_waits : number of wait states seen in the last completed transfer
//   - proto_err  : sticky flag, set if the bridge breaks an APB3 rule:
//        * PENABLE without PSEL
//        * PENABLE high without a preceding SETUP cycle
//        * SETUP phase lasting more than one cycle
//        * PADDR / PWRITE / PWDATA changing while waiting for PREADY
// =============================================================================
`timescale 1ns/1ps
module apb_slave_model (
    input  wire        PCLK,
    input  wire        PRESETn,
    input  wire        PSEL,
    input  wire        PENABLE,
    input  wire        PWRITE,
    input  wire [31:0] PADDR,
    input  wire [31:0] PWDATA,
    output wire [31:0] PRDATA,
    output wire        PREADY,
    output wire        PSLVERR,

    input  wire [1:0]  wait_cfg,
    input  wire        err_inject,

    output reg  [31:0] write_count,
    output reg  [31:0] read_count,
    output reg  [3:0]  last_waits,
    output reg         proto_err
);

    reg [31:0] mem [0:7];
    integer    k;
    initial begin
        for (k = 0; k < 8; k = k + 1)
            mem[k] = 32'h0;
    end

    wire access = PSEL && PENABLE;

    // ---------------- wait-state generator ----------------
    reg [1:0] wait_cnt;
    always @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn)
            wait_cnt <= 2'd0;
        else if (PSEL && !PENABLE)
            wait_cnt <= wait_cfg;
        else if (access && (wait_cnt != 2'd0))
            wait_cnt <= wait_cnt - 2'd1;
    end

    assign PREADY  = !access || (wait_cnt == 2'd0);
    assign PSLVERR = access && PREADY && err_inject;
    assign PRDATA  = mem[PADDR[4:2]];

    // ---------------- counters, memory, protocol checker ----------------
    reg        prev_psel, prev_penable, prev_pready, prev_pwrite;
    reg [31:0] prev_paddr, prev_pwdata;
    reg [3:0]  wcnt;

    wire prev_setup = prev_psel && !prev_penable;                 // last cycle was SETUP
    wire prev_wait  = prev_psel &&  prev_penable && !prev_pready; // last cycle was a wait state

    always @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) begin
            write_count  <= 32'd0;
            read_count   <= 32'd0;
            last_waits   <= 4'd0;
            wcnt         <= 4'd0;
            proto_err    <= 1'b0;
            prev_psel    <= 1'b0;
            prev_penable <= 1'b0;
            prev_pready  <= 1'b1;
            prev_pwrite  <= 1'b0;
            prev_paddr   <= 32'd0;
            prev_pwdata  <= 32'd0;
        end else begin
            // ---- transfer completion ----
            if (access && PREADY) begin
                if (PWRITE) begin
                    write_count <= write_count + 32'd1;
                    if (!err_inject)
                        mem[PADDR[4:2]] <= PWDATA;
                end else begin
                    read_count <= read_count + 32'd1;
                end
                last_waits <= wcnt;
                wcnt       <= 4'd0;
            end else if (access) begin
                wcnt <= wcnt + 4'd1;
            end

            // ---- APB protocol checks ----
            if (PENABLE && !PSEL)
                proto_err <= 1'b1;
            if (PENABLE && !(prev_setup || prev_wait))
                proto_err <= 1'b1;
            if (PSEL && !PENABLE && prev_setup)
                proto_err <= 1'b1;
            if (prev_wait) begin
                if (!PSEL || !PENABLE || (PADDR !== prev_paddr) ||
                    (PWRITE !== prev_pwrite) ||
                    (PWRITE && (PWDATA !== prev_pwdata)))
                    proto_err <= 1'b1;
            end

            prev_psel    <= PSEL;
            prev_penable <= PENABLE;
            prev_pready  <= PREADY;
            prev_pwrite  <= PWRITE;
            prev_paddr   <= PADDR;
            prev_pwdata  <= PWDATA;
        end
    end

endmodule
