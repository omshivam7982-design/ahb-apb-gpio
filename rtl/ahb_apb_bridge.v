// =============================================================================
// ahb_apb_bridge.v
// Single-clock AHB-Lite slave  ->  APB3 master bridge
//
// - Accepts only selected NONSEQ transfers (HSEL & HTRANS==2'b10 & HREADY)
// - All transfers are treated as aligned 32-bit words (HSIZE is not checked)
// - Stalls the AHB master (HREADYOUT=0) while the APB transfer runs
// - APB wait states: ACCESS phase is held until PREADY=1
// - PSLVERR -> two-cycle AHB ERROR response:
//       cycle 1: HRESP=1, HREADYOUT=0
//       cycle 2: HRESP=1, HREADYOUT=1
//
// State flow:
//   IDLE --accept--> DATA --> SETUP --> ACCESS --(PREADY & !PSLVERR)--> IDLE
//                                          |
//                                          +--(PREADY & PSLVERR)--> ERR1 --> ERR2 --> IDLE
//   IDLE and ERR2 are "response" cycles (HREADYOUT=1) and may accept a new
//   request, which gives back-to-back transfers.
//
// PCLK = HCLK and PRESETn = HRESETn (single clock domain).
// =============================================================================
module ahb_apb_bridge (
    // ---------------- AHB-Lite slave side ----------------
    input  wire        HCLK,
    input  wire        HRESETn,
    input  wire        HSEL,
    input  wire [31:0] HADDR,
    input  wire [1:0]  HTRANS,
    input  wire        HWRITE,
    input  wire [2:0]  HSIZE,      // not used: only aligned 32-bit supported
    input  wire [31:0] HWDATA,
    input  wire        HREADY,     // bus-wide ready (= HREADYOUT in a 1-slave system)
    output wire [31:0] HRDATA,
    output wire        HREADYOUT,
    output wire        HRESP,

    // ---------------- APB3 master side ----------------
    output wire [31:0] PADDR,
    output wire        PSEL,
    output wire        PENABLE,
    output wire        PWRITE,
    output wire [31:0] PWDATA,
    input  wire [31:0] PRDATA,
    input  wire        PREADY,
    input  wire        PSLVERR
);

    // -------------------------------------------------------------------------
    // State encoding
    // -------------------------------------------------------------------------
    localparam [2:0] S_IDLE   = 3'd0;  // response cycle / waiting for request
    localparam [2:0] S_DATA   = 3'd1;  // capture HWDATA (AHB data phase)
    localparam [2:0] S_SETUP  = 3'd2;  // APB setup phase  (PSEL=1, PENABLE=0)
    localparam [2:0] S_ACCESS = 3'd3;  // APB access phase (PSEL=1, PENABLE=1)
    localparam [2:0] S_ERR1   = 3'd4;  // AHB error response, first cycle
    localparam [2:0] S_ERR2   = 3'd5;  // AHB error response, second cycle

    reg [2:0]  state, next_state;

    // Latched request information (kept stable for the whole APB transfer)
    reg [31:0] addr_r;
    reg        write_r;
    reg [31:0] wdata_r;
    reg [31:0] rdata_r;

    // -------------------------------------------------------------------------
    // Request detection
    // A new request is taken only in a response cycle (HREADYOUT=1) and only
    // when the AHB bus says the previous transfer is complete (HREADY=1).
    // -------------------------------------------------------------------------
    wire resp_cycle = (state == S_IDLE) || (state == S_ERR2);
    wire accept     = resp_cycle && HSEL && (HTRANS == 2'b10) && HREADY;

    // -------------------------------------------------------------------------
    // Next-state logic
    // -------------------------------------------------------------------------
    always @(*) begin
        next_state = state;
        case (state)
            S_IDLE:   next_state = accept ? S_DATA : S_IDLE;
            S_DATA:   next_state = S_SETUP;
            S_SETUP:  next_state = S_ACCESS;
            S_ACCESS: begin
                if (PREADY)
                    next_state = PSLVERR ? S_ERR1 : S_IDLE;   // else: wait state
            end
            S_ERR1:   next_state = S_ERR2;
            S_ERR2:   next_state = accept ? S_DATA : S_IDLE;
            default:  next_state = S_IDLE;
        endcase
    end

    // -------------------------------------------------------------------------
    // State and data registers
    // -------------------------------------------------------------------------
    always @(posedge HCLK or negedge HRESETn) begin
        if (!HRESETn) begin
            state   <= S_IDLE;
            addr_r  <= 32'd0;
            write_r <= 1'b0;
            wdata_r <= 32'd0;
            rdata_r <= 32'd0;
        end else begin
            state <= next_state;

            // AHB address phase: latch address and direction
            if (accept) begin
                addr_r  <= HADDR;
                write_r <= HWRITE;
            end

            // AHB data phase of a write: HWDATA is valid one cycle after the
            // address phase, i.e. in the DATA state
            if (state == S_DATA)
                wdata_r <= HWDATA;

            // APB read data is sampled when the transfer completes
            if (state == S_ACCESS && PREADY)
                rdata_r <= PRDATA;
        end
    end

    // -------------------------------------------------------------------------
    // Outputs (depend only on registers -> glitch-free Moore outputs)
    // -------------------------------------------------------------------------
    assign HREADYOUT = (state == S_IDLE) || (state == S_ERR2);
    assign HRESP     = (state == S_ERR1) || (state == S_ERR2);
    assign HRDATA    = rdata_r;

    assign PSEL      = (state == S_SETUP) || (state == S_ACCESS);
    assign PENABLE   = (state == S_ACCESS);
    assign PADDR     = addr_r;
    assign PWRITE    = write_r;
    assign PWDATA    = wdata_r;

endmodule