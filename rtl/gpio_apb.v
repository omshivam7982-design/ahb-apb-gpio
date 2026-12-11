// =============================================================================
// gpio_apb.v
// APB3 slave: 8-bit GPIO peripheral (base address 0x0000, bits [7:0] used)
//
// Register map (word aligned):
//   0x00 DIR    R/W   1 = pin is an output
//   0x04 OUT    R/W   output data
//   0x08 IN     R     pin sample (writes cause PSLVERR)
//   0x0C SET    W1    each written 1 sets   OUT bit     (reads as 0)
//   0x10 CLEAR  W1    each written 1 clears OUT bit     (reads as 0)
//   0x14 TOGGLE W1    each written 1 toggles OUT bit    (reads as 0)  [bonus]
//
// Reset: DIR = 0, OUT = 0. Upper read bits [31:8] are always 0.
//
// Pins:
//   gpio_out = OUT, gpio_oe = DIR  (drive pin from OUT only where DIR = 1)
//   IN sample = output pins read back the driven value, input pins read gpio_in
//
// PSLVERR is raised (only in the completing ACCESS cycle) for:
//   - an address outside 0x00..0x14, or a non-word-aligned address
//   - a write to the read-only IN register
//   - err_inject = 1 (test hook)
// An access that errors has NO side effect on the registers.
//
// Test hooks (leave at 0 for normal operation):
//   wait_cfg   : number of APB wait states (0..3) inserted in the ACCESS phase
//   err_inject : force PSLVERR on completing accesses while held high
// =============================================================================
module gpio_apb (
    input  wire        PCLK,
    input  wire        PRESETn,

    // APB3 slave interface
    input  wire        PSEL,
    input  wire        PENABLE,
    input  wire        PWRITE,
    input  wire [31:0] PADDR,
    input  wire [31:0] PWDATA,
    output reg  [31:0] PRDATA,
    output wire        PREADY,
    output wire        PSLVERR,

    // GPIO pins
    input  wire [7:0]  gpio_in,
    output wire [7:0]  gpio_out,
    output wire [7:0]  gpio_oe,

    // Test hooks
    input  wire [1:0]  wait_cfg,
    input  wire        err_inject
);

    // Word offsets (PADDR[4:2])
    localparam [2:0] R_DIR    = 3'd0;
    localparam [2:0] R_OUT    = 3'd1;
    localparam [2:0] R_IN     = 3'd2;
    localparam [2:0] R_SET    = 3'd3;
    localparam [2:0] R_CLEAR  = 3'd4;
    localparam [2:0] R_TOGGLE = 3'd5;

    reg [7:0] dir_r;
    reg [7:0] out_r;

    // -------------------------------------------------------------------------
    // Address decode
    // -------------------------------------------------------------------------
    wire [2:0] off        = PADDR[4:2];
    wire       addr_ok    = (PADDR[31:5] == 27'd0) &&   // inside 0x00..0x1F
                            (PADDR[1:0]  == 2'b00) &&   // word aligned
                            (off <= R_TOGGLE);          // 0x00..0x14 only

    wire       access     = PSEL && PENABLE;            // APB access phase

    // -------------------------------------------------------------------------
    // Wait-state generator
    // Counter is loaded in the SETUP phase and counts down in ACCESS.
    // PREADY = 1 when it reaches 0, giving exactly wait_cfg wait states.
    // -------------------------------------------------------------------------
    reg [1:0] wait_cnt;

    always @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn)
            wait_cnt <= 2'd0;
        else if (PSEL && !PENABLE)
            wait_cnt <= wait_cfg;                       // SETUP: load
        else if (access && (wait_cnt != 2'd0))
            wait_cnt <= wait_cnt - 2'd1;                // ACCESS: count down
    end

    assign PREADY = !access || (wait_cnt == 2'd0);

    // -------------------------------------------------------------------------
    // Error detection (valid in the completing cycle)
    // -------------------------------------------------------------------------
    wire bad_access = !addr_ok || (PWRITE && (off == R_IN)) || err_inject;

    assign PSLVERR  = access && PREADY && bad_access;

    // -------------------------------------------------------------------------
    // Register writes: exactly one cycle per transfer (completing cycle),
    // so SET / CLEAR / TOGGLE act once even with wait states.
    // -------------------------------------------------------------------------
    wire wr_en = access && PREADY && PWRITE && !bad_access;

    always @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) begin
            dir_r <= 8'd0;
            out_r <= 8'd0;
        end else if (wr_en) begin
            case (off)
                R_DIR:    dir_r <= PWDATA[7:0];
                R_OUT:    out_r <= PWDATA[7:0];
                R_SET:    out_r <= out_r |  PWDATA[7:0];   // atomic set
                R_CLEAR:  out_r <= out_r & ~PWDATA[7:0];   // atomic clear
                R_TOGGLE: out_r <= out_r ^  PWDATA[7:0];   // atomic toggle (bonus)
                default:  ;                                // R_IN not writable
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Pins
    // -------------------------------------------------------------------------
    assign gpio_out = out_r;
    assign gpio_oe  = dir_r;

    // Pin sample: driven pins show OUT, undriven pins show the external input
    wire [7:0] pin_sample = (out_r & dir_r) | (gpio_in & ~dir_r);

    // -------------------------------------------------------------------------
    // Register reads (combinational on PADDR)
    // -------------------------------------------------------------------------
    always @(*) begin
        PRDATA = 32'd0;
        if (addr_ok) begin
            case (off)
                R_DIR:   PRDATA = {24'd0, dir_r};
                R_OUT:   PRDATA = {24'd0, out_r};
                R_IN:    PRDATA = {24'd0, pin_sample};
                default: PRDATA = 32'd0;   // SET / CLEAR / TOGGLE read as 0
            endcase
        end
    end

endmodule