// =============================================================================
// ahb_apb_gpio_top.v
// Top level: AHB-Lite slave port -> AHB-to-APB bridge -> APB GPIO peripheral
//
// Notes:
//  - HREADY is the bus-wide ready input. In a one-slave system (like the
//    testbench) connect it to HREADYOUT.
//  - PCLK = HCLK, PRESETn = HRESETn.
//  - wait_cfg / err_inject are test hooks passed to the GPIO block.
// =============================================================================
module ahb_apb_gpio_top (
    // AHB-Lite slave port
    input  wire        HCLK,
    input  wire        HRESETn,
    input  wire        HSEL,
    input  wire [31:0] HADDR,
    input  wire [1:0]  HTRANS,
    input  wire        HWRITE,
    input  wire [2:0]  HSIZE,
    input  wire [31:0] HWDATA,
    input  wire        HREADY,
    output wire [31:0] HRDATA,
    output wire        HREADYOUT,
    output wire        HRESP,

    // GPIO pins
    input  wire [7:0]  gpio_in,
    output wire [7:0]  gpio_out,
    output wire [7:0]  gpio_oe,

    // Test hooks
    input  wire [1:0]  wait_cfg,
    input  wire        err_inject
);

    // Internal APB bus
    wire [31:0] paddr;
    wire        psel;
    wire        penable;
    wire        pwrite;
    wire [31:0] pwdata;
    wire [31:0] prdata;
    wire        pready;
    wire        pslverr;

    ahb_apb_bridge u_bridge (
        .HCLK      (HCLK),
        .HRESETn   (HRESETn),
        .HSEL      (HSEL),
        .HADDR     (HADDR),
        .HTRANS    (HTRANS),
        .HWRITE    (HWRITE),
        .HSIZE     (HSIZE),
        .HWDATA    (HWDATA),
        .HREADY    (HREADY),
        .HRDATA    (HRDATA),
        .HREADYOUT (HREADYOUT),
        .HRESP     (HRESP),
        .PADDR     (paddr),
        .PSEL      (psel),
        .PENABLE   (penable),
        .PWRITE    (pwrite),
        .PWDATA    (pwdata),
        .PRDATA    (prdata),
        .PREADY    (pready),
        .PSLVERR   (pslverr)
    );

    gpio_apb u_gpio (
        .PCLK       (HCLK),
        .PRESETn    (HRESETn),
        .PSEL       (psel),
        .PENABLE    (penable),
        .PWRITE     (pwrite),
        .PADDR      (paddr),
        .PWDATA     (pwdata),
        .PRDATA     (prdata),
        .PREADY     (pready),
        .PSLVERR    (pslverr),
        .gpio_in    (gpio_in),
        .gpio_out   (gpio_out),
        .gpio_oe    (gpio_oe),
        .wait_cfg   (wait_cfg),
        .err_inject (err_inject)
    );

endmodule