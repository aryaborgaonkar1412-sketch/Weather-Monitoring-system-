`timescale 1ns / 1ps
//==============================================================================
// Module      : top_weather   (TOP LEVEL - set as top in Vivado)
// Project     : FPGA-Based Environmental Weather Monitoring System
// Target      : Digilent Basys 3 (Artix-7 XC7A35T-1CPG236C)
//
// Description :
//   Structural wrapper. Connects board I/O to:
//     u_clk_en : clk_enable   -> 10 Hz / 1 kHz enables + 1 Hz heartbeat
//     u_fsm    : fsm_weather  -> control, math, fan, status LEDs
//     u_seg    : seg_driver   -> 4-digit multiplexed display
//
//   I/O summary:
//     sw[7:0]   Temperature input (0-50 C)
//     sw[15:8]  Humidity input    (0-100 %)
//     btnC      Reset
//     btnR      Read sensor
//     btnL      Fault (press again to clear)
//     btnU      Toggle display: [Temp][Hum] <-> [HeatIdx][Hum]
//     led[7:0]  Status (see fsm_weather)
//     led[14:8] Unused (driven low)
//     led[15]   1 Hz heartbeat
//     an/seg/dp 7-segment display (active low)
//==============================================================================
module top_weather (
    input  wire        clk,     // 100 MHz oscillator (W5)
    input  wire [15:0] sw,      // slide switches
    input  wire        btnC,    // reset
    input  wire        btnU,    // display-mode toggle
    input  wire        btnL,    // fault
    input  wire        btnR,    // read sensor
    output wire [15:0] led,     // user LEDs
    output wire [6:0]  seg,     // segment cathodes {g,f,e,d,c,b,a}, active low
    output wire        dp,      // decimal point, active low
    output wire [3:0]  an       // digit anodes, active low (an[3] = far left)
);

    //--------------------------------------------------------------------------
    // Reset synchroniser: BTNC is asynchronous; pass it through 2 flip-flops
    // so every module sees a clean synchronous, active-high reset.
    //--------------------------------------------------------------------------
    reg [1:0] rst_sync = 2'b11;   // power-up in reset
    wire      rst      = rst_sync[1];

    always @(posedge clk) begin
        rst_sync <= {rst_sync[0], btnC};
    end

    //--------------------------------------------------------------------------
    // Interconnect
    //--------------------------------------------------------------------------
    wire       tick_10hz;
    wire       tick_1khz;
    wire       heartbeat;

    wire [7:0] temp_val;
    wire [7:0] hum_val;
    wire [7:0] hi_val;
    wire       disp_mode;
    wire       fault_flag;
    wire [7:0] status_led;

    //--------------------------------------------------------------------------
    // Clock enable generator
    //--------------------------------------------------------------------------
    clk_enable #(
        .DIV_10HZ  (10_000_000),
        .DIV_1KHZ  (100_000),
        .DIV_HBEAT (50_000_000)
    ) u_clk_en (
        .clk       (clk),
        .rst       (rst),
        .tick_10hz (tick_10hz),
        .tick_1khz (tick_1khz),
        .heartbeat (heartbeat)
    );

    //--------------------------------------------------------------------------
    // Weather monitoring state machine
    //--------------------------------------------------------------------------
    fsm_weather #(
        .DWELL_TICKS   (5),          // 0.5 s per state
        .DEBOUNCE_CYCS (1_000_000)   // 10 ms
    ) u_fsm (
        .clk        (clk),
        .rst        (rst),
        .tick_10hz  (tick_10hz),
        .btn_read   (btnR),
        .btn_fault  (btnL),
        .btn_mode   (btnU),
        .sw_temp    (sw[7:0]),
        .sw_hum     (sw[15:8]),
        .temp_out   (temp_val),
        .hum_out    (hum_val),
        .hi_out     (hi_val),
        .disp_mode  (disp_mode),
        .fault_flag (fault_flag),
        .status_led (status_led)
    );

    //--------------------------------------------------------------------------
    // 7-segment display driver
    //   Left pair  (AN3/AN2): Temperature, or Heat Index when disp_mode = 1
    //   Right pair (AN1/AN0): Humidity
    //--------------------------------------------------------------------------
    seg_driver u_seg (
        .clk       (clk),
        .rst       (rst),
        .tick_1khz (tick_1khz),
        .left_val  (disp_mode ? hi_val : temp_val),
        .right_val (hum_val),
        .mode_hi   (disp_mode),
        .fault     (fault_flag),
        .an        (an),
        .seg       (seg),
        .dp        (dp)
    );

    //--------------------------------------------------------------------------
    // LED assignment
    //--------------------------------------------------------------------------
    assign led[7:0]  = status_led;   // LD0..LD7 status
    assign led[14:8] = 7'b0;         // unused
    assign led[15]   = heartbeat;    // LD15 1 Hz heartbeat

endmodule
