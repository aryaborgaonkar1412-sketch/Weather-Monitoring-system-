timescale 1ns / 1ps
//==============================================================================
// Module      : clk_enable
// Project     : FPGA-Based Environmental Weather Monitoring System
// Target      : Digilent Basys 3 (Artix-7 XC7A35T-1CPG236C)
// Clock       : 100 MHz system clock
//
// Description :
//   Generates single-cycle clock-ENABLE pulses from the 100 MHz system clock.
//   No derived/divided clocks are created - every register in the design runs
//   on the single 100 MHz clock and simply qualifies its logic with an enable.
//   This keeps the design on one clock domain (no CDC, clean timing closure).
//
//   Outputs:
//     tick_10hz  : 1-cycle pulse every 10,000,000 cycles  (100 ms) -> FSM
//     tick_1khz  : 1-cycle pulse every    100,000 cycles  (  1 ms) -> 7-seg mux
//     heartbeat  : square wave toggling every 50,000,000 cycles   -> 1 Hz LED
//
//   All divide ratios are parameters so the module can be shrunk for
//   behavioural simulation (e.g. DIV_10HZ = 10) without editing the RTL.
//==============================================================================
module clk_enable #(
    parameter integer DIV_10HZ  = 10_000_000,  // 100 MHz / 10 Hz
    parameter integer DIV_1KHZ  = 100_000,     // 100 MHz / 1 kHz
    parameter integer DIV_HBEAT = 50_000_000   // half-period of 1 Hz heartbeat
)(
    input  wire clk,        // 100 MHz system clock
    input  wire rst,        // synchronous, active-high reset
    output reg  tick_10hz,  // 1-clock-wide enable pulse @ 10 Hz
    output reg  tick_1khz,  // 1-clock-wide enable pulse @ 1 kHz
    output reg  heartbeat   // 1 Hz square wave (50% duty)
);

    //--------------------------------------------------------------------------
    // Counter widths derived from the divide ratios
    //--------------------------------------------------------------------------
    localparam integer W_10HZ  = $clog2(DIV_10HZ);
    localparam integer W_1KHZ  = $clog2(DIV_1KHZ);
    localparam integer W_HBEAT = $clog2(DIV_HBEAT);

    reg [W_10HZ-1:0]  cnt_10hz;
    reg [W_1KHZ-1:0]  cnt_1khz;
    reg [W_HBEAT-1:0] cnt_hbeat;

    //--------------------------------------------------------------------------
    // 10 Hz enable : counts 0 .. DIV_10HZ-1, pulses high on terminal count
    //--------------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            cnt_10hz  <= {W_10HZ{1'b0}};
            tick_10hz <= 1'b0;
        end else if (cnt_10hz == DIV_10HZ - 1) begin
            cnt_10hz  <= {W_10HZ{1'b0}};
            tick_10hz <= 1'b1;
        end else begin
            cnt_10hz  <= cnt_10hz + 1'b1;
            tick_10hz <= 1'b0;
        end
    end

    //--------------------------------------------------------------------------
    // 1 kHz enable : counts 0 .. DIV_1KHZ-1, pulses high on terminal count
    //--------------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            cnt_1khz  <= {W_1KHZ{1'b0}};
            tick_1khz <= 1'b0;
        end else if (cnt_1khz == DIV_1KHZ - 1) begin
            cnt_1khz  <= {W_1KHZ{1'b0}};
            tick_1khz <= 1'b1;
        end else begin
            cnt_1khz  <= cnt_1khz + 1'b1;
            tick_1khz <= 1'b0;
        end
    end

    //--------------------------------------------------------------------------
    // 1 Hz heartbeat : toggle every 50,000,000 cycles -> exactly 1 Hz.
    // Independent of the FSM, so LD15 proves the clock and bitstream are alive
    // even if the state machine is stuck in FAULT.
    //--------------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            cnt_hbeat <= {W_HBEAT{1'b0}};
            heartbeat <= 1'b0;
        end else if (cnt_hbeat == DIV_HBEAT - 1) begin
            cnt_hbeat <= {W_HBEAT{1'b0}};
            heartbeat <= ~heartbeat;
        end else begin
            cnt_hbeat <= cnt_hbeat + 1'b1;
        end
    end

endmodule
  
