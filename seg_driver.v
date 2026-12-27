`timescale 1ns / 1ps
//==============================================================================
// Module      : seg_driver
// Project     : FPGA-Based Environmental Weather Monitoring System
// Target      : Digilent Basys 3 (Artix-7 XC7A35T-1CPG236C)
//
// Description :
//   Time-multiplexed driver for the Basys 3 4-digit common-anode display.
//   Anodes and cathodes are ACTIVE LOW.
//
//   Physical digit order on the Basys 3:
//        AN3      AN2      AN1      AN0
//     [ LEFT ]  [      ]  [      ]  [RIGHT ]
//      L tens    L ones    R tens    R ones
//
//   left_val  -> AN3/AN2  (Temperature, or Heat Index in HI mode)
//   right_val -> AN1/AN0  (Humidity)
//
//   Multiplexing:
//     digit_sel advances once per tick_1khz (1 ms per digit, 250 Hz full
//     refresh -> flicker free).
//
//   BCD conversion:
//     Tens = value / 10, Ones = value % 10, computed combinationally INSIDE the
//     digit_sel case, i.e. exactly for the digit being lit. A zero tens digit
//     is blanked, so "7" shows as " 7" instead of a phantom "07".
//
//   Special displays:
//     - Humidity of 100 % cannot fit in two digits -> shown as "HI".
//     - fault = 1 -> display shows "Err " .
//     - mode_hi = 1 -> decimal point on AN3 lit, telling the user the left
//       value is the Heat Index rather than raw temperature.
//
//   Outputs are REGISTERED: anode and segment data change on the same clock
//   edge, which avoids ghosting between neighbouring digits.
//==============================================================================
module seg_driver (
    input  wire       clk,        // 100 MHz system clock
    input  wire       rst,        // synchronous, active-high reset
    input  wire       tick_1khz,  // 1 kHz multiplex enable
    input  wire [7:0] left_val,   // value for left pair  (0..99)
    input  wire [7:0] right_val,  // value for right pair (0..100)
    input  wire       mode_hi,    // 1 = left value is Heat Index
    input  wire       fault,      // 1 = show "Err "
    output reg  [3:0] an,         // anodes,   active low (an[3] = far left)
    output reg  [6:0] seg,        // cathodes, active low {g,f,e,d,c,b,a}
    output reg        dp          // decimal point, active low
);

    //--------------------------------------------------------------------------
    // Internal character codes for the segment decoder
    //--------------------------------------------------------------------------
    localparam [3:0] CH_BLANK = 4'd10;
    localparam [3:0] CH_E     = 4'd11;
    localparam [3:0] CH_R     = 4'd12;
    localparam [3:0] CH_H     = 4'd13;
    localparam [3:0] CH_I     = 4'd14;

    //--------------------------------------------------------------------------
    // Digit select counter (0 = AN0 far right ... 3 = AN3 far left)
    //--------------------------------------------------------------------------
    reg [1:0] digit_sel;

    always @(posedge clk) begin
        if (rst)
            digit_sel <= 2'd0;
        else if (tick_1khz)
            digit_sel <= digit_sel + 2'd1;
    end

    //--------------------------------------------------------------------------
    // Combinational digit content selection + on-the-fly BCD
    //--------------------------------------------------------------------------
    reg [7:0] left_clamp;   // left value clamped to 0..99
    reg [7:0] tens;         // scratch: value / 10
    reg [7:0] ones;         // scratch: value % 10
    reg [3:0] char_code;    // character for the currently selected digit
    reg       dp_next;      // decimal point for current digit (active low)

    always @(*) begin
        // Defaults (prevent latches)
        left_clamp = (left_val > 8'd99) ? 8'd99 : left_val;
        tens       = 8'd0;
        ones       = 8'd0;
        char_code  = CH_BLANK;
        dp_next    = 1'b1;                       // DP off

        if (fault) begin
            //------------------------------------------------------------------
            // FAULT screen : "Err "
            //------------------------------------------------------------------
            case (digit_sel)
                2'd3:    char_code = CH_E;
                2'd2:    char_code = CH_R;
                2'd1:    char_code = CH_R;
                default: char_code = CH_BLANK;
            endcase
        end else begin
            case (digit_sel)
                //--------------------------------------------------------------
                // AN3 : left value, tens (leading zero blanked)
                //--------------------------------------------------------------
                2'd3: begin
                    tens      = left_clamp / 8'd10;
                    char_code = (tens == 8'd0) ? CH_BLANK : tens[3:0];
                    dp_next   = ~mode_hi;            // DP marks Heat-Index mode
                end
                //--------------------------------------------------------------
                // AN2 : left value, ones
                //--------------------------------------------------------------
                2'd2: begin
                    ones      = left_clamp % 8'd10;
                    char_code = ones[3:0];
                end
                //--------------------------------------------------------------
                // AN1 : right value (humidity), tens  -> 'H' if 100 %
                //--------------------------------------------------------------
                2'd1: begin
                    if (right_val >= 8'd100) begin
                        char_code = CH_H;
                    end else begin
                        tens      = right_val / 8'd10;
                        char_code = (tens == 8'd0) ? CH_BLANK : tens[3:0];
                    end
                end
                //--------------------------------------------------------------
                // AN0 : right value (humidity), ones  -> 'I' if 100 %
                //--------------------------------------------------------------
                default: begin
                    if (right_val >= 8'd100) begin
                        char_code = CH_I;
                    end else begin
                        ones      = right_val % 8'd10;
                        char_code = ones[3:0];
                    end
                end
            endcase
        end
    end

    //--------------------------------------------------------------------------
    // Segment decoder, active low, bit order {g,f,e,d,c,b,a}
    //--------------------------------------------------------------------------
    function [6:0] seg_decode;
        input [3:0] code;
        begin
            case (code)
                4'd0:     seg_decode = 7'b1000000;
                4'd1:     seg_decode = 7'b1111001;
                4'd2:     seg_decode = 7'b0100100;
                4'd3:     seg_decode = 7'b0110000;
                4'd4:     seg_decode = 7'b0011001;
                4'd5:     seg_decode = 7'b0010010;
                4'd6:     seg_decode = 7'b0000010;
                4'd7:     seg_decode = 7'b1111000;
                4'd8:     seg_decode = 7'b0000000;
                4'd9:     seg_decode = 7'b0010000;
                CH_E:     seg_decode = 7'b0000110;   // E : a,d,e,f,g
                CH_R:     seg_decode = 7'b0101111;   // r : e,g
                CH_H:     seg_decode = 7'b0001001;   // H : b,c,e,f,g
                CH_I:     seg_decode = 7'b1001111;   // I : e,f
                default:  seg_decode = 7'b1111111;   // blank
            endcase
        end
    endfunction

    //--------------------------------------------------------------------------
    // Registered outputs: anode + segments switch on the same edge
    //   digit_sel = 3 -> an = 4'b0111 (AN3, far LEFT)
    //   digit_sel = 0 -> an = 4'b1110 (AN0, far RIGHT)
    //--------------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            an  <= 4'b1111;      // all digits off
            seg <= 7'b1111111;   // all segments off
            dp  <= 1'b1;         // DP off
        end else begin
            an  <= ~(4'b0001 << digit_sel);
            seg <= seg_decode(char_code);
            dp  <= dp_next;
        end
    end

endmodule
