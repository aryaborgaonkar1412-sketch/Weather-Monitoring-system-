`timescale 1ns / 1ps
//==============================================================================
// Module      : fsm_weather
// Project     : FPGA-Based Environmental Weather Monitoring System
// Target      : Digilent Basys 3 (Artix-7 XC7A35T-1CPG236C)
//
// Description :
//   Main control state machine.
//
//   State flow (advances on tick_10hz only):
//     IDLE -> READ_TEMP -> READ_HUM -> CALCULATE -> DISPLAY -> ALERT* -> IDLE
//        (* ALERT only entered if a temperature or humidity alert is active)
//     Any state --(BTNL)--> FAULT --(BTNL again or BTNC reset)--> IDLE
//
//   Each non-IDLE state dwells for DWELL_TICKS x 100 ms so the state LEDs
//   (LD1..LD3) are clearly visible on the board.
//
//   Button handling (fixes the 100 MHz-vs-10 Hz mismatch):
//     1. btn_debounce: 2-stage synchroniser shift register on 100 MHz, then a
//        10 ms stability filter, then rising-edge detect -> ONE 100 MHz pulse
//        per physical press.
//     2. That 1-cycle pulse is LATCHED into a request flag which the FSM
//        consumes on the next tick_10hz, so no press is ever lost and no press
//        is ever counted twice.
//
//   Data path:
//     - Switches latched into temp_reg/hum_reg on the BTNR press in IDLE.
//     - READ states clamp to the valid sensor range (Temp 0-50, Hum 0-100).
//     - CALCULATE: Heat Index, alert flags, fan hysteresis.
//
//   Heat Index (integer):
//     if (Temp > 27 && Hum > 40) HI = Temp + (Hum - 40) / 10 ; else HI = Temp
//
//   Fan (LD7) hysteresis:
//     Temp > 35 -> ON ; Temp < 30 -> OFF ; 30..35 -> hold previous state
//==============================================================================
module fsm_weather #(
    parameter integer DWELL_TICKS   = 5,          // 5 x 100 ms = 0.5 s per state
    parameter integer DEBOUNCE_CYCS = 1_000_000   // 10 ms @ 100 MHz
)(
    input  wire       clk,         // 100 MHz system clock
    input  wire       rst,         // synchronous, active-high reset (BTNC)
    input  wire       tick_10hz,   // 10 Hz FSM enable
    input  wire       btn_read,    // BTNR raw (asynchronous)
    input  wire       btn_fault,   // BTNL raw (asynchronous)
    input  wire       btn_mode,    // BTNU raw (asynchronous)
    input  wire [7:0] sw_temp,     // SW[7:0]  temperature  (0-50 C)
    input  wire [7:0] sw_hum,      // SW[15:8] humidity     (0-100 %)
    output reg  [7:0] temp_out,    // processed temperature for display
    output reg  [7:0] hum_out,     // processed humidity for display
    output reg  [7:0] hi_out,      // heat index for display
    output reg        disp_mode,   // 0 = [Temp][Hum], 1 = [HI][Hum]
    output wire       fault_flag,  // 1 while in FAULT state
    output wire [7:0] status_led   // LD7..LD0
);

    //--------------------------------------------------------------------------
    // State encoding
    //--------------------------------------------------------------------------
    localparam [2:0] S_IDLE      = 3'd0,
                     S_READ_TEMP = 3'd1,
                     S_READ_HUM  = 3'd2,
                     S_CALCULATE = 3'd3,
                     S_DISPLAY   = 3'd4,
                     S_ALERT     = 3'd5,
                     S_FAULT     = 3'd6;

    //--------------------------------------------------------------------------
    // Thresholds
    //--------------------------------------------------------------------------
    localparam [7:0] TEMP_MAX       = 8'd50;
    localparam [7:0] HUM_MAX        = 8'd100;
    localparam [7:0] HI_TEMP_THRESH = 8'd27;   // HI applies if Temp > 27
    localparam [7:0] HI_HUM_THRESH  = 8'd40;   // ... and Hum > 40
    localparam [7:0] TEMP_ALERT_TH  = 8'd35;   // alert if Temp > 35
    localparam [7:0] HUM_ALERT_TH   = 8'd80;   // alert if Hum >= 80
    localparam [7:0] FAN_ON_TH      = 8'd35;   // fan ON  if Temp > 35
    localparam [7:0] FAN_OFF_TH     = 8'd30;   // fan OFF if Temp < 30

    localparam integer DW = (DWELL_TICKS > 1) ? $clog2(DWELL_TICKS) : 1;

    //--------------------------------------------------------------------------
    // Registers
    //--------------------------------------------------------------------------
    reg [2:0]    state;
    reg [DW-1:0] dwell_cnt;
    reg [7:0]    temp_reg;      // raw switch snapshot (latched in IDLE)
    reg [7:0]    hum_reg;       // raw switch snapshot (latched in IDLE)
    reg          temp_alert;
    reg          hum_alert;
    reg          fan_on;
    reg          read_req;      // pending BTNR request
    reg          fault_req;     // pending BTNL request

    wire dwell_done = (dwell_cnt == DWELL_TICKS - 1);

    //--------------------------------------------------------------------------
    // Button conditioning: sync (2-FF) + debounce + rising-edge pulse
    //--------------------------------------------------------------------------
    wire read_pulse, fault_pulse, mode_pulse;

    btn_debounce #(.STABLE_CYCLES(DEBOUNCE_CYCS)) u_db_read (
        .clk(clk), .rst(rst), .btn_in(btn_read),  .pulse(read_pulse)
    );
    btn_debounce #(.STABLE_CYCLES(DEBOUNCE_CYCS)) u_db_fault (
        .clk(clk), .rst(rst), .btn_in(btn_fault), .pulse(fault_pulse)
    );
    btn_debounce #(.STABLE_CYCLES(DEBOUNCE_CYCS)) u_db_mode (
        .clk(clk), .rst(rst), .btn_in(btn_mode),  .pulse(mode_pulse)
    );

    //--------------------------------------------------------------------------
    // Request latches: hold a 1-cycle 100 MHz pulse until the next 10 Hz tick.
    // A new pulse has priority over the clear, so nothing is ever dropped.
    // A BTNR press made while the FSM is busy is discarded at the next tick.
    //--------------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            read_req  <= 1'b0;
            fault_req <= 1'b0;
        end else begin
            if (read_pulse)      read_req  <= 1'b1;
            else if (tick_10hz)  read_req  <= 1'b0;

            if (fault_pulse)     fault_req <= 1'b1;
            else if (tick_10hz)  fault_req <= 1'b0;
        end
    end

    //--------------------------------------------------------------------------
    // Display-mode toggle (BTNU): works in every state, acts immediately
    //--------------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst)
            disp_mode <= 1'b0;
        else if (mode_pulse)
            disp_mode <= ~disp_mode;
    end

    //--------------------------------------------------------------------------
    // Main FSM + data path (single clocked process, advances on tick_10hz)
    //--------------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            state      <= S_IDLE;
            dwell_cnt  <= {DW{1'b0}};
            temp_reg   <= 8'd0;
            hum_reg    <= 8'd0;
            temp_out   <= 8'd0;
            hum_out    <= 8'd0;
            hi_out     <= 8'd0;
            temp_alert <= 1'b0;
            hum_alert  <= 1'b0;
            fan_on     <= 1'b0;
        end else if (tick_10hz) begin

            //------------------------------------------------------------------
            // FAULT has priority from any operating state
            //------------------------------------------------------------------
            if (fault_req && (state != S_FAULT)) begin
                state     <= S_FAULT;
                dwell_cnt <= {DW{1'b0}};
            end else begin
                case (state)

                    //----------------------------------------------------------
                    // IDLE: wait for BTNR, then snapshot the switches so later
                    // switch changes do not corrupt this measurement cycle.
                    //----------------------------------------------------------
                    S_IDLE: begin
                        dwell_cnt <= {DW{1'b0}};
                        if (read_req) begin
                            temp_reg <= sw_temp;
                            hum_reg  <= sw_hum;
                            state    <= S_READ_TEMP;
                        end
                    end

                    //----------------------------------------------------------
                    // READ_TEMP: "sample" temperature, clamp to 0..50 C
                    //----------------------------------------------------------
                    S_READ_TEMP: begin
                        if (dwell_done) begin
                            temp_out  <= (temp_reg > TEMP_MAX) ? TEMP_MAX : temp_reg;
                            dwell_cnt <= {DW{1'b0}};
                            state     <= S_READ_HUM;
                        end else begin
                            dwell_cnt <= dwell_cnt + 1'b1;
                        end
                    end

                    //----------------------------------------------------------
                    // READ_HUM: "sample" humidity, clamp to 0..100 %
                    //----------------------------------------------------------
                    S_READ_HUM: begin
                        if (dwell_done) begin
                            hum_out   <= (hum_reg > HUM_MAX) ? HUM_MAX : hum_reg;
                            dwell_cnt <= {DW{1'b0}};
                            state     <= S_CALCULATE;
                        end else begin
                            dwell_cnt <= dwell_cnt + 1'b1;
                        end
                    end

                    //----------------------------------------------------------
                    // CALCULATE: heat index, alert flags, fan hysteresis
                    //----------------------------------------------------------
                    S_CALCULATE: begin
                        if (dwell_done) begin
                            // Heat Index (integer approximation)
                            if ((temp_out > HI_TEMP_THRESH) && (hum_out > HI_HUM_THRESH))
                                hi_out <= temp_out + ((hum_out - HI_HUM_THRESH) / 8'd10);
                            else
                                hi_out <= temp_out;

                            // Alert flags (held until the next reading / reset)
                            temp_alert <= (temp_out >  TEMP_ALERT_TH);
                            hum_alert  <= (hum_out  >= HUM_ALERT_TH);

                            // Fan hysteresis: dead band 30..35 holds state
                            if (temp_out > FAN_ON_TH)
                                fan_on <= 1'b1;
                            else if (temp_out < FAN_OFF_TH)
                                fan_on <= 1'b0;

                            dwell_cnt <= {DW{1'b0}};
                            state     <= S_DISPLAY;
                        end else begin
                            dwell_cnt <= dwell_cnt + 1'b1;
                        end
                    end

                    //----------------------------------------------------------
                    // DISPLAY: results are already on the 7-seg; decide on alert
                    //----------------------------------------------------------
                    S_DISPLAY: begin
                        if (dwell_done) begin
                            dwell_cnt <= {DW{1'b0}};
                            state     <= (temp_alert || hum_alert) ? S_ALERT : S_IDLE;
                        end else begin
                            dwell_cnt <= dwell_cnt + 1'b1;
                        end
                    end

                    //----------------------------------------------------------
                    // ALERT: alert LEDs (LD4/LD5) remain latched; return to IDLE
                    //----------------------------------------------------------
                    S_ALERT: begin
                        if (dwell_done) begin
                            dwell_cnt <= {DW{1'b0}};
                            state     <= S_IDLE;
                        end else begin
                            dwell_cnt <= dwell_cnt + 1'b1;
                        end
                    end

                    //----------------------------------------------------------
                    // FAULT: halted. Press BTNL again (or BTNC) to recover.
                    //----------------------------------------------------------
                    S_FAULT: begin
                        dwell_cnt <= {DW{1'b0}};
                        if (fault_req)
                            state <= S_IDLE;
                    end

                    default: begin
                        state     <= S_IDLE;
                        dwell_cnt <= {DW{1'b0}};
                    end
                endcase
            end
        end
    end

    //--------------------------------------------------------------------------
    // Status LED mapping (LD7..LD0)
    //--------------------------------------------------------------------------
    assign fault_flag = (state == S_FAULT);

    assign status_led[0] = (state == S_IDLE);       // LD0 : Idle
    assign status_led[1] = (state == S_READ_TEMP);  // LD1 : Reading temperature
    assign status_led[2] = (state == S_READ_HUM);   // LD2 : Reading humidity
    assign status_led[3] = (state == S_CALCULATE);  // LD3 : Calculating
    assign status_led[4] = temp_alert;              // LD4 : Temp alert (>35 C)
    assign status_led[5] = hum_alert;               // LD5 : Hum alert (>=80 %)
    assign status_led[6] = fault_flag;              // LD6 : Fault
    assign status_led[7] = fan_on;                  // LD7 : Fan actuator

endmodule


//==============================================================================
// Module      : btn_debounce
// Description :
//   Push-button conditioner for an asynchronous mechanical input.
//     Stage 1 : 2-stage shift-register synchroniser on the 100 MHz clock
//               (removes metastability).
//     Stage 2 : stability filter - the input must hold a new level for
//               STABLE_CYCLES consecutive clocks before it is accepted
//               (removes contact bounce on both press and release).
//     Stage 3 : rising-edge detect - emits exactly ONE clock-wide pulse per
//               physical press.
//==============================================================================
module btn_debounce #(
    parameter integer STABLE_CYCLES = 1_000_000   // 10 ms @ 100 MHz
)(
    input  wire clk,
    input  wire rst,
    input  wire btn_in,    // raw asynchronous button
    output reg  pulse      // 1-cycle pulse on accepted press
);

    localparam integer CW = $clog2(STABLE_CYCLES);

    reg [1:0]    sync_sr;  // 2-stage synchroniser shift register
    reg          stable;   // debounced level
    reg [CW-1:0] cnt;      // stability counter

    always @(posedge clk) begin
        if (rst) begin
            sync_sr <= 2'b00;
            stable  <= 1'b0;
            cnt     <= {CW{1'b0}};
            pulse   <= 1'b0;
        end else begin
            sync_sr <= {sync_sr[0], btn_in};   // shift in raw button
            pulse   <= 1'b0;                   // default: no pulse

            if (sync_sr[1] == stable) begin
                cnt <= {CW{1'b0}};             // no change pending
            end else if (cnt == STABLE_CYCLES - 1) begin
                stable <= sync_sr[1];          // new level accepted
                cnt    <= {CW{1'b0}};
                if (sync_sr[1])
                    pulse <= 1'b1;             // rising edge -> one pulse
            end else begin
                cnt <= cnt + 1'b1;
            end
        end
    end

endmodule
