// Lab 4: IonDrive FSM Controller
// Author: Malick Ibrahim
// FPGA: Intel MAX 10 (DE10-Lite)
// Description: FSM controller for an Ion Drive engine. Adjusts spacecraft
//              heading via directional thrusters (azimuthal then polar),
//              then controls engine thrust via HC, RF, HF outputs.


// Heading structure: Theta = azimuthal (yaw), Phi = polar (pitch)
typedef struct { logic signed [7:0] Theta;
                 logic signed [7:0] Phi; } HDNG;

// Returns 1 if input is negative, 0 if positive
function Sign;
    input signed [8:0] Num;
    Sign = (Num[8] == 1'b1) ? 1'b1 : 1'b0;
endfunction

// Returns the absolute value of a signed 9-bit number
function [8:0] ABS;
    input signed [8:0] Num;
    ABS = (Sign(Num)) ? ~Num + 9'd1 : Num;
endfunction


// Physical Validation Top-Level Module (for Quartus / DE10-Lite)
// Inputs: clk (KEY0), reset (SW0), AP (SW1), ITH (KEY1)
// Outputs: UP (LED3), DN (LED2), RT (LED1), LT (LED0)
//          HC on SevSeg1:0, RF on SevSeg3:2, HF on SevSeg5:4
module IonDrive_pv(
    input clk, reset,                // KEY0 = clk, SW0 = reset
    input AP,                        // SW1 = aperture
    input signed ITH,                // KEY1 = increase thrust 
    output logic [6:0] SevSeg5, SevSeg4, SevSeg3, SevSeg2, SevSeg1, SevSeg0,
    output logic UP, DN, RT, LT      // LED3 = UP, LED2 = DN, LED1 = RT, LED0 = LT
);

// Internal signals from IonDrive core
logic [3:0] State;
logic [7:0] HC_int, RF_int, HF_int;
logic UP_int, DN_int, RT_int, LT_int;

// Heading assignments per spec: AH = (0,0), DH = (15, 3)
HDNG AH, DH;
assign AH.Theta = 8'd0;
assign AH.Phi   = 8'd0;
assign DH.Theta = 8'd15;
assign DH.Phi   = 8'd3;

// FSM state constants (for display logic)
localparam IDLE = 4'b0000, RUN = 4'b0001, INC = 4'b0010, ANGLE_CHECK = 4'b0011,
           THETA_START = 4'b0100, THETA_RUN = 4'b0101, THETA_STOP = 4'b0110,
           PHI_START = 4'b0111, PHI_RUN = 4'b1000, PHI_STOP = 4'b1001;

// Instantiate IonDrive core
IonDrive CORE (
    .clk(clk), .reset(reset), .AP(AP), .ITH(~ITH),
    .AH(AH), .DH(DH),
    .State(State),
    .HC(HC_int), .RF(RF_int), .HF(HF_int),
    .UP(UP_int), .DN(DN_int), .RT(RT_int), .LT(LT_int)
);

// Route thruster outputs to LED ports 
assign UP = UP_int;
assign DN = DN_int;
assign RT = RT_int;
assign LT = LT_int;

// ASCII message array for 7-segment display )
logic [7:0] Message [5:0];

// Nibble-to-ASCII hex conversion for display
always_comb begin
    Message[0] = (HC_int[3:0] < 4'd10) ? (HC_int[3:0] + 8'h30) : (HC_int[3:0] + 8'h37);
    Message[1] = (HC_int[7:4] < 4'd10) ? (HC_int[7:4] + 8'h30) : (HC_int[7:4] + 8'h37);
    Message[2] = (RF_int[3:0] < 4'd10) ? (RF_int[3:0] + 8'h30) : (RF_int[3:0] + 8'h37);
    Message[3] = (RF_int[7:4] < 4'd10) ? (RF_int[7:4] + 8'h30) : (RF_int[7:4] + 8'h37);
    Message[4] = (HF_int[3:0] < 4'd10) ? (HF_int[3:0] + 8'h30) : (HF_int[3:0] + 8'h37);
    Message[5] = (HF_int[7:4] < 4'd10) ? (HF_int[7:4] + 8'h30) : (HF_int[7:4] + 8'h37);

    // show state during heading correction, "d" when done
    if (State == IDLE && reset == 1'b0 && AP == 1'b0)
        Message[5] = 8'h64;        // ASCII 'd' = heading done / idle
    else if (HC_int == 8'd0 && RF_int == 8'd0 && HF_int == 8'd0)
        Message[5] = (State < 4'd10) ? ({4'b0000, State} + 8'h30) : ({4'b0000, State} + 8'h37);
end

// Instantiate ASCII-to-7-segment decoders
// Display order: SevSeg5:4 = HF, SevSeg3:2 = RF, SevSeg1:0 = HC
ASCII27Seg SevH5 (.AsciiCode(Message[5]), .HexSeg(SevSeg5));
ASCII27Seg SevH4 (.AsciiCode(Message[4]), .HexSeg(SevSeg4));
ASCII27Seg SevH3 (.AsciiCode(Message[3]), .HexSeg(SevSeg3));
ASCII27Seg SevH2 (.AsciiCode(Message[2]), .HexSeg(SevSeg2));
ASCII27Seg SevH1 (.AsciiCode(Message[1]), .HexSeg(SevSeg1));
ASCII27Seg SevH0 (.AsciiCode(Message[0]), .HexSeg(SevSeg0));

endmodule


// IonDrive FSM Core Module
// Implements heading correction (azimuthal then polar) and engine control.
// Uses SpecialDReg for state and direction registers, heading module for
// angle counting.
module IonDrive(
    input clk, reset,               // Clock, Reset
    input AP,                        // Aperture open/close
    input signed ITH,                // Increase thrust flag
    input HDNG AH, DH,              // Actual & Desired heading
    output logic [3:0] State,        // Current FSM state (up to 16 states)
    output logic [7:0] HC,           // Heating coil level
    output logic [7:0] RF,           // RF ionization level
    output logic [7:0] HF,           // High-voltage field level
    output logic UP, DN, RT, LT      // Directional thrusters
);

// FSM state encoding
localparam IDLE        = 4'b0000,
           RUN         = 4'b0001,
           INC         = 4'b0010,
           ANGLE_CHECK = 4'b0011,
           THETA_START = 4'b0100,
           THETA_RUN   = 4'b0101,
           THETA_STOP  = 4'b0110,
           PHI_START   = 4'b0111,
           PHI_RUN     = 4'b1000,
           PHI_STOP    = 4'b1001;

// Internal signals
logic [3:0] next_state;
logic signed [8:0] rTheta, Next_Theta;
logic signed [8:0] rPhi, Next_Phi;
logic Theta_Direction, Phi_Direction;
logic Theta_done, Phi_done;
HDNG current_heading;

// Heading error: difference between desired and actual
assign rTheta = {DH.Theta[7], DH.Theta} - {AH.Theta[7], AH.Theta};
assign rPhi   = {DH.Phi[7], DH.Phi}     - {AH.Phi[7], AH.Phi};

// State register (resets to IDLE)
SpecialDReg #(4) StateReg (
    .clk(clk), .reset(reset), .enable(1'b1),
    .D(next_state), .resetQ(IDLE), .Q(State)
);

// Heading angle counters
// Theta counter resets in IDLE, enabled during THETA_RUN
heading TH (
    .clk(clk),
    .reset(reset || (State == IDLE)),
    .enable(State == THETA_RUN),
    .rAngle(rTheta),
    .Angle(Next_Theta),
    .done(Theta_done)
);

// Phi counter resets in IDLE and ANGLE_CHECK, enabled during PHI_RUN
heading PH (
    .clk(clk),
    .reset(reset || (State == IDLE) || (State == ANGLE_CHECK)),
    .enable(State == PHI_RUN),
    .rAngle(rPhi),
    .Angle(Next_Phi),
    .done(Phi_done)
);

// Direction registers: capture which way to rotate
// Theta direction captured in IDLE, Phi direction captured in IDLE or ANGLE_CHECK
SpecialDReg #(1) Theta_Dir (
    .clk(clk), .reset(reset),
    .enable(State == IDLE),
    .D(AH.Theta > DH.Theta),
    .resetQ(1'b0), .Q(Theta_Direction)
);

SpecialDReg #(1) Phi_Dir (
    .clk(clk), .reset(reset),
    .enable((State == IDLE) || (State == ANGLE_CHECK)),
    .D(AH.Phi > DH.Phi),
    .resetQ(1'b0), .Q(Phi_Direction)
);

// Updates heading by 1 degree each clock in START and RUN states
always_ff @(posedge clk) begin
    if (reset) begin
        current_heading.Theta <= AH.Theta;
        current_heading.Phi   <= AH.Phi;
    end
    else begin
        // Update Theta during THETA_START and THETA_RUN
        if (State == THETA_START || State == THETA_RUN && ~Theta_done) begin
            if (~Theta_Direction)
                current_heading.Theta <= current_heading.Theta + 8'd1;
            else
                current_heading.Theta <= current_heading.Theta - 8'd1;
        end
        // Update Phi during PHI_START and PHI_RUN
        if (State == PHI_START || State == PHI_RUN && ~Phi_done) begin
            if (~Phi_Direction)
                current_heading.Phi <= current_heading.Phi + 8'd1;
            else
                current_heading.Phi <= current_heading.Phi - 8'd1;
        end
    end
end


always_ff @(posedge clk) begin
    if (reset) begin
        HC <= 8'd0;
        RF <= 8'd0;
        HF <= 8'd0;
    end
    else begin
        case (State)
            IDLE: begin
                HC <= 8'd0;
                RF <= 8'd0;
                HF <= 8'd0;
            end

            RUN: begin
                if (HC == 8'd0) begin
                    HC <= 8'd1;
                    RF <= 8'd1;
                    HF <= 8'd1;
                end
            end

            INC: begin
                HC <= HC + 8'd1;
                RF <= RF + 8'd1;
                HF <= HF + 8'd1;
            end

            default: begin end  // No default needed 
        endcase
    end
end

// Next state logic
always_comb begin
    next_state = IDLE;  
    case (State)
        IDLE: begin
            if (AP)
                next_state = RUN;
            else if (DH.Theta != current_heading.Theta)
                next_state = THETA_START;
            else if (DH.Phi != current_heading.Phi)
                next_state = PHI_START;
            else
                next_state = IDLE;
        end

        RUN: begin
            if (ITH)
                next_state = INC;
            else if (~AP)
                next_state = IDLE;
            else
                next_state = RUN;
        end

        INC: begin
            if (~ITH)
                next_state = RUN;
            else if (~AP)
                next_state = IDLE;
            else
                next_state = INC;
        end

        THETA_START:
            next_state = THETA_RUN;

        THETA_RUN: begin
            if (Theta_done)
                next_state = THETA_STOP;
            else
                next_state = THETA_RUN;
        end

        THETA_STOP:
            next_state = ANGLE_CHECK;

        ANGLE_CHECK: begin
            if (DH.Phi != current_heading.Phi)
                next_state = PHI_START;
            else
                next_state = IDLE;
        end

        PHI_START:
            next_state = PHI_RUN;

        PHI_RUN: begin
            if (Phi_done)
                next_state = PHI_STOP;
            else
                next_state = PHI_RUN;
        end

        PHI_STOP:
            next_state = IDLE;

        default:
            next_state = IDLE;
    endcase
end

// Thruster output logic
always_comb begin
    RT = 1'b0;
    LT = 1'b0;
    UP = 1'b0;
    DN = 1'b0;

    case (State)
        THETA_START: begin
            if (Theta_Direction)
                RT = 1'b1;      // Start rotation: fire opposite thruster
            else
                LT = 1'b1;
        end

        THETA_STOP: begin
            if (Theta_Direction)
                LT = 1'b1;      // Stop rotation: fire counter-thruster
            else
                RT = 1'b1;
        end

        PHI_START: begin
            if (Phi_Direction)
                DN = 1'b1;      // Start polar rotation
            else
                UP = 1'b1;
        end

        PHI_STOP: begin
            if (Phi_Direction)
                UP = 1'b1;      // Stop polar rotation
            else
                DN = 1'b1;
        end

        default: begin
            RT = 1'b0;
            LT = 1'b0;
            UP = 1'b0;
            DN = 1'b0;
        end
    endcase
end

endmodule


// Testbench for IonDrive FSM
`timescale 1ns/1ps
module IonDriveTB();

// Testbench signals
logic clk, reset;
logic AP;
logic signed ITH;
HDNG AH, DH;
logic [3:0] State;
logic [7:0] HC, RF, HF;
logic UP, DN, RT, LT;

// CSV logging
string state_name;
integer fd, cycle;

// FSM states
localparam IDLE        = 4'b0000,
           RUN         = 4'b0001,
           INC         = 4'b0010,
           ANGLE_CHECK = 4'b0011,
           THETA_START = 4'b0100,
           THETA_RUN   = 4'b0101,
           THETA_STOP  = 4'b0110,
           PHI_START   = 4'b0111,
           PHI_RUN     = 4'b1000,
           PHI_STOP    = 4'b1001;


IonDrive TEST (
    .clk(clk), .reset(reset), .AP(AP), .ITH(ITH),
    .AH(AH), .DH(DH),
    .State(State),
    .HC(HC), .RF(RF), .HF(HF),
    .UP(UP), .DN(DN), .RT(RT), .LT(LT)
);

// State name decoder for CSV readability
always_comb begin
    case (State)
        4'b0000: state_name = "IDLE";
        4'b0001: state_name = "RUN";
        4'b0010: state_name = "INC";
        4'b0011: state_name = "ANGLE_CHECK";
        4'b0100: state_name = "THETA_START";
        4'b0101: state_name = "THETA_RUN";
        4'b0110: state_name = "THETA_STOP";
        4'b0111: state_name = "PHI_START";
        4'b1000: state_name = "PHI_RUN";
        4'b1001: state_name = "PHI_STOP";
        default: state_name = "UNKNOWN";
    endcase
end

// Clock generator
initial begin
    clk = 1'b0;
    forever #5 clk = ~clk;
end

// Open CSV log file
initial begin
    cycle = 0;
    fd = $fopen("ion_drive_log.csv", "w");
    $fwrite(fd, "Cycle,State,HC,RF,HF,UP,DN,RT,LT,Current_Theta,DH_Theta,Current_Phi,DH_Phi\n");
end

// Log data on every rising clock edge
always @(posedge clk) begin
    cycle <= cycle + 1;
    $fstrobe(fd, "%0d,%s,%0d,%0d,%0d,%b,%b,%b,%b,%0d,%0d,%0d,%0d",
        cycle, state_name, HC, RF, HF, UP, DN, RT, LT,
        TEST.current_heading.Theta, DH.Theta,
        TEST.current_heading.Phi, DH.Phi);
end

// Main test sequence
initial begin
    // Initialize all inputs
    reset = 1'b1;
    AP = 1'b0;
    ITH = 1'b0;
    AH.Theta = 8'd0;
    AH.Phi   = 8'd0;
    DH.Theta = 8'd0;
    DH.Phi   = 8'd0;

    // AH = (Theta=15, Phi=5), DH = (Theta=30, Phi=10)
    @(posedge clk);
    AH.Theta = 8'd15;
    AH.Phi   = 8'd5;
    DH.Theta = 8'd30;
    DH.Phi   = 8'd10;
    #20 reset = 1'b0;

    // Wait for heading correction to complete
    @(posedge clk);
    wait (State == PHI_STOP);
    wait (State == IDLE);
    @(posedge clk);

    // Verify heading correction
    if (TEST.current_heading.Theta == DH.Theta &&
        TEST.current_heading.Phi == DH.Phi) begin
        $display("HEADING TEST PASSED");
    end
    else begin
        $display("HEADING TEST FAILED: got (%0d,%0d) expected (%0d,%0d)",
            TEST.current_heading.Theta, TEST.current_heading.Phi,
            DH.Theta, DH.Phi);
        $finish;
    end

    // Start engine by opening aperture
    @(posedge clk);
    AP = 1'b1;

    //  Set ITH true for 4 clock cycles
    wait (State == RUN);
    ITH = 1'b1;

    repeat (4) @(posedge clk);
    ITH = 1'b0;

    // Close aperture to return to IDLE
    @(posedge clk);
    AP = 1'b0;

    repeat (3) @(posedge clk);

    // Close CSV and end simulation
    $fclose(fd);
    $finish;
end

endmodule


// SpecialDReg: Parameterized D-Register with configurable reset value
// On reset, Q is set to resetQ (not zero). When enabled, Q captures D.
// When not enabled and not reset, Q holds its value.
module SpecialDReg #(parameter N = 9)(
    input clk, reset, enable,
    input signed [N-1:0] D, resetQ,
    output logic signed [N-1:0] Q
);

always_ff @(posedge clk) begin
    if (reset)
        Q <= resetQ;
    else if (enable)
        Q <= D;
end

endmodule


// heading: Angle counter module for heading correction
// Loads rAngle on reset, counts toward zero each clock when enabled.
//  done when |Angle| == 1 (one step from zero).
module heading (
    input clk, reset, enable,
    input signed [8:0] rAngle,       // Initial heading error angle
    output logic signed [8:0] Angle,  // Current angle (counts toward zero)
    output logic done                 // Asserted when correction is nearly complete
);

logic [8:0] NextAngle;

// Done when angle has counted down to magnitude 1
assign done = (ABS(Angle) == 9'd1) ? 1'b1 : 1'b0;

// Compute next angle: count toward zero
always_comb begin
    if (done)
        NextAngle = Angle;              // Hold at target
    else if (Sign(Angle))
        NextAngle = Angle + 9'd1;       // Negative: count up toward zero
    else
        NextAngle = Angle - 9'd1;       // Positive: count down toward zero
end

// Register: resetQ loads rAngle, enable gates counting
SpecialDReg #(9) AngleReg (
    .clk(clk), .reset(reset), .enable(enable),
    .D(NextAngle), .resetQ(rAngle), .Q(Angle)
);

endmodule
