`timescale 1ns/1ps
// Simulation stand-in for the Vivado clocking wizard IP. Passes the clock straight through,
// so testbenches drive sys_clk_p at 100 MHz. Do not add this file to synthesis.
module clk_wiz_0 (
    input  wire clk_in1_p,
    input  wire clk_in1_n,
    input  wire reset,
    output wire clk_out1,
    output wire locked
);
    assign clk_out1 = clk_in1_p;
    assign locked   = ~reset;
endmodule
