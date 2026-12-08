`timescale 1ns/1ps
//==============================================================================
// latency_slave.v
//
// Behavioral slave model with fixed, runtime-configurable response latency.
//
//   LATENCY = 0 : response combinational in the request cycle (not useful
//                  against the registered front-end, kept for completeness)
//   LATENCY = 1 : request at cycle T, slv_resp_valid at T+1  (fast slave)
//   LATENCY = N : request at cycle T, slv_resp_valid at T+N  (slow slave)
//
// At most one request is ever outstanding: the front-end guarantees this,
// and the model asserts on any request that arrives while occupied.
// Read data is a deterministic function of (slave id, address) so the
// testbench can check that every response keeps its own address's data.
//==============================================================================
module latency_slave #(
    parameter integer AW      = 32,
    parameter integer DW      = 32,
    parameter integer SLAVE_ID = 0
) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire [15:0]      latency_i,      // active latency in cycles (>=1)

    input  wire             req_valid,
    input  wire [AW-1:0]    req_addr,
    input  wire             req_write,
    input  wire [DW-1:0]    req_wdata,

    output reg              resp_valid,
    output reg  [DW-1:0]    resp_rdata,

    output reg  [31:0]      pulse_count,    // requests accepted
    output reg  [31:0]      violation_count // requests while already busy
);

    reg [15:0]  timer;
    reg         busy;
    reg [AW-1:0] held_addr;
    reg         held_write;

    function [DW-1:0] read_value;
        input [AW-1:0] addr;
        begin
            read_value = addr ^ {{(DW-8){1'b0}}, SLAVE_ID[7:0], 8'hA5};
        end
    endfunction

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            timer           <= 16'd0;
            busy            <= 1'b0;
            held_addr       <= {AW{1'b0}};
            held_write      <= 1'b0;
            resp_valid      <= 1'b0;
            resp_rdata      <= {DW{1'b0}};
            pulse_count     <= 32'd0;
            violation_count <= 32'd0;
        end else begin
            resp_valid <= 1'b0; // default: single-cycle response pulse

            if (req_valid) begin
                if (busy)
                    violation_count <= violation_count + 1'b1;
                else begin
                    busy        <= 1'b1;
                    timer       <= latency_i;
                    held_addr   <= req_addr;
                    held_write  <= req_write;
                    pulse_count <= pulse_count + 1'b1;
                end
            end

            if (busy) begin
                if (timer <= 16'd1) begin
                    busy       <= 1'b0;
                    timer      <= 16'd0;
                    resp_valid <= 1'b1;
                    resp_rdata <= held_write ? {DW{1'b0}} : read_value(held_addr);
                end else begin
                    timer <= timer - 1'b1;
                end
            end
        end
    end

endmodule
