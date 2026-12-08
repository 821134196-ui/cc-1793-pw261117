`timescale 1ns/1ps
//==============================================================================
// slave_dispatch_frontend.v
//
// Single-master request front-end for N memory-mapped slave devices.
//
// Problem this solves
// -------------------
// Requests arrive on one input port, in order.  Each slave may hold at most
// one outstanding request, and different slaves have different latencies, so
// responses can come back out of order (a later request to a fast slave
// finishes before an earlier request to a slow slave).  The fast slave's data
// must never be tagged with the slow slave's address: responses are delivered
// to the master strictly in request order.
//
// Mechanism
// ---------
//   * One state slot per slave (IDLE -> WAIT -> DONE).
//       IDLE : no outstanding request, new requests accepted
//       WAIT : request launched, waiting on the slave
//       DONE : slave replied, result held, waiting for earlier requests
//   * A reorder FIFO records, per accepted request, the slave id (or an
//     immediate-error marker) in request order.
//   * The FIFO head can retire only when the entry is an error, or its slave
//     slot is DONE.  Completed fast requests therefore sit in DONE behind an
//     unfinished slow request and are delivered in the correct order.
//   * An address that decodes to no slave produces an immediate error entry:
//     no downstream request is issued, yet it still participates in ordering.
//
// Throughput
// ----------
// No backpressure (req_ready / resp_ready both 1) and promptly answering
// slaves => one request accepted and one response delivered per clock.
//
// Coding
// ------
// Pure synchronous design: every storage element is a clocked register with
// an async reset, all other logic is combinational with complete assignment
// (no latches).  Verilog-2001 compatible.
//==============================================================================
module slave_dispatch_frontend #(
    parameter integer NS          = 4,        // number of slaves
    parameter integer AW          = 32,       // address width
    parameter integer DW          = 32,       // data width
    parameter integer FIFO_DEPTH  = 8,        // reorder FIFO entries (power of 2)
    parameter integer BASE0       = 32'h0000_0000,  // decode table, one per slave
    parameter integer BASE1       = 32'h0000_1000,
    parameter integer BASE2       = 32'h0000_2000,
    parameter integer BASE3       = 32'h0000_3000
) (
    input  wire                clk,
    input  wire                rst_n,

    //--------------------------- upstream (master) -------------------------
    // request channel (valid/ready)
    input  wire                req_valid,
    output reg                 req_ready,
    input  wire [AW-1:0]       req_addr,
    input  wire                req_write,
    input  wire [DW-1:0]       req_wdata,

    // response channel (valid/ready), delivered in request order.
    // Combinational read of the FIFO head; the head advances on pop in the
    // same cycle the handshake occurs, so no entry can be skipped or repeated.
    output wire                resp_valid,
    input  wire                resp_ready,
    output wire [AW-1:0]       resp_addr,
    output wire [DW-1:0]       resp_rdata,
    output wire                resp_error,

    //--------------------------- downstream (slaves) -----------------------
    // request pulses, at most one outstanding per slave by construction
    output reg  [NS-1:0]       slv_req_valid,
    output wire [AW-1:0]       slv_req_addr,   // valid with the corresponding pulse
    output wire                slv_req_write,
    output wire [DW-1:0]       slv_req_wdata,
    // response handshake, one cycle per response; one data bus per slave so
    // concurrent responses from different slaves never corrupt each other
    input  wire [NS-1:0]            slv_resp_valid,
    input  wire [NS*DW-1:0]         slv_resp_rdata
);

    //--------------------------------------------------------------------------
    // Local parameters and helper
    //--------------------------------------------------------------------------
    localparam integer SID_W   = (NS <= 1) ? 1 : clog2(NS);
    localparam integer PTR_W   = clog2(FIFO_DEPTH);
    localparam integer CNT_W   = clog2(FIFO_DEPTH + 1);

    function integer clog2;
        input integer value;
        integer i;
        begin
            clog2 = 0;
            for (i = value - 1; i > 0; i = i >> 1)
                clog2 = clog2 + 1;
        end
    endfunction

    // Elaboration-time parameter sanity
    initial begin
        if (FIFO_DEPTH < 2)
            $fatal(1, "slave_dispatch_frontend: FIFO_DEPTH must be >= 2");
        if (NS < 1 || NS > 4)
            $fatal(1, "slave_dispatch_frontend: NS must be 1..4 (extend BASE table)");
        if (AW < 13)
            $fatal(1, "slave_dispatch_frontend: AW must be >= 13 for 4KB decode pages");
    end

    // decode table (extend BASE4..BASEn when parameterizing NS beyond 4).
    // Wired constants; the decode block lists them explicitly in its
    // sensitivity list instead of using an array-sensitive @*.
    wire [AW-1:0] base0 = BASE0[AW-1:0];
    wire [AW-1:0] base1 = BASE1[AW-1:0];
    wire [AW-1:0] base2 = BASE2[AW-1:0];
    wire [AW-1:0] base3 = BASE3[AW-1:0];

    //--------------------------------------------------------------------------
    // Address decode (slave 0..NS-1, or none => error)
    //--------------------------------------------------------------------------
    reg [NS-1:0]    hit;
    reg             dec_error;
    reg [SID_W-1:0] dec_sid;
    integer         di;
    reg [AW-1:0]    base_sel;

    always @(*) begin
        hit       = {NS{1'b0}};
        dec_error = 1'b1;
        dec_sid   = {SID_W{1'b0}};
        for (di = 0; di < NS; di = di + 1) begin
            case (di)
                0: base_sel = base0;
                1: base_sel = base1;
                2: base_sel = base2;
                default: base_sel = base3;
            endcase
            if (req_addr[AW-1:12] == base_sel[AW-1:12]) begin
                hit[di]    = 1'b1;
                dec_error  = 1'b0;
                dec_sid    = di[SID_W-1:0];
            end
        end
    end

    //--------------------------------------------------------------------------
    // Per-slave state slots
    //   IDLE : no request in flight and no held result
    //   WAIT : request launched, awaiting slave response
    //   DONE : response received and stored, waiting its turn at the FIFO head
    //--------------------------------------------------------------------------
    localparam [1:0] IDLE = 2'd0,
                     WAIT = 2'd1,
                     DONE = 2'd2;

    reg [1:0]        slot_state [0:NS-1];
    reg [AW-1:0]     slot_addr  [0:NS-1];
    reg [DW-1:0]     slot_rdata [0:NS-1];

    // The selected target slot is free exactly when it is IDLE.
    wire target_free = slot_state[dec_sid] == IDLE;

    //--------------------------------------------------------------------------
    // Reorder FIFO: one entry per accepted request, in request order
    //--------------------------------------------------------------------------
    reg [PTR_W-1:0]   head, tail;
    reg [CNT_W-1:0]   fifo_count;
    reg               fifo_err    [0:FIFO_DEPTH-1];
    reg [SID_W-1:0]   fifo_sid    [0:FIFO_DEPTH-1];
    reg [AW-1:0]      fifo_addr   [0:FIFO_DEPTH-1];

    wire fifo_full  = (fifo_count == FIFO_DEPTH[CNT_W-1:0]);
    wire fifo_empty = (fifo_count == {CNT_W{1'b0}});

    wire f_err  = fifo_err[head];
    wire [SID_W-1:0] f_sid  = fifo_sid[head];
    wire [AW-1:0]    f_addr = fifo_addr[head];

    // Head entry can retire: error entries retire immediately; slave entries
    // retire once their slot holds a completed (DONE) response.
    wire head_done = fifo_empty ? 1'b0 :
                     (f_err || (slot_state[f_sid] == DONE));

    wire pop  = head_done && resp_ready;
    wire push = req_valid && req_ready;

    //--------------------------------------------------------------------------
    // Upstream accept and downstream launch (combinational)
    //--------------------------------------------------------------------------
    always @(*) begin
        req_ready = ~fifo_full && (dec_error || target_free);
    end

    // A downstream request is issued only for a decoded, idle slave.
    // Decode misses never toggle any slave request line.
    always @(*) begin : slv_req_comb
        integer si;
        for (si = 0; si < NS; si = si + 1)
            slv_req_valid[si] = push && !dec_error && (dec_sid == si[SID_W-1:0]);
    end

    assign slv_req_addr  = req_addr;
    assign slv_req_write = req_write;
    assign slv_req_wdata = req_wdata;

    //--------------------------------------------------------------------------
    // Response mux at the FIFO head (combinational).  Valid while the head
    // entry is retireable; pop (and therefore head advance) happens only with
    // resp_ready, giving one ordered response per cycle under no backpressure.
    //--------------------------------------------------------------------------
    assign resp_valid = head_done;
    assign resp_addr  = f_addr;
    assign resp_error = f_err;
    assign resp_rdata = f_err ? {DW{1'b0}} : slot_rdata[f_sid];

    //--------------------------------------------------------------------------
    // Sequential logic: FIFO, slots, output registers
    //--------------------------------------------------------------------------
    integer k;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            head       <= {PTR_W{1'b0}};
            tail       <= {PTR_W{1'b0}};
            fifo_count <= {CNT_W{1'b0}};
            for (k = 0; k < NS; k = k + 1) begin
                slot_state[k] <= IDLE;
                slot_addr[k]  <= {AW{1'b0}};
                slot_rdata[k] <= {DW{1'b0}};
            end
            for (k = 0; k < FIFO_DEPTH; k = k + 1) begin
                fifo_err[k]  <= 1'b0;
                fifo_sid[k]  <= {SID_W{1'b0}};
                fifo_addr[k] <= {AW{1'b0}};
            end
        end else begin
            //--------------------------------------------------------------
            // Reorder FIFO pointers / occupancy
            //--------------------------------------------------------------
            if (push) begin
                fifo_err[tail]  <= dec_error;
                fifo_sid[tail]  <= dec_sid;
                fifo_addr[tail] <= req_addr;
                tail            <= tail + 1'b1;
            end

            if (push && !pop)
                fifo_count <= fifo_count + 1'b1;
            else if (!push && pop)
                fifo_count <= fifo_count - 1'b1;

            if (pop)
                head <= head + 1'b1;

            //--------------------------------------------------------------
            // Per-slave slot updates
            //--------------------------------------------------------------
            for (k = 0; k < NS; k = k + 1) begin
                if (slv_resp_valid[k]) begin
                    // slave replies: capture result, mark held for in-order retire
                    slot_state[k] <= DONE;
                    slot_rdata[k] <= slv_resp_rdata[k*DW +: DW];
                end else if (push && !dec_error && (dec_sid == k[SID_W-1:0])) begin
                    // new request launched into an IDLE slot
                    slot_state[k] <= WAIT;
                    slot_addr[k]  <= req_addr;
                end else if (pop && !f_err && (f_sid == k[SID_W-1:0])) begin
                    // head of FIFO retired this slot's held result
                    slot_state[k] <= IDLE;
                end
            end
        end
    end

endmodule
