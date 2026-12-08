//==============================================================================
// tb_frontend.v
//
// Self-checking testbench for slave_dispatch_frontend.
//
// Scenarios
//   Phase 1  fast slave overtakes slow slave; responses still retire in
//            request order and every data word keeps its own address.
//   Phase 2  address-decode miss: error response, zero downstream pulses,
//            ordering preserved around the error.
//   Phase 3  no-backpressure throughput: one request / one response per cycle
//            across distinct (prompt) slaves.
//   Phase 4  same slave back-to-back: front-end back-pressures (ready low)
//            while the slot is occupied, then accepts the next request.
//   Phase 5  response backpressure: resp_ready stalls retire ordering without
//            corrupting held results.
//
// Exit: $display "TEST PASSED" / "TEST FAILED", plus a watchdog timeout.
//==============================================================================
`timescale 1ns/1ps

module tb_frontend;

    localparam integer NS   = 4;
    localparam integer AW   = 32;
    localparam integer DW   = 32;
    localparam integer DEPTH = 8;

    reg                clk;
    reg                rst_n;

    // upstream
    reg                req_valid;
    wire               req_ready;
    reg  [AW-1:0]      req_addr;
    reg                req_write;
    reg  [DW-1:0]      req_wdata;

    wire               resp_valid;
    reg                resp_ready;
    wire [AW-1:0]      resp_addr;
    wire [DW-1:0]      resp_rdata;
    wire               resp_error;

    // downstream flattened buses
    wire [NS-1:0]      slv_req_valid;
    wire [AW-1:0]      slv_req_addr;
    wire               slv_req_write;
    wire [DW-1:0]      slv_req_wdata;
    wire [NS-1:0]      slv_resp_valid;
    wire [NS*DW-1:0]   slv_resp_rdata;

    // per-slave latencies (driven by the test between phases)
    reg  [15:0]        latency [0:NS-1];

    // per-slave instrumentation
    wire [31:0]        pulse_cnt [0:NS-1];
    wire [31:0]        viol_cnt  [0:NS-1];

    integer            i;
    integer            errors;
    integer            total_accepted;
    integer            total_responses;

    //--------------------------------------------------------------------------
    // DUT
    //--------------------------------------------------------------------------
    slave_dispatch_frontend #(
        .NS(NS), .AW(AW), .DW(DW), .FIFO_DEPTH(DEPTH),
        .BASE0(32'h0000_0000),
        .BASE1(32'h0000_1000),
        .BASE2(32'h0000_2000),
        .BASE3(32'h0000_3000)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .req_valid(req_valid), .req_ready(req_ready),
        .req_addr(req_addr), .req_write(req_write), .req_wdata(req_wdata),
        .resp_valid(resp_valid), .resp_ready(resp_ready),
        .resp_addr(resp_addr), .resp_rdata(resp_rdata), .resp_error(resp_error),
        .slv_req_valid(slv_req_valid),
        .slv_req_addr(slv_req_addr),
        .slv_req_write(slv_req_write),
        .slv_req_wdata(slv_req_wdata),
        .slv_resp_valid(slv_resp_valid),
        .slv_resp_rdata(slv_resp_rdata)
    );

    //--------------------------------------------------------------------------
    // Slave models
    //--------------------------------------------------------------------------
    genvar g;
    generate
        for (g = 0; g < NS; g = g + 1) begin : g_slaves
            latency_slave #(.AW(AW), .DW(DW), .SLAVE_ID(g)) u_slave (
                .clk(clk), .rst_n(rst_n),
                .latency_i(latency[g]),
                .req_valid(slv_req_valid[g]),
                .req_addr(slv_req_addr),
                .req_write(slv_req_write),
                .req_wdata(slv_req_wdata),
                .resp_valid(slv_resp_valid[g]),
                .resp_rdata(slv_resp_rdata[g*DW +: DW]),
                .pulse_count(pulse_cnt[g]),
                .violation_count(viol_cnt[g])
            );
        end
    endgenerate

    //--------------------------------------------------------------------------
    // Clock
    //--------------------------------------------------------------------------
    initial clk = 1'b0;
    always #5 clk = ~clk;

    //--------------------------------------------------------------------------
    // In-order expectation queue (mirrors the DUT reorder FIFO)
    //--------------------------------------------------------------------------
    localparam integer QD = 32;
    reg [AW-1:0] exp_addr  [0:QD-1];
    reg          exp_err   [0:QD-1];
    reg [DW-1:0] exp_data  [0:QD-1];
    integer      q_head, q_tail, q_count;

    function [DW-1:0] expected_read;
        input integer sid;
        input [AW-1:0] addr;
        reg [DW-1:0] tag;
        begin
            // must match latency_slave.read_value: addr ^ {SID, 8'hA5}
            tag = {{(DW-16){1'b0}}, sid[7:0], 8'hA5};
            expected_read = addr ^ tag;
        end
    endfunction

    task automatic push_expect(input [AW-1:0] addr, input is_err, input integer sid);
        begin
            if (q_count == QD) begin
                $display("FAIL: expectation queue overflow");
                errors = errors + 1;
            end else begin
                exp_addr[q_tail] = addr;
                exp_err[q_tail]  = is_err;
                exp_data[q_tail] = is_err ? {DW{1'b0}} : expected_read(sid, addr);
                q_tail = (q_tail + 1) % QD;
                q_count = q_count + 1;
            end
        end
    endtask

    //--------------------------------------------------------------------------
    // Response checker: strict request-order retirement.
    // Sampled on negedge so every posedge NBA update in the DUT has settled
    // (race-free sampling of the registered outputs).
    //--------------------------------------------------------------------------
    always @(negedge clk) begin
        if (rst_n && resp_valid && resp_ready) begin
            total_responses = total_responses + 1;
            if (q_count == 0) begin
                $display("FAIL [%0t]: unexpected response, no request outstanding", $time);
                errors = errors + 1;
            end else begin
                if (resp_addr !== exp_addr[q_head]) begin
                    $display("FAIL [%0t]: out-of-order addr. exp %h got %h",
                             $time, exp_addr[q_head], resp_addr);
                    errors = errors + 1;
                end
                if (resp_error !== exp_err[q_head]) begin
                    $display("FAIL [%0t]: error flag mismatch at %h. exp %b got %b",
                             $time, resp_addr, exp_err[q_head], resp_error);
                    errors = errors + 1;
                end
                if (!resp_error && (resp_rdata !== exp_data[q_head])) begin
                    $display("FAIL [%0t]: data mismatch at %h. exp %h got %h",
                             $time, resp_addr, exp_data[q_head], resp_rdata);
                    errors = errors + 1;
                end
                q_head = (q_head + 1) % QD;
                q_count = q_count - 1;
            end
        end
    end

    // One-hot check on request and response side buses (negedge sampling)
    integer ones;
    always @(negedge clk) begin
        if (rst_n) begin
            ones = 0;
            for (i = 0; i < NS; i = i + 1)
                if (slv_req_valid[i]) ones = ones + 1;
            if (ones > 1) begin
                $display("FAIL [%0t]: more than one slave request in one cycle", $time);
                errors = errors + 1;
            end
        end
    end

    //--------------------------------------------------------------------------
    // Continuous monitors
    //   overtake_seen : a fast slot is DONE while the slow slot is still WAIT
    //   best_run      : longest back-to-back run of accepted retirements
    //--------------------------------------------------------------------------
    reg         overtake_seen;
    integer     run_len, best_run;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            overtake_seen <= 1'b0;
            run_len        <= 0;
            best_run       <= 0;
        end else begin
            if ((dut.slot_state[1] == 2'd2 || dut.slot_state[2] == 2'd2)
                 && dut.slot_state[0] == 2'd1)
                overtake_seen <= 1'b1;
            if (resp_valid && resp_ready) begin
                run_len  <= run_len + 1;
                best_run <= (run_len + 1 > best_run) ? run_len + 1 : best_run;
            end else begin
                run_len <= 0;
            end
        end
    end

    //--------------------------------------------------------------------------
    // Helpers
    //--------------------------------------------------------------------------
    task automatic do_reset;
        begin
            rst_n     = 1'b0;
            req_valid = 1'b0;
            req_addr  = {AW{1'b0}};
            req_write = 1'b0;
            req_wdata = {DW{1'b0}};
            resp_ready = 1'b1;
            q_head = 0; q_tail = 0; q_count = 0;
            // note: total_accepted / total_responses are global cumulative
            // counters and are intentionally NOT cleared here
            repeat (4) @(posedge clk);
            rst_n = 1'b1;
            @(posedge clk);
        end
    endtask

    // Fire one request and wait until the front-end accepts it.
    // Stimulus is driven on negedge (blocking) so the DUT samples stable
    // values on the following posedge; the expectation is pushed in lockstep
    // with that acceptance cycle.
    task automatic send_request(input [AW-1:0] addr, input write);
        integer sid_local, hit_local, s;
        begin
            @(negedge clk);
            req_valid = 1'b1;
            req_addr  = addr;
            req_write = write;
            req_wdata = {DW{1'b0}};
            @(posedge clk);
            while (!req_ready) @(posedge clk);
            // accepted this cycle; decode the same way for the expectation
            // (slave s occupies page s, matching the DUT's BASEs = s*0x1000)
            hit_local = 0; sid_local = 0;
            for (s = 0; s < NS; s = s + 1) begin
                if (addr[AW-1:12] == s[19:0]) begin
                    hit_local = 1; sid_local = s;
                end
            end
            push_expect(addr, hit_local ? 1'b0 : 1'b1, sid_local);
            total_accepted = total_accepted + 1;
            @(negedge clk);
            req_valid = 1'b0;
        end
    endtask

    // Back-to-back stream: req_valid stays asserted, one acceptance per cycle
    // when ready is high.  Driven on negedge for race-free sampling.
    task automatic send_burst(input integer n, input integer sid0);
        integer n_accepted, sid_local;
        reg [AW-1:0] addr;
        begin
            n_accepted = 0;
            while (n_accepted < n) begin
                sid_local = (sid0 + n_accepted) % NS;
                addr      = sid_local * 32'h1000 + n_accepted * 4;
                @(negedge clk);
                req_valid = 1'b1;
                req_addr  = addr;
                req_write = 1'b0;
                @(posedge clk);
                if (req_ready) begin
                    push_expect(addr, 1'b0, sid_local);
                    total_accepted = total_accepted + 1;
                    n_accepted = n_accepted + 1;
                end
            end
            @(negedge clk);
            req_valid = 1'b0;
        end
    endtask

    task automatic wait_drain;
        begin
            @(posedge clk);
            while (q_count != 0) @(posedge clk);
            repeat (2) @(posedge clk);
        end
    endtask

    //--------------------------------------------------------------------------
    // Main stimulus
    //--------------------------------------------------------------------------
    integer t0, cycles, j;
    integer pulses_before, pulses_after;
    integer stall_cycles;

    initial begin
        if ($test$plusargs("dump")) begin
            $dumpfile("sim/wave.vcd");
            $dumpvars(0, tb_frontend);
        end

        errors = 0;
        total_accepted = 0;
        total_responses = 0;
        for (i = 0; i < NS; i = i + 1) latency[i] = 16'd1;

        //======================================================================
        // Phase 1: fast slave overtakes slow slave
        //======================================================================
        do_reset();
        latency[0] = 16'd5;   // slow
        latency[1] = 16'd1;   // fast
        latency[2] = 16'd1;
        latency[3] = 16'd1;
        $display("[phase1] slow=slave0(5 cyc), fast=slave1(1 cyc)");

        send_request(32'h0000_0010, 1'b0); // 1st -> slow slave 0
        // Immediately launch two fast requests; they must NOT pass slave 0 in
        // the response order even though their data returns much earlier.
        send_request(32'h0000_1010, 1'b0); // 2nd -> fast slave 1
        send_request(32'h0000_2010, 1'b0); // 3rd -> fast slave 2
        // While slow is pending, a new request to slave 0 must be back-pressured.
        // Poll from the first sampling edge and require at least one cycle of
        // ready==0 before the slot frees up.
        begin : stall_check
            stall_cycles = 0;
            @(negedge clk);
            req_valid = 1'b1; req_addr = 32'h0000_0020; req_write = 1'b0;
            while (1) begin
                @(posedge clk);
                if (req_ready) disable stall_check;
                stall_cycles = stall_cycles + 1;
            end
        end
        if (stall_cycles == 0) begin
            $display("FAIL [%0t]: second request to busy slave 0 was never gated", $time);
            errors = errors + 1;
        end else begin
            $display("[phase1] same-slave request back-pressured for %0d cycles", stall_cycles);
        end
        push_expect(32'h0000_0020, 1'b0, 0);
        total_accepted = total_accepted + 1;
        @(negedge clk);
        req_valid = 1'b0;

        wait_drain();
        if (total_responses !== 4) begin
            $display("FAIL: phase1 expected 4 responses, got %0d", total_responses);
            errors = errors + 1;
        end
        if (!overtake_seen) begin
            $display("FAIL: phase1 fast slave never completed ahead of slow slave");
            errors = errors + 1;
        end else begin
            $display("[phase1] overtaking observed: fast result held DONE while slow still WAIT");
        end
        // strict order check already done per-response in the checker
        $display("[phase1] %0d responses retired in request order", total_responses);

        //======================================================================
        // Phase 2: decode miss -> error, no downstream traffic
        //======================================================================
        total_responses = 0;
        do_reset();
        pulses_before = 0;
        for (i = 0; i < NS; i = i + 1) pulses_before = pulses_before + pulse_cnt[i];

        send_request(32'h0000_1004, 1'b0); // valid slave 1
        send_request(32'hDEAD_0000, 1'b1); // no slave -> error, write
        send_request(32'hBEEF_0008, 1'b0); // no slave -> error, read
        send_request(32'h0000_3004, 1'b0); // valid slave 3
        wait_drain();

        pulses_after = 0;
        for (i = 0; i < NS; i = i + 1) pulses_after = pulses_after + pulse_cnt[i];
        if ((pulses_after - pulses_before) !== 2) begin
            $display("FAIL: decode miss issued downstream pulses (delta=%0d, want 2)",
                     pulses_after - pulses_before);
            errors = errors + 1;
        end
        if (total_responses !== 4) begin
            $display("FAIL: phase2 expected 4 responses, got %0d", total_responses);
            errors = errors + 1;
        end
        $display("[phase2] 2 error responses delivered in order, 0 spurious slave pulses");

        //======================================================================
        // Phase 3: no-backpressure throughput, one per cycle
        //======================================================================
        total_responses = 0;
        do_reset();
        for (i = 0; i < NS; i = i + 1) latency[i] = 16'd1; // all prompt

        cycles = 0; t0 = total_accepted;
        @(posedge clk);
        send_burst(8, 0);            // rotates across 4 distinct slaves
        // send_burst returns one cycle after the last acceptance; count
        // accept cycles via ready history instead: measure response rate below.
        wait_drain();
        if (total_responses !== 8) begin
            $display("FAIL: phase3 expected 8 responses, got %0d", total_responses);
            errors = errors + 1;
        end

        // Dedicated accept-rate measurement: 4 requests, distinct slaves,
        // req_ready must be high on every request cycle -> exactly 4 cycles.
        total_responses = 0;
        @(posedge clk);
        begin : accept_rate
            integer n_ok, sid_local, accept_cycles;
            reg [AW-1:0] addr;
            n_ok = 0;
            accept_cycles = 0;
            for (j = 0; j < 4; j = j + 1) begin
                sid_local = j;
                addr      = sid_local * 32'h1000 + 32'h100 + j*4;
                @(negedge clk);
                req_valid = 1'b1;
                req_addr  = addr;
                req_write = 1'b0;
                @(posedge clk);
                accept_cycles = accept_cycles + 1;
                if (req_ready !== 1'b1) begin
                    $display("FAIL: phase3 backpressure at request %0d", j);
                    errors = errors + 1;
                end else begin
                    n_ok = n_ok + 1;
                    push_expect(addr, 1'b0, sid_local);
                    total_accepted = total_accepted + 1;
                end
            end
            @(negedge clk);
            req_valid = 1'b0;
            if (n_ok !== 4)
                $display("FAIL: phase3 only %0d/4 accepted at full rate", n_ok);
            else if (accept_cycles !== 4)
                $display("FAIL: phase3 %0d accepts took %0d cycles (want 4)", n_ok, accept_cycles);
            else
                $display("[phase3] 4 accepts in 4 cycles => one request per cycle");
        end
        // Response-side throughput is measured by the continuous monitor
        // (best_run): with 1-cycle slaves and no backpressure the 4 accepted
        // requests must retire back-to-back, i.e. a run of 4 cycles.
        wait_drain();
        if (best_run < 4)
            $display("FAIL: phase3 longest back-to-back retirement run %0d (want >=4)", best_run);
        else
            $display("[phase3] response side: %0d-cycle back-to-back retirement run", best_run);
        $display("[phase3] full-rate burst accepted, %0d ordered responses", total_responses);

        //======================================================================
        // Phase 4: same-slave back-to-back, ready must gate the second
        //======================================================================
        total_responses = 0;
        do_reset();
        latency[2] = 16'd3;
        send_request(32'h0000_2000, 1'b0); // slave 2, takes 3 cycles
        @(negedge clk);
        req_valid = 1'b1; req_addr = 32'h0000_2040; req_write = 1'b0;
        @(posedge clk);
        while (!req_ready) @(posedge clk);
        push_expect(32'h0000_2040, 1'b0, 2);
        total_accepted = total_accepted + 1;
        @(negedge clk);
        req_valid = 1'b0;
        wait_drain();
        if (total_responses !== 2) begin
            $display("FAIL: phase4 expected 2 responses, got %0d", total_responses);
            errors = errors + 1;
        end
        $display("[phase4] second same-slave request gated until slot free, then ordered");

        //======================================================================
        // Phase 5: response backpressure — block retire BEFORE issuing, so all
        // three responses are held and must drain in order on release.
        //======================================================================
        total_responses = 0;
        do_reset();
        for (i = 0; i < NS; i = i + 1) latency[i] = 16'd1;
        resp_ready = 1'b0;               // block retire first
        send_request(32'h0000_0000, 1'b0);
        send_request(32'h0000_1000, 1'b0);
        send_request(32'h0000_2000, 1'b0);
        // sanity: nothing can retire while resp_ready is low
        if (total_responses !== 0) begin
            $display("FAIL: phase5 retired %0d responses while blocked", total_responses);
            errors = errors + 1;
        end
        repeat (3) @(posedge clk);      // let all three complete into DONE slots
        if (total_responses !== 0) begin
            $display("FAIL: phase5 retired while blocked (post-wait)");
            errors = errors + 1;
        end
        @(negedge clk);
        resp_ready = 1'b1;               // release: all three, in order
        wait_drain();
        if (total_responses !== 3) begin
            $display("FAIL: phase5 expected 3 responses, got %0d", total_responses);
            errors = errors + 1;
        end
        $display("[phase5] held responses drained in order after resp_ready");

        //======================================================================
        // Final slave-protocol checks
        //======================================================================
        for (i = 0; i < NS; i = i + 1) begin
            if (viol_cnt[i] != 0) begin
                $display("FAIL: slave %0d saw %0d overlapping requests", i, viol_cnt[i]);
                errors = errors + 1;
            end
        end

        if (errors == 0)
            $display("\nTEST PASSED: %0d requests, in-order delivery, no protocol violations",
                     total_accepted);
        else
            $display("\nTEST FAILED: %0d check error(s)", errors);

        $finish;
    end

    // Watchdog
    initial begin
        #200000;
        $display("FAIL: watchdog timeout");
        $finish;
    end

endmodule
