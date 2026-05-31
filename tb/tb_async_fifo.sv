//----------------------------------------------------------------------------------------
//                   --     Copyright ChaseYang Technology. Co. Ltd      --
//                   --             All rights reserved.                --
//----------------------------------------------------------------------------------------
// --  Module       : tb_async_fifo
// --  Top Module   : async_fifo
// --  Project      : async
// --  Author       : yc
//----------------------------------------------------------------------------------------
// --  Description  : Testbench for async_fifo — dual-clock, two testcases:
// --                 TC1: Basic write-then-read integrity
// --                 TC2: Full/empty stress with simultaneous read/write
//----------------------------------------------------------------------------------------
// --  History      :
// --  Ver             By                      Date
// --  V1.000          yc                      2026-05-31
// --  Description  :   Initial implementation.
//----------------------------------------------------------------------------------------

`define SIMU_ON

//synopsys translate_off
`timescale 1 ns / 1 ps
//synopsys translate_on

module tb_async_fifo();

    //-----------------------------------parameter------------------------------------------//

    localparam DATA_WIDTH          = 8;
    localparam FIFO_DEPTH          = 16;
    localparam ALMOST_FULL_OFFSET  = 2;
    localparam ALMOST_EMPTY_OFFSET = 2;
    localparam FWFT_EN             = 0;
    localparam CDC_SYNC_STAGES     = 2;

    localparam PTR_WIDTH           = $clog2(FIFO_DEPTH) + 1;

    localparam WR_CLK_PERIOD       = 10;   // 100 MHz
    localparam RD_CLK_PERIOD       = 13;   // ~76.9 MHz (fractional relationship)

    //-----------------------------------wire & reg-----------------------------------------//

    reg                            clk_wr;
    reg                            clk_rd;
    reg                            rst_sys;

    reg        [DATA_WIDTH-1:0]    wr_data;
    reg                            wr_en;
    wire                           wr_full;
    wire                           wr_almost_full;
    wire       [PTR_WIDTH-1:0]     wr_data_count;

    reg                            rd_en;
    wire       [DATA_WIDTH-1:0]    rd_data;
    wire                           rd_empty;
    wire                           rd_almost_empty;
    wire       [PTR_WIDTH-1:0]     rd_data_count;

    int                            error_count;

    //-----------------------------------reset----------------------------------------------//
    initial begin
        rst_sys = 1'b1;
        #50;
        rst_sys = 1'b0;
    end

    //-----------------------------------clock----------------------------------------------//

    // Write clock: 100 MHz
    initial begin
        clk_wr = 1'b0;
        forever begin
            #(WR_CLK_PERIOD / 2.0);
            clk_wr = ~clk_wr;
        end
    end

    // Read clock: ~76.9 MHz (fractional relationship with write clock)
    initial begin
        clk_rd = 1'b0;
        forever begin
            #(RD_CLK_PERIOD / 2.0);
            clk_rd = ~clk_rd;
        end
    end

    //-----------------------------------test-----------------------------------------------//
    initial begin
        error_count = 0;

        // Initialize
        wr_data = '0;
        wr_en   = 1'b0;
        rd_en   = 1'b0;

        // Wait for reset release
        @(negedge rst_sys);
        repeat (5) @(posedge clk_wr);
        repeat (5) @(posedge clk_rd);

        // Run testcases
        tc_basic_write_read();
        tc_full_empty_stress();

        // Report
        if (error_count == 0) begin
            $display("=======================================");
            $display("  SIMULATION PASSED — %0d errors", error_count);
            $display("=======================================");
        end
        else begin
            $display("=======================================");
            $display("  SIMULATION FAILED — %0d errors", error_count);
            $display("=======================================");
        end
        $finish();
    end

    //-----------------------------------timeout--------------------------------------------//
    initial begin
        #10_000_000; // 10 ms timeout
        $error("SIMULATION TIMEOUT!");
        $finish();
    end

    //-----------------------------------dut------------------------------------------------//

    async_fifo
    #(
        .DATA_WIDTH             ( DATA_WIDTH             ),
        .FIFO_DEPTH             ( FIFO_DEPTH             ),
        .ALMOST_FULL_OFFSET     ( ALMOST_FULL_OFFSET     ),
        .ALMOST_EMPTY_OFFSET    ( ALMOST_EMPTY_OFFSET    ),
        .FWFT_EN                ( FWFT_EN                ),
        .CDC_SYNC_STAGES        ( CDC_SYNC_STAGES        )
    )
    async_fifo_inst
    (
        .clk_wr                 ( clk_wr                 ),
        .clk_rd                 ( clk_rd                 ),
        .rst_sys                ( rst_sys                ),

        .i_wr_data              ( wr_data                ),
        .i_wr_en                ( wr_en                  ),
        .o_wr_full              ( wr_full                ),
        .o_wr_almost_full       ( wr_almost_full         ),
        .o_wr_data_count        ( wr_data_count          ),

        .i_rd_en                ( rd_en                  ),
        .o_rd_data              ( rd_data                ),
        .o_rd_empty             ( rd_empty               ),
        .o_rd_almost_empty      ( rd_almost_empty        ),
        .o_rd_data_count        ( rd_data_count          )
    );

    //-----------------------------------fsdb-----------------------------------------------//
    `ifdef DUMP_FSDB
    initial begin
        $fsdbDumpvars();
        $fsdbDumpMDA();
    end
    `endif

    //----------------------------------------------------------------------------------------
    // Task: tc_basic_write_read
    // Write FIFO_DEPTH/2 words sequentially, then read them back, verify data integrity.
    //----------------------------------------------------------------------------------------
    task automatic tc_basic_write_read();
        reg [DATA_WIDTH-1:0] readback_data;
        int                  i;

        $display("-----------------------------------------");
        $display("TC1: Basic Write-Then-Read Integrity");
        $display("-----------------------------------------");

        // -- Phase 1: Write FIFO_DEPTH/2 words --
        // Use #1 delay after posedge to avoid race with DUT sampling
        wr_en   = 1'b0;
        wr_data = '0;
        for (i = 0; i < FIFO_DEPTH/2; i = i + 1) begin
            @(posedge clk_wr);
            #1;
            wr_data = i[DATA_WIDTH-1:0];
            wr_en   = 1'b1;
        end
        @(posedge clk_wr);
        #1;
        wr_en   = 1'b0;
        wr_data = '0;

        // Wait for write to settle through CDC to read domain
        repeat (CDC_SYNC_STAGES + 2) @(posedge clk_rd);

        // Verify data count on read side
        if (rd_data_count != FIFO_DEPTH/2) begin
            $error("TC1 FAIL: Expected rd_data_count=%0d, got %0d", FIFO_DEPTH/2, rd_data_count);
            error_count = error_count + 1;
        end

        // Verify not empty
        if (rd_empty) begin
            $error("TC1 FAIL: Expected rd_empty=0 after write");
            error_count = error_count + 1;
        end

        // -- Phase 2: Read back and verify --
        // Read with #1 delay: sample rd_data after DUT updates settle
        for (i = 0; i < FIFO_DEPTH/2; i = i + 1) begin
            @(posedge clk_rd);
            #1;
            readback_data = rd_data;     // sample pre-fetched word
            rd_en = 1'b1;                // advance to next
            @(posedge clk_rd);
            #1;
            rd_en = 1'b0;

            if (readback_data != i[DATA_WIDTH-1:0]) begin
                $error("TC1 FAIL: idx=%0d, expected=0x%0h, got=0x%0h",
                       i, i[DATA_WIDTH-1:0], readback_data);
                error_count = error_count + 1;
            end
        end

        // Verify empty after reading all data
        @(posedge clk_rd);
        if (!rd_empty) begin
            $error("TC1 FAIL: Expected rd_empty=1 after reading all data");
            error_count = error_count + 1;
        end

        $display("TC1: Complete (errors=%0d)", error_count);
    endtask

    //----------------------------------------------------------------------------------------
    // Task: tc_full_empty_stress
    // Fill FIFO to full, verify full flag and write blocking.
    // Then drain to empty, verify empty flag and read blocking.
    // Verify almost_full / almost_empty flags.
    //----------------------------------------------------------------------------------------
    task automatic tc_full_empty_stress();
        int i;
        int base_error;

        $display("-----------------------------------------");
        $display("TC2: Full/Empty Stress + Almost Flags");
        $display("-----------------------------------------");
        base_error = error_count;

        // -- Phase 1: Fill until full --
        // Use #1 delay after posedge to avoid race with DUT sampling
        wr_en   = 1'b0;
        wr_data = '0;
        i = 0;
        while (!wr_full) begin
            @(posedge clk_wr);
            #1;
            wr_data = i[DATA_WIDTH-1:0];
            wr_en   = 1'b1;
            i = i + 1;
        end
        @(posedge clk_wr);
        #1;
        wr_en = 1'b0;

        $display("TC2: FIFO full after %0d writes", i);

        // Verify full flag
        if (!wr_full) begin
            $error("TC2 FAIL: Expected wr_full=1");
            error_count = error_count + 1;
        end

        // Verify almost_full was asserted (ALMOST_FULL_OFFSET=2)
        if (!wr_almost_full) begin
            $error("TC2 FAIL: Expected wr_almost_full=1 when full");
            error_count = error_count + 1;
        end

        // -- Phase 2: Attempt write when full (should be silently ignored) --
        @(posedge clk_wr);
        wr_data = 8'hFF;
        wr_en   = 1'b1;
        @(posedge clk_wr);
        wr_en   = 1'b0;

        // Wait for read domain to see the full FIFO
        repeat (CDC_SYNC_STAGES + 2) @(posedge clk_rd);

        // Data count should not exceed FIFO_DEPTH
        if (rd_data_count > FIFO_DEPTH) begin
            $error("TC2 FAIL: rd_data_count=%0d exceeds FIFO_DEPTH=%0d after overflow attempt",
                   rd_data_count, FIFO_DEPTH);
            error_count = error_count + 1;
        end

        // -- Phase 3: Read until empty --
        i = 0;
        while (!rd_empty) begin
            @(posedge clk_rd);
            rd_en = 1'b1;
            @(posedge clk_rd);
            rd_en = 1'b0;
            i = i + 1;
        end

        $display("TC2: FIFO empty after %0d reads", i);

        // Verify empty flag
        if (!rd_empty) begin
            $error("TC2 FAIL: Expected rd_empty=1");
            error_count = error_count + 1;
        end

        // Verify almost_empty was asserted (ALMOST_EMPTY_OFFSET=2)
        if (!rd_almost_empty) begin
            $error("TC2 FAIL: Expected rd_almost_empty=1 when empty");
            error_count = error_count + 1;
        end

        // Verify data count is zero
        if (rd_data_count != 0) begin
            $error("TC2 FAIL: Expected rd_data_count=0 when empty, got %0d", rd_data_count);
            error_count = error_count + 1;
        end

        // -- Phase 4: Attempt read when empty (should be silently ignored) --
        @(posedge clk_rd);
        rd_en = 1'b1;
        @(posedge clk_rd);
        rd_en = 1'b0;

        // Should still be empty
        if (!rd_empty) begin
            $error("TC2 FAIL: Expected rd_empty=1 after underflow attempt");
            error_count = error_count + 1;
        end

        $display("TC2: Complete (errors=%0d)", error_count - base_error);
    endtask

endmodule
