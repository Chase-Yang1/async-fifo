//----------------------------------------------------------------------------------------
//                   --     Copyright ChaseYang Technology. Co. Ltd     --
//                   --             All rights reserved.                --
//----------------------------------------------------------------------------------------
// --  Module       : async_fifo
// --  Top Module   : N/A (IP Core)
// --  Project      : async
// --  Author       : yc
//----------------------------------------------------------------------------------------
// --  Description  : Parameterized asynchronous FIFO with Gray-code pointer sync.
// --                 Supports standard/FWFT read mode, almost-full/empty flags,
// --                 data counts, and configurable CDC synchronizer depth.
// --                 rst_sys is asynchronous-assert (posedge-sensitive in always
// --                 blocks). Sync de-assert via clock-edge sampling in each domain.
//----------------------------------------------------------------------------------------
// --  History      :
// --  Ver             By                      Date
// --  V1.000          yc                      2026-05-31
// --  Description  :   Initial implementation.
// --  Last Modified:  2026-05-31
//----------------------------------------------------------------------------------------

//`define SIMU_ON

//synopsys translate_off
`timescale 1 ns / 1 ps
//synopsys translate_on

module async_fifo
#(
    parameter  DATA_WIDTH                = 8  ,
    parameter  FIFO_DEPTH                = 16 ,
    parameter  ALMOST_FULL_OFFSET        = 1  ,
    parameter  ALMOST_EMPTY_OFFSET       = 1  ,
    parameter  FWFT_EN                   = 0  ,
    parameter  CDC_SYNC_STAGES           = 2
)
(
    input                                  clk_wr              ,
    input                                  clk_rd              ,
    input                                  rst_sys             ,

    input         [DATA_WIDTH-1:0]         i_wr_data           ,
    input                                  i_wr_en             ,
    output                                 o_wr_full           ,
    output                                 o_wr_almost_full    ,
    output        [$clog2(FIFO_DEPTH):0]   o_wr_data_count     ,

    input                                  i_rd_en             ,
    output        [DATA_WIDTH-1:0]         o_rd_data           ,
    output                                 o_rd_empty          ,
    output                                 o_rd_almost_empty   ,
    output        [$clog2(FIFO_DEPTH):0]   o_rd_data_count
);

    //----------------------------------------------------------------------------------------
    // Parameters
    //----------------------------------------------------------------------------------------

    //----------------------------------------------------------------------------------------
    // Localparams
    //----------------------------------------------------------------------------------------
    localparam  ADDR_WIDTH                = $clog2(FIFO_DEPTH);
    localparam  PTR_WIDTH                 = ADDR_WIDTH + 1;

    // -- Parameter validation --
    localparam  FIFO_DEPTH_MIN            = 4;
    localparam  CDC_SYNC_STAGES_MIN       = 2;

    //----------------------------------------------------------------------------------------
    // Reg & Wire
    //----------------------------------------------------------------------------------------

    // -- Write domain pointers --
    reg         [PTR_WIDTH-1:0]           wptr_bin;
    reg         [PTR_WIDTH-1:0]           wptr_gray;
    wire        [PTR_WIDTH-1:0]           wptr_bin_next;
    wire        [PTR_WIDTH-1:0]           wptr_gray_next;

    // -- Read domain pointers --
    reg         [PTR_WIDTH-1:0]           rptr_bin;
    reg         [PTR_WIDTH-1:0]           rptr_gray;
    wire        [PTR_WIDTH-1:0]           rptr_bin_next;
    wire        [PTR_WIDTH-1:0]           rptr_gray_next;

    // -- CDC synchronizer chains --
    reg         [PTR_WIDTH-1:0]           rptr_gray_sync_ff  [0:CDC_SYNC_STAGES-1];
    wire        [PTR_WIDTH-1:0]           rptr_gray_sync;
    wire        [PTR_WIDTH-1:0]           rptr_bin_sync;

    reg         [PTR_WIDTH-1:0]           wptr_gray_sync_ff  [0:CDC_SYNC_STAGES-1];
    wire        [PTR_WIDTH-1:0]           wptr_gray_sync;
    wire        [PTR_WIDTH-1:0]           wptr_bin_sync;

    // -- Data counts --
    reg         [PTR_WIDTH-1:0]           wr_data_count;
    reg         [PTR_WIDTH-1:0]           rd_data_count;

    // -- Output flags --
    reg                                    wr_full;
    reg                                    wr_almost_full;
    reg                                    rd_empty;
    reg                                    rd_almost_empty;

    // -- Dual-port RAM --
    reg         [DATA_WIDTH-1:0]          mem  [0:FIFO_DEPTH-1];

    // -- Read data register --
    reg         [DATA_WIDTH-1:0]          rd_data;

    //----------------------------------------------------------------------------------------
    // Combination Logic
    //----------------------------------------------------------------------------------------

    // -- Next pointer computation (gated by full/empty) --
    assign  wptr_bin_next = (i_wr_en && !wr_full)  ? wptr_bin + {{(PTR_WIDTH-1){1'b0}}, 1'b1} : wptr_bin;
    assign  rptr_bin_next = (i_rd_en && !rd_empty) ? rptr_bin + {{(PTR_WIDTH-1){1'b0}}, 1'b1} : rptr_bin;

    // -- Binary-to-Gray conversion --
    assign  wptr_gray_next = wptr_bin_next ^ (wptr_bin_next >> 1);
    assign  rptr_gray_next = rptr_bin_next ^ (rptr_bin_next >> 1);

    // -- Gray-to-Binary conversion function --
    function [PTR_WIDTH-1:0] gray2bin;
        input [PTR_WIDTH-1:0] gray;
        integer i;
        begin
            gray2bin[PTR_WIDTH-1] = gray[PTR_WIDTH-1];
            for (i = PTR_WIDTH-2; i >= 0; i = i - 1)
            begin
                gray2bin[i] = gray2bin[i+1] ^ gray[i];
            end
        end
    endfunction

    // -- Decode synchronized Gray pointers to binary --
    assign  rptr_bin_sync = gray2bin(rptr_gray_sync);
    assign  wptr_bin_sync = gray2bin(wptr_gray_sync);

    // -- Synchronized pointer tap (last stage of sync chain) --
    assign  rptr_gray_sync = rptr_gray_sync_ff[CDC_SYNC_STAGES-1];
    assign  wptr_gray_sync = wptr_gray_sync_ff[CDC_SYNC_STAGES-1];

    // -- Full flag: wptr_gray == {~rptr_gray_sync[MSB:MSB-1], rptr_gray_sync[MSB-2:0]} --
    //    For PTR_WIDTH >= 3, use the standard Cummings formula.
    //    For PTR_WIDTH == 2 (FIFO_DEPTH=2, edge case), full is wptr_gray == ~rptr_gray_sync.
    wire  full_comb;
    generate
        if (PTR_WIDTH >= 3)
        begin : gen_full_cmp
            assign  full_comb = (wptr_gray_next == {~rptr_gray_sync[PTR_WIDTH-1:PTR_WIDTH-2],
                                                      rptr_gray_sync[PTR_WIDTH-3:0]});
        end
        else
        begin : gen_full_cmp_2
            assign  full_comb = (wptr_gray_next == ~rptr_gray_sync);
        end
    endgenerate

    // -- Empty flag: rptr_gray == wptr_gray_sync --
    wire  empty_comb;
    assign  empty_comb = (rptr_gray_next == wptr_gray_sync);

    // -- Data count computation (PTR_WIDTH-bit arithmetic handles wrap-around) --
    wire  [PTR_WIDTH-1:0]                  wr_data_count_comb;
    wire  [PTR_WIDTH-1:0]                  rd_data_count_comb;
    assign  wr_data_count_comb = wptr_bin_next - rptr_bin_sync;
    assign  rd_data_count_comb = wptr_bin_sync - rptr_bin_next;

    // -- Almost full: remaining space = FIFO_DEPTH - data_count <= ALMOST_FULL_OFFSET --
    wire  almost_full_comb;
    assign  almost_full_comb = ((FIFO_DEPTH - wr_data_count_comb) <= ALMOST_FULL_OFFSET);

    // -- Almost empty: data_count <= ALMOST_EMPTY_OFFSET --
    wire  almost_empty_comb;
    assign  almost_empty_comb = (rd_data_count_comb <= ALMOST_EMPTY_OFFSET);

    //----------------------------------------------------------------------------------------
    // Sequential Logic — Write Domain (clk_wr)
    //----------------------------------------------------------------------------------------

    // -- Write pointers --
    always @(posedge clk_wr or posedge rst_sys)
    begin
        if (rst_sys)
        begin
            wptr_bin  <= {PTR_WIDTH{1'b0}};
            wptr_gray <= {PTR_WIDTH{1'b0}};
        end
        else
        begin
            wptr_bin  <= wptr_bin_next;
            wptr_gray <= wptr_gray_next;
        end
    end

    // -- Write domain output flags --
    always @(posedge clk_wr or posedge rst_sys)
    begin
        if (rst_sys)
        begin
            wr_full         <= 1'b0;
            wr_almost_full  <= 1'b0;
            wr_data_count   <= {PTR_WIDTH{1'b0}};
        end
        else
        begin
            wr_full         <= full_comb;
            wr_almost_full  <= almost_full_comb;
            wr_data_count   <= wr_data_count_comb;
        end
    end

    //----------------------------------------------------------------------------------------
    // Sequential Logic — Read Domain (clk_rd)
    //----------------------------------------------------------------------------------------

    // -- Read pointers --
    always @(posedge clk_rd or posedge rst_sys)
    begin
        if (rst_sys)
        begin
            rptr_bin  <= {PTR_WIDTH{1'b0}};
            rptr_gray <= {PTR_WIDTH{1'b0}};
        end
        else
        begin
            rptr_bin  <= rptr_bin_next;
            rptr_gray <= rptr_gray_next;
        end
    end

    // -- Read domain output flags --
    always @(posedge clk_rd or posedge rst_sys)
    begin
        if (rst_sys)
        begin
            rd_empty         <= 1'b1;
            rd_almost_empty  <= 1'b1;
            rd_data_count    <= {PTR_WIDTH{1'b0}};
        end
        else
        begin
            rd_empty         <= empty_comb;
            rd_almost_empty  <= almost_empty_comb;
            rd_data_count    <= rd_data_count_comb;
        end
    end

    //----------------------------------------------------------------------------------------
    // Dual-Port RAM — Write Port (clk_wr)
    //----------------------------------------------------------------------------------------
    // No reset on mem array — required for BRAM inference

    always @(posedge clk_wr)
    begin
        if (i_wr_en && !wr_full)
        begin
            mem[wptr_bin[ADDR_WIDTH-1:0]] <= i_wr_data;
        end
    end

    //----------------------------------------------------------------------------------------
    // Dual-Port RAM — Read Path (clk_rd)
    //----------------------------------------------------------------------------------------

    generate
        if (FWFT_EN == 0)
        begin : gen_rd_std
            // Standard mode: pre-fetch next address, data appears one cycle after i_rd_en
            always @(posedge clk_rd or posedge rst_sys)
            begin
                if (rst_sys)
                begin
                    rd_data <= {DATA_WIDTH{1'b0}};
                end
                else
                begin
                    rd_data <= mem[rptr_bin_next[ADDR_WIDTH-1:0]];
                end
            end
        end
        else
        begin : gen_rd_fwft
            // FWFT mode: first word appears immediately when FIFO becomes non-empty.
            // Use empty_comb (not rd_empty) to avoid one-cycle lag on first-word display.
            // Use rptr_bin_next for the address so that after a read, the next word
            // appears in the same cycle.
            always @(posedge clk_rd or posedge rst_sys)
            begin
                if (rst_sys)
                begin
                    rd_data <= {DATA_WIDTH{1'b0}};
                end
                else if (!empty_comb)
                begin
                    rd_data <= mem[rptr_bin_next[ADDR_WIDTH-1:0]];
                end
            end
        end
    endgenerate

    //----------------------------------------------------------------------------------------
    // CDC — Synchronizer Chains
    //----------------------------------------------------------------------------------------

    // -- rptr_gray → write domain (clk_wr) --
    generate
        genvar  g_wr;
        for (g_wr = 0; g_wr < CDC_SYNC_STAGES; g_wr = g_wr + 1)
        begin : gen_rptr_sync
            if (g_wr == 0)
            begin : gen_first
                always @(posedge clk_wr or posedge rst_sys)
                begin
                    if (rst_sys)
                    begin
                        rptr_gray_sync_ff[0] <= {PTR_WIDTH{1'b0}};
                    end
                    else
                    begin
                        rptr_gray_sync_ff[0] <= rptr_gray;
                    end
                end
            end
            else
            begin : gen_rest
                always @(posedge clk_wr or posedge rst_sys)
                begin
                    if (rst_sys)
                    begin
                        rptr_gray_sync_ff[g_wr] <= {PTR_WIDTH{1'b0}};
                    end
                    else
                    begin
                        rptr_gray_sync_ff[g_wr] <= rptr_gray_sync_ff[g_wr-1];
                    end
                end
            end
        end
    endgenerate

    // -- wptr_gray → read domain (clk_rd) --
    generate
        genvar  g_rd;
        for (g_rd = 0; g_rd < CDC_SYNC_STAGES; g_rd = g_rd + 1)
        begin : gen_wptr_sync
            if (g_rd == 0)
            begin : gen_first
                always @(posedge clk_rd or posedge rst_sys)
                begin
                    if (rst_sys)
                    begin
                        wptr_gray_sync_ff[0] <= {PTR_WIDTH{1'b0}};
                    end
                    else
                    begin
                        wptr_gray_sync_ff[0] <= wptr_gray;
                    end
                end
            end
            else
            begin : gen_rest
                always @(posedge clk_rd or posedge rst_sys)
                begin
                    if (rst_sys)
                    begin
                        wptr_gray_sync_ff[g_rd] <= {PTR_WIDTH{1'b0}};
                    end
                    else
                    begin
                        wptr_gray_sync_ff[g_rd] <= wptr_gray_sync_ff[g_rd-1];
                    end
                end
            end
        end
    endgenerate

    //----------------------------------------------------------------------------------------
    // Output Assignments
    //----------------------------------------------------------------------------------------

    assign  o_wr_full         = wr_full;
    assign  o_wr_almost_full  = wr_almost_full;
    assign  o_wr_data_count   = wr_data_count;

    assign  o_rd_data         = rd_data;
    assign  o_rd_empty        = rd_empty;
    assign  o_rd_almost_empty = rd_almost_empty;
    assign  o_rd_data_count   = rd_data_count;

    //----------------------------------------------------------------------------------------
    // Instance
    //----------------------------------------------------------------------------------------

    //----------------------------------------------------------------------------------------
    // Parameter Validation
    //----------------------------------------------------------------------------------------

    // FIFO_DEPTH must be at least 4 for the Gray-pointer full/empty scheme to work.
    // Lower depths produce invalid part-select ranges.
    generate
        if (FIFO_DEPTH < FIFO_DEPTH_MIN)
        begin : gen_err_fifo_depth
            ERROR_FIFO_DEPTH_MUST_BE_AT_LEAST_4  invalid_parameter();
        end
    endgenerate

    // CDC_SYNC_STAGES must be at least 2 for proper metastability protection.
    generate
        if (CDC_SYNC_STAGES < CDC_SYNC_STAGES_MIN)
        begin : gen_err_cdc_stages
            ERROR_CDC_SYNC_STAGES_MUST_BE_AT_LEAST_2  invalid_parameter();
        end
    endgenerate

endmodule

/*
//----------------------------------------------------------------------------------------
// Instance Template
//----------------------------------------------------------------------------------------
async_fifo
#(
    .DATA_WIDTH             ( 8                     ),
    .FIFO_DEPTH             ( 16                    ),
    .ALMOST_FULL_OFFSET     ( 1                     ),
    .ALMOST_EMPTY_OFFSET    ( 1                     ),
    .FWFT_EN                ( 0                     ),
    .CDC_SYNC_STAGES        ( 2                     )
)
async_fifo_inst
(
    .clk_wr                 (                       ),
    .clk_rd                 (                       ),
    .rst_sys                (                       ),

    .i_wr_data              (                       ),
    .i_wr_en                (                       ),
    .o_wr_full              (                       ),
    .o_wr_almost_full       (                       ),
    .o_wr_data_count        (                       ),

    .i_rd_en                (                       ),
    .o_rd_data              (                       ),
    .o_rd_empty             (                       ),
    .o_rd_almost_empty      (                       ),
    .o_rd_data_count        (                       )
);
*/
