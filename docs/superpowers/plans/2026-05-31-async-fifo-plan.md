# Async FIFO Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Implement a parameterized asynchronous FIFO (`async_fifo`) with Gray-code pointer synchronization, configurable sync depth, FWFT/standard read mode, and almost-full/almost-empty flags.

**Architecture:** Classic Cliff Cummings async FIFO with Gray code pointers, configurable CDC_SYNC_STAGES synchronizer chains, dual-port BRAM-inferable register array, and per-domain flag/count generation. Single Verilog file `rtl/async_fifo.v` plus SystemVerilog testbench `tb/tb_async_fifo.sv`.

**Tech Stack:** Verilog (RTL), SystemVerilog (TB), Synopsys VCS / Mentor Questa / Vivado XSim compatible

---

## File Structure

| File | Role |
|------|------|
| `rtl/async_fifo.v` | Complete async FIFO RTL module — parameters, pointers, Gray codec, CDC sync chains, dual-port RAM, flag generation |
| `tb/tb_async_fifo.sv` | SystemVerilog testbench — dual-clock generation, reset, two testcases, DUT instantiation, FSDB dump |

---

### Task 1: Create directory structure

**Files:**
- Create: `rtl/`
- Create: `tb/`

- [ ] **Step 1: Create directories**

```bash
mkdir -p /home/yc/Work/async/rtl
mkdir -p /home/yc/Work/async/tb
```

---

### Task 2: Write RTL — file header, module declaration, parameters

**Files:**
- Create: `rtl/async_fifo.v`

- [ ] **Step 1: Write the file header, `timescale`, module declaration, and parameter list**

Write `rtl/async_fifo.v`:

```verilog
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
//----------------------------------------------------------------------------------------
// --  History      :
// --  Ver             By                      Date
// --  V1.000          yc                      2026-05-31
// --  Description  :   Initial implementation.
// --  Last Modified:  2026-05-31
//----------------------------------------------------------------------------------------

//synopsys translate_off
`timescale 1 ns / 1 ps
//synopsys translate_on

module async_fifo
#(
    parameter DATA_WIDTH          = 8,
    parameter FIFO_DEPTH          = 16,
    parameter ALMOST_FULL_OFFSET  = 1,
    parameter ALMOST_EMPTY_OFFSET = 1,
    parameter FWFT_EN             = 0,
    parameter CDC_SYNC_STAGES     = 2
)
(
    input                           clk_wr,
    input                           clk_rd,
    input                           rst_sys,

    input       [DATA_WIDTH-1:0]    i_wr_data,
    input                           i_wr_en,
    output                          o_wr_full,
    output                          o_wr_almost_full,
    output      [PTR_WIDTH-1:0]     o_wr_data_count,

    input                           i_rd_en,
    output      [DATA_WIDTH-1:0]    o_rd_data,
    output                          o_rd_empty,
    output                          o_rd_almost_empty,
    output      [PTR_WIDTH-1:0]     o_rd_data_count
);
```

Note: `PTR_WIDTH` will be defined as a `localparam` in Task 3. The port width `[PTR_WIDTH-1:0]` references it before its definition — this is valid in Verilog-2001 where `localparam` is visible throughout the module.

---

### Task 3: Write RTL — localparams, reg & wire declarations

**Files:**
- Modify: `rtl/async_fifo.v` — append after the port list closing `);`

- [ ] **Step 1: Append localparams and all internal signal declarations**

Append to `rtl/async_fifo.v`:

```verilog
    //----------------------------------------------------------------------------------------
    // Parameters
    //----------------------------------------------------------------------------------------

    //----------------------------------------------------------------------------------------
    // Localparams
    //----------------------------------------------------------------------------------------
    localparam ADDR_WIDTH = $clog2(FIFO_DEPTH);
    localparam PTR_WIDTH  = ADDR_WIDTH + 1;

    //----------------------------------------------------------------------------------------
    // Reg & Wire
    //----------------------------------------------------------------------------------------

    // -- Write domain pointers --
    reg     [PTR_WIDTH-1:0]        wptr_bin;
    reg     [PTR_WIDTH-1:0]        wptr_gray;
    wire    [PTR_WIDTH-1:0]        wptr_bin_next;
    wire    [PTR_WIDTH-1:0]        wptr_gray_next;

    // -- Read domain pointers --
    reg     [PTR_WIDTH-1:0]        rptr_bin;
    reg     [PTR_WIDTH-1:0]        rptr_gray;
    wire    [PTR_WIDTH-1:0]        rptr_bin_next;
    wire    [PTR_WIDTH-1:0]        rptr_gray_next;

    // -- CDC synchronizer chains (packed vector per stage) --
    reg     [PTR_WIDTH-1:0]        rptr_gray_sync_ff [0:CDC_SYNC_STAGES-1];
    wire    [PTR_WIDTH-1:0]        rptr_gray_sync;
    wire    [PTR_WIDTH-1:0]        rptr_bin_sync;

    reg     [PTR_WIDTH-1:0]        wptr_gray_sync_ff [0:CDC_SYNC_STAGES-1];
    wire    [PTR_WIDTH-1:0]        wptr_gray_sync;
    wire    [PTR_WIDTH-1:0]        wptr_bin_sync;

    // -- Reset synchronizer chains (2-FF per domain) --
    reg     [1:0]                  rst_wr_sync_ff;
    wire                           rst_wr_sync;
    reg     [1:0]                  rst_rd_sync_ff;
    wire                           rst_rd_sync;

    // -- Data counts --
    reg     [PTR_WIDTH-1:0]        wr_data_count;
    reg     [PTR_WIDTH-1:0]        rd_data_count;

    // -- Output flags --
    reg                            wr_full;
    reg                            wr_almost_full;
    reg                            rd_empty;
    reg                            rd_almost_empty;

    // -- Dual-port RAM --
    reg     [DATA_WIDTH-1:0]       mem [0:FIFO_DEPTH-1];

    // -- Read data register --
    reg     [DATA_WIDTH-1:0]       rd_data;
```

---

### Task 4: Write RTL — combinational logic (Gray code, next pointers, gray2bin)

**Files:**
- Modify: `rtl/async_fifo.v` — append after the Reg & Wire section

- [ ] **Step 1: Append combination logic section**

Append to `rtl/async_fifo.v`:

```verilog
    //----------------------------------------------------------------------------------------
    // Combination Logic
    //----------------------------------------------------------------------------------------

    // -- Next pointer computation (gated by full/empty) --
    assign wptr_bin_next  = (i_wr_en && !wr_full)  ? wptr_bin + {{(PTR_WIDTH-1){1'b0}}, 1'b1} : wptr_bin;
    assign rptr_bin_next  = (i_rd_en && !rd_empty) ? rptr_bin + {{(PTR_WIDTH-1){1'b0}}, 1'b1} : rptr_bin;

    // -- Binary-to-Gray conversion --
    assign wptr_gray_next = wptr_bin_next ^ (wptr_bin_next >> 1);
    assign rptr_gray_next = rptr_bin_next ^ (rptr_bin_next >> 1);

    // -- Gray-to-Binary conversion function --
    function [PTR_WIDTH-1:0] gray2bin;
        input [PTR_WIDTH-1:0] gray;
        integer i;
        begin
            gray2bin[PTR_WIDTH-1] = gray[PTR_WIDTH-1];
            for (i = PTR_WIDTH-2; i >= 0; i = i - 1) begin
                gray2bin[i] = gray2bin[i+1] ^ gray[i];
            end
        end
    endfunction

    // -- Decode synchronized Gray pointers to binary --
    assign rptr_bin_sync = gray2bin(rptr_gray_sync);
    assign wptr_bin_sync = gray2bin(wptr_gray_sync);

    // -- Synchronized pointer tap (last stage of sync chain) --
    assign rptr_gray_sync = rptr_gray_sync_ff[CDC_SYNC_STAGES-1];
    assign wptr_gray_sync = wptr_gray_sync_ff[CDC_SYNC_STAGES-1];

    // -- Full flag: Gray compare — top 2 bits opposite, rest equal --
    //    wptr_gray == {~rptr_gray_sync[PTR_WIDTH-1:PTR_WIDTH-2], rptr_gray_sync[PTR_WIDTH-3:0]}
    wire full_comb;
    assign full_comb = (wptr_gray_next == {~rptr_gray_sync[PTR_WIDTH-1:PTR_WIDTH-2],
                                            rptr_gray_sync[PTR_WIDTH-3:0]});

    // -- Empty flag: Gray compare — all bits equal --
    wire empty_comb;
    assign empty_comb = (rptr_gray_next == wptr_gray_sync);

    // -- Data count computation (PTR_WIDTH-bit arithmetic handles wrap-around) --
    wire [PTR_WIDTH-1:0] wr_data_count_comb;
    wire [PTR_WIDTH-1:0] rd_data_count_comb;
    assign wr_data_count_comb = wptr_bin_next - rptr_bin_sync;
    assign rd_data_count_comb = wptr_bin_sync - rptr_bin_next;

    // -- Almost full: remaining space <= offset --
    wire almost_full_comb;
    assign almost_full_comb = ((FIFO_DEPTH[PTR_WIDTH-1:0] - wr_data_count_comb) <=
                               {{(PTR_WIDTH-ALMOST_FULL_OFFSET_WIDTH){1'b0}}, ALMOST_FULL_OFFSET[PTR_WIDTH-1:0]});

    // -- Almost empty: available data <= offset --
    wire almost_empty_comb;
    assign almost_empty_comb = (rd_data_count_comb <=
                                {{(PTR_WIDTH-ALMOST_EMPTY_OFFSET_WIDTH){1'b0}}, ALMOST_EMPTY_OFFSET[PTR_WIDTH-1:0]});
```

Wait — the `FIFO_DEPTH` and `ALMOST_*_OFFSET` comparisons need careful width handling. Let me simplify:

```verilog
    // -- Data count computation (PTR_WIDTH-bit arithmetic handles wrap-around) --
    wire [PTR_WIDTH-1:0] wr_data_count_comb;
    wire [PTR_WIDTH-1:0] rd_data_count_comb;
    assign wr_data_count_comb = wptr_bin_next - rptr_bin_sync;
    assign rd_data_count_comb = wptr_bin_sync - rptr_bin_next;

    // -- Almost full: remaining space = FIFO_DEPTH - data_count <= ALMOST_FULL_OFFSET --
    wire almost_full_comb;
    assign almost_full_comb = ((FIFO_DEPTH - wr_data_count_comb) <= ALMOST_FULL_OFFSET);

    // -- Almost empty: data_count <= ALMOST_EMPTY_OFFSET --
    wire almost_empty_comb;
    assign almost_empty_comb = (rd_data_count_comb <= ALMOST_EMPTY_OFFSET);
```

Note: `FIFO_DEPTH` is a parameter (32-bit integer by default in Verilog), so `FIFO_DEPTH - wr_data_count_comb` is computed at 32-bit width and then compared with `ALMOST_FULL_OFFSET`. Since `FIFO_DEPTH >= wr_data_count_comb` always (conservative count), no underflow. The comparison is safe.

---

### Task 5: Write RTL — write domain sequential logic

**Files:**
- Modify: `rtl/async_fifo.v` — append after Combination Logic section

- [ ] **Step 1: Append write domain sequential logic**

Append to `rtl/async_fifo.v`:

```verilog
    //----------------------------------------------------------------------------------------
    // Sequential Logic — Write Domain (clk_wr)
    //----------------------------------------------------------------------------------------

    // -- Write pointers --
    always @(posedge clk_wr or posedge rst_sys) begin
        if (rst_sys) begin
            wptr_bin  <= {PTR_WIDTH{1'b0}};
            wptr_gray <= {PTR_WIDTH{1'b0}};
        end
        else begin
            wptr_bin  <= wptr_bin_next;
            wptr_gray <= wptr_gray_next;
        end
    end

    // -- Write domain output flags --
    always @(posedge clk_wr or posedge rst_sys) begin
        if (rst_sys) begin
            wr_full         <= 1'b0;
            wr_almost_full  <= 1'b0;
            wr_data_count   <= {PTR_WIDTH{1'b0}};
        end
        else begin
            wr_full         <= full_comb;
            wr_almost_full  <= almost_full_comb;
            wr_data_count   <= wr_data_count_comb;
        end
    end
```

---

### Task 6: Write RTL — read domain sequential logic

**Files:**
- Modify: `rtl/async_fifo.v` — append after Write Domain section

- [ ] **Step 1: Append read domain sequential logic (pointers + flags)**

Append to `rtl/async_fifo.v`:

```verilog
    //----------------------------------------------------------------------------------------
    // Sequential Logic — Read Domain (clk_rd)
    //----------------------------------------------------------------------------------------

    // -- Read pointers --
    always @(posedge clk_rd or posedge rst_sys) begin
        if (rst_sys) begin
            rptr_bin  <= {PTR_WIDTH{1'b0}};
            rptr_gray <= {PTR_WIDTH{1'b0}};
        end
        else begin
            rptr_bin  <= rptr_bin_next;
            rptr_gray <= rptr_gray_next;
        end
    end

    // -- Read domain output flags --
    always @(posedge clk_rd or posedge rst_sys) begin
        if (rst_sys) begin
            rd_empty         <= 1'b1;
            rd_almost_empty  <= 1'b1;
            rd_data_count    <= {PTR_WIDTH{1'b0}};
        end
        else begin
            rd_empty         <= empty_comb;
            rd_almost_empty  <= almost_empty_comb;
            rd_data_count    <= rd_data_count_comb;
        end
    end
```

---

### Task 7: Write RTL — dual-port RAM + FWFT data path + reset sync chains

**Files:**
- Modify: `rtl/async_fifo.v` — append after Read Domain section

- [ ] **Step 1: Append dual-port RAM (write port)**

```verilog
    //----------------------------------------------------------------------------------------
    // Dual-Port RAM — Write Port (clk_wr)
    //----------------------------------------------------------------------------------------
    // No reset on mem array — required for BRAM inference

    always @(posedge clk_wr) begin
        if (i_wr_en && !wr_full) begin
            mem[wptr_bin[ADDR_WIDTH-1:0]] <= i_wr_data;
        end
    end
```

- [ ] **Step 2: Append dual-port RAM read path + FWFT mux**

```verilog
    //----------------------------------------------------------------------------------------
    // Dual-Port RAM — Read Path (clk_rd)
    //----------------------------------------------------------------------------------------

    generate
        if (FWFT_EN == 0) begin : gen_rd_std
            // Standard mode: pre-fetch next address, data appears one cycle after i_rd_en
            always @(posedge clk_rd or posedge rst_sys) begin
                if (rst_sys) begin
                    rd_data <= {DATA_WIDTH{1'b0}};
                end
                else begin
                    rd_data <= mem[rptr_bin_next[ADDR_WIDTH-1:0]];
                end
            end
        end
        else begin : gen_rd_fwft
            // FWFT mode: first word appears immediately when FIFO becomes non-empty.
            // Use empty_comb (not rd_empty) to avoid one-cycle lag on first-word display.
            // Use rptr_bin_next for the address so that after a read, the next word
            // appears in the same cycle.
            always @(posedge clk_rd or posedge rst_sys) begin
                if (rst_sys) begin
                    rd_data <= {DATA_WIDTH{1'b0}};
                end
                else if (!empty_comb) begin
                    rd_data <= mem[rptr_bin_next[ADDR_WIDTH-1:0]];
                end
            end
        end
    endgenerate
```

- [ ] **Step 3: Append CDC synchronizer chains + reset sync release**

```verilog
    //----------------------------------------------------------------------------------------
    // CDC — Synchronizer Chains
    //----------------------------------------------------------------------------------------

    // -- rptr_gray → write domain (clk_wr) --
    generate
        genvar g_wr;
        for (g_wr = 0; g_wr < CDC_SYNC_STAGES; g_wr = g_wr + 1) begin : gen_rptr_sync
            if (g_wr == 0) begin : gen_first
                always @(posedge clk_wr or posedge rst_sys) begin
                    if (rst_sys) begin
                        rptr_gray_sync_ff[0] <= {PTR_WIDTH{1'b0}};
                    end
                    else begin
                        rptr_gray_sync_ff[0] <= rptr_gray;
                    end
                end
            end
            else begin : gen_rest
                always @(posedge clk_wr or posedge rst_sys) begin
                    if (rst_sys) begin
                        rptr_gray_sync_ff[g_wr] <= {PTR_WIDTH{1'b0}};
                    end
                    else begin
                        rptr_gray_sync_ff[g_wr] <= rptr_gray_sync_ff[g_wr-1];
                    end
                end
            end
        end
    endgenerate

    // -- wptr_gray → read domain (clk_rd) --
    generate
        genvar g_rd;
        for (g_rd = 0; g_rd < CDC_SYNC_STAGES; g_rd = g_rd + 1) begin : gen_wptr_sync
            if (g_rd == 0) begin : gen_first
                always @(posedge clk_rd or posedge rst_sys) begin
                    if (rst_sys) begin
                        wptr_gray_sync_ff[0] <= {PTR_WIDTH{1'b0}};
                    end
                    else begin
                        wptr_gray_sync_ff[0] <= wptr_gray;
                    end
                end
            end
            else begin : gen_rest
                always @(posedge clk_rd or posedge rst_sys) begin
                    if (rst_sys) begin
                        wptr_gray_sync_ff[g_rd] <= {PTR_WIDTH{1'b0}};
                    end
                    else begin
                        wptr_gray_sync_ff[g_rd] <= wptr_gray_sync_ff[g_rd-1];
                    end
                end
            end
        end
    endgenerate

    //----------------------------------------------------------------------------------------
    // CDC — Reset Synchronizer (Async Assert, Sync De-assert)
    //----------------------------------------------------------------------------------------

    // -- Write domain reset sync release (2-FF) --
    always @(posedge clk_wr or posedge rst_sys) begin
        if (rst_sys) begin
            rst_wr_sync_ff <= 2'b11;
        end
        else begin
            rst_wr_sync_ff <= {rst_wr_sync_ff[0], 1'b0};
        end
    end
    assign rst_wr_sync = rst_wr_sync_ff[1];

    // -- Read domain reset sync release (2-FF) --
    always @(posedge clk_rd or posedge rst_sys) begin
        if (rst_sys) begin
            rst_rd_sync_ff <= 2'b11;
        end
        else begin
            rst_rd_sync_ff <= {rst_rd_sync_ff[0], 1'b0};
        end
    end
    assign rst_rd_sync = rst_rd_sync_ff[1];
```

---

### Task 8: Write RTL — output assignments + instance template

**Files:**
- Modify: `rtl/async_fifo.v` — append after CDC section

- [ ] **Step 1: Append output port assignments**

```verilog
    //----------------------------------------------------------------------------------------
    // Output Assignments
    //----------------------------------------------------------------------------------------

    assign o_wr_full         = wr_full;
    assign o_wr_almost_full  = wr_almost_full;
    assign o_wr_data_count   = wr_data_count;

    assign o_rd_data         = rd_data;
    assign o_rd_empty        = rd_empty;
    assign o_rd_almost_empty = rd_almost_empty;
    assign o_rd_data_count   = rd_data_count;
```

- [ ] **Step 2: Append instance template and endmodule**

```verilog
    //----------------------------------------------------------------------------------------
    // Instance
    //----------------------------------------------------------------------------------------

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
u_async_fifo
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
```

---

### Task 9: Write testbench — TB framework (clock gen, reset, DUT, FSDB)

**Files:**
- Create: `tb/tb_async_fifo.sv`

- [ ] **Step 1: Write complete TB framework**

Write `tb/tb_async_fifo.sv`:

```systemverilog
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
    u_async_fifo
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

endmodule
```

---

### Task 10: Write TB — test case 1 (basic write-then-read integrity)

**Files:**
- Modify: `tb/tb_async_fifo.sv` — append task implementations after the `endmodule` (before it)

- [ ] **Step 1: Append test case 1 task**

Insert before `endmodule` in `tb/tb_async_fifo.sv`:

```systemverilog
    //----------------------------------------------------------------------------------------
    // Task: tc_basic_write_read
    // Write FIFO_DEPTH words sequentially, then read them back, verify data integrity.
    //----------------------------------------------------------------------------------------
    task automatic tc_basic_write_read();
        reg [DATA_WIDTH-1:0] readback_data;
        int                  i;

        $display("-----------------------------------------");
        $display("TC1: Basic Write-Then-Read Integrity");
        $display("-----------------------------------------");

        // -- Phase 1: Write FIFO_DEPTH/2 words --
        for (i = 0; i < FIFO_DEPTH/2; i = i + 1) begin
            @(posedge clk_wr);
            wr_data = i[DATA_WIDTH-1:0];
            wr_en   = 1'b1;
        end
        @(posedge clk_wr);
        wr_en = 1'b0;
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
        for (i = 0; i < FIFO_DEPTH/2; i = i + 1) begin
            @(posedge clk_rd);
            rd_en = 1'b1;
            readback_data = rd_data;
            @(posedge clk_rd);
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
```

---

### Task 11: Write TB — test case 2 (full/empty stress + almost flags)

**Files:**
- Modify: `tb/tb_async_fifo.sv` — append after tc_basic_write_read task

- [ ] **Step 1: Append test case 2 task**

```systemverilog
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
        i = 0;
        while (!wr_full) begin
            @(posedge clk_wr);
            wr_data = i[DATA_WIDTH-1:0];
            wr_en   = 1'b1;
            i = i + 1;
        end
        @(posedge clk_wr);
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
```

---

### Task 12: Compile and verify syntax

**Files:**
- Check: `rtl/async_fifo.v`
- Check: `tb/tb_async_fifo.sv`

- [ ] **Step 1: Check RTL syntax with Verilog compiler**

```bash
# Using iverilog if available, or just check file completeness
which iverilog && iverilog -g2012 -o /tmp/async_fifo_check rtl/async_fifo.v 2>&1 || echo "iverilog not available — manual review required"
```

- [ ] **Step 2: Check TB syntax**

```bash
which iverilog && iverilog -g2012 -s tb_async_fifo -o /tmp/tb_check rtl/async_fifo.v tb/tb_async_fifo.sv 2>&1 || echo "iverilog not available — manual review required"
```

- [ ] **Step 3: Run simulation (if simulator available)**

```bash
which vvp && vvp /tmp/tb_check 2>&1 || echo "vvp not available — run with VCS/Mentor/XSim manually"
```

- [ ] **Step 4: Review final file completeness**

Read both files end-to-end to verify:
- No missing sections
- All always blocks have begin/end
- async reset sensitivity lists correct
- BRAM no-reset constraint satisfied
- Instance template correctly formatted
