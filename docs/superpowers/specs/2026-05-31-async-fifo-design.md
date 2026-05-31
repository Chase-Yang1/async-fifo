# Async FIFO Design Specification

- **Date**: 2026-05-31
- **Author**: yc
- **Module**: `async_fifo`
- **Status**: Approved

## 1. Overview

A parameterized asynchronous FIFO (First-In First-Out) for general-purpose IP library use. Supports two independent clock domains (write side `clk_wr` and read side `clk_rd`), with full/empty/almost-full/almost-empty flag generation, data count outputs, and configurable read mode (standard or first-word fall-through).

## 2. Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `DATA_WIDTH` | 8 | Data width in bits |
| `FIFO_DEPTH` | 16 | FIFO depth (must be power of 2) |
| `ALMOST_FULL_OFFSET` | 1 | Distance from "full" to trigger almost_full |
| `ALMOST_EMPTY_OFFSET` | 1 | Distance from "empty" to trigger almost_empty |
| `FWFT_EN` | 0 | 0 = standard mode, 1 = first-word fall-through |
| `CDC_SYNC_STAGES` | 2 | Number of synchronizer flip-flop stages |

Localparams derived from parameters:
- `ADDR_WIDTH = $clog2(FIFO_DEPTH)` — address bus width
- `PTR_WIDTH = ADDR_WIDTH + 1` — pointer width (extra MSB for full/empty discrimination)

## 3. Ports

| Direction | Signal | Width | Clock Domain | Description |
|-----------|--------|-------|--------------|-------------|
| input | `clk_wr` | 1 | — | Write clock |
| input | `clk_rd` | 1 | — | Read clock |
| input | `rst_sys` | 1 | — | Unified async reset (active high) |
| input | `i_wr_data` | `DATA_WIDTH` | `clk_wr` | Write data |
| input | `i_wr_en` | 1 | `clk_wr` | Write enable |
| output | `o_wr_full` | 1 | `clk_wr` | FIFO full flag |
| output | `o_wr_almost_full` | 1 | `clk_wr` | Almost full flag |
| output | `o_wr_data_count` | `PTR_WIDTH` | `clk_wr` | Written entries (from write-domain perspective) |
| input | `i_rd_en` | 1 | `clk_rd` | Read enable |
| output | `o_rd_data` | `DATA_WIDTH` | `clk_rd` | Read data |
| output | `o_rd_empty` | 1 | `clk_rd` | FIFO empty flag |
| output | `o_rd_almost_empty` | 1 | `clk_rd` | Almost empty flag |
| output | `o_rd_data_count` | `PTR_WIDTH` | `clk_rd` | Available entries (from read-domain perspective) |

## 4. Architecture

### 4.1 Top-Level Block Diagram

```
┌─────────────────────────────────────────────────────────┐
│                     async_fifo                           │
│                                                          │
│  ┌─────── clk_wr domain ───────┐  ┌── clk_rd domain ──┐ │
│  │                              │  │                   │ │
│  │  i_wr_en → wptr_bin++        │  │  rptr_bin++ ← i_rd_en │
│  │  wptr_bin → bin2gray         │  │  rptr_bin → bin2gray  │
│  │                              │  │                   │ │
│  │  rptr_gray ← CDC sync ←──────┼──┼── rptr_gray       │ │
│  │  wptr_gray ────── CDC sync ──┼──┼→ wptr_gray_sync    │ │
│  │                              │  │                   │ │
│  │  Full / Almost Full detect   │  │  Empty / Almost Empty │
│  │  wr_data_count               │  │  rd_data_count    │ │
│  │                              │  │  rd_data output   │ │
│  └──────────────────────────────┘  └───────────────────┘ │
│                                                          │
│              ┌─── Dual-Port RAM ───┐                     │
│              │  mem[0:DEPTH-1]     │                     │
│              │  W: clk_wr domain   │                     │
│              │  R: clk_rd domain   │                     │
│              └─────────────────────┘                     │
└─────────────────────────────────────────────────────────┘
```

### 4.2 Six Core Components

1. **Write Pointer Manager** (clk_wr): Increments `wptr_bin` on valid write; generates `wptr_gray` via binary-to-Gray conversion.
2. **Write-to-Read Synchronizer** (clk_rd): `CDC_SYNC_STAGES`-stage FF synchronizer on `wptr_gray`; Gray-to-binary decode for `wptr_bin_sync`.
3. **Read Pointer Manager** (clk_rd): Increments `rptr_bin` on valid read; generates `rptr_gray` via binary-to-Gray conversion.
4. **Read-to-Write Synchronizer** (clk_wr): `CDC_SYNC_STAGES`-stage FF synchronizer on `rptr_gray`; Gray-to-binary decode for `rptr_bin_sync`.
5. **Flag Generator**: Full/empty detection via Gray code comparison; almost flags via data_count threshold comparison.
6. **Dual-Port RAM**: BRAM-inferable register array, separate write (clk_wr) and read (clk_rd) always blocks, **no reset on memory array**.

### 4.3 Full/Empty Detection (Gray Code Comparison)

**Full** (write domain, `o_wr_full`):
```
wptr_gray == {~rptr_gray_sync[PTR_WIDTH-1:PTR_WIDTH-2], rptr_gray_sync[PTR_WIDTH-3:0]}
```
When the write pointer has wrapped around and caught up to the synchronized read pointer (top 2 bits opposite, rest equal) → FIFO is full.

**Empty** (read domain, `o_rd_empty`):
```
rptr_gray == wptr_gray_sync
```
When the read pointer has caught up to the synchronized write pointer entirely → FIFO is empty.

### 4.4 Data Count

- `o_wr_data_count` = `wptr_bin - rptr_bin_sync` (with wrap-around handling), in `clk_wr` domain.
- `o_rd_data_count` = `wptr_bin_sync - rptr_bin` (with wrap-around handling), in `clk_rd` domain.
- Conservative by design: synchronized pointer lags actual value by `CDC_SYNC_STAGES` cycles, so count never exceeds true physical occupancy.

### 4.5 Almost Flags

- `o_wr_almost_full` = `(FIFO_DEPTH - wr_data_count) <= ALMOST_FULL_OFFSET`
- `o_rd_almost_empty` = `rd_data_count <= ALMOST_EMPTY_OFFSET`

## 5. Read Mode: FWFT vs Standard

### Standard Mode (`FWFT_EN = 0`)
- Read enable (`i_rd_en`) causes data to appear on `o_rd_data` **one cycle later**.
- `o_rd_data` is sourced from `mem[rptr_bin_next]` (next address pre-fetched).
- Symmetric write/read behavior.

### FWFT Mode (`FWFT_EN = 1`)
- When not empty, the first available word appears directly on `o_rd_data` **without waiting** for `i_rd_en`.
- `i_rd_en` acts as "acknowledge and pop next word".
- Additional logic prevents reading past empty.

Both modes controlled via `generate` block on `FWFT_EN`.

## 6. Reset Strategy

- **Unified async assert**: Single `rst_sys` (active high) resets both clock domains asynchronously.
- **Per-domain sync de-assert**: Each domain has its own 2-FF synchronizer chain for safe reset release.
  - `rst_sys → [FF] → [FF] → rst_wr_sync` (clk_wr)
  - `rst_sys → [FF] → [FF] → rst_rd_sync` (clk_rd)
- **Memory array NOT reset**: `mem` register array has no reset logic — required for BRAM inference.
- Reset values: `o_wr_full=0`, `o_wr_almost_full=0`, `o_wr_data_count=0`, `o_rd_empty=1`, `o_rd_almost_empty=1`, `o_rd_data_count=0`, `o_rd_data=0`, all pointers = 0.

## 7. Error Handling (Overflow / Underflow)

- **Write when full**: Write is silently ignored — `wptr_bin` does not increment, no data written to RAM. Data integrity preserved.
- **Read when empty**: Read is silently ignored — `rptr_bin` does not increment, `o_rd_data` holds last value. No underflow.
- No dedicated error flags — caller can externally compare `o_wr_full & i_wr_en` or `o_rd_empty & i_rd_en` for error detection if needed.

## 8. BRAM Inference Guidelines

To ensure synthesis tools (Xilinx Vivado, Intel Quartus, etc.) infer block RAM:

- Write port and read port in **separate `always` blocks** clocked by respective clocks.
- **No reset on `mem` array** — BRAM primitives do not support reset.
- Simple read pattern: `o_rd_data <= mem[<addr>]` (synchronous read).
- No write-before-read dependency on same address (cross-domain guarantee).
- No `initial` block or `$readmemh` in synthesis path.

## 9. Code Structure

File: `rtl/async_fifo.v`

Sections (per RTL coding standard):
1. File header (module, project, author, changelog)
2. `timescale` (inside `synopsys translate_off/on`)
3. Parameters
4. Localparams
5. Reg & Wire declarations
6. Combination Logic (Gray encode/decode, flag comparison)
7. Sequential Logic (pointers, synchronizers, RAM, output registers)
8. CDC (synchronizer chains)
9. Instance template comment block

## 10. Verification Plan (Summary)

Testbench targets:
1. **Basic write-then-read**: Write N words, read N words, verify data integrity.
2. **Full → write-throttled**: Fill FIFO, verify `o_wr_full` asserts and write is blocked.
3. **Empty → read-throttled**: Read until empty, verify `o_rd_empty` asserts and read is blocked.
4. **Almost flags**: Verify `o_wr_almost_full` / `o_rd_almost_empty` thresholds.
5. **Simultaneous read/write**: Continuous write and read with different clock frequencies, verify no data loss or corruption.
6. **FWFT mode** (if enabled): Verify first-word availability without read enable.

Two test cases minimum per TB standard (basic integrity + full/empty stress).

## 11. References

- Cummings, C.E. "Simulation and Synthesis Techniques for Asynchronous FIFO Design", SNUG 2002.
- Cummings, C.E. "Clock Domain Crossing (CDC) Design & Verification Techniques Using SystemVerilog", SNUG 2008.
