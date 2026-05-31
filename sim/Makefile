#-------------------------------------------------------------------------------
# Async FIFO Simulation Makefile (Synopsys VCS 2018 + Verdi 2018)
#-------------------------------------------------------------------------------

RTL     = ../rtl/async_fifo.v
TB      = ../tb/tb_async_fifo.sv
TOP     = tb_async_fifo
LOGDIR  = log
WAVEDIR = ../waves

# VCS 2018 + GCC 13 requires --no-as-needed for linker compatibility
VCS_OPTS  = -sverilog -full64 +v2k
VCS_OPTS += -debug_access+all -kdb
VCS_OPTS += -LDFLAGS "-Wl,--no-as-needed"

SIM_OPTS  = -l $(LOGDIR)/simv.log

.PHONY: all compile run verdi clean help

help:
	@echo "Usage:"
	@echo "  make compile   - Compile RTL + TB with VCS"
	@echo "  make run       - Run simulation (with FSDB dump)"
	@echo "  make verdi     - Open Verdi with waveform"
	@echo "  make clean     - Remove all generated files"
	@echo "  make all       - compile + run"

all: compile run

#-------------------------------------------------------------------------------
# Compilation
#-------------------------------------------------------------------------------
compile:
	@mkdir -p $(LOGDIR) $(WAVEDIR)
	vcs $(VCS_OPTS) $(RTL) $(TB) -o simv -top $(TOP)

#-------------------------------------------------------------------------------
# Simulation (with FSDB dump for Verdi)
#-------------------------------------------------------------------------------
run:
	@mkdir -p $(LOGDIR) $(WAVEDIR)
	./simv $(SIM_OPTS) +fsdbfile=$(WAVEDIR)/tb_async_fifo.fsdb +DUMP_FSDB

#-------------------------------------------------------------------------------
# Open Verdi
#-------------------------------------------------------------------------------
verdi:
	verdi -ssf $(WAVEDIR)/tb_async_fifo.fsdb -top $(TOP) $(RTL) $(TB) &

#-------------------------------------------------------------------------------
# Clean
#-------------------------------------------------------------------------------
clean:
	rm -rf simv simv.daidir csrc ucli.key vc_hdrs.h DVEfiles
	rm -rf $(LOGDIR) $(WAVEDIR)
