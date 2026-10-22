#=============================================================================
# Makefile — AXI4-Lite Peripheral Verification UVM Environment
#=============================================================================

TEST        ?= axi4_lite_smoke_test
SIMULATOR   ?= questa
SEED        ?= random
VERBOSITY   ?= UVM_LOW

RTL_SRCS    = axi4_lite_if.sv axi4_lite_regbank.sv
TB_SRCS     = axi4_lite_pkg.sv axi4_lite_tb_top.sv
ALL_SRCS    = $(RTL_SRCS) $(TB_SRCS)

# Default target
all: run

#-----------------------------------------------------------------------------
# Siemens QuestaSim / ModelSim
#-----------------------------------------------------------------------------
questa_build:
	vlib work
	vlog -sv -timescale 1ns/1ps +acc=rmb -suppress 2181 $(ALL_SRCS)

questa_run: questa_build
	vsim -c -voptargs=+acc -sv_seed $(SEED) +UVM_TESTNAME=$(TEST) +UVM_VERBOSITY=$(VERBOSITY) work.axi4_lite_tb_top -do "run -all; quit -f"

#-----------------------------------------------------------------------------
# Synopsys VCS
#-----------------------------------------------------------------------------
vcs_build:
	vcs -sverilog -ntb_opts uvm-1.2 -timescale=1ns/1ps -full64 \
	    +incdir+. $(ALL_SRCS) -o simv

vcs_run: vcs_build
	./simv +UVM_TESTNAME=$(TEST) +UVM_VERBOSITY=$(VERBOSITY) +ntb_random_seed=$(SEED)

#-----------------------------------------------------------------------------
# Aldec Riviera-PRO (EDA Playground Engine)
#-----------------------------------------------------------------------------
riviera_build:
	vlib work
	vlog -sv -timescale 1ns/1ps -mfcu +acc=rmb -suppress 2181 $(ALL_SRCS)

riviera_run: riviera_build
	vsim -c -voptargs=+acc work.axi4_lite_tb_top +UVM_TESTNAME=$(TEST) +UVM_VERBOSITY=$(VERBOSITY) -do "run -all; quit -force"

#-----------------------------------------------------------------------------
# Cadence Xcelium
#-----------------------------------------------------------------------------
xcelium_run:
	xrun -64bit -sv -uvm -timescale 1ns/1ps -access +rwc \
	     $(ALL_SRCS) +UVM_TESTNAME=$(TEST) +UVM_VERBOSITY=$(VERBOSITY)

#-----------------------------------------------------------------------------
# Generic Run target dispatching to selected SIMULATOR
#-----------------------------------------------------------------------------
run:
ifeq ($(SIMULATOR), vcs)
	$(MAKE) vcs_run
else ifeq ($(SIMULATOR), riviera)
	$(MAKE) riviera_run
else ifeq ($(SIMULATOR), xcelium)
	$(MAKE) xcelium_run
else
	$(MAKE) questa_run
endif

# Testsuite suites
test_smoke:
	$(MAKE) run TEST=axi4_lite_smoke_test

test_invalid:
	$(MAKE) run TEST=axi4_lite_invalid_access_test

test_reset:
	$(MAKE) run TEST=axi4_lite_reset_test

test_random:
	$(MAKE) run TEST=axi4_lite_random_test

all_tests: test_smoke test_invalid test_reset test_random

clean:
	rm -rf work transcript vsim.wlf simv* *.log *.key *.vpd *.vcd DVEfiles csrc ucli.key xcelium.d waves.shm
