# Standalone crypto CII testbench. All compile/sim work goes through LSF (site policy).
#   make submit RUN=r1 [TESTS=T1a,T3] [SEED=1] [DEFS="+define+RING_DEPTH_TB=1"]
RUN   ?= tb
SEED  ?= 1
TESTS ?=
submit:
	DEFS="$(DEFS)" ./submit_crypto_cii_tb.sh $(RUN) +SEED=$(SEED) $(if $(TESTS),+TESTS=$(TESTS),)
