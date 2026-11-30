#!/bin/sh
# run_all.sh : every oracle of the 63F09 simulator, one line of summary each (about 10 minutes).  Run from anywhere.
cd "$(dirname "$0")" || exit 1
for t in run_isa run_wide run_misc run_exc run_exc16 run_irq run_acia run_dma run_mmu run_mmu_exp run_smp run_ptm run_ctxeng run_sleep run_pia run_amc run_nor run_spi run_twi run_ps2 run_eth run_i2s run_interleave run_gdb run_telnet; do
  printf '%-10s ' $t; python3 $t.py 2>&1 | tail -1
done
printf '%-10s ' run_shn; python3 run_shn.py 2>&1 | tail -1
for s in 1 2; do printf 'run_fpu %s ' $s; python3 run_fpu.py 600 $s 2>&1 | tail -1; done
for s in 1 2; do printf 'run_fpu2 %s ' $s; python3 run_fpu2.py 300 $s 2>&1 | tail -1; done
