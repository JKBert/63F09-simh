#!/bin/sh
# run_all.sh : every oracle of the 63F09 simulator, one line of summary each (about 20 minutes).  Run from anywhere.
# The line is the last one printed by the oracle ; when the oracle exits with an error, its exit code and its lines that say FAIL (or
# that are not OK) follow, so that a failure in the middle of an oracle is never hidden by a last line that says OK.
cd "$(dirname "$0")" || exit 1
# The reference: the RTL emulator built from the current VHDL tree (the oracles that compare with the RTL read SOC63F09).
SOC63F09=${SOC63F09:-$HOME/cvs/gcc/work_63f09/install_20261130/soc63f09.rtl}
export SOC63F09
one()
{
  out=$("$@" 2>&1)
  rc=$?
  printf '%s\n' "$out" | tail -1
  if [ $rc -ne 0 ]; then
    echo "           EXIT $rc"
    printf '%s\n' "$out" | grep -E 'FAIL|differ|wrong|Error|Traceback' | grep -v -E ' 0 differ| 0 wrong|0 of [0-9]+ values wrong' | head -8 | sed 's/^/           /'
  fi
}
for t in run_isa run_wide run_misc run_exc run_exc16 run_rescue run_irq run_acia run_dma run_mmu run_mmu_exp run_smp run_ipi run_ptm run_ctxeng run_sleep run_pia run_amc run_nor run_spi run_twi run_ps2 run_eth run_i2s run_comp run_comp_gfx run_comp_eth run_comp_sata run_comp_atapi run_comp_pq run_comp_input run_comp_pcie run_comp_usb run_comp_dbg run_comp_iommu run_interleave run_threads run_gdb run_telnet; do
  printf '%-10s ' $t; one python3 $t.py
done
printf '%-10s ' run_shn; one python3 run_shn.py
printf '%-10s ' run_oqvw; one python3 run_oqvw.py
for s in 1 2; do printf 'run_fpu %s ' $s; one python3 run_fpu.py 600 $s; done
for s in 1 2; do printf 'run_fpu2 %s ' $s; one python3 run_fpu2.py 300 $s; done
