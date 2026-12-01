/* m63f09_wdg.c: watchdog 63F46 of the 63F09 SoC

   Copyright (c) 2026, Dr. BERTRAND Joël and Claude (Anthropic)

       Permission is hereby granted, free of charge, to any person obtaining a
       copy of this software and associated documentation files (the "Software"),
       to deal in the Software without restriction, including without limitation
       the rights to use, copy, modify, merge, publish, distribute, sublicense,
       and/or sell copies of the Software, and to permit persons to whom the
       Software is furnished to do so, subject to the following conditions:

       The above copyright notice and this permission notice shall be included in
       all copies or substantial portions of the Software.

       THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
       IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
       FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
       THE AUTHORS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
       IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
       CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

   Source: 63F46.vhd and the chapter "Le chien de garde 63F46" of the manual.  WDG0 at $FFFE9000, five bytes:
     +0..+3  write: reload value (MSB first ; the write of +3 reloads the counter), read: the counter
     +4      status: 7-6 division of SYSCLK (1, 4, 16, 64), 5-1 kept as written, 0 ACT.  A write with ACT = 1 reloads the counter, with
             ACT = 0 stops it (the counter reads the reload value).
   The counter counts SYSCLK / d ; at 0 the whole SoC is reset (the cores, the BAC, the peripherals, not the watchdog), then the counter
   is reloaded and stays armed: after a reset by the watchdog ACT reads 1, after RESET (SCP reset, the pin) the status is 0.
   Not modelled: the two or three SYSCLK edges of the clock crossing, the 1024 SYSCLK edges (42.7 us) of the reset pulse (the cores start
   again at once).
*/

#include <string.h>
#include "m63f09_defs.h"

static struct {
    uint32 reload;
    uint8  status;
    double start;                                       /* sim_gtime when the counter was loaded with reload */
    int    resetting;                                   /* the reset comes from the watchdog: keep the state */
    uint32 resets;                                      /* resets produced (statistics) */
} wdg;

extern DEVICE wdg_dev;
UNIT wdg_unit;

static double cycles_per_count (void)
{
    static const int div[4] = { 1, 4, 16, 64 };

    return (double) div[wdg.status >> 6] * (double) m63f09_cpu_hz / (double) M63_SYSCLK_HZ;
}

static uint32 counter (void)
{
    double n;

    if (!(wdg.status & 1))
        return wdg.reload;
    n = (m63f09_ptime () - wdg.start) / cycles_per_count ();
    return n >= (double) wdg.reload ? 0 : wdg.reload - (uint32) n;
}

static void load (void)
{
    double c;

    wdg.start = m63f09_ptime ();
    sim_cancel (&wdg_unit);
    if (!(wdg.status & 1))
        return;
    c = (double) wdg.reload * cycles_per_count ();
    sim_activate (&wdg_unit, c < 1.0 ? 1 : (c > 2.0e9 ? 2000000000 : (int32) (c + 0.5)));
}

static t_stat wdg_svc (UNIT *uptr)
{
    if (!(wdg.status & 1))
        return SCPE_OK;
    if (counter () != 0) {                              /* a long timeout split into several events */
        double c = (double) counter () * cycles_per_count ();

        sim_activate (&wdg_unit, c > 2.0e9 ? 2000000000 : (int32) (c + 0.5));
        return SCPE_OK;
    }
    wdg.resets++;
    wdg.resetting = 1;
    reset_all (0);                                      /* the reset of the SoC, the watchdog keeps its state */
    wdg.resetting = 0;
    load ();
    return SCPE_OK;
}

static int wdg_rd (void *ctx, uint32 off, uint8 *val)
{
    if (off < 4)
        *val = (uint8) (counter () >> (24 - 8 * off));
    else if (off == 4)
        *val = wdg.status;
    else
        *val = 0;
    return 0;
}

static int wdg_wr (void *ctx, uint32 off, uint8 val)
{
    if (off < 4) {
        wdg.reload = (wdg.reload & ~(0xFFu << (24 - 8 * off))) | ((uint32) val << (24 - 8 * off));
        if (off == 3)
            load ();
    } else if (off == 4) {
        wdg.status = val;
        load ();
    }
    return 0;
}

static t_stat wdg_reset (DEVICE *dptr)
{
    if (!wdg.resetting) {
        wdg.reload = 0;
        wdg.status = 0;
        sim_cancel (&wdg_unit);
    }
    m63f09_io_register (0xFFFFE9000ULL, 5, wdg_rd, wdg_wr, NULL, &wdg_dev);
    return SCPE_OK;
}

UNIT wdg_unit = { UDATA (&wdg_svc, 0, 0) };

REG wdg_reg[] = {
    { HRDATAD (RELOAD, wdg.reload, 32, "reload value") },
    { HRDATAD (STATUS, wdg.status, 8, "status: 7-6 division, 0 ACT") },
    { DRDATAD (RESETS, wdg.resets, 32, "resets produced by the watchdog"), REG_RO },
    { NULL }
};

DEVICE wdg_dev = {
    "WDG", &wdg_unit, wdg_reg, NULL,
    1, 16, 8, 1, 16, 8,
    NULL, NULL, &wdg_reset, NULL, NULL, NULL,
    NULL, 0, 0, NULL, NULL, NULL, NULL, NULL, NULL, NULL
};
