/* m63f09_gdb.c: gdb remote stub (RSP) of the 63F09 simulator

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

   The command GDB [port] (1234 by default) waits for m6809-unknown-elf-gdb (target remote :port) and serves its packets until it
   detaches, kills or closes the connection ; the simulator then goes back to its prompt, stopped.
   Registers : the raw registers of gdb/m6809-tdep.c, in its order, big-endian : PC S U X Y (2 or 4 bytes), DP CC A B E F (1 byte),
   V (2 or 4 bytes), DS (2 bytes), then for a program with the FPU (flag 2 of the ELF) FP0-FP15 (8 bytes, FP0 the top of the
   stack, a single in the low 32 bits) and FPCC (1 byte).  The width (4 for a 63F09 32-bit program) comes from the flags of the ELF loaded (else from MD of
   the core), the same rule as gdb, which takes it from the ELF it reads.
   Memory : the addresses of gdb are logical addresses of the selected core, through its MMU and its state, without any effect on the
   MMU ; only memory is read or written (never the register of a device) ; the ROM can be written.
   Breakpoints : Z0/z0 use the breakpoints of SIMH (the code in memory is not changed) ; watchpoints Z2 (write), Z3 (read), Z4 (access) are
   breakpoints of type W, R, R and W on each byte watched (logical addresses, stop after the instruction, reply watch/rwatch/awatch).  Threads : one per core (thread k + 1 = core
   k) ; s (step) runs one instruction of the selected core, c (continue) runs every core.  Ctrl-C from gdb stops the run.
   Stop replies : T05 (breakpoint, step, end of a program by bra *, Ctrl-C gives T02), T04 for an illegal instruction, T0B for an
   access where nothing answers ; with the thread of the core that stopped.
*/

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "m63f09_defs.h"
#include "sim_sock.h"

/* scp.c (not declared by scp.h) */
t_stat sim_brk_set (t_addr loc, int32 sw, int32 ncnt, CONST char *act);
t_stat sim_brk_clr (t_addr loc, int32 sw);

#define PKT     16384

static SOCKET gsock = INVALID_SOCKET;
static int gthread = -1;                                /* core selected by Hg (-1 : the one that stopped) */
static int gcthread = -1;                               /* core selected by Hc */
static int ginterrupted = 0;

#define NWATCH  32
static struct { uint32 a, len; int type; } gwatch[NWATCH];   /* watchpoints set by gdb (type 2, 3, 4), to name the one that stopped */

static t_stat gdb_poll_svc (UNIT *uptr);
UNIT gdb_unit = { UDATA (&gdb_poll_svc, 0, 0) };
DEVICE gdb_dev = {
    "GDB", &gdb_unit, NULL, NULL,
    1, 16, 8, 1, 16, 8,
    NULL, NULL, NULL, NULL, NULL, NULL,
    NULL, 0, 0, NULL, NULL, NULL, NULL, NULL, NULL, NULL
};

/* While the simulator runs : a Ctrl-C from gdb (the byte $03 outside a packet) stops it */
static t_stat gdb_poll_svc (UNIT *uptr)
{
    char c;

    if (gsock == INVALID_SOCKET)
        return SCPE_OK;
    if (sim_read_sock (gsock, &c, 1) == 1 && c == 0x03) {
        ginterrupted = 1;
        return SCPE_STOP;
    }
    sim_activate_after (uptr, 20000);                  /* every 20 ms */
    return SCPE_OK;
}

static int hexv (int c)
{
    return (c >= '0' && c <= '9') ? c - '0' : (c >= 'a' && c <= 'f') ? c - 'a' + 10 : (c >= 'A' && c <= 'F') ? c - 'A' + 10 : -1;
}

static int rd_byte (void)
{
    char c;
    int n;

    for (;;) {
        n = sim_read_sock (gsock, &c, 1);
        if (n == 1)
            return (unsigned char) c;
        if (n < 0)
            return -1;
        sim_os_ms_sleep (2);
    }
}

/* One packet into buf (without $ and the checksum), acknowledged ; -1 when the connection is closed.  A lone $03 gives "\003". */
static int get_packet (char *buf)
{
    int c, n, cs, sum;

    for (;;) {
        do {
            c = rd_byte ();
            if (c < 0)
                return -1;
            if (c == 0x03) {
                buf[0] = 0x03;
                buf[1] = 0;
                return 1;
            }
        } while (c != '$');
        n = 0;
        sum = 0;
        while ((c = rd_byte ()) >= 0 && c != '#') {
            if (n < PKT - 1)
                buf[n++] = (char) c;
            sum += c;
        }
        if (c < 0)
            return -1;
        cs = hexv (rd_byte ()) << 4;
        cs |= hexv (rd_byte ());
        buf[n] = 0;
        if ((sum & 0xFF) == cs) {
            sim_write_sock (gsock, "+", 1);
            return n;
        }
        sim_write_sock (gsock, "-", 1);
    }
}

static void put_packet (const char *data)
{
    static char out[2 * PKT];
    int n = 0, sum = 0, tries;
    const char *p;
    int c;

    out[n++] = '$';
    for (p = data; *p && n < (int) sizeof (out) - 4; p++) {
        out[n++] = *p;
        sum += (unsigned char) *p;
    }
    n += sprintf (out + n, "#%02x", sum & 0xFF);
    for (tries = 0; tries < 5; tries++) {
        sim_write_sock (gsock, out, n);
        c = rd_byte ();
        if (c != '-')
            break;
    }
}

static int wide_of (const m63f09_core_t *c)
{
    return m63f09_elf_loaded ? (int) (m63f09_elf_flags & 1) : (c->md & MD_32) != 0;
}

static int sel_core (int which)
{
    int k = which >= 0 ? which : m63f09_cur;

    return (k >= 0 && k < m63f09_ncores) ? k : 0;
}

static char *put_hex (char *o, t_uint64 v, int n)
{
    int i;

    for (i = n - 1; i >= 0; i--)
        o += sprintf (o, "%02x", (unsigned) ((v >> (8 * i)) & 0xFF));
    return o;
}

static t_uint64 get_hex (const char **p, int n)
{
    t_uint64 v = 0;
    int i;

    for (i = 0; i < 2 * n && hexv ((*p)[0]) >= 0; i++, (*p)++)
        v = (v << 4) | (t_uint64) hexv ((*p)[0]);
    return v;
}

/* Registers of gdb/m6809-tdep.c : 13, or 30 with the FPU (FP0-FP15 of 8 bytes, FPCC of 1 byte, after DS) */
static int fpu_of (void)
{
    return m63f09_elf_loaded && (m63f09_elf_flags & 2) != 0;
}

static int nregs (void)
{
    return fpu_of () ? 30 : 13;
}

/* register k of gdb/m6809-tdep.c : its size and a pointer-free read / write */
static int reg_size (int k, int w)
{
    static const int sz[13] = { 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 0, 2 };

    if (k < 0 || k >= nregs ())
        return 0;
    if (k >= 13)
        return k == 29 ? 1 : 8;
    return (k <= 4 || k == 11) ? (w ? 4 : 2) : sz[k];
}

static t_uint64 reg_get (const m63f09_core_t *c, int k, int w)
{
    uint32 m = w ? 0xFFFFFFFFu : 0xFFFFu;

    switch (k) {
    case 0: return c->pc & m;
    case 1: return c->s & m;
    case 2: return c->u & m;
    case 3: return c->x & m;
    case 4: return c->y & m;
    case 5: return c->dp;
    case 6: return c->cc;
    case 7: return c->a;
    case 8: return c->b;
    case 9: return c->e;
    case 10: return c->f;
    case 11: return c->v & m;
    case 12: return c->ds;
    case 29: return c->fpcc;
    default: return c->fp[k - 13];
    }
}

static void reg_set (m63f09_core_t *c, int k, int w, t_uint64 v)
{
    uint32 m = w ? 0xFFFFFFFFu : 0xFFFFu, u = w ? 0 : 0xFFFF0000u;

    switch (k) {
    case 0: c->pc = (uint32) (v & m) | (w ? 0 : (c->pc & u)); break;
    case 1: c->s = (uint32) (v & m) | (c->s & u); break;
    case 2: c->u = (uint32) (v & m) | (c->u & u); break;
    case 3: c->x = (uint32) (v & m) | (c->x & u); break;
    case 4: c->y = (uint32) (v & m) | (c->y & u); break;
    case 5: c->dp = (uint8) v; break;
    case 6: c->cc = (uint8) v; break;
    case 7: c->a = (uint8) v; break;
    case 8: c->b = (uint8) v; break;
    case 9: c->e = (uint8) v; break;
    case 10: c->f = (uint8) v; break;
    case 11: c->v = (uint32) (v & m) | (c->v & u); break;
    case 12: c->ds = (uint16) v; break;
    case 29: c->fpcc = (uint8) v; break;
    default: c->fp[k - 13] = v; break;
    }
}

/* PC of gdb -> PC of the simulator (a 16-bit state keeps its PC in the segment $FFFF) */
static uint32 to_sim_pc (const m63f09_core_t *c, uint32 a)
{
    return wide_of (c) ? a : (0xFFFF0000u | (a & 0xFFFF));
}

static void stop_reply (char *o, t_stat r)
{
    int sig = 5;

    if (ginterrupted || r == SCPE_STOP)
        sig = 2;
    else if (r == STOP_UNIMPL)
        sig = 4;
    else if (r == STOP_NXM)
        sig = 11;
    o += sprintf (o, "T%02x", sig);
    if (r == STOP_WATCH) {
        const m63f09_core_t *c = &m63f09_cores[m63f09_cur];
        uint32 a = c->waddr;
        int i, type = c->whit == 'W' ? 2 : 3;

        if (!wide_of (c))
            a &= 0xFFFF;                                /* the address as gdb sees it */
        for (i = 0; i < NWATCH; i++)                    /* an access watchpoint (Z4) on this address is named awatch */
            if (gwatch[i].type == 4 && a - gwatch[i].a < gwatch[i].len)
                type = 4;
        o += sprintf (o, "%s:%x;", type == 2 ? "watch" : type == 3 ? "rwatch" : "awatch", a);
    }
    sprintf (o, "thread:%x;", m63f09_cur + 1);
}

/* Runs the simulator (continue, or one instruction of core k) ; returns the stop reason */
static t_stat run (int step_core)
{
    t_stat r;

    ginterrupted = 0;
    m63f09_step_core = step_core;
    sim_activate_after (&gdb_unit, 20000);
    r = run_cmd (RU_CONT, "");
    sim_cancel (&gdb_unit);
    m63f09_step_core = -1;
    return r;
}

static t_stat serve (void)
{
    static char in[PKT], out[2 * PKT + 64];
    t_stat last = SCPE_STEP;
    int n;

    gthread = gcthread = -1;
    memset (gwatch, 0, sizeof (gwatch));
    for (;;) {
        const char *p;
        m63f09_core_t *c;
        int w, k;

        n = get_packet (in);
        if (n < 0)
            return SCPE_OK;                             /* connection closed */
        out[0] = 0;
        p = in + 1;
        c = &m63f09_cores[sel_core (gthread)];
        w = wide_of (c);
        switch (in[0]) {
        case '?':
            stop_reply (out, last);
            break;
        case 'g': {
            char *o = out;

            for (k = 0; k < nregs (); k++)
                o = put_hex (o, reg_get (c, k, w), reg_size (k, w));
            break;
        }
        case 'G':
            for (k = 0; k < nregs (); k++)
                reg_set (c, k, w, get_hex (&p, reg_size (k, w)));
            strcpy (out, "OK");
            break;
        case 'p':
            k = (int) strtoul (p, NULL, 16);
            if (reg_size (k, w))
                put_hex (out, reg_get (c, k, w), reg_size (k, w));
            else
                strcpy (out, "E01");
            break;
        case 'P': {
            char *e;

            k = (int) strtoul (p, &e, 16);
            if (*e == '=' && reg_size (k, w)) {
                p = e + 1;
                reg_set (c, k, w, get_hex (&p, reg_size (k, w)));
                strcpy (out, "OK");
            }
            else
                strcpy (out, "E01");
            break;
        }
        case 'm': {
            char *e;
            uint32 a = (uint32) strtoul (p, &e, 16), len = (uint32) strtoul (e + 1, NULL, 16), i;
            uint8 b[4096];
            int got;

            if (len > sizeof (b))
                len = sizeof (b);
            got = m63f09_peek_bytes (c, a, b, (int) len);
            if (got == 0 && len)
                strcpy (out, "E14");
            else
                for (i = 0; i < (uint32) got; i++)
                    sprintf (out + 2 * i, "%02x", b[i]);
            break;
        }
        case 'M': {
            char *e;
            uint32 a = (uint32) strtoul (p, &e, 16), len = (uint32) strtoul (e + 1, &e, 16), i;
            uint8 b[4096];

            if (len > sizeof (b))
                len = sizeof (b);
            p = e + 1;
            for (i = 0; i < len; i++)
                b[i] = (uint8) get_hex (&p, 1);
            strcpy (out, m63f09_poke_bytes (c, a, b, (int) len) == (int) len ? "OK" : "E14");
            break;
        }
        case 'Z':
        case 'z': {
            char *e;
            unsigned long type = strtoul (p, &e, 16);
            uint32 a = (uint32) strtoul (e + 1, &e, 16), len = (uint32) strtoul (e + 1, NULL, 16), i;

            if (type >= 2 && type <= 4) {               /* watchpoints : one SIMH breakpoint per byte */
                int32 sw = type == 2 ? SWMASK ('W') : type == 3 ? SWMASK ('R') : (SWMASK ('R') | SWMASK ('W'));
                t_stat st = SCPE_OK;
                int slot = -1;

                if (len == 0 || len > 64) {
                    strcpy (out, "E01");
                    break;
                }
                for (i = 0; i < NWATCH; i++)
                    if (in[0] == 'Z' ? (gwatch[i].type == 0 && slot < 0)
                                     : (gwatch[i].type == (int) type && gwatch[i].a == a && gwatch[i].len == len))
                        slot = (int) i;
                if (slot < 0 && in[0] == 'Z') {
                    strcpy (out, "E01");                /* too many */
                    break;
                }
                for (i = 0; i < len && st == SCPE_OK; i++) {
                    t_addr b = (t_addr) (wide_of (c) ? a + i : (0xFFFF0000u | ((a + i) & 0xFFFF)));

                    st = (in[0] == 'Z') ? sim_brk_set (b, sw, 0, NULL) : sim_brk_clr (b, sw);
                }
                if (slot >= 0) {
                    gwatch[slot].a = a;
                    gwatch[slot].len = len;
                    gwatch[slot].type = in[0] == 'Z' ? (int) type : 0;
                }
                strcpy (out, st == SCPE_OK ? "OK" : "E01");
                break;
            }
            if (type != 0 && type != 1)
                break;                                  /* unknown type : empty reply */
            a = to_sim_pc (c, a);
            if (in[0] == 'Z')
                strcpy (out, sim_brk_set ((t_addr) a, SWMASK ('E'), 0, NULL) == SCPE_OK ? "OK" : "E01");
            else
                strcpy (out, sim_brk_clr ((t_addr) a, SWMASK ('E')) == SCPE_OK ? "OK" : "E01");
            break;
        }
        case 'c':
        case 's':
            if (*p) {                                   /* c addr / s addr : resume at addr */
                c = &m63f09_cores[sel_core (in[0] == 's' ? gcthread : gthread)];
                c->pc = to_sim_pc (c, (uint32) strtoul (p, NULL, 16));
            }
            last = run (in[0] == 's' ? sel_core (gcthread) : -1);
            gthread = -1;                               /* the registers shown are those of the core that stopped */
            stop_reply (out, last);
            break;
        case 'H':
            k = (int) strtol (p + 1, NULL, 16);
            k = (k <= 0) ? -1 : k - 1;                  /* 0 : any, -1 : all */
            if (k >= m63f09_ncores)
                strcpy (out, "E01");
            else {
                if (*p == 'g')
                    gthread = k;
                else
                    gcthread = k;
                strcpy (out, "OK");
            }
            break;
        case 'T':
            k = (int) strtol (p, NULL, 16) - 1;
            strcpy (out, (k >= 0 && k < m63f09_ncores && m63f09_bac_started (k)) ? "OK" : "E01");
            break;
        case 'q':
            if (!strncmp (in, "qSupported", 10))
                sprintf (out, "PacketSize=%x", PKT - 1);
            else if (!strcmp (in, "qAttached"))
                strcpy (out, "1");
            else if (!strcmp (in, "qC"))
                sprintf (out, "QC%x", m63f09_cur + 1);
            else if (!strcmp (in, "qfThreadInfo")) {
                char *o = out;

                *o++ = 'm';
                for (k = 0; k < m63f09_ncores; k++)
                    if (m63f09_bac_started (k))
                        o += sprintf (o, "%s%x", o == out + 1 ? "" : ",", k + 1);
                *o = 0;
            }
            else if (!strcmp (in, "qsThreadInfo"))
                strcpy (out, "l");
            else if (!strncmp (in, "qThreadExtraInfo,", 17)) {
                char txt[32];
                int i;

                k = (int) strtol (in + 17, NULL, 16) - 1;
                sprintf (txt, "core %d%s", k, (k >= 0 && k < m63f09_ncores && m63f09_cores[k].wait) ? " (waiting)" : "");
                for (i = 0; txt[i]; i++)
                    sprintf (out + 2 * i, "%02x", (unsigned char) txt[i]);
            }
            break;
        case 'D':
            put_packet ("OK");
            return SCPE_OK;
        case 'k':
            return SCPE_OK;
        case 0x03:                                      /* Ctrl-C while stopped : nothing runs */
            stop_reply (out, SCPE_STOP);
            break;
        default:
            break;                                      /* unsupported : empty reply */
        }
        put_packet (out);
    }
}

/* GDB [port] */
static t_stat gdb_cmd (int32 flag, CONST char *cptr)
{
    char port[64];
    SOCKET master;
    int ps = 0;
    char *peer = NULL;
    t_stat r;

    snprintf (port, sizeof (port), "%s", (cptr && *cptr) ? cptr : "1234");
    master = sim_master_sock_ex (port, &ps, SIM_SOCK_OPT_REUSEADDR);
    if (master == INVALID_SOCKET)
        return sim_messagef (SCPE_OPENERR, "GDB: cannot listen on port %s\n", port);
    sim_printf ("GDB: waiting for gdb on port %s (target remote :%s)\n", port, port);
    do {
        gsock = sim_accept_conn (master, &peer);
        if (gsock == INVALID_SOCKET)
            sim_os_ms_sleep (50);
    } while (gsock == INVALID_SOCKET);
    sim_close_sock (master);
    sim_printf ("GDB: connected%s%s\n", peer ? " from " : "", peer ? peer : "");
    free (peer);
    r = serve ();
    m63f09_view_sync ();                                /* gdb may have written registers */
    sim_close_sock (gsock);
    gsock = INVALID_SOCKET;
    sim_printf ("GDB: connection ended\n");
    return r;
}

CTAB m63f09_cmds[] = {
    { "GDB", &gdb_cmd, 0, "gdb [port]               wait for gdb (target remote :port, 1234 by default) and serve it\n" },
    { NULL }
};
