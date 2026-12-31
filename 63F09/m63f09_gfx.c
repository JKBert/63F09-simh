/* m63f09_gfx.c: graphics controller 63F45 of the companion FPGA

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

   Source: the VHDL of the companion (63F45.vhd) and 63F45_SPEC.md.  Present with the companion (SET COMP ENABLE) :
     registers in the slot 1 ($E:0000:8000 + 8 n) : 0 CTRL, 1 STATUS, 2 START, 3 PITCH, 4-11 timing, 12 FRAME, 13 FIFO, 15 ID,
     14 capabilities, 16-26 the 2D engine (FILL, COPY, MONO with a raster operation, coverage of 4 bits, pattern of 8 x 8, operations
     out of the memory refused, interrupt at the end with CTRL bit 8), 32-39 the hardware cursor and the pattern
     frame memory of 24 MiB at $D:0000:0000, 3 bytes per pixel (B, G, R ; R, G, B with CTRL bit 5), a beat of 6 bytes = 2 pixels :
     START and PITCH are in beats.  Window of 64 MiB : at offset 0 the bytes (32 MiB, it wraps), at offset 32 MiB the same pixels
     with 4 bytes each (the fourth is read as 0 and dropped)
   The screen is a window of SDL2 (sim_video), of HACT x VACT pixels, opened when CTRL bit 0 (ENABLE) is set ; it is redrawn at
   the start of each vertical blanking (the period is that of the timing registers at 148.5 MHz), which counts a frame and raises
   the interrupt.  SCREENSHOT file writes the picture.  Without SDL2 the registers, the memory and the engine work, with no window.
   SET GFX WINDOW opens the window at once and keeps it through the resets ; SET GFX NOWINDOW : there is none ; SET GFX
   AUTOWINDOW : as said above (default).  SHOW GFX says which one is chosen.
   Not modelled : the time of the 2D engine (an operation is done at once), the underrun of the line FIFO, the transmitter (INT).
*/

#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "m63f09_defs.h"
#ifdef USE_SIM_VIDEO
#include "sim_video.h"
#endif

#define GFX_SIZE        (24u << 20)
#define GFX_ID          0x63F45001u
#define ADDR_MASK       0x3FFFFFu                       /* a beat address : 22 bits */
#define ROW_MAX        2046                            /* pixels of a row of the engine */
#define GFX_BEATS       (GFX_SIZE / 6)
#define GFX_VIEW4       (32u << 20)                     /* offset of the view of 4 bytes per pixel in the window */
#define GFX_CAPS        0x3Fu                           /* 0 coverage, 1 view of 4 bytes, 2 cursor, 3 interrupt of the engine,
                                                           4 pattern, 5 operations out of the memory refused */
#define PCLK_MHZ        148.4375                        /* after configuration */
#define MAXW            4096
#define MAXH            4096

#define CTRL_ENABLE     0x01
#define CTRL_TESTPAT    0x02
#define CTRL_IRQ_EN     0x10
#define CTRL_SWAP       0x20
#define CTRL_EIRQ       0x100                           /* interrupt at the end of an operation of the engine */

extern DEVICE gfx_dev;

static uint8 *fb = NULL;                                /* allocated at the first use */

static struct {
    uint32 ctrl, start, pitch;
    uint32 tim[8];                                      /* HACT HFP HSW HBP VACT VFP VSW VBP */
    uint32 frame;
    uint32 irq_pend, vblank;
    uint32 e_ctrl, e_dbase, e_dpitch, e_dxy, e_wh, e_sbase, e_spitch, e_sxy, e_fg, e_bg, e_done, e_err, e_oor;
    uint32 pat[2];                                      /* rows 0-3 and 4-7, row 0 in the bits 31:24 */
    uint32 cur_en, cur_xy, cur_c0, cur_c1, cur_addr;
} g;

/* The image of the cursor : 64 rows of 4 words of 16 pixels of 2 bits ; kept over a reset, as the block RAM */
static uint32 cur_img[256];

static UNIT gfx_unit;

/* The pixel MMCM (registers 28 and 29) : the registers of its reconfiguration port, 100 MHz in.  They keep their content when
   the companion is reset, as the MMCM does. */
static struct {
    uint16 reg[128];
    uint16 rd;
    int prst;
} mmcm;

/* SET GFX MONITOR=WxH[/inches] : the screen plugged in, whose EDID the HDMI transmitter gives on the TWI of the SoC */
static uint32 mon_w = 0, mon_h = 0;
static uint32 mon_wmm = 0, mon_hmm = 0;                 /* size of the image, 0 : not given */

static void mmcm_init (void)
{
    memset (&mmcm, 0, sizeof (mmcm));
    mmcm.reg[0x14] = (47 << 6) | 48;                    /* M 95 */
    mmcm.reg[0x08] = (4 << 6) | 4;                      /* O 8 */
    mmcm.reg[0x16] = (4 << 6) | 4;                      /* D 8 */
}

/* the divide of a counter : bit 6 of its second register, or high and low times */
static uint32 count_of (uint16 r1, int by_one)
{
    return by_one ? 1 : ((r1 >> 6) & 0x3F) + (r1 & 0x3F);
}

static double pclk_mhz (void)
{
    uint32 m = count_of (mmcm.reg[0x14], (mmcm.reg[0x15] >> 6) & 1);
    uint32 o = count_of (mmcm.reg[0x08], (mmcm.reg[0x09] >> 6) & 1);
    uint32 d = count_of (mmcm.reg[0x16], (mmcm.reg[0x16] >> 12) & 1);

    return m && o && d ? 100.0 * m / (d * o) : PCLK_MHZ;
}

/* the byte off of the EDID of the screen, -1 : no screen */
int m63f09_gfx_edid (unsigned off)
{
    uint8 e[128];
    unsigned i, sum = 0;

    if (!mon_w || off > 127)
        return -1;
    memset (e, 0, sizeof (e));
    memset (e + 1, 0xFF, 6);                            /* header 00 FF FF FF FF FF FF 00 */
    e[18] = 1;                                          /* version 1.3 */
    e[19] = 3;
    e[54] = 0x02;                                       /* a detailed timing : pixel clock not zero */
    e[55] = 0x3A;
    e[56] = (uint8) mon_w;
    e[58] = (uint8) ((mon_w >> 4) & 0xF0);
    e[59] = (uint8) mon_h;
    e[61] = (uint8) ((mon_h >> 4) & 0xF0);
    e[21] = (uint8) ((mon_wmm + 5) / 10);              /* size of the screen, cm */
    e[22] = (uint8) ((mon_hmm + 5) / 10);
    e[66] = (uint8) mon_wmm;                           /* and of the image of the timing, mm */
    e[67] = (uint8) mon_hmm;
    e[68] = (uint8) (((mon_wmm >> 4) & 0xF0) | (mon_hmm >> 8));
    for (i = 0; i < 127; i++)
        sum += e[i];
    e[127] = (uint8) (0u - sum);
    return e[off];
}

#ifdef USE_SIM_VIDEO
static VID_DISPLAY *win = NULL;
static uint32 win_w, win_h;
static uint32 *pix = NULL, *last = NULL;
#endif

/* SET GFX AUTOWINDOW | WINDOW | NOWINDOW */
#define WINDOW_AUTO     0                               /* opened when the program turns the display on */
#define WINDOW_KEPT     1                               /* opened by the command, kept through the resets */
#define WINDOW_NONE     2                               /* never */
static int window_mode = WINDOW_AUTO;

static uint8 *fb_mem (void)
{
    if (!fb)
        fb = (uint8 *) calloc (GFX_SIZE, 1);
    return fb;
}

/* The byte of the frame memory at offset off of its window, or NULL.  View of 4 bytes per pixel : the first byte of a pixel (the most
   significant of the big-endian word 0x00RRGGBB) is a byte that always reads 0 (the pointer is used for one access). */
uint8 *m63f09_gfx_ptr (t_addr off)
{
    static uint8 pad;
    uint32 i;

    if (!fb_mem ())
        return NULL;
    if (off < GFX_VIEW4)
        return fb + off % GFX_SIZE;
    off -= GFX_VIEW4;
    i = 3 - (off & 3);                                  /* 0, R, G, B : the bytes 2, 1, 0 of the pixel */
    if (i == 3) {
        pad = 0;
        return &pad;
    }
    return fb + (off / 4 * 3 + i) % GFX_SIZE;
}

static void gfx_irq (void)
{
    m63f09_comp_irq (1, (g.irq_pend && (g.ctrl & CTRL_IRQ_EN)) || (g.e_done && (g.ctrl & CTRL_EIRQ)));
}

/* 2D engine : the byte address of a pixel of the rectangle whose first beat is base, pitch in beats */
static uint32 pix_addr (uint32 base, uint32 pitch, uint32 x, uint32 y)
{
    return (uint32) ((((t_uint64) base + (t_uint64) y * pitch) * 6 + (t_uint64) x * 3) % GFX_SIZE);
}

static uint8 rop (uint32 r, uint8 s, uint8 d)
{
    return (uint8) (((r & 8) ? s & d : 0) | ((r & 4) ? s & ~d : 0) | ((r & 2) ? ~s & d : 0) | ((r & 1) ? ~s & ~d : 0));
}

/* is the last beat of a rectangle inside the memory ?  base + (y + h - 1) * pitch + last */
static int inside (uint32 base, uint32 pitch, uint32 y, uint32 h, uint32 last)
{
    return (t_uint64) base + ((t_uint64) y + h - 1) * pitch + last < GFX_BEATS;
}

static void engine (void)
{
    uint32 op = g.e_ctrl & 3, r = (g.e_ctrl >> 2) & 15, transp = (g.e_ctrl >> 6) & 1;
    uint32 aa = (g.e_ctrl >> 7) & 1, pat = (g.e_ctrl >> 9) & 1;
    uint32 w = g.e_wh & 0xFFFF, h = g.e_wh >> 16;
    uint32 dx = g.e_dxy & 0xFFFF, dy = g.e_dxy >> 16, sx = g.e_sxy & 0xFFFF, sy = g.e_sxy >> 16;
    uint8 row[ROW_MAX * 3], draw[ROW_MAX], cov[ROW_MAX];
    uint32 i, j, k, y;
    int up;

    g.e_done = 1;
    if (w > ROW_MAX)
        w = ROW_MAX;
    if (op == 0 || w == 0 || h == 0 || !fb_mem ())
        return;
    /* nothing is done when a rectangle would end after the memory */
    if (!inside (g.e_dbase, g.e_dpitch, dy, h, (dx + w - 1) / 2) ||
        (op != 1 && !inside (g.e_sbase, g.e_spitch, sy, h, (sx + w - 1) / (op == 2 ? 2 : aa ? 12 : 48)))) {
        g.e_oor = 1;
        return;
    }
    /* a copy goes from the last row when the destination is after the source, as memmove */
    up = op == 2 && ((t_uint64) g.e_dbase + (t_uint64) dy * g.e_dpitch) * 2 + (dx & 1) >
                    ((t_uint64) g.e_sbase + (t_uint64) sy * g.e_spitch) * 2 + (sx & 1);
    for (k = 0; k < h; k++) {
        y = up ? h - 1 - k : k;
        for (i = 0; i < w; i++) {                       /* the source row first */
            draw[i] = 1;
            if (op == 2) {
                uint32 a = pix_addr (g.e_sbase, g.e_spitch, sx + i, sy + y);

                for (j = 0; j < 3; j++)
                    row[3 * i + j] = fb[(a + j) % GFX_SIZE];
            } else {
                uint32 c = g.e_fg;

                if (op == 1 && pat) {                   /* pattern : origin e_sxy, the pixel 0 of a row is its bit 7 */
                    uint32 py = (dy + y - sy) & 7, px = (dx + i - sx) & 7;

                    if (!(g.pat[py >> 2] & (0x80000000u >> (8 * (py & 3) + px)))) {
                        c = g.e_bg;
                        draw[i] = !transp;
                    }
                }
                if (op == 3 && aa) {                    /* 4 bits of coverage per pixel, high nibble first */
                    uint32 a = (pix_addr (g.e_sbase, g.e_spitch, 0, sy + y) + (sx + i) / 2) % GFX_SIZE;

                    cov[i] = ((sx + i) & 1) ? fb[a] & 15 : fb[a] >> 4;
                    draw[i] = !transp || cov[i];
                } else if (op == 3) {                          /* bitmap : most significant bit first, a row begins on a beat */
                    uint32 a = (pix_addr (g.e_sbase, g.e_spitch, 0, sy + y) + (sx + i) / 8) % GFX_SIZE;

                    if (!(fb[a] & (0x80 >> ((sx + i) & 7)))) {
                        c = g.e_bg;
                        draw[i] = !transp;
                    }
                }
                for (j = 0; j < 3; j++)
                    row[3 * i + j] = (uint8) (c >> (8 * j));
            }
        }
        for (i = 0; i < w; i++) {
            uint32 a = pix_addr (g.e_dbase, g.e_dpitch, dx + i, dy + y);

            if (!draw[i])
                continue;
            for (j = 0; j < 3; j++) {
                uint8 *d = &fb[(a + j) % GFX_SIZE];

                if (op == 3 && aa) {                    /* b + a (fg - b) in sixteenths ; b : the pixel, or BG */
                    uint32 al = cov[i] + cov[i] / 8, f = (g.e_fg >> (8 * j)) & 0xFF;
                    uint32 b = transp ? *d : (g.e_bg >> (8 * j)) & 0xFF;
                    uint8 m = (uint8) ((b * (16 - al) + f * al + 8) / 16);

                    *d = transp ? m : rop (r, m, *d);
                } else
                    *d = rop (r, row[3 * i + j], *d);
            }
        }
    }
}

/* The picture */
#ifdef USE_SIM_VIDEO
static void screen_close (void)
{
    if (win)
        vid_close_window (win);
    win = NULL;
    free (pix);
    free (last);
    pix = last = NULL;
}

/* a window of w x h pixels, black ; the one which has another size is closed first */
static t_bool screen_open (uint32 w, uint32 h)
{
    if (win && (w != win_w || h != win_h))
        screen_close ();
    if (win)
        return TRUE;
    pix = (uint32 *) calloc ((size_t) w * h, 4);
    last = (uint32 *) calloc ((size_t) w * h, 4);
    vid_set_keyboard_positional (TRUE);                 /* PS/2 and USB give places of keys, the guest has the layout */
    if (!pix || !last || vid_open_window (&win, &gfx_dev, "63F45", w, h, SIM_VID_INPUTCAPTURED) != SCPE_OK) {
        win = NULL;
        screen_close ();
        return FALSE;
    }
    win_w = w;
    win_h = h;
    return TRUE;
}

static void screen_draw (void)
{
    static const uint32 bars[8] = { 0xFFFFFF, 0xFFFF00, 0x00FFFF, 0x00FF00, 0xFF00FF, 0xFF0000, 0x0000FF, 0x000000 };
    uint32 w = g.tim[0], h = g.tim[4], x, y;
    SIM_KEY_EVENT ev;
    SIM_MOUSE_EVENT mev;
    static int buttons = 0;

    if (window_mode == WINDOW_NONE || w == 0 || h == 0 || w > MAXW || h > MAXH)
        return;
    if (!screen_open (w, h))
        return;
    /* A key or a movement of the window goes to one device only, the PS/2 one of the SoC if it is there and enabled, else
       the USB one : with both, a program that reads the two keyboards would see every key twice. */
    while (vid_poll_mouse (&mev) == SCPE_OK) {
        buttons = (mev.b1_state != 0) | ((mev.b3_state != 0) << 1) | ((mev.b2_state != 0) << 2);
        if (!m63f09_ps2_window_mouse (mev.x_rel, mev.y_rel, buttons))
            m63f09_usb_window_mouse (mev.x_rel, mev.y_rel, buttons);
    }
    m63f09_ps2_window_mouse (0, 0, buttons);
    while (vid_poll_kb (&ev) == SCPE_OK) {
        if (!m63f09_ps2_window_key (ev.key, ev.state == SIM_KEYPRESS_UP))
            m63f09_usb_window_key (ev.key, ev.state == SIM_KEYPRESS_UP);
    }
    if (!fb_mem ())
        return;
    for (y = 0; y < h; y++) {
        uint32 a = pix_addr (g.start, g.pitch, 0, y);

        for (x = 0; x < w; x++, a = (a + 3) % GFX_SIZE) {
            uint8 b0 = fb[a], b1 = fb[(a + 1) % GFX_SIZE], b2 = fb[(a + 2) % GFX_SIZE];
            uint32 c = (g.ctrl & CTRL_TESTPAT) ? bars[(x * 8 / w) & 7]
                       : ((uint32) b2 << 16) | ((uint32) b1 << 8) | b0;

            if (g.ctrl & CTRL_SWAP)
                c = (c & 0x00FF00) | (c >> 16) | ((c & 0xFF) << 16);
            if (g.cur_en) {                             /* hardware cursor, position signed */
                int cx = (int) x - (int16) (g.cur_xy & 0xFFFF), cy = (int) y - (int16) (g.cur_xy >> 16);

                if (cx >= 0 && cx < 64 && cy >= 0 && cy < 64) {
                    uint32 pair = (cur_img[cy * 4 + cx / 16] >> (30 - 2 * (cx & 15))) & 3;

                    if (pair & 2)
                        c = (pair & 1) ? g.cur_c1 : g.cur_c0;
                }
            }
            pix[(size_t) y * w + x] = vid_map_rgb_window (win, (uint8) (c >> 16), (uint8) (c >> 8), (uint8) c);
        }
    }
    if (memcmp (pix, last, (size_t) w * h * 4)) {
        memcpy (last, pix, (size_t) w * h * 4);
        vid_draw_window (win, 0, 0, (int32) w, (int32) h, pix);
        vid_refresh_window (win);
    }
}

/* The simulation stops: the screen shows what the memory holds, whatever frames were skipped (screen_refresh) and even if the
   program has written after the last one.  Otherwise the window, and a SCREENSHOT, keep an older picture. */
void m63f09_gfx_flush (void)
{
    if (win)
        screen_draw ();
}
#else
static void screen_close (void) { }
static void screen_draw (void) { }
void m63f09_gfx_flush (void) { }
#endif

/* The two parts of a frame : the displayed lines, then the vertical blanking */
static double frame_us (int blank)
{
    double htot = (double) g.tim[0] + g.tim[1] + g.tim[2] + g.tim[3];
    double vblk = (double) g.tim[5] + g.tim[6] + g.tim[7];
    double us = htot * (blank ? vblk : (double) g.tim[4]) / pclk_mhz ();

    return us < 100.0 ? 100.0 : us;
}

/* A large picture costs more host time than a frame lasts : drawn at each frame, it starves the simulation, the calibration of SCP
   then finds a slow machine and schedules the frames closer and closer (the console stops answering).  The next drawing waits
   three times what the last one has cost : a small picture is still drawn at each frame. */
static void screen_refresh (void)
{
    static uint32 next = 0;
    uint32 t0 = sim_os_msec (), t1;

    if ((int32) (t0 - next) < 0)
        return;
    screen_draw ();
    t1 = sim_os_msec ();
    next = t1 + 3 * (t1 - t0);
}

static t_stat gfx_svc (UNIT *uptr)
{
    g.vblank = !g.vblank;
    if (g.vblank) {
        g.frame++;
        g.irq_pend = 1;
        gfx_irq ();
        screen_refresh ();
    }
    sim_activate_after_d (uptr, frame_us ((int) g.vblank));
    return SCPE_OK;
}

static uint32 gfx_rd (int reg, int hi)
{
    if (reg >= 4 && reg <= 11)
        return g.tim[reg - 4];
    switch (reg) {
    case 0: return g.ctrl;
    case 1: return g.vblank | (g.irq_pend << 2) | 0x08;         /* memory ready */
    case 2: return g.start;
    case 3: return g.pitch;
    case 12: return g.frame;
    case 14: return GFX_CAPS;
    case 15: return GFX_ID;
    case 16: return g.e_ctrl;
    case 17: return g.e_dbase;
    case 18: return g.e_dpitch;
    case 19: return g.e_dxy;
    case 20: return g.e_wh;
    case 21: return g.e_sbase;
    case 22: return g.e_spitch;
    case 23: return g.e_sxy;
    case 24: return g.e_fg;
    case 25: return g.e_bg;
    case 26: return (g.e_done << 1) | (g.e_err << 2) | (g.e_oor << 3);
    case 32: return g.cur_en;
    case 33: return g.cur_xy;
    case 28: return mmcm.prst | (!mmcm.prst << 1) | ((mmcm.prst && !(g.ctrl & CTRL_ENABLE)) << 3);
    case 29: return mmcm.rd;
    default: return 0;
    }
}

static void gfx_wr (int reg, int hi, uint32 val)
{
    if (reg >= 4 && reg <= 11) {
        g.tim[reg - 4] = val & 0xFFFF;
        return;
    }
    switch (reg) {
    case 0:
        if ((val & CTRL_ENABLE) && !(g.ctrl & CTRL_ENABLE)) {
            g.vblank = 0;
            sim_activate_after_d (&gfx_unit, frame_us (0));
        } else if (!(val & CTRL_ENABLE)) {
            sim_cancel (&gfx_unit);
            g.vblank = 0;
        }
        g.ctrl = val & 0x1FF;
        gfx_irq ();
        break;
    case 1:
        if (val & 4)
            g.irq_pend = 0;
        gfx_irq ();
        break;
    case 2: g.start = val & ADDR_MASK; break;
    case 3: g.pitch = val & ADDR_MASK; break;
    case 28:
        mmcm.prst = val & 1;
        break;
    case 29:                                            /* 31 write, 22:16 address ; written only in reset, display off */
        if (!(val & 0x80000000u))
            mmcm.rd = mmcm.reg[(val >> 16) & 0x7F];
        else if (mmcm.prst && !(g.ctrl & CTRL_ENABLE))
            mmcm.reg[(val >> 16) & 0x7F] = (uint16) val;
        break;
    case 16:
        g.e_ctrl = val & 0x2FF;
        if (val & 0x100) {                              /* the engine is never busy : no error */
            g.e_done = 0;
            engine ();
            g.e_done = 1;
            gfx_irq ();
        }
        break;
    case 17: g.e_dbase = val & ADDR_MASK; break;
    case 18: g.e_dpitch = val & ADDR_MASK; break;
    case 19: g.e_dxy = val; break;
    case 20: g.e_wh = val; break;
    case 21: g.e_sbase = val & ADDR_MASK; break;
    case 22: g.e_spitch = val & ADDR_MASK; break;
    case 23: g.e_sxy = val; break;
    case 24: g.e_fg = val & 0xFFFFFF; break;
    case 25: g.e_bg = val & 0xFFFFFF; break;
    case 26:
        if (val & 2)
            g.e_done = 0;
        if (val & 4)
            g.e_err = 0;
        if (val & 8)
            g.e_oor = 0;
        gfx_irq ();
        break;
    case 32: g.cur_en = val & 1; break;
    case 33: g.cur_xy = val; break;
    case 34: g.cur_c0 = val & 0xFFFFFF; break;
    case 35: g.cur_c1 = val & 0xFFFFFF; break;
    case 36: g.cur_addr = val & 0xFF; break;
    case 37:
        cur_img[g.cur_addr] = val;
        g.cur_addr = (g.cur_addr + 1) & 0xFF;
        break;
    case 38: g.pat[0] = val; break;
    case 39: g.pat[1] = val; break;
    default:
        break;
    }
}

/* RST_n of the companion (or a reset of the system) : the display stops, the memory keeps its content */
static void gfx_hw_reset (void)
{
    sim_cancel (&gfx_unit);
    memset (&g, 0, sizeof (g));
    mmcm.prst = 0;                                      /* the registers of the MMCM are kept */
    if (window_mode != WINDOW_KEPT)
        screen_close ();
}

static const m63f09_comp_slot_t gfx_slot = { gfx_rd, gfx_wr, gfx_hw_reset, 0 };

static t_stat gfx_reset (DEVICE *dptr)
{
    static int configured = 0;

    if (!configured) {                                  /* the configuration of the FPGA */
        mmcm_init ();
        configured = 1;
    }
    m63f09_comp_slot (1, &gfx_slot);
    gfx_hw_reset ();
    return SCPE_OK;
}

static UNIT gfx_unit = { UDATA (&gfx_svc, 0, 0) };

static t_stat set_monitor (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    unsigned w, h;
    double d = 0, mm;
    char c;
    int n;

    if (cptr && !MATCH_CMD (cptr, "NONE")) {
        mon_w = mon_h = mon_wmm = mon_hmm = 0;
        return SCPE_OK;
    }
    if (!cptr)
        return SCPE_ARG;
    n = sscanf (cptr, "%u%*1[xX]%u/%lf%c", &w, &h, &d, &c);
    if ((n != 3 && sscanf (cptr, "%u%*1[xX]%u%c", &w, &h, &c) != 2) || w < 2 || w > 4095 || h < 1 || h > 4095)
        return SCPE_ARG;
    if (n == 3 && !(d >= 1 && d <= 100))
        return SCPE_ARG;
    mon_w = w;
    mon_h = h;
    mon_wmm = mon_hmm = 0;
    if (n == 3) {                                       /* square pixels : mm of a pixel from the diagonal */
        mm = d * 25.4 / sqrt ((double) w * w + (double) h * h);
        mon_wmm = (uint32) (w * mm + 0.5);
        mon_hmm = (uint32) (h * mm + 0.5);
    }
    return SCPE_OK;
}

static t_stat show_monitor (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    if (mon_w) {
        fprintf (st, "monitor=%ux%u, pixel clock %.3f MHz", mon_w, mon_h, pclk_mhz ());
        if (mon_wmm)
            fprintf (st, ", %u x %u mm", mon_wmm, mon_hmm);
    }
    else
        fprintf (st, "monitor=none, pixel clock %.3f MHz", pclk_mhz ());
    return SCPE_OK;
}

static t_stat set_window (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    if (cptr && *cptr)
        return SCPE_ARG;
    if (val == WINDOW_KEPT) {
#ifdef USE_SIM_VIDEO
        /* before the program runs : the size it has set, else that of the screen plugged in */
        uint32 w = g.tim[0] ? g.tim[0] : mon_w ? mon_w : 640;
        uint32 h = g.tim[4] ? g.tim[4] : mon_h ? mon_h : 480;

        if (w > MAXW || h > MAXH || !screen_open (w, h))
            return sim_messagef (SCPE_OPENERR, "The window cannot be opened\n");
#else
        return SCPE_NOFNC;                              /* built without SDL2 */
#endif
    }
    else
        screen_close ();
    window_mode = val;
    return SCPE_OK;
}

static t_stat show_window (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    fprintf (st, "%s", window_mode == WINDOW_KEPT ? "window" : window_mode == WINDOW_NONE ? "nowindow" : "autowindow");
    return SCPE_OK;
}

static MTAB gfx_mod[] = {
    { MTAB_XTD | MTAB_VDV, WINDOW_KEPT, "WINDOW", "WINDOW", &set_window, &show_window, NULL,
      "the window is opened at once and stays open (a change of resolution opens it again)" },
    { MTAB_XTD | MTAB_VDV, WINDOW_NONE, NULL, "NOWINDOW", &set_window, NULL, NULL, "no window" },
    { MTAB_XTD | MTAB_VDV, WINDOW_AUTO, NULL, "AUTOWINDOW", &set_window, NULL, NULL,
      "the window is opened when the display is turned on (default)" },
    { MTAB_XTD | MTAB_VDV | MTAB_VALR, 0, "MONITOR", "MONITOR", &set_monitor, &show_monitor, NULL,
      "screen plugged in : WxH of its preferred mode (EDID), with /inches its diagonal, or NONE" },
    { 0 }
};

static REG gfx_reg[] = {
    { HRDATAD (CTRL, g.ctrl, 9, "CTRL") },
    { HRDATAD (START, g.start, 22, "beat address of the first line") },
    { HRDATAD (PITCH, g.pitch, 22, "beats between two lines") },
    { DRDATAD (FRAME, g.frame, 32, "frames displayed") },
    { NULL }
};

static const char *gfx_description (DEVICE *dptr)
{
    return "graphics controller 63F45 of the companion";
}

DEVICE gfx_dev = {
    "GFX", &gfx_unit, gfx_reg, gfx_mod,
    1, 16, 36, 1, 16, 8,
    NULL, NULL, &gfx_reset, NULL, NULL, NULL,
    NULL, DEV_DEBUG, 0,
    NULL, NULL, NULL, NULL, NULL, NULL,
    &gfx_description
};
