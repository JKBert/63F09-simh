/* m63f09_usb.c: USB 2.0 host 63F60 of the companion, a hub, a keyboard and a mouse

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

   Source: the VHDL of the companion (63F60.vhd), USB.md, the EHCI 1.0 specification and the USB 2.0 one (hub, HID boot protocol).
   An EHCI controller with one root port in the slot 8 : registers of 32 bits contiguous, read and written as they are by a
   big-endian access of 32 bits.  The descriptors are in the memory of the companion, big-endian at reset (X_CTRL.DESC_BE).
   Behind the root port, the hub of the board (high speed, 4 ports, one translator) with a keyboard on its port 1 and a mouse on
   its port 2 (low speed, boot protocol), fed by the window of the graphics.  ATTACH USB1 <file> plugs a mass storage (bulk
   only, high speed) in the port 3.  PHY and hub are held in reset until X_CTRL says.
   The schedule runs every micro-frame of 125 us of the processor ; a split transaction is one transaction, the queue head must
   carry the address of the hub and the port of the device.  Not modelled: isochronous devices (there is none : the transactions
   of an iTD or siTD end with XactErr), PING and NYET, the errors of the bus, the data toggle seen by the devices.
*/

#include <stdlib.h>
#include <string.h>
#include "m63f09_defs.h"
#include "sim_video.h"

#define ID_63F60        0x63F60001u
#define SIE_NAK         (-1)
#define SIE_STALL       (-2)
#define SIE_ERR         (-3)
#define PID_OUT         0
#define PID_IN          1
#define PID_SETUP       2

#define D_HUB           0
#define D_KBD           1
#define D_MOUSE         2
#define D_DISK          3                   /* a mass storage, port 3 of the hub, high speed */
#define NDEV            4
#define SECTOR          512
#define NPORT           4
#define QLEN            32

extern DEVICE usb_dev;
static UNIT usb_unit[2];                    /* 0 : the schedule ; 1 : the file of the USB disk */

typedef struct {
    int present;                        /* plugged (SET USB) */
    uint32 addr, newaddr, config;
    uint32 boot;                        /* SET_PROTOCOL : 0 the report protocol (after a reset), 1 the boot one */
    uint8 setup[8], data[256];
    int len, pos, stall;
    uint8 q[QLEN][8];                   /* the reports of the interrupt endpoint */
    int qh, qn;
} dev_t_usb;

static struct {
    uint32 rs, pse, ase, iaad, itc, sts, intr, fri, dsseg, perbase, async, cfgflag;
    uint32 preset, enabled, conn, csc, pec;
    uint32 desc_be, phy_rst, hub_rst, nodma;
    uint32 ulpi, p_int, p_err, itcn;
    uint32 cnt[6];                      /* transactions, ACK, NAK, CRC, timeouts, memory errors */
    uint8 phy[64];
    uint32 pstat[NPORT];                /* the ports of the hub : wPortChange << 16 | wPortStatus */
} u;

static dev_t_usb dv[NDEV];
static uint8 kbd_mod, kbd_keys[6], kbd_leds;
static int mouse_dx, mouse_dy, mouse_btn, mouse_sent;

/* the mass storage, bulk only transport : a command block, the data, the status */
static struct {
    int stage;                          /* 0 : waits for a CBW ; 1 : data ; 2 : the CSW is due */
    int in, write;
    uint32 tag, left, at, residue;
    t_uint64 lba;                       /* of the next block */
    uint8 status, key, asc;
    uint8 data[SECTOR];
    int have;                           /* bytes of data : read, what is ready ; write, what is received */
} ms;

/* ---------------------------------------------------------------- the descriptors of the devices */

static const uint8 hub_devd[18] = { 18, 1, 0x00, 0x02, 9, 0, 1, 64, 0x51, 0x04, 0x25, 0x81, 0x00, 0x01, 0, 0, 0, 1 };
static const uint8 hub_cfg[25] = { 9, 2, 25, 0, 1, 1, 0, 0xE0, 0,   9, 4, 0, 0, 1, 9, 0, 0, 0,   7, 5, 0x81, 3, 1, 0, 12 };
static const uint8 hub_hubd[9] = { 9, 0x29, NPORT, 0x09, 0x00, 50, 100, 0x00, 0xFF };
static const uint8 kbd_devd[18] = { 18, 1, 0x10, 0x01, 0, 0, 0, 8, 0x09, 0x12, 0x01, 0x00, 0x00, 0x01, 0, 0, 0, 1 };
static const uint8 mouse_devd[18] = { 18, 1, 0x10, 0x01, 0, 0, 0, 8, 0x09, 0x12, 0x02, 0x00, 0x00, 0x01, 0, 0, 0, 1 };
static const uint8 disk_devd[18] = { 18, 1, 0x00, 0x02, 0, 0, 0, 64, 0x09, 0x12, 0x03, 0x00, 0x00, 0x01, 0, 0, 0, 1 };
static const uint8 disk_cfg[32] = { 9, 2, 32, 0, 1, 1, 0, 0x80, 50,   9, 4, 0, 0, 2, 8, 6, 0x50, 0,
                                    7, 5, 0x81, 2, 0, 2, 0,           7, 5, 0x02, 2, 0, 2, 0 };
static const uint8 kbd_rep[63] = {
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08,
    0x81, 0x02, 0x95, 0x01, 0x75, 0x08, 0x81, 0x01, 0x95, 0x05, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01, 0x29, 0x05, 0x91, 0x02,
    0x95, 0x01, 0x75, 0x03, 0x91, 0x01, 0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x05, 0x07, 0x19, 0x00, 0x29, 0x65,
    0x81, 0x00, 0xC0 };
static const uint8 mouse_rep[50] = {
    0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x09, 0x01, 0xA1, 0x00, 0x05, 0x09, 0x19, 0x01, 0x29, 0x03, 0x15, 0x00, 0x25, 0x01,
    0x95, 0x03, 0x75, 0x01, 0x81, 0x02, 0x95, 0x01, 0x75, 0x05, 0x81, 0x01, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x15, 0x81,
    0x25, 0x7F, 0x75, 0x08, 0x95, 0x02, 0x81, 0x06, 0xC0, 0xC0 };

/* configuration, interface (HID, boot, keyboard or mouse), HID, endpoint 1 IN */
static int hid_config (uint8 *d, int mouse)
{
    static const uint8 c[34] = { 9, 2, 34, 0, 1, 1, 0, 0xA0, 50,   9, 4, 0, 0, 1, 3, 1, 1, 0,
                                 9, 0x21, 0x11, 0x01, 0, 1, 0x22, 63, 0,   7, 5, 0x81, 3, 8, 0, 10 };

    memcpy (d, c, sizeof (c));
    if (mouse) {
        d[16] = 2;
        d[25] = sizeof (mouse_rep);
        d[31] = 4;
    }
    return sizeof (c);
}

static void dev_bus_reset (int i)
{
    dv[i].addr = dv[i].newaddr = dv[i].config = dv[i].boot = 0;
    dv[i].len = dv[i].pos = dv[i].stall = 0;
    if (i == D_DISK)
        ms.stage = 0;
}

static void port_update (int n)
{
    int d = n < 3 ? D_KBD + n : -1;
    uint32 *p = &u.pstat[n];
    uint32 con = d >= 0 && dv[d].present && (*p & 0x100);

    if (con != (*p & 1)) {
        /* low speed, or high speed for the disk */
        *p = (*p & ~0x607u) | con | (con ? (d == D_DISK ? 0x400 : 0x200) : 0) | 0x10000;
        if (d >= 0)
            dev_bus_reset (d);
    }
}

/* The request of a control transfer : fills data, -1 : STALL */
static int control (int i)
{
    dev_t_usb *d = &dv[i];
    uint8 type = d->setup[0], req = d->setup[1];
    uint32 val = d->setup[2] | (d->setup[3] << 8), idx = d->setup[4] | (d->setup[5] << 8);
    int n = 0;

    if (type == 0x80 && req == 6) {                                 /* GET_DESCRIPTOR of the device */
        if ((val >> 8) == 1) {
            memcpy (d->data, i == D_HUB ? hub_devd : i == D_KBD ? kbd_devd : i == D_DISK ? disk_devd : mouse_devd, 18);
            n = 18;
        }
        else if ((val >> 8) == 2) {
            if (i == D_HUB) {
                memcpy (d->data, hub_cfg, sizeof (hub_cfg));
                n = sizeof (hub_cfg);
            }
            else if (i == D_DISK) {
                memcpy (d->data, disk_cfg, sizeof (disk_cfg));
                n = sizeof (disk_cfg);
            }
            else
                n = hid_config (d->data, i == D_MOUSE);
        }
        else
            return -1;
    }
    else if (i == D_DISK && type == 0xA1 && req == 254) {           /* GET MAX LUN */
        d->data[0] = 0;
        n = 1;
    }
    else if (i == D_DISK && ((type == 0x21 && req == 255) || (type == 2 && req == 1)))  /* reset ; CLEAR_FEATURE (halt) */
        ms.stage = 0;
    else if (type == 0x81 && req == 6 && (i == D_KBD || i == D_MOUSE) && (val >> 8) == 0x22) {
        n = i == D_KBD ? sizeof (kbd_rep) : sizeof (mouse_rep);
        memcpy (d->data, i == D_KBD ? kbd_rep : mouse_rep, n);
    }
    else if (type == 0xA0 && req == 6 && i == D_HUB) {
        memcpy (d->data, hub_hubd, sizeof (hub_hubd));
        n = sizeof (hub_hubd);
    }
    else if ((type & 0x80) && req == 0) {                           /* GET_STATUS */
        uint32 s = 0;

        if (i == D_HUB && type == 0xA3) {
            if (idx < 1 || idx > NPORT)
                return -1;
            s = u.pstat[idx - 1];
        }
        else if (type == 0x80)
            s = i == D_HUB;                                         /* self powered */
        d->data[0] = (uint8) s;
        d->data[1] = (uint8) (s >> 8);
        d->data[2] = (uint8) (s >> 16);
        d->data[3] = (uint8) (s >> 24);
        n = (type == 0xA0 || type == 0xA3) ? 4 : 2;
    }
    else if (type == 0 && req == 5)                                 /* SET_ADDRESS : after the status */
        d->newaddr = val & 127;
    else if (type == 0 && req == 9)
        d->config = val & 0xFF;
    else if (type == 0x80 && req == 8) {
        d->data[0] = (uint8) d->config;
        n = 1;
    }
    else if (i == D_HUB && type == 0x23 && (req == 1 || req == 3)) {    /* CLEAR, SET_FEATURE of a port */
        uint32 *p;
        int port = (int) (idx & 0xFF);

        if (port < 1 || port > NPORT)
            return -1;
        p = &u.pstat[port - 1];
        if (req == 3 && val == 8)                                   /* PORT_POWER */
            *p |= 0x100;
        else if (req == 3 && val == 2) {                            /* PORT_SUSPEND : the device hears nothing */
            if (*p & 2)
                *p |= 4;
        }
        else if (req == 1 && val == 2) {                            /* resume : done at once, C_PORT_SUSPEND */
            if (*p & 4)
                *p = (*p & ~4u) | 0x40000;
        }
        else if (req == 3 && val == 4) {                            /* PORT_RESET : done at once */
            if (*p & 1) {
                *p &= ~4u;
                *p |= 0x100002;
                if (port <= 3)
                    dev_bus_reset (D_KBD + port - 1);
            }
        }
        else if (req == 1 && val == 1)                              /* PORT_ENABLE */
            *p &= ~2u;
        else if (req == 1 && val == 8)
            *p &= ~0x103u;
        else if (req == 1 && val >= 16 && val <= 20)                /* C_PORT_... */
            *p &= ~(1u << val);
        port_update (port - 1);
    }
    else if (i == D_HUB && (type == 0x23 || type == 0x20))          /* CLEAR_TT_BUFFER, features of the hub */
        n = 0;
    else if (i != D_HUB && type == 0x21 && req == 10)               /* SET_IDLE */
        n = 0;
    else if (i != D_HUB && type == 0x21 && req == 11)               /* SET_PROTOCOL */
        d->boot = !val;
    else if (i != D_HUB && type == 0xA1 && req == 3) {              /* GET_PROTOCOL */
        d->data[0] = (uint8) !d->boot;
        n = 1;
    }
    else if (i == D_KBD && type == 0x21 && req == 9)                /* SET_REPORT : the LEDs */
        n = 0;
    else if (i != D_HUB && type == 0xA1 && req == 1) {              /* GET_REPORT */
        memset (d->data, 0, 8);
        n = i == D_KBD ? 8 : 3;
        if (i == D_KBD && d->qn) {                                  /* keys of SET USB PRESS, not yet read : */
            memcpy (d->data, d->q[d->qh], 8);                       /* the states which the keyboard went through, */
            d->qh = (d->qh + 1) % QLEN;                             /* one by request */
            d->qn--;
        }
        else if (i == D_KBD) {
            d->data[0] = kbd_mod;
            memcpy (d->data + 2, kbd_keys, 6);
        }
        else
            d->data[0] = (uint8) mouse_btn;
    }
    else
        return -1;
    return n;
}

static void report_put (int i, const uint8 *r)
{
    dev_t_usb *d = &dv[i];

    if (d->qn < QLEN)
        memcpy (d->q[(d->qh + d->qn++) % QLEN], r, 8);
}

static void kbd_report (void)
{
    uint8 r[8] = { 0 };

    r[0] = kbd_mod;
    memcpy (r + 2, kbd_keys, 6);
    report_put (D_KBD, r);
}

static void kbd_usage (uint8 code, int up)
{
    int i, free_at = -1;

    if (code >= 0xE0 && code <= 0xE7) {
        uint8 bit = (uint8) (1 << (code - 0xE0));
        uint8 m = up ? (kbd_mod & ~bit) : (kbd_mod | bit);

        if (m == kbd_mod)
            return;
        kbd_mod = m;
    }
    else {
        for (i = 0; i < 6; i++) {
            if (kbd_keys[i] == code)
                break;
            if (!kbd_keys[i] && free_at < 0)
                free_at = i;
        }
        if (up) {
            if (i == 6)
                return;
            kbd_keys[i] = 0;
        }
        else {
            if (i < 6 || free_at < 0)                               /* held (the repeat is for the software) */
                return;
            kbd_keys[free_at] = code;
        }
    }
    kbd_report ();
}

void m63f09_usb_window_key (uint32 key, int up)
{
    static const uint8 code[] = {                       /* in the order of sim_video.h */
        0x3A, 0x3B, 0x3C, 0x3D, 0x3E, 0x3F, 0x40, 0x41, 0x42, 0x43, 0x44, 0x45,                     /* F1 .. F12 */
        0x27, 0x1E, 0x1F, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26,                                 /* 0 .. 9 */
        0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16,
        0x17, 0x18, 0x19, 0x1A, 0x1B, 0x1C, 0x1D,                                                   /* A .. Z */
        0x35, 0x2D, 0x2E, 0x2F, 0x30, 0x33, 0x34, 0x31, 0x64, 0x36, 0x37, 0x38,                     /* ` - = [ ] ; ' \ <> , . / */
        0x46, 0x47, 0x48,                                                   /* print, scroll lock, pause */
        0x29, 0x2A, 0x2B, 0x28, 0x2C,                                       /* escape, backspace, tab, enter, space */
        0x49, 0x4C, 0x4A, 0x4D, 0x4B, 0x4E,                                 /* insert, delete, home, end, page up, down */
        0x52, 0x51, 0x50, 0x4F,                                             /* up, down, left, right */
        0x39, 0x53,                                                         /* caps lock, num lock */
        0xE2, 0xE6, 0xE0, 0xE4, 0xE1, 0xE5, 0xE3, 0xE7, 0x65,               /* alt, control, shift, window, menu */
        0x57, 0x56, 0x59, 0x5A, 0x5B, 0x5C, 0x5D, 0x5E, 0x5F, 0x60, 0x61, 0x62, 0x63, 0x58, 0x55, 0x54 };  /* keypad */

    if (dv[D_KBD].present && dv[D_KBD].config && key < sizeof (code))
        kbd_usage (code[key], up);
}

/* A movement of the mouse of the window (dy downwards, as in USB ; buttons : 0 left, 1 right, 2 middle) */
void m63f09_usb_window_mouse (int dx, int dy, int buttons)
{
    if (!dv[D_MOUSE].present || !dv[D_MOUSE].config) {
        mouse_dx = mouse_dy = mouse_btn = mouse_sent = 0;
        return;
    }
    mouse_dx += dx;
    mouse_dy += dy;
    mouse_btn = buttons & 7;
}

static void put_be32 (uint8 *p, uint32 v)
{
    p[0] = (uint8) (v >> 24);
    p[1] = (uint8) (v >> 16);
    p[2] = (uint8) (v >> 8);
    p[3] = (uint8) v;
}

static t_uint64 disk_blocks (void)
{
    return (usb_unit[1].flags & UNIT_ATT) ? (t_uint64) sim_fsize_ex (usb_unit[1].fileref) / SECTOR : 0;
}

/* n bytes of a command block, the high one first */
static t_uint64 get_be (const uint8 *p, int n)
{
    t_uint64 v = 0;
    int i;

    for (i = 0; i < n; i++)
        v = (v << 8) | p[i];
    return v;
}

/* the next block of a READ (10) or (16) */
static int disk_sector (void)
{
    sim_fseeko (usb_unit[1].fileref, (t_offset) ms.lba * SECTOR, SEEK_SET);
    ms.at = 0;
    ms.have = SECTOR;
    ms.lba++;
    return sim_fread (ms.data, 1, SECTOR, usb_unit[1].fileref) == SECTOR;
}

/* the SCSI command of a CBW : what the data phase will carry */
static void disk_command (const uint8 *c, uint32 length)
{
    int wide = (c[0] == 0x88) || (c[0] == 0x8A);            /* (16) : 64 bits of address, 32 of length */
    t_uint64 lba = wide ? get_be (c + 2, 8) : get_be (c + 2, 4);
    t_uint64 n = wide ? get_be (c + 10, 4) : get_be (c + 7, 2);
    t_uint64 blocks = disk_blocks ();
    uint32 size = 0;

    ms.status = 0;
    ms.write = 0;
    ms.at = ms.have = 0;
    memset (ms.data, 0, sizeof (ms.data));
    if (c[0] == 0x12) {                                     /* INQUIRY */
        ms.data[1] = 0x80;
        ms.data[3] = 2;
        ms.data[4] = 31;
        memcpy (ms.data + 8, "SIMH    63F09 USB DISK  1.0 ", 28);
        size = 36;
        ms.have = (int) size;
    }
    else if (c[0] == 0x03) {                                /* REQUEST SENSE */
        ms.data[0] = 0x70;
        ms.data[2] = ms.key;
        ms.data[7] = 10;
        ms.data[12] = ms.asc;
        ms.key = ms.asc = 0;
        size = 18;
        ms.have = (int) size;
    }
    else if (!blocks) {
        ms.status = 1;
        ms.key = 2;
        ms.asc = 0x3A;
    }
    else if (c[0] == 0x25) {                                /* READ CAPACITY (10) */
        put_be32 (ms.data, (blocks - 1 > 0xFFFFFFFF) ? 0xFFFFFFFF : (uint32) (blocks - 1));
        put_be32 (ms.data + 4, SECTOR);
        size = 8;
        ms.have = (int) size;
    }
    else if (c[0] == 0x9E && (c[1] & 0x1F) == 0x10) {       /* READ CAPACITY (16) */
        put_be32 (ms.data, (uint32) ((blocks - 1) >> 32));
        put_be32 (ms.data + 4, (uint32) (blocks - 1));
        put_be32 (ms.data + 8, SECTOR);
        size = 32;
        ms.have = (int) size;
    }
    else if (c[0] == 0x28 || c[0] == 0x2A || wide) {        /* READ, WRITE (10), (16) */
        if (lba > blocks || n > blocks - lba || n > 0x7FFFFFFF / SECTOR) {
            ms.status = 1;
            ms.key = 5;
            ms.asc = 0x21;
        }
        else {
            ms.lba = lba;
            ms.write = c[0] == 0x2A || c[0] == 0x8A;
            size = (uint32) n * SECTOR;
        }
    }
    else if (c[0] != 0x00) {                                /* TEST UNIT READY is done */
        ms.status = 1;
        ms.key = 5;
        ms.asc = 0x20;
    }
    ms.left = size < length ? size : length;
    ms.residue = length - ms.left;
    ms.stage = length ? 1 : 2;
    if (!ms.left)
        ms.stage = 2;                                       /* nothing to move : the status says it */
}

/* a bulk transaction of the disk */
static int disk_bulk (int ep, int pid, uint8 *buf, int len)
{
    int n;

    if (ep == 2 && pid == PID_OUT) {
        if (ms.stage == 0) {
            if (len != 31 || memcmp (buf, "USBC", 4))
                return SIE_STALL;
            ms.tag = buf[4] | (buf[5] << 8) | (buf[6] << 16) | ((uint32) buf[7] << 24);
            ms.in = (buf[12] & 0x80) != 0;
            disk_command (buf + 15, buf[8] | (buf[9] << 8) | (buf[10] << 16) | ((uint32) buf[11] << 24));
            return len;
        }
        if (ms.stage != 1 || ms.in || !ms.write)
            return SIE_STALL;
        for (n = 0; n < len && ms.left; n++, ms.left--) {
            ms.data[ms.have++] = buf[n];
            if (ms.have == SECTOR) {
                sim_fseeko (usb_unit[1].fileref, (t_offset) ms.lba++ * SECTOR, SEEK_SET);
                if (sim_fwrite (ms.data, 1, SECTOR, usb_unit[1].fileref) != SECTOR)
                    ms.status = 1;
                ms.have = 0;
            }
        }
        if (!ms.left)
            ms.stage = 2;
        return len;
    }
    if (ep == 1 && pid == PID_IN) {
        if (ms.stage == 1 && ms.in) {
            if (!ms.write && ms.at >= (uint32) ms.have && !disk_sector ()) {
                ms.status = 1;
                ms.residue += ms.left;
                ms.stage = 2;
                return 0;
            }
            n = ms.have - (int) ms.at;
            if (n > len)
                n = len;
            if ((uint32) n > ms.left)
                n = (int) ms.left;
            memcpy (buf, ms.data + ms.at, n);
            ms.at += n;
            ms.left -= n;
            if (!ms.left)
                ms.stage = 2;
            return n;
        }
        if (ms.stage == 2) {
            if (len < 13)
                return SIE_ERR;
            memcpy (buf, "USBS", 4);
            for (n = 0; n < 4; n++) {
                buf[4 + n] = (uint8) (ms.tag >> (8 * n));
                buf[8 + n] = (uint8) (ms.residue >> (8 * n));
            }
            buf[12] = ms.status;
            ms.stage = 0;
            return 13;
        }
        return SIE_NAK;
    }
    return SIE_STALL;
}

/* One transaction : the bytes moved, or SIE_NAK, SIE_STALL, SIE_ERR */
static int xact (int i, int ep, int pid, uint8 *buf, int len)
{
    dev_t_usb *d = &dv[i];
    int mps = i == D_HUB || i == D_DISK ? 64 : 8, n;

    if (ep == 0) {
        if (pid == PID_SETUP) {
            if (len != 8)
                return SIE_ERR;
            memcpy (d->setup, buf, 8);
            d->pos = 0;
            n = control (i);
            d->stall = n < 0;
            d->len = n < 0 ? 0 : n;
            n = d->setup[6] | (d->setup[7] << 8);
            if ((d->setup[0] & 0x80) && d->len > n)
                d->len = n;
            return 8;
        }
        if (d->stall)
            return SIE_STALL;
        if (pid == PID_IN) {
            if (d->setup[0] & 0x80) {
                n = d->len - d->pos;
                if (n > mps)
                    n = mps;
                if (n > len)
                    n = len;
                memcpy (buf, d->data + d->pos, n);
                d->pos += n;
                return n;
            }
            if (d->newaddr) {                           /* the status of SET_ADDRESS */
                d->addr = d->newaddr;
                d->newaddr = 0;
            }
            return 0;
        }
        return len;                                     /* OUT : data or status */
    }
    if (i == D_DISK)
        return d->config ? disk_bulk (ep, pid, buf, len) : SIE_STALL;
    if (ep != 1 || pid != PID_IN || !d->config)
        return SIE_STALL;
    if (i == D_HUB) {
        uint8 map = 0;

        for (n = 0; n < NPORT; n++)
            if (u.pstat[n] >> 16)
                map |= (uint8) (2 << n);
        if (!map || len < 1)
            return SIE_NAK;
        buf[0] = map;
        return 1;
    }
    if (i == D_MOUSE && !d->qn && (mouse_dx || mouse_dy || mouse_btn != mouse_sent)) {
        uint8 r[8] = { 0 };
        int x = mouse_dx > 127 ? 127 : mouse_dx < -127 ? -127 : mouse_dx;
        int y = mouse_dy > 127 ? 127 : mouse_dy < -127 ? -127 : mouse_dy;

        r[0] = (uint8) mouse_btn;
        r[1] = (uint8) x;
        r[2] = (uint8) y;
        mouse_dx -= x;
        mouse_dy -= y;
        mouse_sent = mouse_btn;
        report_put (D_MOUSE, r);
    }
    if (!d->qn)
        return SIE_NAK;
    n = i == D_KBD ? 8 : 3;
    if (n > len)
        return SIE_ERR;
    memcpy (buf, d->q[d->qh], n);
    d->qh = (d->qh + 1) % QLEN;
    d->qn--;
    return n;
}

/* The device that hears the address addr ; a slow one only through the split of its hub and port */
static int usb_find (uint32 addr, int high, uint32 hubaddr, uint32 port)
{
    if (!u.enabled)
        return -1;
    if (high) {
        if (dv[D_HUB].addr == addr)
            return D_HUB;
        return dv[D_HUB].config && (u.pstat[2] & 6) == 2 && dv[D_DISK].addr == addr ? D_DISK : -1;
    }
    if (port >= 1 && port <= 2 && hubaddr == dv[D_HUB].addr && dv[D_HUB].config && (u.pstat[port - 1] & 6) == 2 &&
        dv[D_KBD + port - 1].addr == addr)
        return D_KBD + (int) port - 1;
    return -1;
}

/* ---------------------------------------------------------------- the schedule */

static uint32 rd32 (uint32 a)
{
    uint8 b[4];
    t_uint64 pa = ((t_uint64) u.dsseg << 32) | a;

    m63f09_comp_dma_rd (M63F09_IOM_USB, pa, b, 4);
    if (u.desc_be)
        return ((uint32) b[0] << 24) | (b[1] << 16) | (b[2] << 8) | b[3];
    return ((uint32) b[3] << 24) | (b[2] << 16) | (b[1] << 8) | b[0];
}

static void wr32 (uint32 a, uint32 v)
{
    uint8 b[4];
    int i;

    for (i = 0; i < 4; i++)
        b[i] = (uint8) (v >> (u.desc_be ? 24 - 8 * i : 8 * i));
    m63f09_comp_dma_wr (M63F09_IOM_USB, ((t_uint64) u.dsseg << 32) | a, b, 4);
}

/* The queue head at qa (words of q), at most max transactions */
static void run_qh (uint32 qa, uint32 *q, int max)
{
    uint32 chars = q[1], caps = q[2], tk, mps, pid;
    int eps = (chars >> 12) & 3, dtc = (chars >> 14) & 1, i, d, n = 0, moved = 0;

    tk = q[6];
    if (tk & 0x40)                                      /* halted */
        return;
    if (!(tk & 0x80)) {                                 /* advance the queue */
        uint32 next = q[4], t[13];

        if (((tk >> 16) & 0x7FFF) && !(q[5] & 1))
            next = q[5];
        if (next & 1)
            return;
        next &= ~31u;
        for (i = 0; i < 13; i++)
            t[i] = rd32 (next + 4 * i);
        if (!(t[2] & 0x80))
            return;
        q[3] = next;
        q[4] = t[0];
        q[5] = t[1];
        if (!dtc)
            t[2] = (t[2] & 0x7FFFFFFF) | (tk & 0x80000000u);    /* the toggle stays in the queue head */
        q[6] = tk = t[2];
        for (i = 0; i < 5; i++) {
            q[7 + i] = t[3 + i];
            q[12 + i] = t[8 + i];
        }
    }
    mps = (chars >> 16) & 0x7FF;
    if (mps > 1024)
        mps = 1024;
    pid = (tk >> 8) & 3;
    d = usb_find (chars & 127, eps == 2, (caps >> 16) & 127, (caps >> 23) & 127);
    while ((tk & 0x80) && n++ < max) {
        uint32 total = (tk >> 16) & 0x7FFF, page = (tk >> 12) & 7, off = q[7] & 0xFFF;
        uint32 len = total < mps ? total : mps, k;
        uint8 buf[1024];
        int r;

        if (page > 4)
            page = 4;
        for (k = 0; pid != PID_IN && k < len; k++) {
            uint32 o = off + k, p = page + (o >> 12);

            if (p > 4)
                break;
            m63f09_comp_dma_rd (M63F09_IOM_USB, ((t_uint64) (q[12 + p] & 15) << 32) | (q[7 + p] & ~0xFFFu) | (o & 0xFFF), buf + k, 1);
        }
        u.cnt[0]++;
        r = d < 0 ? SIE_ERR : xact (d, (chars >> 8) & 15, (int) pid, buf, (int) (pid == PID_IN ? mps : len));
        if (r == SIE_NAK) {
            u.cnt[2]++;
            break;
        }
        moved = 1;
        if (r == SIE_STALL) {
            tk = (tk & ~0x80u) | 0x40;
            u.p_err = 1;
            break;
        }
        if (r == SIE_ERR) {
            uint32 cerr = (tk >> 10) & 3;

            u.cnt[4]++;
            tk |= 0x08;
            if (cerr == 1)
                tk = (tk & ~0x80u) | 0x40;
            if (cerr)
                tk = (tk & ~0xC00u) | ((cerr - 1) << 10);
            if (!(tk & 0x80))
                u.p_err = 1;
            break;
        }
        u.cnt[1]++;
        if (pid == PID_IN) {
            if ((uint32) r > total) {                   /* babble */
                tk = (tk & ~0x80u) | 0x50;
                u.p_err = 1;
                break;
            }
            for (k = 0; k < (uint32) r; k++) {
                uint32 o = off + k, p = page + (o >> 12);

                if (p > 4)
                    break;
                m63f09_comp_dma_wr (M63F09_IOM_USB, ((t_uint64) (q[12 + p] & 15) << 32) | (q[7 + p] & ~0xFFFu) | (o & 0xFFF), buf + k, 1);
            }
        }
        total -= (uint32) r;
        off += (uint32) r;
        page += off >> 12;
        q[7] = (q[7] & ~0xFFFu) | (off & 0xFFF);
        tk = (tk & 0x80008FFFu) | (total << 16) | ((page & 7) << 12);
        tk ^= 0x80000000u;
        if (!total || (pid == PID_IN && (uint32) r < mps)) {
            tk &= ~0x80u;
            if ((tk & 0x8000) || total)                 /* IOC, or a short packet */
                u.p_int = 1;
        }
    }
    if (!(tk & 0x80) && (tk & 0x40) && (tk & 0x8000))
        u.p_int = 1;
    q[6] = tk;
    if (!moved)
        return;
    for (i = 3; i < 17; i++)
        wr32 (qa + 4 * i, q[i]);
    if (!(tk & 0x80))
        wr32 (q[3] + 8, tk);
}

static void load_qh (uint32 qa, uint32 *q)
{
    int i;

    for (i = 0; i < 17; i++)
        q[i] = rd32 (qa + 4 * i);
}

/* An iTD or a siTD of this micro-frame : no device has an isochronous endpoint */
static void run_iso (uint32 a, int sitd, int uf)
{
    uint32 w = a + (sitd ? 12 : 4 + 4 * uf), s = rd32 (w);

    if (!(s & (sitd ? 0x80u : 0x80000000u)))
        return;
    u.cnt[4]++;
    if (sitd) {
        wr32 (w, (s & ~0x80u) | 0x08);
        if (s & 0x80000000u)
            u.p_int = 1;
    }
    else {
        wr32 (w, (s & ~0x80000000u) | 0x10000000);
        if (s & 0x8000)
            u.p_int = 1;
    }
    u.p_err = 1;
}

static void run_periodic (void)
{
    uint32 link = rd32 (u.perbase + 4 * ((u.fri >> 3) & 1023)), q[17];
    int uf = u.fri & 7, n;

    for (n = 0; n < 64 && !(link & 1); n++) {
        uint32 a = link & ~31u, type = (link >> 1) & 3;

        if (type == 1) {                                /* a queue head */
            load_qh (a, q);
            if (q[2] & (1u << uf))
                run_qh (a, q, 1);
            link = q[0];
        }
        else {
            if (type != 3)
                run_iso (a, type == 2, uf);
            link = rd32 (a);
        }
    }
}

static void run_async (void)
{
    uint32 first = u.async, a = first, q[17];
    int n;

    for (n = 0; n < 64; n++) {
        load_qh (a, q);
        run_qh (a, q, 13);                              /* 13 packets of 512 bytes in a micro-frame */
        if (q[0] & 1)
            break;
        a = q[0] & ~31u;
        if (a == first)
            break;
    }
}

static void usb_irq (void)
{
    m63f09_comp_irq (8, (u.sts & u.intr) != 0);
}

static void usb_sched (void)
{
    if (!sim_is_active (&usb_unit[0]) && (u.rs || u.iaad))
        sim_activate (&usb_unit[0], (int32) (125.0e-6 * (double) m63f09_cpu_hz) + 1);
}

static t_stat usb_svc (UNIT *uptr)
{
    if (u.rs) {
        u.fri = (u.fri + 1) & 0x3FFF;
        if (u.enabled && !u.nodma) {
            if (u.pse)
                run_periodic ();
            if (u.ase)
                run_async ();
        }
        if (++u.itcn >= u.itc) {
            u.itcn = 0;
            u.sts |= u.p_int | (u.p_err << 1);
            u.p_int = u.p_err = 0;
        }
    }
    if (u.iaad) {                                       /* the doorbell, after a pass of the list */
        u.iaad = 0;
        if (u.rs && u.ase && u.enabled && !u.nodma)
            u.sts |= 0x20;
    }
    usb_irq ();
    usb_sched ();
    return SCPE_OK;
}

/* ---------------------------------------------------------------- the root port */

static void bus_reset_all (void)
{
    int i;

    for (i = 0; i < NDEV; i++)
        dev_bus_reset (i);
    memset (u.pstat, 0, sizeof (u.pstat));
}

static void port_connect (void)
{
    uint32 c = !u.phy_rst && !u.hub_rst && dv[D_HUB].present;

    if (c != u.conn) {
        u.conn = c;
        u.csc = 1;
        u.sts |= 4;
        if (!c) {
            if (u.enabled) {
                u.enabled = 0;
                u.pec = 1;
            }
            bus_reset_all ();
        }
        usb_irq ();
    }
}

/* ---------------------------------------------------------------- the registers, slot 8 */

static void usb_hcreset (void)
{
    u.rs = u.pse = u.ase = u.iaad = u.sts = u.intr = u.fri = u.dsseg = u.perbase = u.async = u.cfgflag = 0;
    u.preset = u.enabled = u.csc = u.pec = u.p_int = u.p_err = u.itcn = u.conn = 0;
    u.itc = 8;
    memset (u.cnt, 0, sizeof (u.cnt));
    bus_reset_all ();
    sim_cancel (&usb_unit[0]);
    port_connect ();                                    /* seen again, with a change */
    usb_irq ();
}

static uint32 bswap (uint32 v)
{
    return (v >> 24) | ((v >> 8) & 0xFF00) | ((v << 8) & 0xFF0000) | (v << 24);
}

static uint32 reg_rd (int r)
{
    uint32 ass = u.ase && u.rs && u.enabled && !u.nodma;

    switch (r) {
    case 0: return 0x01000010;                          /* HCIVERSION 1.00, CAPLENGTH 16 */
    case 1: return 1;                                   /* one port, no companion */
    case 2: return 1;                                   /* 64-bit addressing */
    case 3: return ID_63F60;
    case 4: return (u.itc << 16) | (u.iaad << 6) | (u.ase << 5) | (u.pse << 4) | u.rs;
    case 5: return u.sts | ((!u.rs && !ass) << 12) | (ass << 13) | ((u.pse && u.rs) << 14) | (ass << 15);
    case 6: return u.intr;
    case 7: return u.fri;
    case 8: return u.dsseg;
    case 9: return u.perbase;
    case 10: return u.async;
    case 20: return u.cfgflag;
    case 21: {
        uint32 line = !u.conn || u.preset || u.enabled ? 0 : 1;    /* J of a full speed device before the reset */

        return u.conn | (u.csc << 1) | (u.enabled << 2) | (u.pec << 3) | (u.preset << 8) | (line << 11) | 0x1000;
    }
    case 24: return u.desc_be | (u.phy_rst << 1) | (u.hub_rst << 2) | (u.nodma << 8);
    case 25: return u.ulpi;
    case 26: case 27: case 28: case 29: case 30: case 31: return u.cnt[r - 26];
    default: return 0;
    }
}

static void reg_wr (int r, uint32 v)
{
    switch (r) {
    case 4:
        if (v & 2) {
            usb_hcreset ();
            return;
        }
        u.rs = v & 1;
        u.pse = (v >> 4) & 1;
        u.ase = (v >> 5) & 1;
        u.iaad |= (v >> 6) & 1;
        u.itc = (v >> 16) & 0xFF;
        usb_sched ();
        break;
    case 5: u.sts &= ~(v & 0x3F); break;
    case 6: u.intr = v & 0x3F; break;
    case 7: u.fri = v & 0x3FFF; break;
    case 8: u.dsseg = v & 15; break;
    case 9: u.perbase = v & ~0xFFFu; break;
    case 10: u.async = v & ~31u; break;
    case 20: u.cfgflag = v & 1; break;
    case 21:
        if (v & 2)
            u.csc = 0;
        if (v & 8)
            u.pec = 0;
        if (v & 0x100) {                                /* reset of the port */
            u.preset = 1;
            u.enabled = 0;
            bus_reset_all ();
        }
        else if (u.preset) {
            u.preset = 0;
            u.enabled = u.conn;                         /* the chirp : high speed */
        }
        break;
    case 24:
        u.desc_be = v & 1;
        u.phy_rst = (v >> 1) & 1;
        u.hub_rst = (v >> 2) & 1;
        u.nodma = (v >> 8) & 1;
        port_connect ();
        break;
    case 25:
        if (v & 0x80000000u) {                          /* a register of the PHY */
            uint32 a = (v >> 16) & 63;

            if ((v & 0x40000000u) && a >= 4)
                u.phy[a] = (uint8) v;
            u.ulpi = (v & 0x403F00FFu) | ((uint32) u.phy[a] << 8);
        }
        break;
    case 26: memset (u.cnt, 0, sizeof (u.cnt)); break;
    default: break;
    }
    usb_irq ();
}

static uint32 usb_rd (int reg, int hi)
{
    return reg_rd (((reg << 1) | hi) & 31);
}

static void usb_wr (int reg, int hi, uint32 v)
{
    reg_wr (((reg << 1) | hi) & 31, v);
}

static void usb_hw_reset (void)
{
    static const uint8 id[4] = { 0x24, 0x04, 0x07, 0x00 };              /* USB3320 */

    memset (u.phy, 0, sizeof (u.phy));
    memcpy (u.phy, id, 4);
    u.ulpi = 0;
    u.desc_be = u.phy_rst = u.hub_rst = 1;
    u.nodma = 0;
    kbd_mod = 0;
    memset (kbd_keys, 0, sizeof (kbd_keys));
    mouse_dx = mouse_dy = mouse_btn = mouse_sent = 0;
    usb_hcreset ();
}

static const m63f09_comp_slot_t usb_slot = { usb_rd, usb_wr, usb_hw_reset, 1 };

/* SCP ----------------------------------------------------------------------------------------------------------- */

static t_stat usb_reset (DEVICE *dptr)
{
    static int first = 1;

    if (first) {
        dv[D_HUB].present = dv[D_KBD].present = dv[D_MOUSE].present = 1;
        first = 0;
    }
    m63f09_comp_slot (8, &usb_slot);
    dv[D_KBD].qn = dv[D_MOUSE].qn = 0;              /* not at a reset of the companion : SET USB PRESS before GO */
    usb_hw_reset ();
    return SCPE_OK;
}

static t_stat usb_set_plug (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    int d = val >> 1, on = val & 1;

    dv[d].present = on;
    dv[d].qn = 0;
    dev_bus_reset (d);
    if (d == D_HUB)
        port_connect ();
    else
        port_update (d - D_KBD);
    return SCPE_OK;
}

/* SET USB PRESS=hh : a key (HID usage, hexadecimal) pressed and released, without a window */
static t_stat usb_set_key (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    t_stat r;
    uint32 code;

    if (!cptr)
        return SCPE_ARG;
    code = (uint32) get_uint (cptr, 16, 0xE7, &r);
    if (r != SCPE_OK || !code)
        return SCPE_ARG;
    kbd_usage ((uint8) code, 0);
    kbd_usage ((uint8) code, 1);
    return SCPE_OK;
}

static t_stat usb_show_bus (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    fprintf (st, "hub %s, keyboard %s, mouse %s, disk %s", dv[D_HUB].present ? "on" : "off",
             dv[D_KBD].present ? "on" : "off", dv[D_MOUSE].present ? "on" : "off", dv[D_DISK].present ? "on" : "off");
    return SCPE_OK;
}

static t_stat usb_attach (UNIT *uptr, CONST char *cptr)
{
    t_stat r;

    if (uptr != &usb_unit[1])
        return SCPE_NOATT;
    r = attach_unit (uptr, cptr);
    if (r == SCPE_OK) {                                     /* plugged in the port 3 */
        dv[D_DISK].present = 1;
        dev_bus_reset (D_DISK);
        port_update (2);
    }
    return r;
}

static t_stat usb_detach (UNIT *uptr)
{
    if (uptr == &usb_unit[1]) {
        dv[D_DISK].present = 0;
        port_update (2);
    }
    return detach_unit (uptr);
}

static UNIT usb_unit[2] = {
    { UDATA (&usb_svc, 0, 0) },
    { UDATA (NULL, UNIT_ATTABLE | UNIT_FIX, 0) },
};

static REG usb_reg[] = {
    { NULL }
};

static MTAB usb_mod[] = {
    { MTAB_XTD | MTAB_VDV, D_HUB * 2 + 1, NULL, "HUB", &usb_set_plug, NULL, NULL, "The hub of the board (default)" },
    { MTAB_XTD | MTAB_VDV, D_HUB * 2, NULL, "NOHUB", &usb_set_plug, NULL, NULL, "Nothing on the root port" },
    { MTAB_XTD | MTAB_VDV, D_KBD * 2 + 1, NULL, "KEYBOARD", &usb_set_plug, NULL, NULL, "A keyboard on the port 1 (default)" },
    { MTAB_XTD | MTAB_VDV, D_KBD * 2, NULL, "NOKEYBOARD", &usb_set_plug, NULL, NULL, "No keyboard" },
    { MTAB_XTD | MTAB_VDV, D_MOUSE * 2 + 1, NULL, "MOUSE", &usb_set_plug, NULL, NULL, "A mouse on the port 2 (default)" },
    { MTAB_XTD | MTAB_VDV, D_MOUSE * 2, NULL, "NOMOUSE", &usb_set_plug, NULL, NULL, "No mouse" },
    { MTAB_XTD | MTAB_VDV | MTAB_VALR | MTAB_NMO, 0, "PRESS", "PRESS", &usb_set_key, NULL, NULL, "Press and release a key" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 0, "BUS", NULL, NULL, &usb_show_bus, NULL, "What is plugged" },
    { 0 }
};

static const char *usb_description (DEVICE *dptr)
{
    return "USB 2.0 host 63F60 of the companion";
}

DEVICE usb_dev = {
    "USB", usb_unit, usb_reg, usb_mod,
    2, 16, 32, 1, 16, 8,
    NULL, NULL, &usb_reset, NULL, &usb_attach, &usb_detach,
    NULL, DEV_DEBUG, 0, NULL, NULL, NULL, NULL, NULL, NULL, &usb_description
};
