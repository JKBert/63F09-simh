/* The debug master 63F99 of the companion, driven by the ACIA1 like the commands `cp` of the monitor will
   (SPEC_MONITEUR.md, section 10).  The requests are in req.h, written by run_comp_dbg.py ; each response is printed in
   hexadecimal on ACIA0, "-" when nothing comes.
   Copyright (C) 2026 Dr. BERTRAND Joël, Claude */

#define REG(a)      (*(volatile unsigned char *) (a))
#define ACIA(n, o)  REG(0xFFFEE000UL + 4 * (n) + (o))
#define LINK_CTRL   REG(0xFFFE1021UL)

#include "req.h"

static void put(int line, unsigned char c)
{
    while ((ACIA(line, 0) & 2) == 0)
    {
    }

    ACIA(line, 1) = c;
}

static int get(void)
{
    unsigned long n;

    for (n = 0; n < 200000UL; n++)
    {
        if (ACIA(1, 0) & 1)
        {
            return ACIA(1, 1);
        }
    }

    return -1;
}

static void hex(unsigned char c)
{
    put(0, "0123456789abcdef"[c >> 4]);
    put(0, "0123456789abcdef"[c & 15]);
}

int main(void)
{
    const unsigned char *p = req;
    int                 r, c, i, len;

    ACIA(0, 0) = 0x03;
    ACIA(0, 2) = 0;
    ACIA(0, 3) = 12;
    ACIA(0, 0) = 0x15;

    for (r = 0; r < NREQ; r++)
    {
        /* LINK_CTRL and divisor of the ACIA1 for this request */
        LINK_CTRL = *p++;
        ACIA(1, 0) = 0x03;
        ACIA(1, 2) = 0;
        ACIA(1, 3) = *p++;
        ACIA(1, 0) = 0x15;
        len = (p[0] << 8) | p[1];
        p += 2;

        for (i = 0; i < len; i++)
        {
            put(1, *p++);
        }

        put(0, 'R');
        len = 6;

        for (i = 0; i < len; i++)
        {
            c = get();

            if (c < 0)
            {
                put(0, '-');
                break;
            }

            hex((unsigned char) c);

            if (i == 2)
            {
                len += c << 8;
            }

            if (i == 3)
            {
                len += c;
            }
        }

        put(0, '\n');
    }

    return 0;
}
