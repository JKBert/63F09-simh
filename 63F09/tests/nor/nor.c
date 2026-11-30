/* The NOR flash on the byte side, driven like the monitor will (monitor_20261129/SPEC_MONITEUR.md) : CFI query,
   autoselect, sector erase, byte program with DQ7 / DQ6 polling, verify.  Run with
     --ext 0xF00000000:0x1000000 --nor 0xF80000000:0x1000000[,file=PATH]
   Copyright (C) 2026 Joel Bertrand <joel.bertrand@systella.fr> and Claude (Anthropic). */

#define ACIA_STATUS  (*(volatile unsigned char *) 0xFFFEE000UL)
#define ACIA_CONTROL (*(volatile unsigned char *) 0xFFFEE000UL)
#define ACIA_DATA    (*(volatile unsigned char *) 0xFFFEE001UL)
#define ACIA_DIV_HI  (*(volatile unsigned char *) 0xFFFEE002UL)
#define ACIA_DIV_LO  (*(volatile unsigned char *) 0xFFFEE003UL)
#define AMC(o)       (*(volatile unsigned char *) (0xFFFE1000UL + (o)))

static volatile unsigned char *const nor = (volatile unsigned char *) 0x80000000UL;
static int fails;

static void putc_(char c)
{
    while ((ACIA_STATUS & 2) == 0)
    {
    }

    ACIA_DATA = (unsigned char) c;
}

static void puts_(const char *s)
{
    while (*s != '\0')
    {
        putc_(*s++);
    }
}

static void puthex(unsigned long v)
{
    int i;

    for (i = 28; i >= 0; i -= 4)
    {
        putc_("0123456789ABCDEF"[(v >> i) & 15]);
    }
}

static void check(const char *name, int ok, unsigned long a, unsigned long b)
{
    puts_(name);
    puts_(ok ? " OK " : " FAIL ");
    puthex(a);
    putc_(' ');
    puthex(b);
    putc_('\n');

    if (!ok)
    {
        fails++;
    }
}

static void unlock(void)
{
    nor[0xAAA] = 0xAA;
    nor[0x555] = 0x55;
}

/* DQ6 toggles while an operation runs : the number of reads until it stops (0 : the operation never started) */
static unsigned long wait_done(unsigned long a)
{
    unsigned long n;
    unsigned char x;
    unsigned char y;

    n = 0;
    x = nor[a];

    for (;;)
    {
        y = nor[a];

        if (((x ^ y) & 0x40) == 0)
        {
            return n;
        }

        x = y;
        n++;

        if (n > 1000000UL)
        {
            return 0xFFFFFFFFUL;
        }
    }
}

static unsigned long erase_sector(unsigned long a)
{
    unlock();
    nor[0xAAA] = 0x80;
    unlock();
    nor[a] = 0x30;
    return wait_done(a);
}

static unsigned long program(unsigned long a, unsigned char v)
{
    unlock();
    nor[0xAAA] = 0xA0;
    nor[a] = v;
    return wait_done(a);
}

int main(void)
{
    unsigned long i;
    unsigned long bad;
    unsigned long w;
    unsigned long polls;
    unsigned long size;
    unsigned long nsect;

    ACIA_CONTROL = 3;
    ACIA_DIV_HI = 0;
    ACIA_DIV_LO = 0;
    ACIA_CONTROL = 0x15;

    /* window 0 : $F-8000-0000, 16 MiB, byte side, ATT 3 */
    AMC(0) = 0xF8;
    AMC(1) = 0x00;
    AMC(2) = 0x00;
    AMC(3) = 0xFF;
    AMC(4) = 0x00;
    AMC(5) = 0x00;
    AMC(6) = 0x83;

    /* CFI */
    nor[0xAA] = 0x98;
    size = 1UL << nor[0x4E];
    nsect = (nor[0x5A] | ((unsigned long) nor[0x5C] << 8)) + 1;
    check("1 CFI QRY", nor[0x20] == 'Q' && nor[0x22] == 'R' && nor[0x24] == 'Y' && nor[0x26] == 2, size, nsect);
    nor[0] = 0xF0;
    check("2 back to read (erased)", nor[0] == 0xFF && nor[0x20] == 0xFF, nor[0], nor[0x20]);

    /* autoselect */
    unlock();
    nor[0xAAA] = 0x90;
    w = ((unsigned long) nor[0] << 8) | nor[2];
    nor[0] = 0xF0;
    check("3 autoselect", w == 0x017E, w, 0);

    /* program 256 bytes, verify */
    for (bad = 0, polls = 0, i = 0; i < 256; i++)
    {
        w = program(0x20000 + i, (unsigned char) (i * 13 + 7));

        if (w == 0 || w == 0xFFFFFFFFUL)
        {
            bad++;
        }

        polls += w;
    }

    check("4 program 256 bytes (each one busy)", bad == 0, bad, polls);

    for (bad = 0, i = 0; i < 256; i++)
    {
        if (nor[0x20000 + i] != (unsigned char) (i * 13 + 7))
        {
            bad++;
        }
    }

    check("5 verify", bad == 0, bad, 0);

    /* a program only clears bits */
    program(0x20000, 0xF0);
    check("6 program clears bits only", nor[0x20000] == (unsigned char) (7 & 0xF0), nor[0x20000], 0);

    /* erase the sector, it reads FF ; the next sector is untouched */
    program(0x40000, 0x12);
    polls = erase_sector(0x20000);

    for (bad = 0, i = 0; i < 0x20000; i += 97)
    {
        if (nor[0x20000 + i] != 0xFF)
        {
            bad++;
        }
    }

    check("7 sector erase", bad == 0 && polls != 0 && polls != 0xFFFFFFFFUL && nor[0x40000] == 0x12, bad, polls);
    erase_sector(0x40000);
    check("8 second sector erased", nor[0x40000] == 0xFF, nor[0x40000], 0);

    /* leave a signature for a second run with the same backing file */
    program(0x60000, 0x63);
    program(0x60001, 0xF0);
    check("9 signature", nor[0x60000] == 0x63 && nor[0x60001] == 0xF0, nor[0x60000], nor[0x60001]);
    puts_(fails == 0 ? "ALL OK\n" : "FAILURES\n");
    puts_("END\n");

    for (;;)
    {
    }
}
