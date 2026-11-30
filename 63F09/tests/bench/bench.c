/* bench.c : speed of the simulator on compiled code (sieve, CRC-32, insertion sort), see the chapter on the simulator
   Copyright (C) 2026 Dr. BERTRAND Joel, Claude */

#define N 8000

static unsigned char crible[N];
static unsigned long table[256];
static int tab[600];
volatile unsigned long resultat;

static unsigned long premiers (void)
{
    unsigned long n = 0;
    int i, j;

    for (i = 0; i < N; i++)
    {
        crible[i] = 1;
    }
    for (i = 2; i < N; i++)
    {
        if (crible[i])
        {
            n++;
            for (j = 2 * i; j < N; j += i)
            {
                crible[j] = 0;
            }
        }
    }
    return n;
}

static unsigned long crc32 (const unsigned char *p, int n)
{
    unsigned long c = 0xFFFFFFFFUL;

    while (n-- > 0)
    {
        c = table[(c ^ *p++) & 0xFF] ^ (c >> 8);
    }
    return c ^ 0xFFFFFFFFUL;
}

static void tri (void)
{
    int i, j, v;

    for (i = 0; i < 600; i++)
    {
        tab[i] = (i * 7919) % 1000;
    }
    for (i = 1; i < 600; i++)
    {
        v = tab[i];
        for (j = i - 1; j >= 0 && tab[j] > v; j--)
        {
            tab[j + 1] = tab[j];
        }
        tab[j + 1] = v;
    }
}

int main (void)
{
    unsigned long c;
    int i, k, r;

    for (i = 0; i < 256; i++)
    {
        c = (unsigned long) i;
        for (k = 0; k < 8; k++)
        {
            c = (c & 1) ? 0xEDB88320UL ^ (c >> 1) : c >> 1;
        }
        table[i] = c;
    }
    for (r = 0; r < 40; r++)
    {
        resultat = premiers ();
        resultat += crc32 (crible, N);
        tri ();
        resultat += (unsigned long) tab[300];
    }
    return 0;
}
