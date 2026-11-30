/* carre.c : program of run_gdb.py (debugged by m6809-unknown-elf-gdb through the GDB command of the simulator)
   Copyright (C) 2026 Dr. BERTRAND Joel, Claude */

volatile int total = 0;

int carre (int n)
{
    int r = n * n;

    return r + 1;
}

int main (void)
{
    int i;

    for (i = 1; i <= 5; i++)
    {
        total += carre (i);
    }

    return 0;
}
