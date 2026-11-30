/* flottant.c : program of run_gdb.py, compiled -m63f09hf (the registers of the FPU in gdb)
   Copyright (C) 2026 Dr. BERTRAND Joel, Claude */

volatile float gf;
volatile double gd;

float moitie (float x)
{
    return x * 0.5f;
}

double carre (double x)
{
    return x * x;
}

int main (void)
{
    float f = 3.0f;
    double d = 1.5;

    gf = moitie (f);
    gd = carre (d);
    return 0;
}
