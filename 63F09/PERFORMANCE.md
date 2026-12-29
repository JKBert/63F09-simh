# Vitesse du simulateur 63F09

Copyright (C) 2026 Dr. BERTRAND Joël, Claude.

## Mesure du 29 décembre 2026 (cœurs entrelacés sur un seul fil)

| | 1 cœur | 2 cœurs |
|---|---|---|
| Durée | 11,8 s | 31 s |
| Instructions par seconde, au total | environ 28 millions | environ 21 millions |
| Instructions par seconde, par cœur | environ 28 millions | environ 11 millions |
| Par rapport à un 63F09 à 100 MHz (cycles simulés) | à peu près le temps réel | environ 40 % |

Avec deux cœurs, on est 2,6 fois plus lent pour deux fois plus de travail.

## Conditions

- Hôte : Intel i9-10900F (10 cœurs, 20 fils), à 4,8 GHz pendant la mesure ; Linux x86-64.
- SIMH : `master`, `ed71b4d8` ou proche (binaire compilé sur `96878bd0` avec des modifications non commitées).
- Charge : chaque cœur exécute 1000 × 65535 tours d'une boucle de 5 instructions (`ldd ,s`, `addd #1`, `std ,s`,
  `leax -1,x`, `bne`), soit 328 millions d'instructions et 1,245 milliard de cycles ; MMU coupée, aucun périphérique.
- Trois mesures par cas, temps total du processus (démarrage de SIMH compris).

C'est une boucle très simple : un système réel (MMU, périphériques, interruptions) donnera un autre chiffre.

## Mesures antérieures (30 novembre 2026, `CLAUDE.md`, un cœur, même machine)

Environ 41 millions d'instructions par seconde sur une boucle simple, et 33 millions sur du code compilé
(`tests/bench/bench.c`, `-O2`). L'écart avec les 28 millions ci-dessus n'est **pas expliqué** : la boucle n'est pas la
même, et le simulateur a beaucoup changé depuis. À vérifier avant de conclure à une régression.
