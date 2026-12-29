# Un fil hôte par cœur (`SET CPU THREADS`)

Copyright (C) 2026 Dr. BERTRAND Joel, Claude

## But et portée

L'entrelacement déterministe (défaut, inchangé) exécute tous les cœurs sur un seul fil : deux cœurs vont moins vite
qu'un seul. `SET CPU THREADS` exécute chaque cœur simulé dans son propre fil hôte ; `SET CPU NOTHREADS` (défaut)
revient à l'ordonnanceur. Le mode à fils n'est **pas reproductible**.

L'ordonnanceur déterministe reste utilisé, même avec `THREADS`, dès que l'exécution le demande : un seul cœur,
point d'arrêt ou d'observation posé (console ou gdb `Z0`-`Z4`), `STEP`, pas à pas gdb, `HISTORY`,
`INTERLEAVE=ACCESS|RANDOM`. Ces outils gardent ainsi leur sémantique exacte.

## Règle générale

- **Sans verrou** : registres du cœur et sa MMU (privés au fil), ROM, RAM interne, mémoire externe, mémoires du côté
  octet et mémoire du compagnon.
- **Sous le moniteur** (un seul mutex `M`) : tout le reste. Le détenteur de `M` est le propriétaire de SIMH :
  `sim_asynch_main_threadid` prend sa valeur (sinon `sim_cancel` avorte et `sim_activate` part dans la file
  asynchrone). Aucun fil n'appelle SIMH sans `M`.
- **Monde arrêté** (exclusivité, sous `M`) : tous les autres cœurs sont entre deux instructions, ou bloqués à
  attendre eux-mêmes l'exclusivité. Utilisé pour : le traitement des événements SIMH (donc tous les moteurs DMA et
  tout périphérique qui lit la mémoire), les écritures vers le compagnon (adresses externes), la page de l'AMC, la
  configuration et la vitesse du BAC, la MMU d'un autre cœur, `LOCK` ... `UNLOCK`.

## Ce que le mode à fils change pour l'invité

- **Vitesses relatives arbitraires** : un fil hôte peut être préempté ou réveillé avec retard. Un programme qui
  attend un autre cœur en comptant des tours de boucle (quelques microsecondes) peut échouer : `run_ipi.py`
  (`ipi/ipi.asm`, attentes de 200 tours) échoue environ une fois sur trente avec `THREADS` ; il reste un essai de
  l'ordonnanceur, et `run_threads.py` le rejoue avec des attentes 100 fois plus longues. L'avance d'un cœur sur les
  autres n'est pas bornée (seul le temps du système suit le plus lent).
- **Cœurs tous inactifs** : le temps suit l'horloge réelle. Une charge qui dort beaucoup est donc plus longue qu'avec
  l'ordonnanceur, qui par défaut saute les attentes.
- **Chien de garde** : un cœur qui attend au milieu d'une instruction au moment de la remise à zéro termine celle-ci.
  Ses registres reprennent leur valeur de départ, mais une écriture qu'il fait dans un périphérique arrive sur le SoC
  remis à zéro.
- **`SLEEP`** : les autres cœurs ne le voient qu'à leur synchronisation suivante, jusqu'à environ 2 000 cycles après
  l'écriture qui met le SoC en sommeil.

## Sécurité

Un invité hostile peut modifier un descripteur en mémoire pendant qu'un périphérique le lit (double lecture,
indice validé puis relu), ou reconfigurer une fenêtre de l'AMC pendant qu'un autre cœur la décode. En arrêtant le
monde pour les événements, les doorbells et la configuration, **le code des périphériques voit la même atomicité
que dans le mode déterministe** : il n'a pas à être durci contre des courses, et il n'y a pas de course sur ses
pointeurs ni sur ses indices. Les seules courses restantes sont entre cœurs sur les octets de la mémoire invitée
(c'est le matériel) ; elles passent par des accès atomiques de l'hôte, toujours dans les bornes.

La mémoire du compagnon, allouée au premier accès, est allouée avant le lancement des fils (deux cœurs
l'alloueraient sinon en même temps).

## Ordre des accès invités

Chaque octet lu est un `load acquire`, chaque octet écrit un `store release` : sur x86-64 ce sont des `mov`
ordinaires, et le modèle vu par l'invité est **TSO** (les écritures d'un cœur sont vues dans son ordre, les lectures
ne se dépassent pas). Seule réorganisation possible : une lecture peut passer avant une écriture antérieure à une
autre adresse (algorithmes de Dekker ou de Peterson sans instruction atomique). `CASB`, tout accès à un
périphérique et toute remise d'interruption sont des barrières complètes. Si le SoC est séquentiellement
cohérent, c'est un écart, à connaître.

Comme sur le circuit, seuls `CASB` et `LOCK` sont indivisibles : `INC`, `OIM`... en mémoire et les accès de 2 ou
4 octets peuvent être coupés par un autre cœur (le mode déterministe par défaut ne le montre jamais).

- `CASB` : lecture, puis `compare-exchange` de l'hôte sur l'octet. Sur un registre ou la ROM : monde arrêté.
- `LOCK` / `UNLOCK` : monde arrêté tant que le verrou est tenu.

## Interruptions et requêtes entre cœurs

`irq_lines`, `eirq_edge` et `nmi_pend` restent privés au fil du cœur (une faute de page les restaure avec le
reste). `m63f09_set_line`, appelée sous `M`, écrit dans une **boîte aux lettres** du cœur et lève son drapeau
`attn`. Le cœur teste ce drapeau entre deux instructions et recopie alors la boîte. Les requêtes du BAC (+38,
EIRQ14) suivent ce chemin.

## TLB et MMU

Chaque cœur n'a que sa MMU ; le simulateur ne garde aucune traduction en cache : rien à invalider chez les autres.
La purge demandée par le noyau passe par sa boîte aux lettres et une interruption entre cœurs, comme sur le
circuit. L'accès à la MMU d'un autre cœur arrête le monde. Le magasin de contextes, partagé, n'est touché que par
des registres (sous `M`) et des événements.

## Temps

Chaque cœur compte ses cycles. Au moins tous les 2000 cycles (ou à l'échéance du prochain événement, ou à un accès à
un périphérique), il prend `M` et le temps du système avance du **minimum** des avances des cœurs qui exécutent ;
l'avance accumulée par un cœur est bornée (8000 cycles), pour qu'aucun saut de temps ne suive l'arrêt du plus lent.
Les horloges des périphériques suivent donc le cœur le plus lent. Le cœur qui constate l'échéance arrête le monde
et traite les événements.

## Cœurs inactifs

Un cœur en `CWAI`/`SYNC`, arrêté par le BAC ou endormi (`SLEEP`) attend sur sa variable de condition (après une
courte attente active) : il ne consomme pas de processeur. Quand plus aucun cœur n'exécute, le dernier fil devient
l'horloge : il avance jusqu'à l'événement suivant **au rythme du temps réel** (comme `SET CPU IDLE`, quel que soit
ce réglage).

## Arrêts

Ctrl-E, `SIGINT`, erreur, `HCF`, tous les cœurs en `bra *` ou en attente sans réveil possible : le premier qui le
voit note la raison et réveille tout le monde ; chaque fil termine son instruction et sort ; le fil principal (le
cœur 0) les rejoint. `SHOW CPU STATE`, `EXAMINE`, gdb voient alors des cœurs entre deux instructions. Un `LOCK`
tenu reste tenu à la reprise. Le chien de garde (remise à zéro pendant l'exécution) a lieu monde arrêté ; il relâche
`LOCK`, et le fil qui le détenait, même inactif, rend alors l'exclusivité.

## Essais

La variable d'environnement `M63F09_THREADS=1` rend `THREADS` actif par défaut : toute la suite peut être rejouée
ainsi (`run_interleave.py` et `run_ipi.py` l'ignorent : ils essaient l'ordonnanceur). `tests/run_threads.py` essaie
le mode à fils : `LOCK`, `CASB` à 8 cœurs, remise à zéro pendant un `LOCK`, interruptions entre cœurs, cœurs
inactifs. Ces essais ont été vérifiés en rendant `CASB` non atomique, `LOCK` sans effet entre fils, et en retirant le
relâchement de `LOCK` d'un cœur inactif : chaque défaut est détecté.

## Mesures (2026-12-29)

i9-10900F (10 cœurs, 20 fils), machine partagée (charge 3 à 8), boucle de 65,5 millions d'instructions utiles par cœur
sans partage de mémoire. Temps réel écoulé ; « avant » est le binaire de la branche principale.

| Cœurs | Avant | Défaut | `THREADS` | Instructions utiles (M/s) avec `THREADS` |
|---|---|---|---|---|
| 1 | 2,2 s | 2,2 s | 2,2 à 2,4 s | 29 |
| 2 | 6,1 s | 6,1 s | 2,3 s | 57 |
| 4 | 13,5 à 15,4 s | 13,6 à 14,8 s | 2,6 à 3,0 s | environ 95 |
| 8 | 31,7 à 32,6 s | 31,7 s | 3,0 à 3,3 s | environ 170 |

Le temps de 1 à 8 cœurs n'est pas constant avec `THREADS` (fréquence de l'hôte, synchronisation du temps). Une charge
qui partage des données ou accède souvent aux périphériques gagnera moins.

## Analyse dynamique

- **ThreadSanitizer** : essais multicœurs et noyaux FreeVMS à 8 cœurs. Une course trouvée et corrigée (identité du
  cœur lue pendant la restauration après un défaut de page). Reste `eth_close` contre le fil lecteur de `sim_ether.c`
  (code amont, au détachement, mode à fils sans rapport).
- **AddressSanitizer / UBSan** : aucun rapport sur le code du simulateur.
- `run_comp_gfx.py` et `run_comp_input.py` échouent sous les deux instruments (saut à l'adresse 0 dans un fil d'une
  bibliothèque de l'affichage), aussi sans `THREADS` pour `run_comp_input.py` ; ils passent avec le binaire normal.
