# Contexte projet : simulateur SIMH du SoC 63F09

Fork de `simh/simh` (`git@github.com:JKBert/simh.git`, branche `master`, base 698dc8a1, 2026-10-25) destiné à recevoir un
simulateur fonctionnel rapide du SoC **63F09** (extension VHDL du 6809 conçue par l'utilisateur, modes 16 et 32 bits, FPU,
MMU à 4 anneaux, jusqu'à 8 cœurs). Rédigé le 2026-11-10. **Aucun code n'est écrit à ce jour** : ce document est le plan.

Le chantier est **en pause jusqu'à la fin du SoC** (AMC = cache associatif de niveau 2, DMA, interface I2S) : décision de
l'utilisateur. Ce plan sert à reprendre sans repartir de zéro.

## Pourquoi un simulateur fonctionnel

L'émulateur exact du SoC (`~/cvs/gcc/github/63F09-emulator`, `build/soc63f09`) est **généré du VHDL signal par signal**
(simulation du RTL compilée en C). Mesuré le 2026-11-10 sur un cœur isolé : 82,7 Mticks/s au repos, 43 Mticks/s en
exécution, soit environ **13 000 instructions/s**, **3 300 fois plus lent que le vrai SoC** (qui fait environ 43 MIPS sur une
boucle serrée d'instructions courtes ; 1 tick = 1/144 ns). Deux cœurs instanciés : 6 200 fois plus lent ; 8 cœurs actifs :
4,8 Mticks/s. Un démarrage de NetBSD (~1e9 instructions) prendrait plus de 20 h. Il n'y a pas de drapeau « rapide » à
ajouter : il faut **un nouveau modèle fonctionnel du jeu d'instructions**, l'émulateur RTL restant l'**oracle**.

Choix SIMH plutôt que QEMU (discuté avec l'utilisateur, 2026-11-10) : interpréteur C, donc `FUSE` exact (le compte de cycles se
retranche par instruction, l'ordre des accès dans `RTI`/`PULS` est du code ordinaire), vieillissement LRU de la MMU exact
possible (chaque accès passe par la traduction), défauts de page précis triviaux, mono-thread donc déterministe (courses
entre cœurs reproductibles), pas de fork de QEMU à rebaser. Coût : 50 à 150 MIPS au total (8 cœurs actifs se les partagent),
pas de virtio, pas de stub gdb natif. QEMU reste possible plus tard si l'on isole le noyau fonctionnel (voir architecture).

Objectif de vitesse : au moins **43 MIPS en monocœur**, soit la vitesse du matériel.

## Sources de vérité (par ordre de priorité)

1. **Le VHDL** : `~/vhdl/63F09/63F09.srcs/sources_1/imports/rtl/` — `63F09.vhd` (cœur, l'en-tête liste tous les opcodes avec
   un marqueur de disponibilité : rien = 6809/6309/63F09, `*` = 6309+63F09, `#` = 63F09 seul, `%` = 6309 seul ; ces marqueurs
   sont parfois imprécis, c'est le décodage réel qui fait foi), `63F29.vhd` (MMU), `63F39.vhd` (FPU), `63F81.vhd` (BAC,
   arbitre de bus, cœurs), `63F21` PIA, `63F40` PTM, `63F50` ACIA, `63F52` SPI, `63F54` TWI, `63F46` watchdog, `63F75`
   horloge, `SoC.vhd` (carte mémoire). Le cache DMC (`63F41`) n'est **pas** modélisé (transparent pour le logiciel).
2. **L'émulateur RTL** `~/cvs/gcc/github/63F09-emulator` : oracle exécutable (`build/soc63f09 --elf f.elf --ticks N --dump F`),
   `docs/MEMORY_MAP.md` et `docs/EMULATOR.md`. Quand le modèle et l'émulateur divergent, l'émulateur tranche, puis le
   datasheet (Atkinson, *Motorola 6809 and Hitachi 6309 Programming Reference*, `~/datasheets/CPU/`).
3. **L'outillage** `~/cvs/gcc/binutils-gdb` : `CLAUDE.md` (historique de ~67 révisions, tous les pièges), `opcodes/m6809-opc.c`
   (table des ~1 400 lignes d'instructions avec cycles), `CYCLES_AUDIT.md`, `test/` (torture-tests `.s`/`.a09`).
   Compilateur : `~/cvs/gcc/gcc-16.2.0/CLAUDE.md` ; bibliothèque : `~/cvs/gcc/newlib-4.6.0/CLAUDE.md`.
4. **Le banc de non-régression VHDL** `~/vhdl/63F09/regress` : `regress.py`, `tests*.json`, `asm/*.asm`, générateurs
   `gen_*.py` (avec leurs modèles Python indépendants), `buslib.py` ; assembleur A09 `~/vhdl/63F09asmb/a09`.

## Sémantique à respecter (pièges déjà rencontrés)

Le modèle suit le VHDL **corrigé** (plusieurs défauts matériels ont été trouvés et corrigés ; un vieux comportement n'est pas
une référence). À reprendre un par un dans le VHDL au moment de coder, pas de mémoire :

- **Registres** : `PC S U X Y DP CC A B` partout ; `E F V` dès le 6309 ; `DS` en 63F09. Pseudo-registres `D=A:B`, `W=E:F`,
  `Q=D:W` (32 bits), `O=Q:V` (**64 bits**). En mode 63F09 32 bits, `PC S U X Y V` font 32 bits ; `D W DS` restent 16 bits.
- **`MD`** : `LDMD` doit être la **première** instruction (avant `S`), sinon TRAP ; valeurs `$01` (6309), `$11`/`$31`
  (63F09 32 bits sans/avec FPU). Codes de cause de TRAP dans `MD(7:6)`, `BITMD` (voir `63F09.vhd` rév. CVS 1.48).
- **`EXG`/`TFR`** et la famille `ADDR/ADCR/SUBR/SBCR/ANDR/ORR/EORR/CMPR` : deux registres de **même taille** uniquement.
  `OP r0,r1` range **`r1 <- r1 OP r0`** (donc `SUBR r0,r1 = r1 - r0`, `CMPR` compare `r1 - r0`).
- **Adressage direct 63F09** : `DS:DP:opérande`. `,R+`/`,R++` : l'incrément suit la largeur de la donnée en mode 32 bits.
  Vecteurs d'interruption : mots de 16 bits à `$FFFFFFC0`..`$FFFFFFFF`, le CPU ajoute le préfixe `$FFFF` (vecteur de reset `$F000`
  lu puis exécuté à `$FFFFF000`).
- **`PSHS`/`PULS`/`PSHU`/`PULU`** : octet de masque non signé en 16 bits (défaut VHDL corrigé le 2026-10-30).
- **`LDV` immédiat** : 63F09 32 bits seulement. `MULOU` : produit modulo 2^64 (64 pas toujours exécutés). Division par zéro :
  TRAP. `TFM` : repris après interruption, 4 formes, compte dans `W`.
- **Décalages/rotations de n bits** (63F09 seul, 84 mnémoniques) : encodages dans `CLAUDE.md` de binutils-gdb, rév. 67 ;
  `RORN`/`ROLN` sans retenue ; `C` = dernier bit sorti ; compte 0 ne change que `N` et `Z` ; octet non décodé = TRAP. Le modèle
  Python de `regress/proto/dmcnew/gen_shn.py` (`shn_model`) est une référence indépendante.
- **FPU** (`63F39.vhd` et en-tête de `63F09.vhd`) : pile de registres, formats S/D, niveaux de pile 1 à 16 pour
  `DUPNFP/DROPNFP/ROLLFP/ROLLDFP/PICKFP/EXGFP`, variantes **non dépilantes** `...NS/ND` (le résultat remplace le sommet,
  l'opérande du dessous est conservé), `FCMP*` range son résultat dans **`CC.Z` du CPU** (`CCFPU` garde `NV/DZ/OF/UF/NX`),
  `FNMADD = -(a*b) - c`, `FNMSUB = -(a*b) + c`, `PSHSNFP` etc. avec compte N, modes d'arrondi `SETRND*`, convention RISC-V
  (NaN canonique, `FCLASS`, `FSGNJ`, `FMIN/FMAX`). FPU **32 bits uniquement** (variante `63f09hf`). À relever : l'état de la
  pile FP quand le FPU est partagé entre cœurs (`FPU_BY_CORE = false`).
- **MMU 63F29** (lire les commentaires de `63F29.vhd` lignes ~425-660, ils sont la spécification) : transparente au reset ;
  `RING` (bit 7 = MMU active, bits 1:0 = anneau), `FUSE` (+1), `STATUS` (+2), `MAXRING` (+3), `TAG_STAGING` (+4..+7) ;
  fenêtres `TAG` `$100-$5FF`, `LRU` `$600-$7FF`, `INDIRECTIONS` `$800-$FFF` ; 4 anneaux, 64 indirections de 4 Ko par
  processus ; charge utile : bit 26 exécution, 25 écriture, 24 lecture, bits 23-0 page physique (36 bits au total).
  Écriture d'une indirection : tag d'abord, puis les 4 octets de charge utile, **le dernier valide** ; l'index écrit est
  **ignoré** : le matériel remplace l'entrée la plus ancienne non « toujours mappée ». Faute de page = TRAP vers l'anneau 0,
  causes dans `STATUS`. Après chaque push de pile (anneau > 0) le CPU écrit le drapeau « toujours mappé » et sonde `S-36`.
  **`FUSE`** : compteur décrémenté à chaque cycle de bus tant qu'il est non nul, interruptions masquées pendant ce temps,
  l'anneau effectif ne se resynchronise sur `RING` qu'à `FUSE = 0` ; la séquence type (écrire `RING`, `FUSE = N`, `JSR` vers
  un `RTI`) fait changer d'anneau **au milieu** de `RTI` : il faut le compte de cycles exact et l'ordre exact des accès de
  `RTI`/`PULS`/`JSR`/`RTS` (à confirmer ligne par ligne dans `63F29.vhd` ~1250-1265 et ~1530-1545).
- **Accès distant à la MMU** : le cœur 0 peut programmer la MMU d'un autre cœur **arrêté** (`HALT`, état `HALTED`) ; écriture
  complète, **lecture limitée aux registres `$000-$008`** (`RING FUSE STATUS MAXRING TAG_STAGING`, nombre d'indirections) ; les
  tableaux se relisent à `$FF`. Hors cet état, lecture `$FF` et écriture ignorée.
- **Carte mémoire** (physique, 36 bits, `~/cvs/gcc/github/63F09-emulator/docs/MEMORY_MAP.md`) : ROM 64 Ko `FFFFF0000`,
  RAM interne 64 Ko `FFFFC0000`, MMU `k` à `FFFFD0000 + k*1000h` (4 Ko), PIA0-4 `FFFFEF000+2k`, ACIA0/1 `FFFFEE000/4`, PTM0/1
  `FFFFED000/8`, SPI0 `FFFFEC000`, TWI0 `FFFFEB000`, BAC0 `FFFFEA000`, WDG0 `FFFFE9000` ; le reste va au bus externe EXT0 (le
  FPGA compagnon, 64 bits). Sans MMU, adresse physique = `$F` suivi des 32 bits logiques (un programme lié à 0 tourne à
  `F00000000`). BAC : écrire `$03/$07/$0F` dans `BAC0` réveille les cœurs (reset = `$01`) ; l'identité du cœur se lit à `BAC0+1`
  (à relever dans `63F81.vhd`).
- **Adresses en modes 16 bits (6809/6309)** : le VHDL actuel (`63F09.vhd`, processus de sortie d'adresse, ~l.5185) force
  `A(31 downto 16) <= x"FFFF"` quand `MD` n'est pas en 32 bits : **toute adresse 16 bits est dans le dernier segment
  `FFFF:xxxx`** (ROM et banc ROM, aucune RAM atteignable). Les vecteurs d'interruption ont toujours 16 bits
  (`REG_PC(31:16) <= x"FFFF"`). Un programme 16 bits ne peut donc lire que dans cette ROM et doit passer en mode 32 bits
  (`LDMD #$31`, légal tant que `S` n'est pas chargé) pour écrire ses résultats. L'ancienne incohérence (extension de signe
  selon l'instruction) a été corrigée le 2026-10-28 (CVS 1.49) ; l'ancien comportement n'est pas une référence.

## Architecture proposée

Répertoire **`63F09/`** ajouté à ce dépôt (aucun fichier amont modifié, sauf quelques lignes de `makefile` : variables
`M63F09D`, `M63F09`, cible `m63f09`, sur le modèle de `SWTP6800D` autour de la ligne 2387 et du bloc cible ~3045), compilation avec
`-DUSE_INT64 -DUSE_ADDR64` (`t_value` 64 bits pour `O`, `t_addr` 64 bits pour les 36 bits physiques). Squelette SCP copié de
`swtp6800/` (CPU 6800 déjà dans l'arbre).

- **Noyau fonctionnel portable** `m63f09_core.[ch]` : état d'un cœur, décodage, exécution, MMU, FPU ; **aucune dépendance
  SIMH** (interface : lecture/écriture mémoire physique, ligne d'interruption, horloge). Il pourra être enveloppé plus tard
  dans QEMU ou un autre hôte.
- **MMU dans un fichier à part** (`m63f09_mmu.[ch]`, partie du noyau portable ; VAX et 3B2 font de même, le PDP-11 non) : le
  chemin rapide (micro-TLB à correspondance directe, droits) est en `static inline` dans l'en-tête `m63f09_mmu.h`, car chaque
  accès mémoire le traverse ; le chemin lent (parcours des indirections, LRU, fautes de page, registres, protocole d'écriture,
  accès distant) est dans `m63f09_mmu.c`. Un `DEVICE` par MMU (`MMU0`..`MMU7`) expose ses registres à `examine`/`show`.
- **Colle SIMH** : `m63f09_cpu.c` (DEVICE/UNIT/REG, `sim_instr()`), `m63f09_sys.c` (`sim_devices`, `sim_load`, `sim_fprint_sym`),
  un fichier par périphérique (`m63f09_acia.c`, `_ptm.c`, `_pia.c`, `_spi.c`, `_twi.c`, `_wdg.c`, `_bac.c`).
- **Décodage généré** : `tools/gen_optab.py` lit `~/cvs/gcc/binutils-gdb/opcodes/m6809-opc.c` (page, opcode, mode, longueur,
  cycles, masque d'architecture) et produit `m63f09_optab.h` ; le même tableau sert au désassemblage de `examine -m` (aucune
  dépendance à BFD). Piège : une même (page, opcode) a plusieurs lignes selon l'architecture/largeur, et la famille décalages-n
  se décode à partir de l'octet postfixe (voir `opcodes/m6809-dis.c`).
- **Temps** : `sim_interval` décrémenté du nombre de cycles de l'instruction (`cycles_63F09`, minimums audités ; formules pour
  `PSHSNFP` etc. dans `CYCLES_AUDIT.md`). Fréquence du cœur en paramètre (objectif matériel 100 MHz, SYSCLK 24 MHz pour les
  périphériques : ACIA = `24e6 / (16 * (div + 1))`). Le cache DMC et la contention de bus ne sont pas modélisés.
- **8 cœurs, deux modes** (idée de l'utilisateur, 2026-11-10 : « un thread par cœur, si c'est possible, pourquoi s'en priver ? ») :
  (a) **déterministe** (défaut) : N cœurs ordonnancés à tour de rôle dans `sim_instr()` par quanta de cycles, courses
  reproductibles, mise au point simple ; (b) **un thread hôte par cœur** (`set cpu threads`), seule façon d'approcher la vitesse du
  matériel avec 8 cœurs actifs (8 x 43 MIPS = 344 MIPS, contre ~150 MIPS pour un seul thread). SIMH n'est pas multi-thread (file
  d'événements, `sim_interval`, `sim_debug`, `sim_printf`, points d'arrêt : rien n'est protégé), donc **le noyau fonctionnel doit être
  écrit pour le permettre dès le départ** : aucune variable globale (un `core_t` par cœur, MMU comprise) ; mémoire physique
  accessible par des accesseurs qui peuvent devenir atomiques (le TSO de x86-64 est proche du matériel cohérent) ; `LOCK`/`UNLOCK`
  par un verrou hôte ; interruptions et `HALT`/`DMA` par drapeaux atomiques ; accès aux **périphériques sous un verrou global**
  (comme le BQL de QEMU), jamais par la file d'événements SIMH depuis un autre thread ; seul le cœur 0 (le thread de SIMH) appelle
  `sim_activate`, `sim_debug` et le débogueur ; arrêt par un drapeau testé tous les N cycles puis barrière. Temps : chaque cœur a
  son compteur de cycles, resynchronisé par barrière à chaque quantum (écart borné, plus déterministe). À faire après M5
  (+4 à 8 jours) et seulement après avoir mesuré le mode (a).
- **MMU** : une instance par cœur ; micro-TLB à correspondance directe devant les 64 indirections, vieillissement LRU
  reproduit exactement (algorithme à relever dans `63F29.vhd` : depuis le 31 décembre 2026, les âges de l'anneau
  n'augmentent qu'au chargement d'une page, un accès remet seulement à zéro l'âge de l'entrée utilisée) ;
  restauration de l'état d'une instruction fautive (registres validés **après** l'accès mémoire).
- **FPU** : commencer avec `<fenv.h>` de l'hôte (x86-64 SSE) pour flags, arrondis et FMA ; basculer sur Berkeley softfloat
  seulement si l'émulateur RTL révèle des écarts (NaN, drapeaux).
- **Compagnon FPGA** (écran, réseau, audio I2S ; interface **pas encore spécifiée**) : bibliothèque C autonome (lecture/écriture
  d'adresse, un pas de temps, pointeur vers l'image), partagée avec l'émulateur RTL (`--ext`, « companion interface » prévue
  dans son README). Côté SIMH : `sim_video` (SDL2, `vid_draw`, `vid_poll_kb`, `vid_poll_mouse`, `vid_screenshot` pour des tests
  graphiques), `sim_ether` (PCAP/TAP/VDE/slirp), disques via `sim_disk`. Pas d'API audio dans SIMH : à ajouter (SDL audio).
  **Écrire d'abord la spécification d'interface du FPGA.**
- **gdb** : fait le 2026-11-30 (`m63f09_gdb.c`, commande `GDB [port]`, 1234 par défaut). Registres dans l'ordre de `gdb/m6809-tdep.c`
  (PC S U X Y, DP CC A B E F, V, DS ; largeur 2 ou 4 d'après les drapeaux de l'ELF chargé) ; mémoire logique du cœur choisi par
  `m63f09_peek_bytes`/`m63f09_poke_bytes` (MMU sans effet, mémoire seulement, ROM inscriptible) ; Z0/z0 = points d'arrêt de SIMH ;
  un thread par cœur (s = une instruction du cœur choisi : `m63f09_step_core`) ; Ctrl-C par une unité de scrutation (`gdb_unit`,
  20 ms) ; `run_cmd (RU_CONT)` pour courir. Trois défauts de `gdb/m6809-tdep.c` corrigés le même jour (binutils-gdb, révision 111) :
  V et DS mal dimensionnés, aucune table DWARF -> gdb (les variables étaient illisibles), valeur de retour lue dans X:D. Essai
  `run_gdb.py` (gdb installé). Registres FPU ajoutés le même jour (après DS : FP0-FP15 sur 8 octets, FPCC sur 1, seulement si l'ELF a
  le bit FPU ; binutils-gdb révision 112). Points d'observation faits le 2026-12-01 : types de points d'arrêt `R` et `W` de SCP
  (`BREAK -R`/`-W`, `sim_brk_types`), testés sur chaque octet de DONNÉES lu (`rd8`) ou écrit (`wr8`) de `m63f09_exec.c`, jamais sur les
  octets de l'instruction, adresse logique sous la forme d'une adresse de point `E` ; `watch_test` marque le cœur (`whit`, `waddr`),
  l'instruction va jusqu'au bout et `finish` rend `STOP_WATCH` (8) une fois son temps compté (une faute de page restaure le cœur, la
  marque avec) ; gdb : `Z2`/`Z3`/`Z4` = un point par octet (`W`, `R`, `R|W`), réponse `watch:`/`rwatch:`/`awatch:` (table `gwatch`
  pour nommer un `Z4`). Coût sans point posé : un test de `sim_brk_summ` par accès. Essai : cas `watch` de `run_gdb.py`. Non fait : un
  programme 16 bits (un ELF 16 bits n'est pas exécutable par le simulateur : le cœur 16 bits ne voit que le segment $FFFF).

## Jalons et critères de réussite

État au 2026-11-18. Les jalons sont les neuf du plan d'origine (M0 à M8). Deux d'entre eux, **M2 et M4, ont été réalisés avec M1** : la
section « M1 : état et reste à faire » plus bas décrit donc le jeu d'instructions complet, FPU et exceptions comprises, et non le seul M1 du tableau.

| Jalon | Contenu | Critère | État |
|---|---|---|---|
| M0 | squelette, `make m63f09`, chargeur ELF, lecture du vecteur de reset | `sim> boot` s'exécute, `examine` désassemble | **fait** (2026-11-10) |
| M1 | jeu d'instructions de base en mode 32 bits + exceptions + ACIA0 sur la console (critère révisé : un programme 16 bits ne voit que `FFFF:xxxx` sans MMU) | `newlib_hello` compilé `-m63f09` s'affiche sur l'ACIA0 ; tous les oracles identiques à `soc63f09` | **fait** (2026-11-11) : 546 mnémoniques, `hello world` |
| M2 | 63F09 32 bits complet (modes, `TFM`, mul/div, décalages-n, bit-transfer) | programmes de `regress` : mémoire finale identique à l'émulateur RTL | **fait, avec M1** : `run_isa` 613/613, `run_wide` 320/320, `run_shn` 1920/1920, `run_misc` 176/176 |
| M3 | MMU, anneaux, interruptions, `TRAP`, `FUSE` | tests `mmuR*`, `ring*` de `regress` | **fait** (2026-11-17), pour le cœur 0 : `run_mmu` 34/34 (contre l'émulateur RTL), `run_mmu_exp` 13 programmes sans écart, `run_exc`, `run_irq`. Les programmes `mmuR*` et `ring*` du critère d'origine n'ont pas été rejoués tels quels |
| M4 | FPU | `dir_fnma`, tests FPU de `regress`, `test/fpu_*` | **fait, avec M1** : `run_fpu`, `run_fpu2`, `run_fpu_edge` |
| M5 | SMP, BAC, `HALT`/`DMA`, tous les périphériques | tests `dir_*` fonctionnels (sans les critères de cache) | **fait** (2026-11-30) : SMP (entrelacement `INSTRUCTION`/`ACCESS`/`RANDOM`), BAC (arrêt et relance des cœurs, SLEEP), DMA 63F44 et moteur de contextes, ACIA0/1, PTM0/1, PIA0-4, chien de garde, page de l'AMC et NOR, SPI (MRAM, RTC), TWI, PS/2, Ethernet, I2S ; essais de `run_all.sh`. Ce qui manque encore : « Reste à faire » n° 2 |
| M6 | stub gdb | `gdb` + `m6809-tdep` : point d'arrêt réellement atteint (jamais testable jusqu'ici) | **fait** (2026-11-30, commande `GDB`) : arrêts, registres (FPU comprise), pile, variables, `finish`, un thread par cœur ; points d'observation le 2026-12-01 ; essai `run_gdb.py` |
| M7 | compagnon : écran, réseau, audio | selon la spécification du FPGA | commencé le 2026-12-23 (socle et écran), voir « Compagnon » |
| M8 | systèmes (FLEX9, UniFLEX, NetBSD) | démarrage | pas commencé |

**Méthode de validation** (prévoir dès M1) : un script `tools/diff_rtl.py` lance le **même ELF** dans SIMH et dans
`soc63f09 --dump`, compare les plages mémoire surveillées (`watched` des `tests*.json`) ; les sorties des générateurs
`gen_*.py` (modèles Python indépendants) servent d'attendus. Corriger sur preuve (octet réel), jamais par relecture seule.

## Estimation (jours de travail concentré, ±40 %, hors compagnon)

Squelette et décodeur 2-3 ; état du CPU 2-3 ; **jeu d'instructions 22-32 (le plus gros, surtout de la vérification)** ; MMU 5-7 ;
interruptions/TRAP/instructions reprenables 3-4 ; `FUSE` et temps 3-4 ; FPU 4-5 ; périphériques 5-8 ; SMP 3-4 ; stub gdb 2-3 ;
validation différentielle 5-8. **Total 56 à 81 jours.** Compagnon, à part : écran + clavier/souris 3-5, réseau 3-5, audio I2S
2-4, blitter 2D 3-6 s'il existe.

## Périphériques externes prévus et démarrage (informations de l'utilisateur, 2026-11-10)

À connecter au SoC par le SPI (`63F52`, maître : **16 sorties `SS`**, `CPOL`/`CPHA` et diviseur d'horloge de 16 bits dans les
registres de contrôle, donc suffisant pour les deux composants) :

- **RTC Epson RX4111CE** (fiches dans `~/datasheets/horloges/`) : SPI 4 fils, **4 MHz maximum**, bascule automatique sur
  batterie (`VBAT`), calendrier complet, alarme, minuteur de réveil, sortie 32,768 kHz, **horodatage de 8 événements** dont un
  déclenché par accès SPI, 64 octets de mémoire utilisateur ; registres en banques. À relever dans la fiche : mode SPI
  (`CPOL`/`CPHA`), indicateurs de perte d'alimentation/arrêt de l'oscillateur, ligne d'interruption.
- **MRAM Everspin MR25H256A** (`~/datasheets/memoires/`) : 32 Ko (32K×8), SPI modes 0 et 3, 40 MHz maximum, sans délai
  d'écriture ni limite d'endurance ; commandes `WREN 06h`, `WRDI 04h`, `RDSR 05h`, `WRSR 01h`, `READ 03h`, `WRITE 02h`
  (adresse sur 2 octets), `SLEEP B9h`, `WAKE ABh` ; registre d'état `SRWD`/`BP1`/`BP0`/`WEL`, broche `WP`. Sert à **garder la
  configuration**.

**Démarrage prévu** : le SoC utilise sa ROM de 64 Ko et sa RAM de 64 Ko pour charger une **console de type SRM** qui charge
l'OS depuis le réseau, un disque ou autre support **dans la mémoire externe (`$0:0000:0000`)** et **mappe de nouvelles
interruptions** (la table de vecteurs en ROM, `$FFFFFFC0`, ne doit pas rester celle de l'OS : la MMU permet de remplacer la
page des vecteurs). Le démarrage est **multi-fichiers** (noyau + serveurs indispensables).

Conséquences pour ce simulateur :

- Modèles de **RTC** et de **MRAM** sur le SPI (deux sélections de puce), avec persistance : le contenu de la MRAM dans un
  fichier (`attach`), l'heure de la RTC sur celle de l'hôte ou figée pour des tests reproductibles.
- Le simulateur doit pouvoir **exécuter la vraie console** (ROM) et non seulement charger un noyau en mémoire : `sim> boot`
  part du vecteur de reset, comme le matériel. Le chargeur ELF direct (`load`) reste un raccourci pour les tests.
- Réseau et disque : `sim_ether` pour un démarrage réseau, `sim_disk` pour un démarrage disque.
- La console, côté logiciel, doit traiter le **démarrage multi-fichiers**, c'est-à-dire **Multiboot** (modules de démarrage :
  noyau + serveurs indispensables, liste de modules passée au noyau) ; terme retenu avec l'utilisateur le 2026-11-10. Les cas
  dégradés de la MRAM et de la RTC (vierge, corrompue, absente, protégée, heure invalide) restent à confirmer.
- Impact binutils/`ld` (voir `~/cvs/gcc/binutils-gdb/CLAUDE.md`, « Reste à faire » n° 3) : la console est une seconde image
  ROM liée à part de l'amorce (`-T`, émulation `m6809soc`), les noyaux et serveurs sont liés pour la mémoire externe ; un
  démarrage Multiboot demande une liste de modules passée au noyau (adresses et tailles des fichiers chargés en mémoire).

## Points ouverts (à trancher avec l'utilisateur)

- **Précision du temps** : proposé fonctionnel + `FUSE` exact, sans cache DMC.
- **MMU** : figer la 63F29 actuelle ; le cahier des charges des contextes (SAVE/LOAD/CLEAR dans le BAC) est en v21 sans VHDL.
- **Interface du compagnon FPGA** : à spécifier avant d'écrire le modèle.
- **FPU partagé** : état de la pile FP entre cœurs à relever.
- **Licence** : `LICENSE.txt` est de type MIT mais ajoute des contraintes par fichier ; à lire en entier avant de reprendre du
  code, conserver les mentions d'origine.
- **Allègement de l'arbre** (question de l'utilisateur, 2026-11-10) : voir ci-dessous.

## Allègement de l'arbre (fait le 2026-11-10, commité le 2026-11-11 sur `master`)

Décision de l'utilisateur : un seul simulateur, pas l'ensemble. Fait après la lecture (`NOTES_63F09_LECTURE.md`) : suppression
de 38 répertoires de simulateurs (dont `display`), de `Visual Studio Projects`, `.github`, `appveyor.yml`, des `build_*.bat` et
de `descrip.mms`. **Gardés pour l'instant** : `swtp6800` (gabarit), `VAX` et `PDP11` (références MMU, vidéo, réseau ; le VAX
compile avec des fichiers du PDP-11), `AltairZ80` (ACIA de type 6850), `slirp`, `slirp_glue`, `frontpanel`, `doc`. À retirer
une fois le squelette 63F09 en place : `VAX`, `PDP11`, `AltairZ80`, puis `swtp6800`. 554 fichiers suivis (de 1 689), 56 Mo (de 125).
`makefile` : seule la variable `ALL` est réduite (l'arbre d'origine est en CRLF ; **converti en LF le 2026-11-10 sur demande de l'utilisateur**, 430 fichiers texte, binaires intacts, `* text=auto eol=lf` ajouté à `.gitattributes` ; pour relire les vraies modifications, `git diff --ignore-cr-at-eol`) ;
`sim_BuildROMs.c` : retrait des 4 entrées de `SDS` (l'outil échoue si un fichier listé manque). Vérifié : `make swtp6800mp-a2`
compile et tourne ; répondre `n` à la question sur `libpcre3-dev`/`libedit-dev` (inutile : PCRE et EditLine sont chargés à
l'exécution par `dlopen`, `EXPECT` fonctionne). Les fusions avec l'amont produiront des conflits « modifié/supprimé » dans les
répertoires supprimés : les résoudre par `git rm`.

**`VAX` et `swtp6800` retirés le 2026-12-23** (demande de l'utilisateur), avec leurs cibles du `makefile` (dont `frontpaneltest`, qui
demandait le VAX) et leurs 28 entrées de `sim_BuildROMs.c`. **Puis `PDP11` et `AltairZ80`**
le même jour : il ne reste que le simulateur `m63f09` (`ALL = m63f09` ; `make` seul le construit).

## Avancement

- **2026-11-10 : générateur du décodeur** `63F09/tools/gen_optab.py` (hors `tools/` racine pour ne rien ajouter à l'arbre amont)
  -> `63F09/m63f09_optab.h` (1 420 lignes, une par mnémonique et mode, avec le masque d'architecture et les cycles ; le
  nombre de `M6809_INSN` du source est vérifié, constantes `ADDR_*`/`ARCH_*` recopiées sous le préfixe `M63_`). Relancer le
  script après tout changement de `opcodes/m6809-opc.c`.
- **Décodage par état du CPU** (mesuré sur la table) : opcodes distincts 269 (6809), 437 (6309), 755 (63F09), 879 (63F09
  avec FPU). Pour un état donné, un (page, opcode) n'a plusieurs lignes que dans trois cas : alias de même encodage
  (`asl`/`lsl`, `bhs`/`bcc`, `lbhs`/`lbcc`, `asla`/`lsla`), indexé contre indexé indirect (séparés par le bit 4 de l'octet
  postfixe), et la famille décalages-n (le registre est dans le mnémonique, l'octet postfixe décide). Le décodeur peut donc
  être une table `[page][opcode]` par état, construite au démarrage, sans backtracking.
- **2026-11-10 : M0 fait** (critère : `boot` s'exécute, `examine -m` désassemble). Fichiers de `63F09/` : `m63f09_defs.h` (carte
  physique de 36 bits relevée dans `SoC.vhd`, état d'un cœur, codes d'arrêt), `m63f09_cpu.c` (DEVICE `CPU`, registres, ROM 64 Ko en
  `0xFFFFF0000`, RAM 64 Ko en `0xFFFFC0000`, mémoire externe optionnelle `SET CPU EXTMEM=n` en `0xF00000000`, reset par le vecteur
  `0xFFFFFFFE` + `0xFFFF` devant, `sim_instr` qui décode puis s'arrête « non implémenté »), `m63f09_sys.c` (chargeur ELF32
  grand-boutiste par les **sections** à leur adresse de chargement tirée des en-têtes de programme ; chargeur binaire brut ;
  `fprint_sym`), `m63f09_dis.c` (port du désassembleur de binutils, même syntaxe). Cible `make m63f09`.
- **Compiler** : `echo n | make -j5 m63f09` (la question sur `libpcre3-dev`/`libedit-dev` bloque `make` sinon, y compris en tâche de
  fond). Lancer : `BIN/m63f09 63F09/tests/m0.ini`.
- **Décodage = MD, pas l'architecture de l'assembleur** : le noyau décode selon `MD` (0 = 6809, bit 0 = 6309, bit 4 = 63F09 32 bits,
  bit 5 = FPU) ; les rangs de la table disent quelle cible de l'assembleur accepte une instruction. Une exception vue dans le VHDL
  (`63F09.vhd`, `113D`) : **`LDMD` immédiat est décodé dans tous les états**, sinon rien ne sortirait de l'état 6809 du reset.
  `m63f09_find_op()` l'applique ; l'exécuteur de M1 doit l'utiliser. `examine -m` suit `MD` (donc l'état 6809 avant le `LDMD`) :
  `SET CPU DISASM=63F09` force un autre état.
- **Validation du désassembleur** : `63F09/tests/check_dis.py` assemble les `test/*.s` de binutils, les charge en ROM et compare
  `examine -m` à `objdump -d` (adresses, donc longueurs, et mnémoniques) : 35 fichiers sur 36 identiques. L'écart restant est
  `pseudo_data.s`, où `objdump` lui-même échoue (« Address 0x9 is out of bounds », opérande qui traverse une étiquette). SCP fusionne
  les lignes identiques consécutives de `examine` en « A: thru B: same as above. » (pas d'option pour l'éviter) : le script les développe.
- **2026-11-10 : exécuteur du jeu de base (M1)** `63F09/m63f09_exec.c` : classification des lignes de la table par mnémonique
  (une seule fois), décodage par état `MD`, modes d'adressage (indexé avec pas de `,R++`/`,--R` selon la largeur de la donnée, 1/2/4/8), ALU par
  largeur, chargements/stockages sur tous les registres, branchements, `LEA`, `TFR`/`EXG`, registre-registre, `PSH`/`PUL` (ordre du VHDL),
  `TFM`, bit-transfer, `OIM`..., `DAA`, `SEX`/`SEXW`, `MUL`. **Validation différentielle** : `63F09/tests/run_isa.py` (programmes `isaN.asm` de
  `regress`, A09 -> ELF par `tools/s09_to_elf.py`, exécutés par `soc63f09` et par `BIN/m63f09`, 96 octets de résultat comparés par cas) : 12
  parties sur 13 identiques (563 cas). Reste la partie 12 (`MULD`/`DIVD`/`DIVQ`, pas encore écrits). `M63_RTL_ADCR8_NO_CARRY` vaut 0 (le VHDL est
  corrigé, voir binutils-gdb/CLAUDE.md révision #68) : `soc63f09` n'est pas régénéré, d'où 3 écarts attendus sur la partie 10.
- **2026-11-10 : partie 12 faite** (`MULD`, `DIVD`, `DIVQ`) : les 13 parties de l'oracle ISA sont identiques à `soc63f09` (613 cas). En 32 bits
  `DIVD` = D / M16 (quotient dans W, reste dans D), `DIVQ` = Q / M32 (quotient dans Q, reste dans V), V toujours à 0 ; en 16 bits : règles
  du manuel (non vérifiées par l'oracle, qui tourne en 32 bits).
- **2026-11-10 : multiplications et divisions non signées et 64 bits faites** (`MULDU`, `MULQ`, `MULQU`, `MULO`, `MULOU`, `DIVDU`, `DIVQU`, `DIVO`,
  `DIVOU`) : `63F09/tests/run_wide.py` (320 cas, 4 formes d'adressage, plusieurs valeurs de signe et de grandeur, 2 CC initiaux) identique à
  `soc63f09`. Résultats lus dans le VHDL : `DIVDU` quotient dans W et reste dans D ; `DIVQU` quotient dans Q et reste dans V ; **`DIVO`/`DIVOU` quotient
  dans O et reste POUSSÉ sur la pile U (8 bytes)** ; drapeaux des divisions : N Z du quotient, C = son bit 0, V = 0 ; drapeaux des multiplications :
  règle du propriétaire (`regress/gen_mulflags.py`). Les programmes `dir_*` de `regress` utilisent le BAC et une boîte aux lettres entre cœurs :
  inutilisables tant que le BAC n'est pas modélisé (`63F09/tests/run_prog.py` est prêt pour ce jour-là).
- **2026-11-10 : décalages et rotations de n bits** (84 mnémoniques) : `63F09/tests/run_shn.py`, 1 920 cas (12 registres, 5 opérations, comptes 0/1/2/
  max/2/max, valeurs de signe variées, 2 CC, et l'octet en mémoire en 3 formes) identique à `soc63f09`. **Instructions isolées** : `LDDP`/`LDDS`/
  `STDP`/`STDS`/`SEXV`/`ENI`/`DII`/`LOCK`/`UNLOCK` (`run_misc.py`, 176 cas identiques) ; `HCF` arrête le simulateur ; `LOCK`/`UNLOCK` sont sans effet avec un seul
  cœur. Le registre `MD` a 24 bits de masque d'interruptions au-dessus des bits de mode (`imask` de `m63f09_core_t`).
- **Couverture** (`63F09/tests/coverage.py`) : **546 mnémoniques sur 546 traités** (2026-11-11). Les opérations arithmétiques sur `O`, `V`, `Q`, `W` passent par les familles
  génériques mais ne sont PAS exercées par l'oracle `isaN` (pas de cas `O`) : à valider avec `gen_mulou.py`, `gen_mulflags.py`, `gen_idxm.py`, `gen_random.py` de `regress`. Pas encore : `FUSE`, MMU.
- **`TFM` recharge les drapeaux par le décrément de W** (RTL : `BLOCK_TRANSFER_STATE`, `W - 1` avec `CC_CTRL <= LOAD_CC` à chaque itération). Vérifié
  par `63F09/tests/gen_tfmcc.py` (80 cas, RTL et simulateur identiques) : avec W >= 1 le CC final a **Z = 1** et N = V = C = 0, H I F E inchangés ;
  avec W = 0 le CC est inchangé. **Décision de l'utilisateur (2026-11-10) : on laisse tel quel** ; N, V, C ne sont PAS garantis par `TFM` (l'ALU décrémente W, ils sont nuls en pratique). Reproduit (`M63_RTL_TFM_LOADS_CC`), à ne pas considérer comme un défaut.
- Découvertes de la validation : voir binutils-gdb/CLAUDE.md révision #68 (`ADCR`, `STBT`).
- Critère M1 révisé : un programme 16 bits ne voit que le segment `FFFF:xxxx` (63F09.vhd 1.49) et ne peut atteindre RAM et périphériques qu'avec
  la MMU configurée : M1 vise donc le jeu de base en mode 32 bits ; le 16 bits avec périphériques relève de la MMU (jalon M3, fait le 2026-11-17).
- **2026-11-11 : exceptions faites** (`m63f09_exec.c`, section « Exceptions »), lues dans `63F09.vhd` (`INTERRUPT_*`, `RTI_*`, `CWAI_*`, `SYNC_STATE`, `ERROR_STATE`) : `SWI`, `SWI2`, `SWI3`,
  `RTI`, `CWAI`, `SYNC`, `BITMD`, les lignes `IRQ`/`FIRQ`/`NMI`/`EIRQ0..23` (priorité NMI, FIRQ, IRQ, EIRQ23 à EIRQ0 ; masques `CC.I`/`CC.F` et `imask` ; EIRQ sur niveau ou sur front selon `MD.ED` ;
  `FIRQ` en trame courte quand `MD.FM` = 0), `TRAP` (instruction illégale `MD(7:6)` = 01, division par zéro 10 avec les drapeaux de `CLR` empilés, `TFR`/`EXG` de tailles différentes, octet de
  décalage-n non décodé, **`LDMD` après le chargement de `S`**). Trames : 16 bits `PC [U Y X DP (F E) B A] CC`, 32 bits `PC [V U Y X DP F E B A DS] MD(4 octets, octet de mode en premier) CC` ; vecteur
  = mot de 16 bits en `$FFFFFFC0 + 2n`, `$FFFF` mis devant en 32 bits. **Oracle** `63F09/tests/run_exc.py` : `SWI`/`SWI2`/`SWI3`/`RTI` et les divisions par zéro (trame de 32 octets, S, tag, `BITMD`
  du handler, registres après retour) : 24 cas identiques à `soc63f09` ; les `TRAP` d'instruction illégale n'ont **pas de référence** (`ERROR_STATE` contient un `finish;` : la simulation RTL
  s'arrête avant d'empiler) : 54 cas vérifiés seulement dans le simulateur (tag, bit `E`, `MD(7:6)` = 01), **le PC empilé n'est pas vérifié contre le RTL** (le simulateur empile le PC après les
  octets lus quand la cause est trouvée). **16 bits** : `run_exc16.py` (6809 et 6309, `SWI`/`SWI2`/`SWI3`/`RTI` et une `FIRQ`, trames contrôlées octet par octet contre le VHDL ; un cœur 16 bits ne voit que
  la ROM : `SET CPU ROMWR` la rend inscriptible pour ce test) ; **lignes d'interruption** : `run_irq.py` (IRQ, CWAI + IRQ, SYNC avec IRQ masquée, IRQ masquée, FIRQ courte, NMI armé par le premier
  chargement de `S`, EIRQ3 sur niveau ; les lignes sont pilotées par les registres `IRQLINES` et `NMIPEND` du CPU, `soc63f09` ne les lève que par `--pins`). `CWAI` 32 bits : l'immédiat est de 32 bits, les 8
  bits bas masquent `CC`, les 24 autres **remplacent** `imask`. **Piège SCP** : `boot cpu` *lance* le programme (il faut `reset` puis `go` quand on pose des lignes avant l'exécution).
- **2026-11-11 : FPU fait** (`m63f09_fpu.c` pour l'unité arithmétique, `do_fpu()` dans `m63f09_exec.c` pour la pile de 16 registres de 64 bits, les chargements/rangements, `PSH*FP`/`PUL*FP` et leurs formes N,
  `TFROFP`/`TFRFPO`, les branchements `BNV`... et `FCMP` qui répond dans le `Z` du CC). L'arithmétique est celle de l'hôte (`fenv`) : RNE, RTZ, RDN, RUP ; **RMM** (égalité vers le plus grand module)
  est reconstituée en détectant les égalités exactes ; la **valeur 7 (SETDYN) se comporte comme RTZ** pour la mantisse mais donne l'infini en cas de dépassement (mesuré). Écarts du RTL avec RISC-V trouvés
  par l'oracle : `LDSFP` étendait le signe sur 64 bits (corrigé dans le VHDL le 2026-11-11) ; les résultats de conversion en entier 32 bits sont étendus par des zéros ; une conversion invalide (NaN, hors plage) donne 0x80..0 en signé et tous
  les bits à 1 en non signé (même pour un négatif) ; `FMAX` avec `rm` > 1 donne 0 et aucun drapeau ; `FMAX` rend l'opérande tel qu'il est dans le registre (64 bits) ; les NaN résultats sont canoniques.
  **Oracles** `run_fpu.py N seed` (arithmétique, conversions, tous modes d'arrondi, valeurs spéciales, 4 x 1 200 cas) et `run_fpu2.py N seed` (pile, `LDSFP`/`STDFP` dans tous les modes d'adressage dont `,X++`,
  `PSH*`/`PUL*`, branchements sur drapeaux, 2 x 900 cas) : voir le tableau. **`soc63f09` exige 2 cœurs et un FPU partagé** (`--ncpus 2 --fpu shared`, valeurs par défaut) : avec 1 cœur ou `by-core` la
  première opération FPU ne rend jamais la main.
- **2026-11-11 : `hello world` complet** : `m6809-unknown-elf-gcc -m63f09hf -msoc -Os hello.c` (`puts` et `printf("%d + %d = %d\n")` de newlib) s'affiche sur l'ACIA0 (`Hello, world!` / `40 + 2 = 42`),
  54 882 octets de code ; en `-m63f09` seul le lien échoue (la ROM de 64 Ko déborde de 5 671 octets : libgcc en virgule flottante logicielle).
- **2026-11-11 : entrée de l'ACIA par un tube et interruption de réception** (`m63f09_acia.c`) : SCP ne scrute la console que si stdin est un terminal (`sim_poll_kbd`) ; le modèle lit lui-même un stdin qui n'en est pas un
  (`poll()` puis `read`, la fin de l'entrée est mémorisée ; la commande `SEND` de SCP continue de marcher). Un caractère n'est pris que si le récepteur a été lu, puis le suivant attend la durée d'un caractère. L'interruption
  de l'ACIA0 est **EIRQ23**, celle de l'ACIA1 EIRQ22 (`SoC.vhd`), niveau actif tant que `(RIE et RDRF) ou (TIE et TDRE)` (drapeau du registre d'état) ; vecteur `$FFFFFFEE` pour EIRQ23. `run_acia.py`.
  **Piège** : après un `reset` le diviseur vaut `$FFFF` (environ 23 bauds) : un programme qui ne le programme pas voit un caractère toutes les 0,4 s de temps simulé.
- **2026-11-17 : DMA 63F44** (`m63f09_dma.c`, nouveau périphérique `DMA`) : modèle fonctionnel du VHDL `63F44.vhd` (écrit le 2026-11-17, testé par `regress/proto/dma/tb_dma.vhd`) et du chapitre « Le DMA 63F44 » du manuel.
  Pages décodées par `SoC.vhd` depuis le 2026-11-17 : contrôle `$FFFE8000`, canal c à `$FFFE7000 - c x $1000` (4 canaux d'E/S). Registres, validation au GO contre les deux fenêtres (causes 7 > 3 > 1 > 2 ; 4 pour un
  chaînage invalide), modes d'adresse incrément/décrément/fixe, blocs de 512 octets en tourniquet (mode rafale : tout d'un coup), chaînage par registres d'ombre, ABORT (cause 6), RESET, acquittement par la lecture de STATE :
  ceux du VHDL. **Écarts voulus** : copie octet par octet (le RTL déplace des mots de 64 bits avec masque : même résultat sauf recouvrement à moins de 8 octets en incrément/incrément, que le RTL laisse indéfini) ; pas de
  cache donc pas de messages `INV_*` ; durée d'un bloc estimée, non mesurée ; seule la mémoire externe répond (ROM, RAM interne, périphériques : erreur de bus, cause 5). La sortie d'interruption est EIRQ15 (vecteur `$FFFFFFDE`, défaut du modèle) :
  `DEPOSIT DMA IRQLINE n` la déplace sur la ligne EIRQn du cœur 0 (255 = aucune). Le côté maître du DMA est relié au bus de 64 bits depuis l'installation du 2026-11-30 (avant : erreur de bus à chaque requête). `63F09/tests/run_dma.py` : 19 / 19 (copies alignée, non alignée, décrément, fixe, rafale, causes 1 2 3 5 7, abandon,
  deux canaux, chaînage valide et invalide, interruption acquittée par la lecture), contrôle négatif vérifié ; sans référence RTL (le banc `soc63f09` n'a pas encore le DMA).
- **2026-11-17 : MMU 63F29** (`m63f09_mmu.c`, périphérique `MMU`, une par cœur) : modèle fonctionnel de `63F29.vhd` (les commentaires de l'architecture sont la spécification). 4 anneaux de 64 entrées (étiquette = page logique,
  charge utile : 27 toujours mappée, 26 X, 25 W, 24 R, 23-0 page physique), registres à `$FFFD0000 + $1000 x cœur` (RING, FUSE, STATUS, MAXRING, TAG_STAGING, nombre d'entrées, flux plat des étiquettes `$100`, âges `$600`, charges
  utiles `$800`), commit à l'écriture du dernier octet = écriture de l'entrée dans l'entrée choisie par le matériel (même étiquette, sinon libre, sinon la plus ancienne non toujours mappée), échec de validation = STATUS(6),
  vieillissement LRU, fautes (non mappé 1, exécution 2, écriture 4, lecture 8, étiquette en double : STATUS(7)), fenêtre de registres de sa propre MMU jamais traduite. Dans l'interpréteur (`m63f09_exec.c`) : chemin rapide intact tant que
  RING, CURRENT_RING et FUSE n'ont jamais été touchés (`m63f09_mmu_active`) ; sinon chaque accès est traduit, une faute positionne `STOP_PF_INT`, **les registres sont restaurés** depuis la copie faite avant l'instruction et le TRAP est pris
  (MD IE = DZ = 1, trame complète dont le PC est l'instruction : RTI la rejoue). Une faute pendant la livraison (pile ou vecteur non mappé) prend le vecteur NMI, la troisième arrête le simulateur (`Third page fault in a row`, le
  matériel réinitialise le cœur et la MMU) ; `PAGEFAULT_NEST` : RTI d'une trame de faute le décrémente. Une prise de vecteur entre en anneau 0 (RING(1:0) et CURRENT_RING forcés à 0) et cherche le vecteur dans l'anneau 0.
  **FUSE** : compte des **cycles de bus**, pas des instructions. L'anneau qui traduit (CURRENT_RING) ne suit RING(1:0) que lorsque FUSE vaut 0, et les lignes d'interruption sont masquées tant qu'il ne vaut pas 0. Écrit en ring 0
  seulement, au dernier cycle de l'instruction qui l'écrit, et l'écriture l'emporte sur la décrémentation de ce cycle : écrit k au cycle Tw, FUSE vaut k au début du cycle Tw + 1 et 0 au début du cycle Tw + k + 1, qui est le premier
  traduit dans le nouvel anneau. Le simulateur compte les cycles de chaque instruction avec ceux de la table ; le premier octet lu est le cycle 1, un accès de donnée est placé dans le dernier cycle. Exact aux frontières d'instruction
  (`JMP` : 2 + 7 + 6 cycles après l'écriture de FUSE, `mmuU1.asm`) et pour `RTI` (opcode dans l'ancien anneau, trame dépilée dans le nouveau, FUSE = 10 : `LDA #` 2 + `STA` 7 + 1) ; **approximatif pour une bascule au milieu d'une longue
  instruction** (une instruction qui lit puis écrit, `TFM`...). Une lecture de FUSE rend la valeur restante.
  **Correction de l'interpréteur** : `wrn` écrivait l'octet de poids faible en premier ; le cœur écrit le poids fort d'abord (la MMU valide une entrée à l'octet 3, le DMA prend un compte à son dernier octet) : corrigé, `run_isa` 613 / 613.
  **Validation** : `run_mmu_exp.py` rejoue les 13 programmes `~/vhdl/63F09/regress/asm/mmu*.asm` (générés par `proto/mmu_test/gen_mmu2.py`, valeurs attendues = modèle Python vérifié contre la simulation VHDL) : 0 écart sur 8 000 valeurs
  (âges LRU, éviction, flux de tags, STATUS...). `run_mmu.py` : balayage de FUSE de 0 à 80 (B = octets de la glissière exécutés dans l'anneau 1, attendu par le calcul ci-dessus), `RTI` retour en anneau 1, trois fautes de page rejouées après
  réparation par le gestionnaire ; auto-contrôle, tout passe. **Comparaison avec l'émulateur RTL `soc63f09`** (`run_mmu.py --rtl`, `--ncpus 1` depuis la correction du BAC, émulateur recompilé le 2026-11-17 à 19:15 ; il fallait `--ncpus 2` avant) : les 34 cas donnent les mêmes octets, FUSE compris (balayage 0 à 80 identique au cycle près, RTI, fautes rejouées). Piège trouvé le 2026-11-17 : avec
  `--ncpus 1` la MMU reste en mode distant (`VM` = 1, `E_M` figé) et ne retient aucune écriture. Cause : dans `63F81.vhd`, branche `SMP : if NCPUS = 1`, l'instance du DMC ne connecte pas `RUN_REQ`, `E_V`, `REM_RW_n`, `REM_E`, dont la valeur par défaut
  du port est `'1'` ; le générateur de l'émulateur met un port ouvert à 0 (même défaut que le port `CE` du FPU, révision 74 de binutils-gdb), donc `VM <= not RUN_REQ` = 1 et `VM` ne retombe jamais (il faut `E_V` = 1). Le VHDL est correct (GHDL, Vivado) ;
  **corrigé le 2026-11-17** dans `rtl/63F81.vhd` (non commité) : `RUN_REQ => '1', E_V => '1', REM_RW_n => '1', REM_E => '1'` écrits explicitement dans cette instance ; émulateur régénéré : `--ncpus 1` donne les mêmes octets que SIMH sur les 34 cas. `mmuU1.asm` de `regress` suppose la valeur par défaut. **Non modélisé** : le micro-TLB (aide de timing), l'accès distant à la MMU d'un cœur arrêté, les attentes de lecture des registres, la ROM écrite par
  `mmuU1` (pile mappée sur une page de ROM : `set cpu romwr`), le temps d'un CWAI/SYNC dans le compte de FUSE ; un NMI relâché pendant FUSE n'est pas perdu (la ligne est mémorisée).
- **2026-11-18 : `FAULT_ADDR` (MMU, base+8..11)** : registre en lecture seule de 32 bits, l'adresse logique de l'octet qui a échoué, chargé au même événement que STATUS(5:0) (`m->faddr = la` dans `m63f09_mmu_xlate`, registre `FAULTADDR0`) ; `INDIRECTIONS` passe de base+8 à base+12, réservé à partir de base+13. Même changement dans `63F29.vhd` (rtl/, non commité). Test `run_mmu.py pf` : les trois fautes (lecture non mappée `$00005000`, écriture refusée `$00006000`, exécution refusée `$00007000`) et `INDIRECTIONS` en +12 ; SIMH et l'émulateur RTL régénéré donnent les mêmes octets (`run_mmu.py --rtl`, variable `SOC63F09` pour désigner l'émulateur à utiliser) ; l'ancien émulateur donne la différence attendue.
- **2026-11-19 : indexé à échelle `R*n,B`** (63F09 seul ; `m63f09_exec.c` `indexed_ea`, case `0x0f`, et `m63f09_dis.c` `print_indexed`) : postoctet `%1RR01111` suivi d'un octet `S I sss rrr` (S signé, I indirect, échelle 1/2/4/8/16, registre A B E F D W Q V ; disposition de `INDEXED_POSTBYTE_STATE` du prototype VHDL, voir `binutils-gdb/CLAUDE.md` révision 85). `[n]` (bit I à 1) est inchangé ; hors 63F09 ou échelle 5-7 : TRAP. La base n'est pas modifiée. Désassembleur : même syntaxe que binutils (`D*4,X`, `D(U)*16,U`, `[V*8,S]`). **Validé** : `63F09/tests/run_idx.py` (génère 1985 cas par `tests/idx/gen_idx.py`, programme `idx/idx_main.c` qui compare sur la cible) : `OK 000007C1 checks, 00000000` sur le simulateur ET sur `soc63f09` régénéré depuis le prototype (variable `EMU`) ; octet d'échelle invalide : TRAP vectoré ; `check_dis.py` : `vq_index.s` identique à `objdump` (seul `pseudo_data.s` diffère, comme avant). Non commité.
- **2026-11-30 : SoC complet**, chaque ajout comparé à l'émulateur RTL de l'arbre privé `amc_win_20261129` (`soc63f09.win9`) :
  - **SMP et BAC** (`m63f09_bac.c`) : 1 à 8 cœurs (`SET CPU CORES=n`, 2 par défaut, `SHOW CPU STATE`), entrelacement instruction par instruction (le cœur démarré le moins avancé), `LOCK`/`UNLOCK` (seul le détenteur tourne), registres 0 à 31
    (configuration, cœur courant, masques d'affectation, information, vitesse), routage des lignes à l'activation (premier cœur démarré autorisé après le dernier servi). `run_smp.py` : compteur sous `LOCK` `$07D0`, sans `$03E9`, registres,
    routage d'EIRQ23, chien de garde : identiques au RTL.
  - **Défaut de SCP contourné** (`sim_instr`) : avec `sim_interval < 0` à l'appel de `sim_process_event`, `scp.c` avance le temps jusqu'à l'événement suivant même s'il n'est pas échu ; la dette est maintenant reportée sur l'intervalle suivant.
  - **PTM 63F40** (`m63f09_ptm.c`, PTM0 `$FFFED000` EIRQ21, PTM1 `+8` EIRQ20) : `run_ptm.py` 16 valeurs identiques au RTL à 1 près. Défaut du VHDL trouvé (RELOAD et remise à zéro logicielle forçaient la bascule `SET_IRQ`), **corrigé dans `rtl/63F40.vhd`** ; le simulateur suit le comportement corrigé.
  - **Chien de garde 63F46** (`m63f09_wdg.c`, `$FFFE9000`) : remise à zéro du SoC, RAM conservée, `ACT` à 1 après ; identique au RTL.
  - **Moteur et magasin de contextes** (`m63f09_mmu.c`) : commandes de `CTX_CMD`, `CTX_STATUS`, recherche en arrière-plan, `SPILL`/`FILL` par le canal de contextes du DMA (image de 512 octets gros-boutiste), 256 emplacements
    (`SET MMU SLOTS=n`) ; `run_ctxeng.py` : 32 octets d'état et l'image identiques au RTL. Carte : registres `PAYLOAD` `$010`-`$01F` toujours ; fenêtres `$100`-`$FFF` (`LEGACY_WINDOWS`) **absentes par défaut**, comme
    dans le SoC (`63F29.vhd` 1.34, 2026-11-21) ; `SET MMU LEGACY` les ajoute (utilisé par `run_mmu_exp.py`, dont les programmes de `regress` en dépendent). Le défaut a été `LEGACY` jusqu'au 2026-12-23 : un programme
    écrit pour les fenêtres marchait dans SIMH et pas sur le matériel.
  - **SLEEP** (BAC, registres base+32 à +43 acceptés par le propriétaire, `TDIV` en bit 7 de `WAKE_MASK`) : modes 1 à 3, figement des périphériques en modes 2-3, reverrouillage (`SET BAC RELOCK=us`), sources du masque,
    broches par `SET BAC ASSERT=` / `RELEASE=` ; `run_sleep.py [--rtl]` (`sleep.s`, `sleep2.s`, `sync.s`). Le VHDL est écrit et installé dans `rtl/` (`binutils-gdb/CLAUDE.md` révision 108) ; SIMH et RTL concordent.
  - **PIA 63F21** (`m63f09_pia.c`, un périphérique `PIA` à cinq unités, `$FFFEF000 + 2n`, EIRQ19-16 et EIRQ8) : registres, drapeaux de `C1`/`C2`, interruption,
    modes de `C2` (sortie, dialogue ; l'impulsion du mode 101 est comptée, `C2` reste à 1) ; broches par `SET PIAn PINS=`/`C1=`/`C2=`. `run_pia.py --rtl` : 13 valeurs
    identiques au RTL, `C1`/`C2` pilotés par `--pins` en suivant la phase affichée sur `PA3`-`PA0`.
  - **Page de contrôle de l'AMC** (`m63f09_amc.c`, `$FFFE1000`) : quatre fenêtres, copies d'ombre, `LINK_STATUS`/`LINK_CTRL` (`LINK_EN` reste à 0 ; **bit 2 = ACIA1 vers son port extérieur**, voir ci-dessous) ; aiguillage des accès
    externes (`map_byte`, `m63f09_read8`/`write8` de `m63f09_cpu.c`, donc aussi le DMA) : fenêtre octet vers les mémoires `SET AMC EXT8=BASE:SIZE`, sans mémoire `$FF` et
    écriture perdue (comme le RTL) ; fenêtre `W64` ou hors fenêtre vers `EXTMEM`. `run_amc.py --rtl` : 17 octets identiques. Non modélisés : `ATT`, `B8`, le temps.
  - **NOR du côté octet** (`m63f09_amc.c`, une seule, `SET AMC NOR=BASE:SIZE`, `NORFILE=`, `NORPROG=`, `NORERASE=`) : modèle de l'émulateur (`src/soc/nor.c`, `--nor`) :
    commandes AMD, CFI, identification, programmation (n'efface aucun bit), effacement de secteur et de la puce, état `DQ7`/`DQ6`/`DQ3` pendant une opération, fichier relu
    et réécrit ; temps = celui du système. `run_nor.py --rtl` (programme C `tests/nor/nor.c`, celui de `amc_win_20261129/test`) : 9 contrôles, mêmes verdicts que le RTL,
    signature présente dans le fichier.
  - **SPI 63F52 et ses esclaves** (`m63f09_spi.c`, `$FFFEC000`, EIRQ13) : maître seulement (le mode esclave ne fait rien : il faut un maître extérieur) ; diviseur, double
    tampon d'émission (un octet en attente est remplacé), octet reçu pendant que `DR` est levé (gardé, `DR` remonte), interruption ; durée d'un octet `(16 + CPHA) x (D + 1) + 2`
    périodes de `PERCLK`. Esclaves sur des lignes `SS` **provisoires** (`SET SPI MRAM=1`, `RTC=2`, `ECHO=none`, la carte n'existe pas) : esclave d'essai de l'émulateur
    (`--spi-slave`), **MRAM MR25H256A** (commandes, `WEL`, `BP`, `SRWD`/`WP`, sommeil, retour à 0 en haut de la mémoire, `MRAMFILE`), **RTC RX4111CE** (mode + adresse sur le premier
    octet, banques 1-7, calendrier BCD 2000-2099, semaine en un bit par jour, `STOP`, `VLF`, 64 octets de RAM). **Horloge réelle** (demande du propriétaire : une heure du
    simulateur = une heure réelle) : heure locale de l'hôte lue à chaque accès (avec sa fraction de seconde), décalée de l'heure écrite par le programme ou posée par
    `RTCTIME=AAMMJJhhmmss` / `RTCLOST` (repart du 2000-01-01, `VLF` = 1) ; par défaut la date et l'heure du jour.
    Non modélisés pour la RTC : alarme, minuterie, interruption de mise à jour, `/INT`, horodatages, `FOUT`. **La broche `CE` de la RX4111CE est active au niveau haut** : le modèle
    la sélectionne par sa ligne `SS` à 0 (inverseur supposé sur la carte). `run_spi.py --rtl` : moteur identique au RTL sauf l'octet 5, **défaut probable du RTL** : la lecture de
    l'octet de poids faible du diviseur (`DIV` = 1, `+1`) rend le registre d'état (`$40`) au lieu de l'octet, car `63F52.vhd` remet `DIV` à 0 à la chute de `E` de cette lecture et
    le multiplexeur de lecture change à ce front (même famille que le FIFO de l'ACIA corrigé le 2026-11-21 ; signalé au propriétaire, `rtl/` non modifié) ; MRAM et RTC
    contrôlées par le simulateur seul (l'émulateur n'en a pas de modèle).
    **Défaut corrigé dans `rtl/63F52.vhd` le 2026-11-30** (demande du propriétaire) : le multiplexeur de lecture garde la vue du diviseur jusqu'à la montée de `E` qui suit la lecture
    (`DIVRD_TOG`/`DIVRD_SEEN`) ; émulateur régénéré : `run_spi.py --rtl` identique, octet 5 compris.
  - **TWI 63F54** (`m63f09_twi.c`, `$FFFEB000`, EIRQ12) : moteur modélisé commande par commande, au niveau des octets du bus (`START`, octet suivant, `START` répété,
    `STOP` seul, `MACK` qui tient l'horloge jusqu'à la lecture, 10 bits, `AERR` et `STOP` automatique, `RST`) ; durées par phases de `D + 1` périodes de `PERCLK`.
    EEPROM I2C de l'émulateur (`--twi-eeprom`) : `SET TWI EEPROM=hh|NONE`, `EEPROMPAGE=`, `EEPROMWR=`, `EEPROMFILE=`. `run_twi.py --rtl` : `twi.s` (17 octets) et
    `twi10.s` (10 bits) identiques au RTL. Non modélisés : l'étirement d'horloge par un esclave, l'arbitrage, les codes d'état fins pendant un octet.
  - **PS/2 63F20** (`m63f09_ps2.c`, `$FFFE2000`, EIRQ10) : deux voies (FIFO de 16), trame de 880 us par octet du périphérique, envoi vers le périphérique
    200 us + 880 us, `TXERR` après 21,8 ms sans périphérique ; clavier (jeu 2, US) et souris qui répondent à leurs commandes et se taisent tant que `EN` = 0.
    `SET PS2 KEYBOARD|NOKEYBOARD|MOUSE[=dx:dy:b]|NOMOUSE|CONSOLE|NOCONSOLE|KEYS=texte|KBBYTES=hh:hh`. `run_ps2.py --rtl` : `ps2.s` (sans périphérique) identique au
    RTL **après une attente ajoutée après `CLR`** (dans le RTL la remise à zéro traverse vers `SYSCLK` et revient : la lecture qui suit immédiatement voit encore
    l'ancien état ; écart de délai, pas de fonction) ; `ps2dev.s` (commandes, touches injectées par le script à des points d'arrêt, paquet de souris) : simulateur seul.
  - **Ethernet 63F62** (`m63f09_eth.c`, `$FFFE0000`, 64 adresses, EIRQ9) : registres, tampons (32 Ko et 128 descripteurs en réception, 8 Ko et 16 en émission), filtre,
    compteurs saturants, registre de maintien des valeurs de 16 bits, `RESET`, PHY de l'émulateur (registres `$3100`, `$786D`, `$2000`, `$A140`, toute adresse,
    25,8 us par accès) ; une trame occupe la ligne (8 + max(L, 60) + 4 + 12) x 80 ns (x 10 avec `SPEED10`). Derrière le PHY : rien, `SET ETH LOOP`, ou
    `ATTACH ETH nat:` (`sim_ether`, slirp ; le `makefile` met `NETWORK_USEFUL` pour `m63f09`). `run_eth.py --rtl` : `eth.s` (66 octets) identique à `soc63f09 --eth-loop` ;
    `arp.s` : requête ARP vers 10.0.2.2 par le NAT, la réponse revient (64 octets).
  - **I2S 63F35** (`m63f09_i2s.c`, `$FFFE3000`, EIRQ11) : FIFO de 4096 octets, seuils, `TXUNDER`/`RXOVER`, préchargement de l'échantillon suivant, démarrage et arrêt des
    horloges en fin de trame ; modèle par tranche de 32 bits (64 BCLK par trame), `F` = `SYSCLK` 24 MHz (`I2S_AUDIO_CLK = false` du SoC) ou `SET I2S AUDIOCLK`. Sorties :
    `SET I2S PLAY[="commande"]` (tube vers `pacat` par défaut, `{FORMAT}`/`{RATE}` remplacés ; le tube plein freine le simulateur au rythme du son), `ATTACH I2S f.wav`.
    Entrées : `SET I2S LOOP`, `SET I2S INFILE=`, sinon des zéros. Mode esclave non modélisé. `run_i2s.py --rtl` : `i2s.s` (19 octets, DIV = 0) identique au RTL
    (attente ajoutée après `CLRERR`, même écart de délai que `CLR` du PS/2) ;
    `i2sloop.s` (rebouclage, WAV, tube) : simulateur seul.
  - **Défaut commun corrigé** : les routines `SHOW` à `MTAB_NMO` de tous les périphériques ajoutés le 2026-11-30 n'écrivaient pas de fin de ligne (SCP n'en ajoute pas pour ces
    modificateurs).
  - **Terminaux telnet** (2026-11-30) : `ATTACH ACIA0 port` / `ATTACH ACIA1 port` (`sim_tmxr`, une ligne par ACIA, `DEV_MUX`) ; débit
    programmé gardé dans les deux sens (un caractère reçu seulement quand le récepteur est vide, les autres attendent dans le tampon de
    la connexion) ; ACIA0 attachée : la console reste à SCP (scrutée pour Ctrl-E et `SET PS2 CONSOLE`, les touches ne vont plus à
    l'ACIA) ; l'ACIA1 a maintenant une unité de scrutation ; `SHOW ACIAn CONNECTIONS|STATISTICS`, `SET ACIAn DISCONNECT`. Essai
    `run_telnet.py` (`acia/echo.s`). Un caractère reçu pendant un sommeil de mode 2 ou 3 réveille le SoC et se perd (ACIA1 : bit 3).
  - **Multiplexeur de l'ACIA1** (propriétaire, 2026-12-01 ; bit 2 de `LINK_CTRL`, `$FFFE1021`, commit `dec408c3`) : 0 (valeur au reset) = l'ACIA1 va vers
    le compagnon, 1 = vers son port extérieur. Le compagnon n'est pas simulé : bit à 0, un caractère envoyé par l'ACIA1 est perdu et rien n'est reçu (ce qui arrive sur la
    connexion `ATTACH ACIA1` est jeté) ; bit à 1, `ATTACH ACIA1 port` se comporte comme avant. **Changement de comportement** : un programme qui utilisait l'ACIA1
    attachée doit maintenant mettre le bit à 1. Fonction `m63f09_acia1_ext()` (`m63f09_amc.c`, déclarée dans `m63f09_defs.h`). Le RTL : arbre privé
    `work_63f09/acia1_mux_20261201` (pas encore dans le `rtl/` du propriétaire) ; même relecture du bit (`$04` puis `$00`) que l'émulateur RTL avec `--acia1-ext`.
    `run_amc.py` et `run_acia.py` inchangés et verts.
  - **Mémoire externe à sa vraie place** (remarque du propriétaire) : `SET CPU EXTMEM=n` la met à `$0:0000:0000` ; `SET CPU EXTBASE=hex` la déplace (les essais, qui
    tournent sans MMU, mettent `F00000000`, là où lit un cœur sans MMU) ; `LOAD -P` charge un ELF à ses adresses physiques au-dessous de 4 Go (programme de la mémoire
    externe que la MMU placera). L'émulateur RTL garde `--ext 0xF00000000:...` par défaut (même commodité d'essai).
  - `run_prog.py` (programmes `dir_*` de `regress`) : non comparable, ces programmes tournent en boucle pendant une durée fixe et l'instantané dépend de la vitesse de chaque cœur.
- Reste à faire de M1 : voir la section suivante.

## M1 : état et reste à faire (2026-11-11)

**Définition retenue de M1** : le jeu d'instructions du 63F09 (6809, 6309, 63F09 32 bits **et FPU**), les exceptions et la console série, validés par des oracles contre `soc63f09` (l'émulateur RTL)
quand le RTL peut les jouer. **M1 est fonctionnellement terminé** : les 546 mnémoniques sont exécutés et `hello world` s'affiche. La MMU est venue ensuite (jalon M3, 2026-11-17) ; le SMP reste à faire (M5).

### Fait et validé (lancer depuis la racine de l'arbre : `python3 63F09/tests/<script>`, ou `63F09/tests/run_all.sh`)

| Oracle | Contenu | Cas identiques à `soc63f09` |
|---|---|---|
| `run_isa.py` | jeu de base : ALU 8/16/32 bits, chargements/stockages, branchements, `LEA`, `TFR`/`EXG`, registre-registre, `PSH`/`PUL`, `TFM`, bit-transfer, `OIM`..., `MULD`/`DIVD`/`DIVQ`, appels | 613 / 613 |
| `run_wide.py` | `MULDU` `MULQ` `MULQU` `MULO` `MULOU` `DIVDU` `DIVQU` `DIVO` `DIVOU` (4 formes d'adressage) | 320 / 320 |
| `run_shn.py` | décalages et rotations de n bits, 12 registres et l'octet en mémoire | 1 920 / 1 920 |
| `run_misc.py` | `LDDP` `LDDS` `STDP` `STDS` `SEXV` `ENI` `DII` `LOCK` `UNLOCK` | 176 / 176 |
| `run_exc.py` | `SWI` `SWI2` `SWI3` `RTI`, divisions par zéro (trame, MD, drapeaux) ; + 54 `TRAP` illégaux sans référence RTL | 24 / 24 (+ 54 contrôlés) |
| `run_fpu.py` | opérations arithmétiques, comparaisons, conversions, arrondis, valeurs spéciales (seeds 1 à 4) | voir la fin du fichier (résultats du jour) |
| `run_fpu2.py` | pile FPU, `LDSFP`... tous modes, `PSH*FP`/`PUL*FP`, `TFROFP`/`TFRFPO`, branchements FPU | voir la fin du fichier |
| `gen_tfmcc.py` | CC juste après `TFM` | 80 / 80 |
| `check_dis.py` | désassembleur contre `objdump` (36 fichiers `test/*.s` de binutils) | 35 / 36 (le 36e : échec d'`objdump` lui-même) |
| `run_exc16.py` | 6809/6309 : `SWI` x3, `RTI`, `FIRQ` (sans référence RTL : un cœur 16 bits ne voit que la ROM) | auto-contrôle, OK |
| `run_irq.py` | lignes IRQ/FIRQ/NMI/EIRQ, `CWAI`, `SYNC` (pilotées par script) | auto-contrôle, 7 / 7 |
| `run_acia.py` | ACIA0 : entrée par un tube sur stdin (écho par scrutation) et interruption de réception sur EIRQ23 (écho par le gestionnaire) | auto-contrôle, 2 / 2 |
| `run_mmu.py` | MMU : FUSE (0 à 80 cycles), RTI vers un autre anneau, fautes de page rejouées | auto-contrôle, 34 / 34 |
| `run_mmu_exp.py` | MMU : 13 programmes de `regress/asm` contre leurs `.exp` (modèle Python) | 0 écart |
| `run_comp_dbg.py` | maître de mise au point 63F99 du compagnon sur l'ACIA1 (`LINK_CTRL` bit 2 = 0), trames de `tools/cp_proto.py` | auto-contrôle, 18 / 18 |
| `run_dma.py` | DMA 63F44 : copies (alignée, non alignée, décrément, fixe, rafale), causes d'erreur, abandon, canaux multiples, chaînage, interruption | auto-contrôle, 19 / 19 |
| `run_smp.py` | BAC et deux cœurs : `LOCK`, registres, routage des interruptions, chien de garde | identiques (`--rtl`) |
| `run_ptm.py` | PTM 63F40 : registre de transfert, modes, prédiviseur, interruption | 16 / 16 à 1 près (`--rtl`) |
| `run_ctxeng.py` | moteur et magasin de contextes, `SPILL`/`FILL` | identiques (`--rtl`) |
| `run_sleep.py` | SLEEP (modes, minuterie, masque, reverrouillage) et `SYNC` après des interruptions masquées | identiques (`--rtl`, `sleep.s` et `sync.s`) |
| `run_oqvw.py` | arithmétique sur W, Q, V, O (tous les modes) et `SEXW` ; pas de `,R+` `,R++` `,-R` `,--R` et `[,R++]` `[,--R]` sur 1, 2, 4 et 8 octets (X, Y, U) ; `PSHS`/`PSHU`/`PULS`/`PULU` avec DS, V, E, F, W, Q, O | 1 784 / 1 784 (RTL du 2026-12-01, après correction de `ASLV`/`LSLV`, `BITW` direct, `ADDV`... direct) |

Mesuré : **43 MIPS** sur une boucle serrée. Programmes GCC exécutés : `gcc-16.2.0/test/soc_hello.c` (`counter = $61`, comme `soc63f09`), `newlib_hello` (`iprintf`), `hello.c` complet (`puts` + `printf`).

**Écarts RTL/manuel reproduits** (macros en tête de `m63f09_exec.c`) : `M63_RTL_ADCR8_NO_CARRY` = 0 (VHDL corrigé le 2026-11-10) ; `M63_RTL_TFM_LOADS_CC` = 1 (accepté par le propriétaire).

### Reste à faire (hors M1)

1. **Non vérifié contre le RTL** : le PC empilé par un `TRAP` d'instruction illégale (la simulation RTL s'arrête dans `ERROR_STATE`) ; la trame `FIRQ`/`IRQ` d'un cœur 16 bits (impossible sur le banc) ; les lignes d'interruption
   (jouables avec `soc63f09 --pins`, socket Unix) ; `SYNC` avec une interruption non masquée (le délai de 3 cycles de la ligne n'est pas modélisé) ; les cas rares de `RMM` pour `FMADD`... en double et
   les conversions `CVTD2S` (les égalités exactes sont traitées pour +, -, *, / et les conversions entières, pas pour les FMA en double) ; `DIVD`/`DIVQ` en mode 16 bits (règle du manuel).
2. **Périphériques** : tous présents depuis le 2026-11-30 (ACIA0/1, PTM0/1, PIA0-4, chien de garde, BAC (SMP, SLEEP), DMA, MMU et moteur de contextes, page de l'AMC
   (fenêtres), NOR du côté octet, SPI (maître) avec la MRAM et la RTC, TWI avec une EEPROM, PS/2, Ethernet, I2S). Manquent : modes esclaves du SPI et de l'I2S ;
   alarme, minuterie et horodatages de la RTC ; `KEEP_ETH` et l'arrêt de `ETHCLK`/`SYSCLK` pendant les sommeils pour l'Ethernet et l'I2S.
3. **SMP** : fait (2026-11-30). **Entrelacement par accès au bus** (2026-11-30, demande du propriétaire : voir les défauts d'atomicité et de
   mutex) : `SET CPU INTERLEAVE=INSTRUCTION` (défaut, entre deux instructions) | `ACCESS` (avant chaque octet lu ou écrit, le cœur le plus en
   retard continue : ordre du bus, cœurs à quelques cycles l'un de l'autre) | `RANDOM` (tirage, `SET CPU SEED=n`, repris à chaque reset :
   reproductible). Un contexte par cœur (`m63f09_co.c`, `ucontext`, un seul actif à la fois) ; `bus_yield` dans `rd8k`/`wr8` de
   `m63f09_exec.c` sauve et restaure `trap_pc`, `trap_cause`, `m63f09_stall`, `m63f09_why` ; à tout arrêt les instructions commencées sont
   terminées (`m63f09_co_drain`). `run_interleave.py` : `tear.s` (lectures coupées : 114 à 145 sur 2000 sans `LOCK` en `RANDOM`, 0 avec) et
   `lock.s` (`$07D0` avec `LOCK`, `$047D`/`$0472`/... sans, même graine = même résultat). `ACCESS` ne montre pas les lectures coupées de
   `tear.s` (déphasage fixe de deux boucles régulières) : c'est `RANDOM` qui explore. Aide aux essais : la variable d'environnement
   `M63F09_INTERLEAVE=ACCESS` ou `RANDOM[:graine]` donne le mode par défaut (toute la suite a été rejouée ainsi).
4. **Validations** : faites le 2026-12-01 (`run_oqvw.py`, 1 784 cas). Le simulateur était juste partout ; l'oracle a trouvé trois défauts de
   décodage du VHDL, corrigés dans `rtl/63F09.vhd` (non commité) : `ASLV`/`LSLV` calculaient les drapeaux sur 16 bits (`ALU_WIDTH_16`),
   `BITW` direct lisait l'octet d'adresse comme une donnée (`IMMEDIATE8` au lieu de `DIRECT8`), `ADDV`/`SUBV`/`CMPV`/`ADCV`/`SBCV` direct ne
   lisaient qu'un octet de l'opérande (`DIRECT8_MODE_READ_STATE` au lieu de `DIRECT32_MODE_READ_STATE`). **Référence RTL** : `run_all.sh`
   exporte `SOC63F09` = l'émulateur construit depuis `rtl/` (`~/cvs/gcc/work_63f09/install_20261130/soc63f09.rtl`) ; jusque-là les oracles
   comparaient à l'émulateur du 18 novembre (`63F09-emulator/build`), qui ne voyait pas les changements du DMC faits depuis : `run_isa`
   contre le RTL actuel a révélé un défaut de lecture anticipée du DMC (8 cas, l'octet précédent servi pour l'adresse suivante), corrigé
   dans `rtl/63F41.vhd` (CVS 1.52) ; décodage commité en 1.66 ; voir binutils `CLAUDE.md` révision 114. Table des opcodes régénérée
   (`tools/gen_optab.py`) : cycles de `ADDV`... direct (7) et `BITW` direct (5), et ceux de la révision 103 de binutils.
5. **Temps** : `sim_interval` est décrémenté du minimum de cycles de la table ; pas de `FUSE`, pas de cache DMC, pas de contention de bus ; les instructions FPU utilisent les cycles de la table (mesurés en RTL).
6. **Outillage** : fait le 2026-11-30 : `SET CPU HISTORY=n` / `SHOW CPU HISTORY[=n]` (cœur, cycles, PC, registres après l'instruction,
   instruction lue avant), message d'arrêt avec le cœur, le PC et l'instruction (`sim_vm_fprint_stopped`), `EXAMINE -V` = adresse logique du
   cœur 0 (MMU traversée sans effet de bord : `m63f09_mmu_peek`, mémoire seulement), `STEP n` compte des instructions (SCP comptait des cycles).
   Choix du cœur affiché fait le 2026-12-01 : `SET CPU VIEW=n|AUTO` ; les registres du CPU de SCP pointent vers une copie (`vshadow`)
   des registres du cœur affiché, rafraîchie à chaque arrêt, au reset, après `LOAD`, après `SET BAC ASSERT/RELEASE` et après une
   session gdb ; au départ de la simulation, seuls les registres changés par `DEPOSIT` (copie différente de `vsnap`) retournent au
   cœur (`view_in`), pour ne pas écraser ce qu'un chargeur, le BAC ou gdb ont changé. `EXAMINE -V` et le désassembleur suivent le
   cœur affiché. Traces par périphérique faites le même jour : `m63f09_io_register` reçoit le `DEVICE` propriétaire, `cpu_reset` donne à
   tout périphérique sans `debflags` le drapeau `REG` (`M63_DBG_REG`) ; `m63f09_read8`/`m63f09_write8` tracent chaque accès à un registre
   (`io_trace` : cœur, PC, adresse, décalage, valeur). Exemple : `SET PTM0 DEBUG=REG`, `SET DEBUG STDOUT`.
7. **Performance** (2026-11-30, mesurée au profileur callgrind ; i9-10900F, un cœur) : boucle simple 15,6 -> **41 MIPS**, code compilé
   (`tests/bench/bench.c`, `-O2`) environ **33 MIPS** (objectif 43 : le circuit). Fait : (1) accès directs à la ROM et à la RAM interne quand
   la MMU ne traduit pas (`m63f09_fast_rd`/`m63f09_fast_wr`, `static inline` dans `m63f09_defs.h`) ; (2) `-O3 -flto` pour `m63f09` dans le
   `makefile` (les accesseurs des autres fichiers sont mis en ligne ; pas en `-O0`) ; (3) boucle rapide de `sim_instr` quand un seul cœur
   est candidat (sort à un événement dû, un point d'arrêt, un arrêt, une attente, ou un accès à un périphérique : `m63f09_io_count`,
   compté dans `m63f09_read8`/`m63f09_write8` hors mémoire) ; (4) pointeur de code dans `f8` (lié à l'adresse : un saut le rend inactif) ;
   (5) numéro de cœur `c->id` (évite une division). Registre `ICOUNT` (instructions exécutées). Reste : l'exécution elle-même (environ
   200 instructions d'hôte par instruction dans `step_inner`), l'ordonnanceur à plusieurs cœurs actifs, la MMU en service.
   **Lancement 930 -> 455 ms** (accord du propriétaire pour toucher `sim_timer.c`, fichier amont) : chronométré, `sim_os_ms_sleep_init`
   315 ms, étalonnage de la boucle de délai de la ROM 470-490 ms, résolution de l'horloge 100 ms. L'étalonnage de la ROM ne sert qu'aux
   VAX (`sim_rom_read_with_delay` : `vax_sysdev.c`, `vax630_sysdev.c`, `vax4xx_stddev.c`, `vax4nn_stddev.c`, `vax_va.c`) : il n'est plus
   fait dans `sim_timer_init` mais au premier appel de `sim_get_rom_delay_factor` ou de `sim_rom_read_with_delay` (même interface).

### Décisions ou informations attendues du propriétaire

- La carte de la **mémoire externe** (provisoirement en `0xF00000000`).
- Valeur de `MD(31:8)` au **reset** : le propriétaire a d'abord dit « comme le VHDL » (0, tout démasqué), puis a choisi l'option A
  (2026-11-30, « c'est une erreur de conception ») : `$FFFFFF`, toutes les EIRQ masquées jusqu'à `ENI` ou l'écriture du masque. Fait dans
  `rtl/63F09.vhd` (CVS 1.65, 2026-12-01). Dans le simulateur, macro `M63_RESET_IMASK` (`m63f09_cpu.c`) = `$FFFFFF`. Les essais qui
  prennent des EIRQ ouvrent le masque : `ENI` puis `ORCC #$50` juste après `LDMD` (`run_exc`, `run_acia`, `run_dma` : même état
  qu'avant, donc identiques sur l'ancien et le nouveau RTL), `ENI` dans la phase EIRQ3 de `run_irq` (une IRQ levée dès le départ serait
  sinon prise avant `LDS`), plus une phase « EIRQ3 masked at the reset » (contrôle négatif).
- `run_all.sh` n'affichait que la dernière ligne de chaque essai et ignorait son code de sortie : un échec au milieu d'un essai était
  caché par une dernière ligne OK. Depuis le 2026-12-01, un code non nul ajoute `EXIT n` et les lignes en échec. En relisant `RESET_STATE`, **`CC` au reset vaut `$D0` (E, F, I)** dans le VHDL
  (`RESET_CC`), le simulateur mettait `$50` (sans E) : corrigé, vérifié par lecture de `CC` après le reset sur `soc63f09` ($D0 des deux côtés).
  `V` n'est pas remis à zéro par le VHDL (indéfini à la mise sous tension) : 0 dans le simulateur.
- `SETDYN` (`$1805`) : **retiré** (décision du propriétaire, 2026-11-11), l'opcode est réservé et déclenche un `TRAP` (VHDL, binutils, A09, simulateur).
- `FMAX`/`FCMP`/`FSGNJ` sont choisis par le registre de mode d'arrondi : **comportement voulu** (propriétaire, 2026-11-11), à documenter avec tous les opcodes. `FMAX` donne le **minimum** sous `SETRNE` (valeur du reset), le maximum sous `SETRTZ`, 0 sans drapeau sinon.
- Les conversions flottant vers entier invalides **saturent**, comme le VHDL (`63F39.vhd` depuis le 2026-11-11, choix B du propriétaire ; « conforme au VHDL », rappel du 2026-12-01) : NaN (compté positif) et trop grand -> le plus grand entier, trop petit (-inf compris) -> le plus petit, négatif vers non signé -> 0 ; `NV` posé, `NX` effacé ; une valeur négative qui s'arrondit à 0 n'est pas invalide (0, `NX`). Résultats de 32 bits étendus par des zéros. `M63_RTL_F2I_INDEFINITE` = 0. Vérifié par `run_fpu_edge.py` contre l'émulateur de `rtl/` (variable `SOC63F09`). `LDSFP` étend par des zéros depuis la révision 70 de binutils.

## Règles de travail

- Répondre en français ; messages de commit en anglais, avec la ligne d'attribution habituelle.
- **Toujours demander avant de commiter** ; `master` est notre propre branche (on ne suit jamais l'amont) ; la branche `63f09` a été supprimée (2026-11-11). Les fins de ligne : l'index de l'amont stocke 430 fichiers en CRLF, `.gitattributes` impose LF : `git status` les montre modifiés ; ne jamais faire `git commit -a`, ajouter les fichiers par leur nom.
- Chaque nouveau fichier source du port porte la ligne de copyright « Dr. BERTRAND Joël » et Claude, ajoutée à la création.
- Ne pas modifier les fichiers amont sauf le `makefile` (quelques lignes), pour garder la fusion avec `simh/simh` simple. Exception
  acceptée par le propriétaire (2026-11-30) : `sim_timer.c`, étalonnage de la ROM rendu paresseux (une ligne retirée, trois ajoutées).
- Construire avec `echo n | make -j5 m63f09` : sans `echo n`, la question sur les paquets (`libpcre3-dev`/`libedit-dev`) bloque `make` en tâche de fond (vécu le
  2026-12-01, six heures perdues). Fichiers durables sous `~/cvs/gcc` (jamais dans `/tmp`).
- Un travail lourd à la fois ; ne pas lancer de simulation VHDL en parallèle d'une qualification en cours.

## Compagnon (M7, commencé le 2026-12-23)

Sources de vérité : les VHDL du compagnon (`work_63f09/compagnon_20261126/rtl`, installés dans `63F09CP`) et ses notes (`COMPAGNON.md`,
`63F45_SPEC.md`, `ETH.md`, `SATA.md`, `PCIE.md`, `ICAP.md`, `USB.md`). Présent avec `SET COMP ENABLE` (désactivé par défaut : le SoC sans
compagnon, `LINK_EN` reste à 0).

- **Fait** : le lien vu par l'AMC (`LINK_STATUS`, `LINK_CTRL` : RST_n et LINK_EN), la mémoire du compagnon (`SET COMP MEM=n`), les fentes de
  registres avec l'assemblage octet par octet (`m63f09_comp.c`), la fente 15, l'interruption sur la ligne IRQ ; le **63F45** (`m63f09_gfx.c`) :
  registres, mémoire d'image à `$D:0000:0000`, moteur 2D, écran dans une fenêtre SDL2 (`sim_video`), interruption de début de blanc vertical.
- **Fait aussi** : l'**Ethernet 63F63** (`m63f09_geth.c`, device `GETH`) : anneaux, dispersion-regroupement, sommes à l'émission et à la réception,
  TSO / USO, étiquette VLAN, filtre, regroupement des interruptions, compteurs, PAUSE reçue et demandée, MDIO (PHY à l'adresse 0) ;
  `ATTACH GETH nat:` (ou `tap:`, une carte) ou `SET GETH LOOP`. Non modélisés : amincissement des accusés et regroupement à la réception
  (registres gardés, trames livrées une à une), PAUSE automatique. Essai `tests/run_comp_eth.py` (74 contrôles en bouclage ; pas d'essai
  sur un réseau).
  Essais : `tests/run_comp.py`, `tests/run_comp_gfx.py`.
- **Fait aussi** : le **SATA 63F98** (`m63f09_sata.c`, device `SATA`, ports `SATA0` à `SATA3`, fentes 0, 4, 5, 6) : `ATTACH SATA0 fichier` (image brute,
  secteurs de 512 octets ; lien établi à 6 Gbit/s), registres et anneau de descripteurs (listes de tampons, `TRIM`, `IDENTIFY`, `FLUSH`,
  erreurs et journal), regroupement, perte du lien. Simplifié : les commandes se terminent dans l'ordre, ni délai dépassé ni réémission.
  Essai `tests/run_comp_sata.py` (31 contrôles).
  La fiche `ICAP` 63F73 (fente 7) est dans `m63f09_comp.c` : la clé redémarre le compagnon (registres et mémoire perdus).
- **Clavier et souris de la fenêtre** : ils vont au PS/2 63F20 du SoC (balayage set 2, paquets de la souris ; clic pour prendre la souris,
  Ctrl-Maj droite pour la rendre). Essai `tests/run_comp_input.py` (serveur X virtuel et `xdotool`). En USB (HID) : avec le modèle 63F60.
- **Fait aussi** : le **PCIe 63F70** (`m63f09_pcie.c`, device `PCIE`, fente 2, fenêtres ECAM, mémoire 32 et 64 bits, E/S) ; `SET PCIE CARD` met une
  carte d'essai sous le port racine (celle du banc VHDL : BAR, MSI, INTx, DMA ; ses BAR se mesurent et se déplacent). Chaque octet du
  processeur est une transaction à part, comme sur le lien ; la carte agit donc à l'écriture du dernier octet d'un mot (celle du banc VHDL
  veut le mot entier). Essai `tests/run_comp_pcie.py` (31 contrôles).
- **Fait aussi** : l'**USB 63F60** (`m63f09_usb.c`, device `USB`, fente 8, EHCI) avec, derrière le port racine, le concentrateur de la carte
  (4 ports), un clavier (port 1) et une souris (port 2) basse vitesse, protocole de démarrage, nourris par la fenêtre graphique en même temps que
  le PS/2. PHY et concentrateur sont en reset tant que `X_CTRL` ne les relâche pas. `SET USB NOHUB|NOKEYBOARD|NOMOUSE`, `SET USB PRESS=hh`
  (code d'usage HID, sans fenêtre ; `KEY` serait pris pour `KEYBOARD`). Pas de périphérique isochrone (`iTD`, `siTD` : `XactErr`), ni `PING`,
  ni erreurs de bus. Essai `tests/run_comp_usb.py` (24 contrôles). Le chemin fenêtre → USB n'est pas essayé de bout en bout (PS/2 seul).
- **Reste** : le temps des opérations.

**Écran : dessin limité par son coût** (2026-12-23) : dessiner 1920x1080 à chaque trame prenait plus d'une trame d'hôte, l'étalonnage de SCP
rapprochait alors les trames et la simulation n'avançait plus (6 400 instructions/s, console muette). Après un dessin, le suivant attend
trois fois sa durée (`screen_refresh`, `m63f09_gfx.c`) : la fenêtre peut donc retarder d'une fraction de seconde sur la mémoire d'image.
À l'arrêt de la simulation, l'écran est redessiné (`m63f09_gfx_flush`, appelé à la sortie de `sim_instr`, 2026-12-31) : sans cela, un
programme qui écrit puis s'arrête aussitôt laissait à la fenêtre, et à `SCREENSHOT`, une image ancienne (essais d'écran en échec par
intermittence sur une machine chargée).

**ACIA, FIFO du 63F50** (2026-12-23) : les huit registres d'extension (`$FFFEE008`, `$FFFEE010`) sont modélisés (FIFO de 32 caractères,
seuils, délai, `AFE` : `RTS_n` retient l'entrée ; `CTS_n` toujours actif). Sans eux, un programme qui écrivait `FCTL` arrêtait le
simulateur (« Nonexistent memory »). Essayés par `tests/run_settings.py` du moniteur (`FEN` et `AFE`) et les essais série ; pas comparés à
l'émulateur RTL.
- Le `makefile` demande la vidéo pour `m63f09` ; après un changement de drapeaux, `rm BIN/m63f09` (make ne reconstruit pas seul).

