# FSM

## Description
Service created based on the `ServiceManager` template with modern CMake build system and shared `libs` integration.

## Directory Structure
```
FSM/
├── CMakeLists.txt          # CMake build configuration
├── README.md               # Documentation
├── inc/
│   └── FSM.hpp    # Service header
└── src/
    ├── FSM.cpp    # Service implementation
    └── main.cpp            # Entry point & signal handling
```

## Shared Libraries Integration
This service automatically links and includes libraries found in `../libs` (e.g. `libs/shared-headers`).
You can directly include shared headers in your code:
```cpp
#include "header/header.hpp"
#include "services/services_telemetry.hpp"
#include "car/full_packet.hpp"
```

## Build Instructions

### Host Build (Dynamic / Default)
```bash
mkdir -p build && cd build
cmake ..
cmake --build .
```

### Embedded Build (Dynamic / Default)
```bash
mkdir -p build && cd build
cmake ..
cmake --build . --target embedded
```

### Static Build (When Needed)
To build statically linked binary, pass `-DSTATIC=ON` to CMake:
```bash
mkdir -p build && cd build
cmake .. -DSTATIC=ON
cmake --build .
```
Or build the dedicated static target:
```bash
cmake --build . --target static
```

## Run
```bash
./FSM
```

## Réglage du mouvement

`SPEED_MPS` est la vitesse de référence en m/s pour le suivi de ligne, le
contournement et le recul. La plage acceptée par la FSM va de 0,05 à 0,32 m/s.
La limite basse est une borne logicielle. La capacité à démarrer à faible vitesse
dépend de la zone morte réelle des moteurs.

La FSM réduit la consigne en virage et à l’approche d’un obstacle. Elle calcule
l’accélération nominale à partir de la coupelle et convertit la consigne
profilée selon la calibration de 0,32 m/s à 50 % de PWM.

Pour migrer un `fsm.conf` personnalisé, recopier la valeur de
`STRAIGHT_CRUISE_SPEED` dans `SPEED_MPS` si elle est dans la plage acceptée,
puis supprimer les anciennes clés de vitesse et de puissance.
Les anciens réglages de l'évitement en 12 étapes (`AVOID_ANGLE_1/2/3_DEG`,
`AVOID_TURN_*_DIST_M`, `AVOID_DIAG_DIST_M`, `AVOID_PARALLEL_DIST_M`) sont remplacés
par une manœuvre en **arc en S à 4 phases** :
1. `AVOID_REVERSE_DIST_M` (0 à 3 m, `0` saute le recul et la pause) + `AVOID_POST_REVERSE_WAIT_S`
2. `AVOID_OUT_ANGLE_DEG` (5 à 45°) et `AVOID_OUT_DIST_M` (0,02 à 3 m) : virage de sortie
3. `AVOID_SWEEP_ANGLE_DEG` (5 à 45°) et `AVOID_SWEEP_DIST_M` (0,05 à 3 m) : arc continu de contournement et retour vers la ligne (détection IR active dès 35 % de l'arc)
4. `AVOID_RETURN_DIST_M` (0,02 à 3 m) : recherche de secours roues droites avant `Failure`.

Les clients qui règlent la vitesse envoient la clé `SPEED_MPS` à la FSM.
La télémétrie garde ses champs existants. Les champs de vitesse du recul,
de la diagonale et du retour reflètent la consigne commune. Les anciens champs
de durée sont des estimations nominales distance / vitesse. Le retour termine
sur détection de ligne. La limite de distance de recherche et l’échéance
globale arrêtent une manœuvre inaboutie.

`MAX_ACCELERATION` règle la rampe longitudinale en m/s². La FSM accepte de
0,05 à 0,735, avec 0,735 par défaut. Une valeur plus basse adoucit les
départs et les freinages et fait anticiper l’approche d’un obstacle.
Le réglage peut être modifié à chaud sans réinitialiser la vitesse profilée.
La FSM conserve la dernière valeur appliquée en cas de rejet ou d’échec de
sauvegarde. La coupure d’urgence reste immédiate.

`AVOID_POST_REVERSE_WAIT_S` fixe la pause après le recul, de 0 à 5 s
(0,20 s par défaut). Le délai commence lorsque la vitesse profilée atteint
zéro. Le braquage du recul reste appliqué jusqu’au départ en avant. Une
modification à chaud est sauvegardée et prend effet au prochain
contournement. La pause avant la décision d’éviter se règle séparément
avec `OBSTACLE_STOP_WAIT_S`.

`FINISH_STOP_DIST_M` règle la distance de freinage après la détection du
T final, de 0,03 à 0,60 m (0,20 m par défaut). À la détection, la FSM fixe
une décélération constante `v² / (2 × distance)`, bornée entre 0,05 m/s² et
`MAX_ACCELERATION`, et la garde jusqu’à l’arrêt. Avec 0,03 m, l’arrêt
redevient aussi sec qu’avant. La distance est estimée à partir de la
vitesse commandée, faute d’encodeur : à mesurer à la règle sur le robot.
La FSM reste en `Stopped` jusqu’à l’arrêt complet, puis repasse en `Armed`
0,5 s plus tard. Le sonar n’est pas pris en compte pendant ce freinage.
Une modification à chaud est sauvegardée et vaut pour la prochaine arrivée.

`CURVE_SLOWDOWN_GAIN` règle le ralentissement en courbe, de 0 à 0,80
(0 par défaut : désactivé). En suivi de ligne, la vitesse visée devient
`SPEED_MPS × (1 − gain × forme(x))`, sans descendre sous 0,05 m/s. x est la
position de la ligne. Elle est calculée par la moyenne pondérée des noirceurs
issues de l’ADC, puis lissée : elle varie sans palier entre deux capteurs.
`forme` est la courbe du braquage ramenée entre 0 et 1 : 0 au centre (Int3),
0,10 à la limite d’Int3, 0,48 à la limite d’Int2/Int4 et 1 sous Int1/Int5.
Avec 0,40, le robot roule à 60 % de `SPEED_MPS` quand la ligne est sous un
capteur extérieur. Quand la ligne est perdue, la FSM garde la vitesse visée
au dernier cycle où la ligne était vue. Les limites de virage et d’approche
d’obstacle s’appliquent ensuite, et la rampe borne chaque variation de
vitesse par `MAX_ACCELERATION`. Le contournement d’obstacle n’est pas
concerné. Une valeur hors plage dans `fsm.conf` empêche le démarrage. Une
modification à chaud est sauvegardée et s’applique au cycle suivant.
