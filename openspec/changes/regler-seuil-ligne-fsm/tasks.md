# Tasks

## 1. Seuil de darkness configurable dans FSM

- [x] 1.1 Ajouter `set_darkness_threshold(float threshold)` (borné `[0.10f, 0.90f]`, défaut `0.50f`) dans `services/FSM/inc/PolynomialLineTracker.hpp`, `services/FSM/inc/ObstacleAvoidance.hpp` / `services/FSM/src/ObstacleAvoidance.cpp`, et `services/FSM/inc/FsmShmBridge.hpp` / `services/FSM/src/FsmShmBridge.cpp` en remplaçant les littéraux `0.5f` / `LINE_MAX_DARKNESS` codés en dur, puis vérifier la compilation via `cd services && ./build.sh FSM`.
- [x] 1.2 Exposer `set_line_darkness_threshold(float)` sur `FsmNavigator` (`services/FSM/inc/FsmNavigator.hpp` / `src/FsmNavigator.cpp`) et câbler `LINE_DARKNESS_THRESHOLD` dans `services/FSM/src/FSM.cpp` (`init()` depuis `fsm.conf` et `apply_config_key` avec bornage `[0.10f, 0.90f]` et persistance), puis vérifier la compilation et les tests via `cd services && ./build.sh FSM && ./build.sh --test`.

## 2. Configuration et dashboard TelemetryClient

- [x] 2.1 Ajouter `LINE_DARKNESS_THRESHOLD=0.50` dans `fsm.conf` et l'entrée `LINE_DARKNESS_THRESHOLD` (`service: 'FSM'`, `group: 'line'`, `def: 0.50`, `hard: [0.10, 0.90]`, `rec: [0.30, 0.70]`, `live: null`) dans `tools/telemetryClient/web/app.js`.
- [x] 2.2 Mettre à jour `tools/telemetryClient/tests/test_params_catalogue.js` pour vérifier les bornes de `FSM.LINE_DARKNESS_THRESHOLD` et confirmer que `node tools/telemetryClient/tests/test_params_catalogue.js` passe sans erreur.
