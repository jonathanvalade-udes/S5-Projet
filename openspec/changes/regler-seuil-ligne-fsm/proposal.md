# Proposal

## Why

Dans `FSM`, plusieurs seuils sur la valeur normalisée `darkness[5]` (`[0.0, 1.0]`) sont codés en dur à `0.5f` (comptage des capteurs actifs pour la détection de la barre d'arrêt en T dans `PolynomialLineTracker::update`, binarisation dans `FsmShmBridge::read_sensors`, et détection de reprise de ligne dans `ObstacleAvoidance::line_seen`). Pouvoir ajuster ce seuil à chaud permet d'adapter la sensibilité de détection de ligne et de fin de parcours sans recompiler `FSM`.

## What Changes

- Ajouter un paramètre dynamique `LINE_DARKNESS_THRESHOLD` dans `services/FSM` (lu dans `fsm.conf` au démarrage, modifiable à chaud via `/tmp/fsm.sock`, borné dans `[0.10, 0.90]`, défaut `0.50`).
- Propager ce seuil configurable à `PolynomialLineTracker` (détection des capteurs actifs pour la barre en T), `FsmShmBridge` (binarisation `line_sensors`) et `ObstacleAvoidance` (`LINE_MAX_DARKNESS`).
- Ajouter `LINE_DARKNESS_THRESHOLD=0.50` dans `fsm.conf` et exposer le réglage dans le catalogue `PARAMS` de `tools/telemetryClient/web/app.js` (groupe `line`).

## Capabilities

### New Capabilities
- `fsm-line-threshold`: Configuration dynamique (fichier `fsm.conf`, IPC `/tmp/fsm.sock` et dashboard web) du seuil de `darkness` normalisé utilisé par `FSM` pour la détection de ligne et la barre en T.

### Modified Capabilities

## Impact

- `services/FSM/` (`FSM.cpp`, `FsmNavigator.hpp/.cpp`, `PolynomialLineTracker.hpp`, `FsmShmBridge.hpp/.cpp`, `ObstacleAvoidance.hpp/.cpp`) : un seul service C++ modifié dans cette tâche.
- `fsm.conf` : ajout de la valeur par défaut `LINE_DARKNESS_THRESHOLD=0.50`.
- `tools/telemetryClient/web/app.js` et `tools/telemetryClient/tests/test_params_catalogue.js` : ajout du paramètre au catalogue web.
- `services/libs/shared-headers/` : aucune modification (interface SHM/IPC gelée).
