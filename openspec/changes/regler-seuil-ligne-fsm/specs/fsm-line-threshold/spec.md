# Spec Delta

## Purpose

Permettre de configurer dynamiquement le seuil de `darkness` normalisé `[0.0, 1.0]` utilisé par `FSM` pour la détection de ligne, la binarisation interne et la détection de la barre d'arrêt en T.

## ADDED Requirements

### Requirement: Dynamic line darkness threshold configuration in FSM
Le service `FSM` SHALL lire `LINE_DARKNESS_THRESHOLD` depuis `fsm.conf` au démarrage (défaut `0.50`) et accepter sa mise à jour à chaud via IPC sur `/tmp/fsm.sock`, bornée dans `[0.10, 0.90]` avec persistance dans `fsm.conf`.

#### Scenario: Updating LINE_DARKNESS_THRESHOLD via IPC
- **WHEN** une commande IPC `LINE_DARKNESS_THRESHOLD` avec la valeur `0.40` est reçue par `FSM`
- **THEN** `FSM` met à jour le seuil actif à `0.40`, le sauvegarde dans `fsm.conf` et l'applique immédiatement au suivi de ligne et à l'évitement

#### Scenario: Clamping out-of-range LINE_DARKNESS_THRESHOLD
- **WHEN** une valeur hors de `[0.10, 0.90]` (ex. `0.02` ou `1.50`) est reçue pour `LINE_DARKNESS_THRESHOLD`
- **THEN** `FSM` borne la valeur dans `[0.10, 0.90]` avant de l'appliquer et de la sauvegarder

### Requirement: FSM line detection uses configured darkness threshold
`PolynomialLineTracker`, `FsmShmBridge` et `ObstacleAvoidance` MUST utiliser la valeur courante de `LINE_DARKNESS_THRESHOLD` au lieu de la constante codée en dur `0.50f`.

#### Scenario: T-bar detection reflects configured threshold
- **WHEN** `LINE_DARKNESS_THRESHOLD` est réglé à `0.35` et 4 capteurs lisent une `darkness` de `0.40`
- **THEN** `PolynomialLineTracker` comptabilise ces 4 capteurs comme actifs et détecte la barre d'arrêt en T

#### Scenario: Obstacle avoidance line re-acquisition uses configured threshold
- **WHEN** `LINE_DARKNESS_THRESHOLD` est réglé à `0.60` pendant la phase de ré-acquisition de ligne
- **THEN** `ObstacleAvoidance::line_seen` compare `max_darkness` à `0.60`

### Requirement: Dashboard exposes FSM line darkness threshold control
`fsm.conf` et le catalogue `PARAMS` de `tools/telemetryClient/web/app.js` SHALL exposer `LINE_DARKNESS_THRESHOLD` dans le groupe `line` avec les mêmes bornes `[0.10, 0.90]` que `FSM`.

#### Scenario: Catalogue validation passes with LINE_DARKNESS_THRESHOLD
- **WHEN** `node tools/telemetryClient/tests/test_params_catalogue.js` est exécuté
- **THEN** le test vérifie la correspondance entre `FSM.cpp`, `fsm.conf` et `PARAMS` sans échec
