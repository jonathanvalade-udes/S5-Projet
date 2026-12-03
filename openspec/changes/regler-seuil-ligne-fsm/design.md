# Design

## Context

Voir `proposal.md` pour la motivation. Dans `services/FSM`, le seuil `0.5f` sur `darkness[5]` est actuellement dupliqué en dur dans `PolynomialLineTracker.hpp` (ligne 115), `FsmShmBridge.cpp` (ligne 38) et `ObstacleAvoidance.cpp` (`LINE_MAX_DARKNESS = 0.50f`). `services/libs/shared-headers/` est gelé et ne doit pas être modifié.

## Goals / Non-Goals

**Goals:**
- Centraliser le seuil de `darkness` dans `FSM` via `LINE_DARKNESS_THRESHOLD` (défaut `0.50f`, borné `[0.10f, 0.90f]`).
- Propager ce seuil sans allocation ni verrouillage temps réel vers `FsmNavigator` (`PolynomialLineTracker`, `ObstacleAvoidance`) et `FsmShmBridge`.
- Mettre à jour `fsm.conf` et `tools/telemetryClient/web/app.js` en cohérence avec `test_params_catalogue.js`.

**Non-Goals:**
- Modifier `services/Sensors` (traité dans `regler-seuil-ligne-sensors`).
- Modifier `services/libs/shared-headers/` ou `ProtocolHandler.cpp` (`live: null` dans le dashboard, sauf si un champ télémétrique existe déjà).

## Decisions

1. **Bornes `[0.10f, 0.90f]`** : Un seuil inférieur à `0.10` déclencherait de faux positifs sur bruit de fond blanc ; un seuil supérieur à `0.90` empêcherait de détecter une ligne légèrement grise ou en virage.
2. **Injection par setter léger** : Ajouter `set_darkness_threshold(float)` sur `PolynomialLineTracker`, `ObstacleAvoidance`, `FsmNavigator` et `FsmShmBridge`, appelé au démarrage et dans `FSM::apply_config_key("LINE_DARKNESS_THRESHOLD", ...)`. Aucune surcharge dans la boucle temps réel à 50/100 Hz.
3. **Validation `test_params_catalogue.js`** : Aligner la détection des bornes dans `test_params_catalogue.js` sur `std::clamp(value, MIN_LINE_DARKNESS_THRESHOLD, MAX_LINE_DARKNESS_THRESHOLD)` ou les constantes déclarées dans `FSM.cpp`/`FsmNavigator.hpp`.

## Risks / Trade-offs

- [Un seuil trop bas en `FSM` peut déclencher prématurément l'arrêt en T sur du bruit] → Bornage à `0.10f` minimum, valeur par défaut conservée à `0.50f`, et plage conseillée `[0.30, 0.70]` dans le dashboard.
- [Interaction avec `LINE_THRESHOLD` de `Sensors`] → `Sensors` publie `line_darkness[5]` (basé sur la calibration `black_adc`/`white_adc`) indépendamment de `m_thresholds[5]`, donc les deux réglages restent orthogonaux et complémentaires.
