# Design

## Context

Voir `proposal.md` pour la motivation. Actuellement, `SensorAcquisition::m_thresholds[5]` est initialisé à `DEFAULT_THRESHOLD` (`60`) ou à `(black_adc[i] + white_adc[i]) * 0.5f` dans `SensorAcquisition::init()`. `Sensors::apply_config_key` ne gère que `HZ`, `FILTER_ALPHA` et `MEDIAN_WINDOW`. Les headers partagés (`services/libs/shared-headers/`) sont gelés : aucune nouvelle donnée de config ne peut être ajoutée au struct SHM `SensorsConfig`.

## Goals / Non-Goals

**Goals:**
- Exposer `LINE_THRESHOLD` dans `Sensors` (`sensors.conf` + IPC `/tmp/sensors.sock` + `SensorAcquisition::set_line_threshold(uint16_t)`).
- Mettre à jour les 5 seuils `m_thresholds[i]` de façon atomique dans la boucle principale (pas de nouveau thread).
- Ajouter le réglage dans `tools/telemetryClient/web/app.js` et vérifier avec `test_params_catalogue.js`.

**Non-Goals:**
- Configurer un seuil distinct par capteur (un seul seuil uniforme `LINE_THRESHOLD` suffit pour l'ajustement rapide ; la calibration par capteur reste gérée au démarrage).
- Modifier `services/libs/shared-headers/` pour renvoyer `LINE_THRESHOLD` en télémétrie SHM (`live: null` dans le dashboard).
- Modifier `services/FSM` (traité dans le changement séparé `regler-seuil-ligne-fsm`).

## Decisions

1. **Clé `LINE_THRESHOLD` uniforme (1..1023)** : Appliquer une valeur unique `uint16_t` aux 5 éléments de `m_thresholds[5]`. Alternative : 5 clés `LINE_THRESHOLD_1..5`, rejetée car inutilement lourde pour l'utilisateur dans le dashboard.
2. **Application après `m_acquisition.init()`** : Si `LINE_THRESHOLD` est présent dans `sensors.conf`, l'appliquer après `m_acquisition.init()` afin qu'il prime sur la moyenne de calibration automatique, sinon conserver la calibration par défaut.
3. **Mode fallback driver** : En mode fallback (sans I2C direct, `m_driver->read_line_darkness`), conserver la binarisation à `0.5f` ou la dériver de `estimated_adc < m_thresholds[i]` pour cohérence.

## Risks / Trade-offs

- [Un seuil ADC trop bas ou trop haut fausse `has_line` en suivi de ligne] → Bornage strict `[1, 1023]` dans `Sensors::apply_config_key` et plage conseillée `[30, 150]` dans `app.js`.
- [Pas de confirmation live SHM dans le dashboard] → Configurer `live: null` dans `PARAMS` (même comportement que `FINISH_STOP_DIST_M`), le dashboard affiche la confirmation d'envoi.
