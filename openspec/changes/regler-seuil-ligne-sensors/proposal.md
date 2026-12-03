# Proposal

## Why

Dans `Sensors`, les seuils de binarisation des 5 capteurs optiques TCRT5000 (`m_thresholds[5]` dans `SensorAcquisition`, initialisés à `DEFAULT_THRESHOLD = 60` ou à la moyenne `(black_adc + white_adc) * 0.5` lors de la calibration) sont figés après l'initialisation. En cas de changement d'éclairage ou de contraste piste/ligne, il est impossible d'ajuster dynamiquement ce seuil sans recompiler ou relancer une calibration complète.

## What Changes

- Ajouter un paramètre dynamique `LINE_THRESHOLD` dans `services/Sensors` (persisté dans `sensors.conf`, modifiable à chaud via `/tmp/sensors.sock`).
- Mettre à jour `SensorAcquisition::m_thresholds[5]` (lecture I2C brute) ainsi que le seuil de binarisation en mode fallback driver lorsque `LINE_THRESHOLD` est appliqué, avec bornage sécuritaire sur la plage ADC valide.
- Exposer le réglage `LINE_THRESHOLD` dans le catalogue `PARAMS` du dashboard web `tools/telemetryClient/web/app.js` (groupe `sensors`), sans retour télémétrie SHM (`live: null`, car `shared-headers` est gelé).

## Capabilities

### New Capabilities
- `sensors-line-threshold`: Configuration dynamique (fichier `sensors.conf`, IPC `/tmp/sensors.sock` et dashboard web) du seuil de binarisation ADC des capteurs de ligne dans `Sensors`.

### Modified Capabilities

## Impact

- `services/Sensors/` (`SensorAcquisition.hpp/.cpp`, `Sensors.cpp`) : un seul service C++ modifié dans cette tâche.
- `tools/telemetryClient/web/app.js` et `tools/telemetryClient/tests/test_params_catalogue.js` : ajout du paramètre au catalogue web.
- `services/libs/shared-headers/` : aucune modification (interface SHM/IPC gelée).
