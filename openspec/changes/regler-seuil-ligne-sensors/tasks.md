# Tasks

## 1. Seuil dynamique dans Sensors

- [x] 1.1 Ajouter `set_line_threshold(uint16_t threshold)` et `get_line_threshold()` dans `services/Sensors/inc/SensorAcquisition.hpp` et `services/Sensors/src/SensorAcquisition.cpp` pour mettre à jour les 5 seuils `m_thresholds[i]` (bornés `[1, 1023]`) et vérifier la compilation locale via `cd services && ./build.sh Sensors`.
- [x] 1.2 Dans `services/Sensors/src/Sensors.cpp`, lire `LINE_THRESHOLD` depuis `m_ipc_handler` au démarrage (si défini, après `m_acquisition.init()`) et gérer la clé `"LINE_THRESHOLD"` dans `Sensors::apply_config_key` (bornage `[1, 1023]`, persistance `m_ipc_handler.set_float`), puis vérifier via `cd services && ./build.sh Sensors` et `./build.sh --test`.

## 2. Exposition dans le dashboard TelemetryClient

- [x] 2.1 Ajouter l'entrée `LINE_THRESHOLD` (`service: 'SENSORS'`, `group: 'sensors'`, `def: 60`, `hard: [1, 1023]`, `rec: [30, 150]`, `live: null`) dans `tools/telemetryClient/web/app.js` et vérifier sa présence dans le catalogue.
- [x] 2.2 Mettre à jour `tools/telemetryClient/tests/test_params_catalogue.js` si nécessaire pour valider les bornes de `SENSORS.LINE_THRESHOLD` et vérifier que `node tools/telemetryClient/tests/test_params_catalogue.js` passe avec succès.
