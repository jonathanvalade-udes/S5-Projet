# Spec Delta

## Purpose

Permettre de configurer dynamiquement le seuil de binarisation ADC des 5 capteurs optiques TCRT5000 dans le service `Sensors` via `sensors.conf`, IPC et le dashboard web.

## ADDED Requirements

### Requirement: Dynamic line threshold configuration in Sensors
Le service `Sensors` SHALL accepter la clé de configuration `LINE_THRESHOLD` au démarrage depuis `sensors.conf` ainsi qu'à chaud via IPC, bornée dans la plage ADC `[1, 1023]` avec persistance dans `sensors.conf`.

#### Scenario: Applying LINE_THRESHOLD via IPC
- **WHEN** une commande IPC `LINE_THRESHOLD` avec une valeur valide (ex. `75`) est reçue sur `/tmp/sensors.sock`
- **THEN** `Sensors` applique ce seuil aux 5 capteurs de ligne, le sauvegarde dans `sensors.conf` et l'utilise dès le cycle de lecture suivant

#### Scenario: Clamping out-of-range LINE_THRESHOLD
- **WHEN** une commande IPC `LINE_THRESHOLD` avec une valeur hors plage (ex. `0` ou `2000`) est reçue
- **THEN** `Sensors` borne la valeur dans `[1, 1023]` avant de l'appliquer et de la sauvegarder

### Requirement: Line binarization uses configured threshold
`SensorAcquisition` MUST utiliser le seuil configuré pour binariser les lectures ADC brutes (`adc < threshold`) et dériver le drapeau `has_line`.

#### Scenario: Detecting line with updated threshold
- **WHEN** `LINE_THRESHOLD` est réglé à `80` et un capteur lit une valeur ADC de `70`
- **THEN** ce capteur est marqué actif (`binarized = 1`) et `has_line` vaut `true`

#### Scenario: Calibration fallback when no custom threshold is set
- **WHEN** `LINE_THRESHOLD` n'est pas défini dans `sensors.conf` au démarrage
- **THEN** `SensorAcquisition` conserve le seuil issu de la calibration matérielle ou `DEFAULT_THRESHOLD` (`60`)

### Requirement: Dashboard exposes Sensors line threshold control
Le catalogue `PARAMS` de `tools/telemetryClient/web/app.js` SHALL exposer `LINE_THRESHOLD` pour `SENSORS` dans le groupe `sensors` sans retour télémétrique SHM (`live: null`).

#### Scenario: Sending LINE_THRESHOLD from web dashboard
- **WHEN** l'utilisateur modifie « Seuil détection ligne (ADC) » dans le dashboard et clique sur Appliquer
- **THEN** le dashboard envoie la commande `SENSORS:LINE_THRESHOLD=<val>` et passe `test_params_catalogue.js` sans erreur
