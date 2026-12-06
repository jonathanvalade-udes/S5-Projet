# Proposal

## Why

Lors des séances de mise au point sur piste ou en simulation, les réglages du robot (vitesses, PID, évitement d'obstacles, filtres capteurs, fréquences) sont ajustés directement dans le tableau de bord web du client TCP (`tools/telemetryClient`). Actuellement, il n'existe aucun moyen de sauvegarder un profil complet de réglages ni de le recharger rapidement après un redémarrage ou pour comparer deux configurations.

## What Changes

- Ajout d'une fonctionnalité d'export de configuration au format JSON dans l'interface web de `telemetryClient` (téléchargement d'un fichier `.json` contenant les valeurs courantes de tous les paramètres du catalogue `PARAMS`).
- Ajout d'une fonctionnalité d'import de configuration depuis un fichier `.json` dans l'interface web de `telemetryClient`, avec validation des clés et des bornes, pré-remplissage des champs concernés et marquage visuel des paramètres modifiés.
- Ajout d'un bouton global « Appliquer toute la config » (ou application des paramètres modifiés sur tous les groupes) afin d'envoyer facilement une configuration importée vers le robot en une action, tout en conservant la possibilité de réviser les champs avant envoi.
- Aucune modification du protocole TCP binaire/JSON ni des services C++ embarqués (`FSM`, `Motors`, `Sensors`, `TelemetryService`, `SimBridge`) ou des headers partagés.

## Capabilities

### New Capabilities
- `telemetry-client/config-portability`: Exportation et importation de profils de configuration JSON côté interface web du client TCP (`tools/telemetryClient/web/`), incluant la validation du format, le marquage des modifications et l'envoi groupé optionnel vers le robot.

### Modified Capabilities

## Impact

- `tools/telemetryClient/web/index.html` : ajout des boutons Exporter / Importer / Appliquer dans la barre d'outils des réglages (`config-toolbar`) et d'un `<input type="file">` caché.
- `tools/telemetryClient/web/app.js` : fonctions de sérialisation/désérialisation JSON, validation, mise à jour de `paramState` et envoi groupé des réglages modifiés.
- `tools/telemetryClient/web/style.css` : styles des nouveaux boutons et retours visuels si nécessaire.
- `tools/telemetryClient/tests/` : ajout de tests unitaires Node.js vérifiant l'export, l'import et la gestion des erreurs de format/bornes.
