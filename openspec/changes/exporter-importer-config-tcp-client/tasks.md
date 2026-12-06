# Tasks

## 1. Fonctions pures d'export et d'import JSON (app.js + tests Node.js)

- [x] 1.1 Ajouter dans `tools/telemetryClient/web/app.js` les fonctions pures `buildConfigExport()` (sérialisation des valeurs courantes de `PARAMS` au format `{ version: 1, exportedAt, params }`) et `parseConfigImport(jsonText, catalogue)` (validation JSON, résolution des clés `SERVICE.KEY` dans `PARAMS`, séparation entre entrées valides, clés inconnues et valeurs invalides), et vérifier que `node tools/telemetryClient/tests/test_params_catalogue.js` passe toujours.
- [x] 1.2 Créer `tools/telemetryClient/tests/test_config_portability.js` testant l'aller-retour export/import, le format JSON plat de secours, les JSON invalides, les clés inconnues et les valeurs non numériques, et vérifier que `node tools/telemetryClient/tests/test_config_portability.js` passe sans erreur.

## 2. Interface utilisateur et intégration DOM (index.html, app.js, style.css)

- [x] 2.1 Ajouter dans `tools/telemetryClient/web/index.html` (bloc `.config-toolbar`) les boutons « Exporter JSON », « Importer JSON », « Tout appliquer » ainsi qu'un `<input type="file" id="cfg-import-file" accept=".json,application/json" hidden>`, et ajuster `tools/telemetryClient/web/style.css` si nécessaire pour l'alignement responsive. Vérifier le rendu dans le navigateur.
- [x] 2.2 Connecter les gestionnaires dans `tools/telemetryClient/web/app.js` : `exportConfig()` (téléchargement d'un fichier `picar-config-YYYY-MM-DD_HH-mm-ss.json`), `importConfigFile(file)` (mise à jour des champs `paramState`, appel à `markTouched` et `updateHint`, journalisation console des clés appliquées/ignorées/erreurs, réinitialisation de la valeur de `<input type="file">`) et `applyAllModified()` (envoi de tous les paramètres `touched` via `applyParam`). Vérifier manuellement l'export, l'import d'un fichier valide/invalide et le bouton « Tout appliquer » sur l'interface web.
