# Design

## Context

Voir `proposal.md` pour la motivation. Dans `tools/telemetryClient/web/app.js`, l'ensemble des réglages du robot est décrit dans un catalogue déclaratif `PARAMS`, et l'état de chaque champ est suivi dans `paramState` (`SERVICE.KEY -> { p, row, input, hint, live, touched, ... }`). La communication vers le robot passe uniquement par `sendConfig(service, key, value)` via `POST /api/command`.

## Goals / Non-Goals

**Goals:**
- Exporter et importer une configuration complète en JSON directement depuis le navigateur, sans dépendre du backend C++ ni du serveur HTTP embarqué.
- Réutiliser la logique existante de `paramState`, `markTouched`, `updateHint` et `applyParam` pour garantir la cohérence visuelle et la sécurité des bornes.
- Permettre de tester la sérialisation, le parsing et la validation dans Node.js (à l'image de `tools/telemetryClient/tests/test_params_catalogue.js`).

**Non-Goals:**
- Stockage de profils côté serveur ou sur la Raspberry Pi (pas de modification de `WebServer.cpp`, `TelemetryClient.cpp`, `ProtocolHandler.cpp` ni des services C++).
- Export/import des réglages libres hors catalogue `PARAMS` (sauf journalisation d'avertissement pour les clés inconnues lors de l'import).
- Envoi automatique immédiat vers le robot dès la sélection du fichier (l'utilisateur doit pouvoir inspecter les valeurs importées avant d'appliquer).

## Decisions

1. **Traitement 100 % côté client web (`app.js` + `index.html`)**
   - *Choix* : Gérer l'export via `Blob` + `<a download>` et l'import via `<input type="file" accept=".json">` + `FileReader` / `file.text()`.
   - *Rationale* : Aucun impact sur le code C++, aucune nouvelle route HTTP à maintenir dans `WebServer.cpp`, fonctionne instantanément même hors ligne.
   - *Alternative écartée* : Ajouter des endpoints `/api/config/export` et `/api/config/import` dans `WebServer.cpp` (complexité inutile et couplage avec le binaire C++).

2. **Format JSON plat indexé par `SERVICE.KEY` avec métadonnées**
   - *Choix* :
     ```json
     {
       "version": 1,
       "exportedAt": "2026-12-06T15:00:00.000Z",
       "params": {
         "FSM.SPEED_MPS": 0.25,
         "FSM.LINE_KP": 0.45
       }
     }
     ```
   - *Rationale* : L'identifiant `SERVICE.KEY` correspond exactement à `paramId(p)` dans `app.js` et à la table `paramState`. Un objet `version` + `params` facilite l'évolution future tout en restant lisible et éditable à la main. Pour la tolérance, l'import pourra aussi accepter un objet JSON plat `{ "FSM.SPEED_MPS": 0.25 }` si la clé `params` est absente.

3. **Import en mode « pré-remplissage + marquage `dirty` » avec bouton « Tout appliquer »**
   - *Choix* : L'import met à jour les inputs, appelle `markTouched(p)` et `updateHint(p)` uniquement pour les valeurs qui diffèrent de la valeur courante (ou pour tous les champs importés valides), sans envoyer automatiquement au robot. Un bouton « Tout appliquer » dans `config-toolbar` appelle `applyParam(p)` pour chaque paramètre `touched` (en ignorant ceux qui échouent à `rejectOutsideHard`).
   - *Rationale* : Évite d'envoyer accidentellement une config dangereuse au robot physique sans relecture ; l'utilisateur garde le contrôle total.

## Risks / Trade-offs

- **Évolution du catalogue `PARAMS`** → Si un paramètre est renommé ou supprimé dans une future version, un ancien fichier JSON contiendra une clé inconnue. Mitigation : l'import ignore les clés inconnues et affiche un avertissement dans la console au lieu d'échouer.
- **Valeurs hors limites (`rejectOutsideHard`) dans un fichier modifié à la main** → Mitigation : `updateHint(p)` affiche immédiatement l'avertissement rouge sous le champ concerné, et `applyParam(p)` refuse l'envoi si `rejectOutsideHard` est vrai.
- **Tests Node.js sans DOM complet** → `test_params_catalogue.js` exécute `app.js` dans un `vm` minimal. Mitigation : extraire des fonctions pures `buildConfigExport(values)` et `parseConfigImport(jsonText, catalogue)` utilisables à la fois par le navigateur et par les tests Node.js.
