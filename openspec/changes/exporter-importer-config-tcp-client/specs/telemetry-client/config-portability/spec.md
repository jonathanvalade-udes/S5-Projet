# Spec Delta

## Purpose

Permettre à l'utilisateur du client TCP (`telemetryClient`) d'exporter la configuration courante du robot dans un fichier JSON portable et de la réimporter ultérieurement dans l'interface web, avec validation et envoi groupé optionnel.

## ADDED Requirements

### Requirement: Exportation de la configuration courante en JSON
Le tableau de bord web SHALL permettre d'exporter les valeurs actuelles de tous les paramètres configurables du catalogue vers un fichier JSON téléchargeable.

#### Scenario: Exportation réussie depuis la barre d'outils
- **WHEN** l'utilisateur clique sur le bouton d'exportation dans la barre d'outils des réglages
- **THEN** le navigateur déclenche le téléchargement d'un fichier `.json` contenant la version du format, l'horodatage d'export et l'ensemble des paires `SERVICE.CLE: valeur` correspondant aux champs courants

#### Scenario: Exportation hors ligne avec valeurs par défaut ou saisies
- **WHEN** aucune télémétrie n'a encore été reçue du robot et l'utilisateur clique sur le bouton d'exportation
- **THEN** le fichier JSON exporté contient les valeurs actuellement affichées dans les champs du formulaire (valeurs par défaut ou saisies à la main)

### Requirement: Importation et validation d'un fichier de configuration JSON
Le tableau de bord web SHALL permettre de charger un fichier `.json` de configuration, d'en valider la structure et les valeurs par rapport au catalogue de paramètres, puis de pré-remplir les champs correspondants.

#### Scenario: Importation d'un fichier JSON valide
- **WHEN** l'utilisateur sélectionne un fichier `.json` valide contenant des clés connues du catalogue
- **THEN** les champs correspondants sont mis à jour avec les valeurs importées, marqués comme modifiés (état visuel `dirty`), les avertissements de plage sont recalculés et un résumé du nombre de paramètres importés est journalisé dans la console

#### Scenario: Fichier JSON invalide ou corrompu
- **WHEN** l'utilisateur sélectionne un fichier qui n'est pas un JSON valide ou ne contient pas d'objet de paramètres exploitable
- **THEN** aucun champ n'est modifié et un message d'erreur explicite est affiché dans la console de commandes

#### Scenario: Clés inconnues ou valeurs non numériques dans le fichier importé
- **WHEN** le fichier JSON contient des clés absentes du catalogue ou des valeurs non numériques
- **THEN** les paramètres valides sont tout de même importés et les clés ignorées ou invalides sont signalées dans la console sans interrompre l'importation

### Requirement: Application groupée des paramètres modifiés
Le tableau de bord web SHALL fournir une action permettant d'envoyer en une seule opération tous les paramètres actuellement marqués comme modifiés vers le robot.

#### Scenario: Envoi groupé après importation
- **WHEN** l'utilisateur clique sur le bouton d'application globale après avoir importé une configuration
- **THEN** chaque paramètre marqué comme modifié est envoyé au robot selon les mêmes règles de validation stricte (`rejectOutsideHard`) et de confirmation en direct que l'application individuelle
