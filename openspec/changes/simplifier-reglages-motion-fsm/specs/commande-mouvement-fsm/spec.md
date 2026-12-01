# Spec Delta

## Purpose

Régler l’allure du PiCar avec une seule consigne de vitesse et appliquer les réductions nécessaires à la trajectoire et à la protection de la bille.

## ADDED Requirements

### Requirement: Une seule consigne de vitesse

La FSM SHALL utiliser `SPEED_MPS` comme unique vitesse de référence en suivi de ligne et dans l’évitement, avec un signe négatif en recul.

#### Scenario: Changement de vitesse commune

- **WHEN** `SPEED_MPS` change et que les manœuvres comparées se déroulent sans réduction de vitesse
- **THEN** la cible de suivi, la cible de chaque segment d’avance et la valeur absolue de la cible de recul suivent toutes le nouveau réglage

### Requirement: Réductions calculées

La FSM SHALL réduire les cibles de mouvement selon le braquage, la distance d’arrêt et la limite issue de la coupelle. La rampe SHALL utiliser la période active et le PWM SHALL découler de la vitesse profilée avec une calibration indépendante de `SPEED_MPS`.

#### Scenario: Virage ou obstacle

- **WHEN** la limite calculée pour le virage ou l’approche d’un obstacle passe sous `SPEED_MPS`
- **THEN** la FSM réduit la cible et la rampe l’applique selon la limite de la coupelle

#### Scenario: Même vitesse profilée

- **WHEN** deux réglages de `SPEED_MPS` produisent la même vitesse profilée
- **THEN** la commande PWM est identique

#### Scenario: Arrêt d’urgence

- **WHEN** une coupure d’urgence est déclenchée
- **THEN** la FSM commande immédiatement zéro PWM

### Requirement: Progression de l’évitement par distance

La FSM SHALL conserver les objectifs de distance des segments à travers les changements de `SPEED_MPS`. La progression SHALL utiliser la distance estimée dans le sens demandé et la recherche finale SHALL se terminer sur détection de ligne ou sur échéance d’arrêt.

#### Scenario: Segment à deux vitesses

- **WHEN** un segment de même géométrie est exécuté avec deux vitesses admissibles
- **THEN** sa progression se termine à la même distance estimée dans la tolérance d’un cycle
- **AND** le temps nécessaire varie avec la vitesse profilée

#### Scenario: Inversion ou manœuvre inaboutie

- **WHEN** la vitesse résiduelle est opposée au sens du segment ou que l’échéance de la manœuvre est atteinte
- **THEN** le mouvement dans le sens opposé ne crédite aucune progression et une échéance atteinte entraîne l’arrêt

### Requirement: Retrait des réglages de mouvement historiques

La FSM SHALL accepter uniquement `SPEED_MPS` comme clé de réglage de vitesse. Les anciennes clés de puissance PWM SHALL être refusées. Les champs existants de l’IPC SHALL garder leur structure.

#### Scenario: Anciennes clés présentes

- **WHEN** une configuration contient des anciennes vitesses par phase ou qu’un client essaie de les appliquer à chaud
- **THEN** ces valeurs ne modifient aucune cible et l’opérateur reçoit un diagnostic de migration ou un refus explicite

#### Scenario: Valeur invalide

- **WHEN** une modification de `SPEED_MPS` est non finie ou hors de la plage validée
- **THEN** la demande est rejetée et la valeur active est conservée
