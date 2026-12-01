# Spec Delta

## Purpose

Insérer une pause réglable à l’arrêt entre le recul et le premier virage avant lors d’un contournement d’obstacle.

## ADDED Requirements

### Requirement: Pause après immobilisation commandée

La FSM SHALL commander le freinage à la fin du recul et maintenir une consigne de vitesse nulle pendant `AVOID_POST_REVERSE_WAIT_S` après le premier cycle où la vitesse profilée atteint zéro. Le premier virage avant SHALL commencer à l’expiration de ce délai.

#### Scenario: Recul résiduel avec rampe douce

- **WHEN** la distance de recul est atteinte et que la vitesse profilée est encore négative
- **THEN** la FSM freine sans engager le virage et ne comptabilise aucune durée de pause
- **AND** après immobilisation commandée, la consigne reste à zéro pendant au moins le délai réglé, avec une précision d’un cycle FSM

#### Scenario: Pause à zéro

- **WHEN** la manœuvre démarre avec une pause de 0 s
- **THEN** le premier virage peut commencer au premier cycle où la vitesse profilée est nulle

#### Scenario: Arrêt d’urgence pendant la pause

- **WHEN** un arrêt d’urgence ou une échéance de sécurité interrompt la manœuvre
- **THEN** la FSM maintient la commande à zéro et la fin de la pause ne relance pas le mouvement

### Requirement: Réglage de la pause dans le dashboard

La FSM SHALL accepter des durées finies de 0 à 5 s, utiliser 0,20 s par défaut et rendre la valeur modifiable depuis le dashboard via le chemin TCP. Une mise à jour valide SHALL être sauvegardée et utilisée à la prochaine manœuvre.

#### Scenario: Modification à chaud

- **WHEN** l’opérateur applique 0,50 s depuis la section Évitement du dashboard
- **THEN** la commande parvient à la FSM, et la manœuvre suivante attend 0,50 s après le recul
- **AND** la valeur survit au redémarrage

#### Scenario: Demande invalide

- **WHEN** la FSM reçoit une durée non finie, négative ou supérieure à 5 s
- **THEN** la demande est refusée et la durée active et persistée reste inchangée
