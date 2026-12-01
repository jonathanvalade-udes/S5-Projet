# Spec Delta

## Purpose

Permettre une rampe de départ et de freinage plus douce depuis le dashboard ou le fichier de configuration, tout en protégeant la coupelle par une limite imposée par la FSM.

## ADDED Requirements

### Requirement: Réglage borné par la FSM

La FSM SHALL accepter `MAX_ACCELERATION` en m/s² dans l’intervalle fermé [0,05 ; 0,735]. La valeur par défaut SHALL être 0,735 m/s². `SPEED_MPS` SHALL rester l’unique réglage de vitesse.

#### Scenario: Réglage valide à chaud

- **WHEN** la FSM reçoit `MAX_ACCELERATION=0.40`
- **THEN** elle applique la nouvelle limite sans redémarrage, sans modifier `SPEED_MPS` ni réinitialiser la vitesse profilée
- **AND** elle publie la limite appliquée et la conserve au redémarrage

#### Scenario: Demande hors plage

- **WHEN** la FSM reçoit une valeur hors plage ou non finie
- **THEN** elle refuse la demande et conserve la valeur active et la valeur persistée

### Requirement: Confirmation du dashboard

Le dashboard SHALL permettre de régler `MAX_ACCELERATION` via la commande TCP existante à destination de la FSM et afficher la limite active issue de la télémétrie. Une confirmation SHALL dépendre de la valeur renvoyée par la FSM.

#### Scenario: Application et retour réel

- **WHEN** l’opérateur saisit 0,40 m/s² puis applique ce réglage
- **THEN** la commande `MAX_ACCELERATION` est transmise à la FSM
- **AND** le dashboard confirme la valeur lorsque la télémétrie la renvoie

#### Scenario: Commande sans retour de la FSM

- **WHEN** la demande est rejetée, la liaison échoue ou la valeur active reste différente après le délai
- **THEN** le dashboard indique l’échec ou l’absence de confirmation et affiche la dernière valeur reçue

### Requirement: Freinage cohérent avec la rampe

La FSM SHALL utiliser la décélération disponible avec la rampe active pour préparer l’approche d’un obstacle. Les corrections de virage SHALL respecter la limite de commande de la coupelle et la coupure d’urgence SHALL rester immédiate.

#### Scenario: Comparaison à vitesse égale

- **WHEN** le robot approche le même obstacle à `SPEED_MPS` constant avec des rampes de 0,735 et 0,40 m/s²
- **THEN** la rampe douce demande le freinage plus tôt et le robot s’immobilise avant la marge minimale utilisée par l’essai

### Requirement: Évitement avec rampe douce

La progression de l’évitement SHALL rester fondée sur les distances estimées et les délais d’arrêt. La rampe douce SHALL s’appliquer au recul, à l’inversion de sens et à l’avance.

#### Scenario: Reprise de ligne en simulation

- **WHEN** le scénario de référence avec obstacle est rejoué à une vitesse déjà validée avec `MAX_ACCELERATION=0.40`
- **THEN** le robot effectue le recul et le contournement, retrouve la ligne et reprend le suivi sans collision ni chute de la bille
