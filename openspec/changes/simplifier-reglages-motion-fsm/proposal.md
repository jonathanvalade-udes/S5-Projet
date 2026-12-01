# Proposal

## Why

Les vitesses de croisière, de courbe et d’évitement se règlent séparément, et la croisière sert aussi de référence PWM. Cette combinaison oblige à retoucher plusieurs paramètres pour changer l’allure du robot.

## What Changes

- Exposer une seule consigne `SPEED_MPS` pour le suivi de ligne, l’évitement et le recul. Le recul inverse son signe.
- Calculer les réductions de vitesse à partir du virage, de l’approche d’un obstacle et de la limite issue de la coupelle.
- Utiliser une calibration moteur fixe pour déduire le PWM. Retirer les réglages de vitesse par phase et de puissance du profil FSM. Le réglage d’accélération est couvert par le changement `regler-acceleration-fsm-dashboard`.
- Faire progresser les segments d’évitement par distance estimée. La détection de ligne termine la recherche finale et les délais bornent la manœuvre.
- **BREAKING** — Les anciennes clés de vitesse et de puissance cessent de régler la FSM. La migration reprend uniquement l’ancienne croisière comme valeur initiale de `SPEED_MPS`.

## Capabilities

### New Capabilities

- `commande-mouvement-fsm` — Consigne unique, réductions automatiques et progression de l’évitement.

### Modified Capabilities

## Impact

La mise en œuvre vise la FSM, sa configuration et ses tests. Les contrats IPC existants restent stables. Les clients qui exposent d’anciennes commandes de réglage devront adopter la clé unique dans un lot distinct.
