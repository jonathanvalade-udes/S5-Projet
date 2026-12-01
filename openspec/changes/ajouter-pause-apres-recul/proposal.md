# Proposal

## Why

Pendant le contournement, la FSM enchaîne actuellement le recul et le premier virage avant avec une inversion de la rampe. Une pause réglable à l’arrêt permet de vérifier et de reproduire cette transition.

## What Changes

- Ajouter `AVOID_POST_REVERSE_WAIT_S` dans `fsm.conf`. Le défaut proposé est 0,20 s, avec une plage de 0 à 5 s.
- Ramener la vitesse profilée à zéro à la fin du recul, maintenir l’arrêt pendant la durée choisie, puis engager le premier virage.
- Ajouter le réglage dans la section Évitement du dashboard et utiliser le chemin de configuration TCP existant pour le modifier à chaud et le sauvegarder.
- Tester la pause à la rampe nominale et à 0,40 m/s², ainsi que la reprise de ligne après contournement.

## Capabilities

### New Capabilities

- `pause-apres-recul-evitement` — Arrêt temporisé entre le recul et le premier virage du contournement.

### Modified Capabilities

## Impact

Le travail se déroule en deux lots, FSM puis dashboard. La pause s’ajoute à la manœuvre par distances. Les réglages `SPEED_MPS`, `MAX_ACCELERATION` et la pause avant la décision d’évitement conservent leurs rôles. Le transport de configuration et les structures IPC restent stables.
