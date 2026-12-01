# Proposal

## Why

Quand les capteurs voient le T final, la FSM passe en `Stopped` et freine à `MAX_ACCELERATION`, soit jusqu’à 0,735 m/s². À 0,32 m/s, le robot s’arrête en environ 7 cm et la bille tombe souvent. Aucun réglage ne permet d’adoucir cet arrêt.

## What Changes

- Ajouter dans `fsm.conf` le réglage `FINISH_STOP_DIST_M`, la distance de décélération après la détection du T. Défaut : 0,20 m. Plage : 0,03 à 0,60 m.
- À la détection du T, freiner à décélération constante `a = v₀² / (2·d)`, bornée par `[0,05 ; MAX_ACCELERATION]`.
- Rester en `Stopped` jusqu’à l’arrêt complet avant de lancer le délai de 0,5 s vers `Armed`.
- Ajouter le réglage « Distance de freinage au T » au client de télémétrie, avec le chemin TCP `SetConfigKey` existant. Le réglage se modifie à chaud et est sauvegardé.

## Choix : distance plutôt que temps

Une distance désigne directement l’endroit de l’arrêt, quelle que soit `SPEED_MPS`. Avec une durée, la distance d’arrêt change dès qu’on modifie la vitesse. Sans encodeur de roue, les deux réglages sont des estimations à partir de la vitesse commandée et ont la même précision.

## Capabilities

### New Capabilities

- `deceleration-arrivee-t-final` — Freinage réglable après la détection du T final.

### Modified Capabilities

## Impact

Deux lots : la FSM, puis le client de télémétrie. `services/libs/` et les structures IPC ne changent pas. La valeur n’est pas renvoyée dans la télémétrie, comme pour `AVOID_POST_REVERSE_WAIT_S`.
