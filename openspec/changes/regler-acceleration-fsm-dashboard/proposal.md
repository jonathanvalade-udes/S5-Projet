# Proposal

## Why

La limite de la coupelle est calculée par la FSM et affichée en lecture seule. Un réglage de rampe plus douce permet d’adapter les départs et freinages sans modifier la vitesse de référence.

## What Changes

- Rendre `MAX_ACCELERATION` réglable dans la FSM et le dashboard, avec un plafond de 0,735 m/s².
- Appliquer la valeur active à la rampe et au calcul d’approche d’un obstacle. Vérifier la reprise de ligne après contournement avec une rampe plus douce.
- Envoyer le réglage à chaud par le chemin HTTP et TCP existant, le persister dans `fsm.conf` et afficher la valeur confirmée par la télémétrie.
- Garder `SPEED_MPS` comme unique réglage de vitesse.

## Capabilities

### New Capabilities

- `reglage-acceleration-fsm` — Ajustement borné de la rampe depuis la configuration ou le dashboard et confirmation de la valeur appliquée.

### Modified Capabilities

## Impact

Deux lots successifs couvrent la FSM, puis le client de télémétrie et son dashboard. Le champ de télémétrie et la commande de configuration TCP existent déjà. Le changement prolonge la proposition `simplifier-reglages-motion-fsm` et remplace sa décision de retirer `MAX_ACCELERATION`.
