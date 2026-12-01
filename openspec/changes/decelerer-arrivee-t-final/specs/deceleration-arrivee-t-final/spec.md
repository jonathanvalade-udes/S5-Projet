# Spec Delta

## Purpose

Freiner progressivement après la détection du T final, sur une distance réglable, pour ne pas faire tomber la bille.

## ADDED Requirements

### Requirement: Décélération réglable au T final

À la détection du T final, la FSM SHALL freiner à décélération constante `a = v₀² / (2 · FINISH_STOP_DIST_M)`, bornée à `[MIN_ACCELERATION, MAX_ACCELERATION]`, jusqu’à ce que la vitesse profilée soit nulle.

#### Scenario: Arrêt nominal

- **WHEN** le T est détecté à 0,32 m/s avec `FINISH_STOP_DIST_M` = 0,20 m
- **THEN** la FSM freine à environ 0,26 m/s² et la vitesse profilée atteint zéro après environ 0,20 m, à un cycle FSM près

#### Scenario: Distance trop courte

- **WHEN** la décélération calculée dépasse `MAX_ACCELERATION`
- **THEN** la FSM freine à `MAX_ACCELERATION`, comme aujourd’hui

#### Scenario: Urgence pendant le freinage

- **WHEN** un arrêt d’urgence survient pendant le freinage d’arrivée
- **THEN** la puissance est coupée immédiatement

### Requirement: Arrêt complet avant le réarmement

La FSM SHALL rester en `Stopped` tant que la vitesse profilée n’est pas nulle et ne SHALL passer en `Armed` que 0,5 s après l’arrêt.

#### Scenario: Freinage long

- **WHEN** le freinage dure plus de 0,5 s
- **THEN** la FSM passe en `Armed` 0,5 s après l’arrêt, pas avant

### Requirement: Réglage depuis le client de télémétrie

La FSM SHALL accepter des distances finies de 0,03 à 0,60 m, utiliser 0,20 m par défaut et sauvegarder toute valeur valide dans `fsm.conf`. Le réglage SHALL être modifiable depuis le dashboard via `SetConfigKey`.

#### Scenario: Modification à chaud

- **WHEN** l’opérateur règle 0,30 m depuis le dashboard
- **THEN** la prochaine arrivée au T freine sur environ 0,30 m, et la valeur est conservée après le redémarrage

#### Scenario: Valeur invalide

- **WHEN** la FSM reçoit une distance non finie ou hors de la plage 0,03 à 0,60 m
- **THEN** la demande est refusée et la valeur active reste inchangée
