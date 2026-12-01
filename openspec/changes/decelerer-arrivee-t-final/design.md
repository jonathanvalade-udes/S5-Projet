# Design

## Context

- `PolynomialLineTracker::update` signale le T dès que 4 capteurs sont actifs. `FsmNavigator::step` passe alors en `Stopped` avec `m_course_finished = true`.
- En `Stopped`, la consigne vaut 0 et la rampe freine à `longitudinal_limit(...)`, soit `MAX_ACCELERATION` en ligne droite.
- Après 0,5 s en `Stopped`, la FSM passe en `Armed` sans vérifier que le robot est arrêté.
- Il n’y a pas d’encodeur. Les distances sont estimées à partir de la vitesse profilée, convertie en puissance par `PHYSICAL_SPEED_AT_HALF_THROTTLE = 0,32 m/s` (mesurée au sonar).

## Decisions

1. **Calcul.** Au cycle de détection : `m_finish_decel = clamp(v₀² / (2·d), MIN_ACCELERATION, m_max_acceleration)`, où `v₀` est la vitesse profilée. Tant que `m_course_finished` est vrai, `compute_bounded_velocity` impose `m_finish_decel` au lieu de `longitudinal_limit(...)`. Le calcul est fait une fois, sans thread ni appel bloquant.
2. **Sortie de `Stopped`.** Le chronomètre de 0,5 s démarre au premier cycle où la vitesse profilée est nulle. `m_course_finished` et `m_finish_decel` sont remis à zéro à la sortie, en urgence et dans `reset_controllers()`. `must_cut_power` reste prioritaire.
3. **Configuration.** `FINISH_STOP_DIST_M` est lu dans `FSM::init` et appliqué dans `apply_config_key` : validation, puis sauvegarde, puis application. La valeur est figée à la détection du T, donc une modification à chaud ne change pas un freinage déjà en cours.
4. **Dashboard.** Une entrée est ajoutée au catalogue `PARAMS` de `tools/telemetryClient/web/app.js` : groupe vitesse, unité m, défaut 0,20, `hard: [0.03, 0.6]`, `rejectOutsideHard: true`. La description indique la décélération obtenue à `SPEED_MPS`.

## Risks / Trade-offs

- **Estimation sans encodeur.** Si la vitesse réelle vaut `k ×` la vitesse estimée, l’arrêt réel est à `k × d`. Il faut le mesurer à la règle sur le robot.
- **Dépassement du T.** Une distance longue fait rouler le robot au-delà du T sans suivi de ligne. La borne de 0,60 m limite ce risque.
- **Sonar ignoré pendant le freinage d’arrivée.** C’est déjà le cas aujourd’hui en `Stopped`. Il faut le noter dans le README.
- **Zone morte du moteur.** À très faible puissance, le robot peut s’arrêter un peu avant la consigne. C’est sans danger pour la bille.

## Migration Plan

FSM d’abord, puis dashboard. Sans la clé, la FSM utilise 0,20 m. Pour retrouver l’arrêt actuel, régler 0,03 m : la décélération est alors bornée à `MAX_ACCELERATION`.
