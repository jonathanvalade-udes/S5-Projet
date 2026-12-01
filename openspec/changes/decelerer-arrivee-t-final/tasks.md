# Tasks

## 1. FSM

- [x] 1.1 Ajouter `FINISH_STOP_DIST_M=0.20` à `fsm.conf` avec un commentaire, puis sa validation, sa lecture dans `FSM::init` et sa branche dans `apply_config_key`. Tester le défaut, les bornes et les valeurs invalides.
- [x] 1.2 Calculer `m_finish_decel` à la détection du T et l’appliquer dans `compute_bounded_velocity`. Dans `test_fsm_navigator.cpp`, tester la distance d’arrêt à 0,20 et 0,32 m/s, ainsi que le bornage à `MAX_ACCELERATION`.
- [x] 1.3 Ne démarrer le délai vers `Armed` qu’à l’arrêt, et réinitialiser l’état d’arrivée. Tester un freinage de plus de 0,5 s et une urgence pendant le freinage. Mettre à jour `services/FSM/README.md`, puis exécuter `cd services && ./build.sh --test`.

## 2. Client de télémétrie

- [x] 2.1 Ajouter `FINISH_STOP_DIST_M` au catalogue `PARAMS` de `web/app.js`, puis l’ajouter dans `test_params_catalogue.js` : clé, bornes, défaut et requête `/api/command`. Mettre à jour le README du client.

## 3. Validation

- [ ] 3.1 Dans Godot, aller jusqu’au T avec `FINISH_STOP_DIST_M` à 0,03, 0,20 et 0,40. Relever la distance d’arrêt et vérifier que la bille reste en place.
- [ ] 3.2 Sur le robot réel, régler la valeur depuis le dashboard, mesurer la distance d’arrêt à la règle et vérifier que la bille ne tombe plus.
