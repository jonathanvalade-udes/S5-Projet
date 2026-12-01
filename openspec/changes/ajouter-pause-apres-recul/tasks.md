# Tasks

## 1. FSM et configuration

- [x] 1.1 Ajouter `AVOID_POST_REVERSE_WAIT_S` à `fsm.conf`, à la validation de la FSM et à sa documentation. Tester le défaut de 0,20 s, les bornes 0 et 5 s, les valeurs invalides et un échec de sauvegarde.
- [x] 1.2 Ajouter la phase d’arrêt après recul. Tester que le chronomètre part du premier zéro profilé, que le braquage de recul est conservé durant l’attente et que 0 s permet la reprise au premier cycle à zéro.
- [x] 1.3 Tester une modification à chaud pendant une manœuvre, l’échéance globale et l’interruption en urgence. Exécuter `./build.sh --test` sous Linux ARM64 et vérifier les tests de navigation.

## 2. Dashboard et commande TCP

- [x] 2.1 Ajouter le champ « Pause après le recul » à la section Évitement. Tester la clé, l’unité, les bornes et le défaut avec le test du catalogue, puis mettre à jour la documentation du dashboard.
- [x] 2.2 Vérifier qu’une saisie valide part vers la FSM via HTTP et TCP, et que le dashboard indique l’envoi sans le présenter comme une confirmation robot. Tester une saisie invalide et vérifier que le serveur local sert les actifs actualisés.

## 3. Validation intégrée

- [x] 3.1 Régler 0,50 s depuis le dashboard d’une pile isolée. Vérifier la transmission à la FSM, le contenu de `fsm.conf` après redémarrage et le refus côté FSM d’une durée hors plage.
- [x] 3.2 Rejouer le même obstacle dans Godot à vitesse égale avec une pause de 0 s puis de 0,50 s, avec les rampes de 0,735 et 0,40 m/s². Mesurer le temps entre le zéro profilé et le premier ordre d’avance, puis vérifier le contournement, la reprise de ligne et le maintien de la bille.
