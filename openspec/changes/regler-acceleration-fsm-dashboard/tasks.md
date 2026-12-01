# Tasks

## 1. FSM et configuration

- [x] 1.1 Ajouter `MAX_ACCELERATION` à `fsm.conf`, rétablir sa mise à jour à chaud et publier la valeur appliquée. Tester la valeur par défaut, 0,40, la borne 0,735, une valeur hors plage et une valeur non finie. Vérifier la persistance après redémarrage et le traitement d’un échec d’écriture.
- [x] 1.2 Appliquer la rampe au départ, au freinage et à l’inversion. Adapter le plafond d’approche à la décélération disponible. Tester à vitesse initiale égale les rampes de 0,735 et 0,40, la conservation de l’état lors d’une mise à jour à chaud, et la coupure d’urgence immédiate.
- [x] 1.3 Vérifier la progression par distance, l’inversion du recul vers l’avance et l’arrêt à échéance avec la rampe douce. Mettre à jour la documentation FSM et exécuter `./build.sh --test` sous Linux ARM64.

## 2. Client de télémétrie et dashboard

- [x] 2.1 Rendre le champ `MAX_ACCELERATION` modifiable, afficher ses bornes et conserver `SPEED_MPS` comme seule vitesse. Vérifier le catalogue et la commande manuelle, y compris le rejet local d’une saisie invalide.
- [x] 2.2 Vérifier la sérialisation et le routage de `MAX_ACCELERATION` via HTTP et TCP avec les tests du client. Vérifier la valeur appliquée dans le JSON de télémétrie, puis l’affichage confirmé, le rejet de commande et l’expiration de la confirmation sans nouvelle trame. Documenter ces états dans le README du client.
- [x] 2.3 Reconstruire ou actualiser les actifs du dashboard local et vérifier que le serveur présente le nouveau contrôle. Garder l’accès à la commande TCP sans dépendance au navigateur.

## 3. Validation bout en bout

- [x] 3.1 Dans une pile de test isolée, régler 0,40 depuis le dashboard, vérifier le passage TCP jusqu’à la FSM et la valeur de retour. Renvoyer une valeur hors plage via TCP pour vérifier le rejet côté robot. Redémarrer la FSM et vérifier la persistance.
- [x] 3.2 Rejouer le même scénario Godot au même `SPEED_MPS` avec les rampes de 0,735 et 0,40. Relever le début du freinage, la distance d’arrêt, les segments d’évitement, le retour en suivi de ligne et l’état de la bille. Distinguer les résultats Godot des essais matériels.
