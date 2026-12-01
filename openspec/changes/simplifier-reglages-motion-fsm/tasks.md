# Tasks

## 1. Référence et configuration FSM

- [x] 1.1 Rejouer la manœuvre actuelle à 50 Hz et relever distances, angles, temps et état de la bille pour chaque segment. Conserver ces traces comme référence du changement.
- [x] 1.2 Introduire `SPEED_MPS` et documenter la migration depuis `STRAIGHT_CRUISE_SPEED`. Tester le rejet des valeurs invalides, des clés obsolètes à chaud et l’absence de priorité des anciennes vitesses dans les fichiers.

## 2. Commande commune et évitement

- [x] 2.1 Dériver les cibles avant et arrière de la même consigne. Vérifier avec deux vitesses que le suivi, le recul et tous les segments avancés suivent la valeur commune.
- [x] 2.2 Appliquer les réductions calculées, la rampe issue de la coupelle et la conversion PWM fixe. Vérifier le freinage, l’inversion par zéro, la coupure d’urgence, les virages et une même vitesse profilée obtenue avec deux réglages.
- [x] 2.3 Remplacer les durées de progression par les distances de référence. Tester la fin d’un segment à deux allures, la vitesse résiduelle opposée, la détection de ligne et l’arrêt à échéance.
- [x] 2.4 Vérifier que l’IPC reste stable et que les anciens paramètres ne pilotent plus la FSM. Documenter la nouvelle clé à utiliser par les clients.

## 3. Validation intégrée

- [x] 3.1 Lancer `./build.sh --test` depuis `services/` sous Linux ARM64 et vérifier les tests de mouvement et d’évitement.
- [ ] 3.2 Comparer deux vitesses en simulation Godot puis sur banc et sur le parcours. Mesurer la vitesse réelle, l’écart de trajectoire, la reprise de ligne et le maintien de la bille. Documenter la plage de vitesse effectivement validée.
