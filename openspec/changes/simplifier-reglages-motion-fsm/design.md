# Design

## Context

La FSM mélange vitesse cible et échelle PWM. Le contournement associe la plupart de ses changements de segment à une durée calibrée, donc changer la vitesse modifie la géométrie parcourue.

## Goals / Non-Goals

**Goals**

Obtenir une seule source de consigne et une manœuvre dont les points de transition dépendent de sa progression estimée.

**Non-Goals**

Le périmètre couvre la FSM, sa configuration et ses tests. La refonte du suivi de ligne, des capteurs et de l’arrêt d’urgence interservices relève de changements séparés.

## Decisions

1. **Consigne commune.** Les états autorisés au mouvement partent de `SPEED_MPS` avec leur direction. Les états d’arrêt demandent zéro. Les limites de courbe et d’approche réduisent la cible sans plancher de vitesse concurrent. Une inversion passe par zéro avec la rampe existante.
2. **Coupelle et calibration.** Conserver le modèle nominal g × profondeur / rayon et la cadence nominale de 50 Hz. Calculer la limite latérale à partir du braquage et partager le budget d’accélération estimé avec la rampe longitudinale. Convertir la vitesse profilée avec la référence fixe de 0,32 m/s à 50 %. Vérifier en simulation et sur banc la zone morte, la saturation et les changements de braquage. La calibration représente une estimation de la vitesse du robot.
3. **Évitement.** Relever les distances effectivement parcourues par segment sur le profil de référence avant de remplacer les durées par des objectifs de distance. Intégrer la vitesse estimée à partir de la commande appliquée par la FSM et du pas actif. Créditer la progression uniquement dans le sens demandé. Conserver les angles et la sortie sur redétection de ligne. Dimensionner des délais d’arrêt qui couvrent la plage validée, avec une borne totale. Ces délais servent uniquement à terminer une manœuvre en échec.
4. **Migration.** Adapter `fsm.conf` pour exposer `SPEED_MPS`. Reprendre explicitement l’ancienne croisière lors de la migration d’un fichier personnalisé et signaler les autres clés obsolètes. Refuser leurs mises à jour à chaud. Préserver les champs IPC comme données de lecture et documenter la signification des valeurs publiées. La nouvelle version de la FSM et son fichier de configuration se déploient et se restaurent ensemble.

## Risks / Trade-offs

- Vitesse estimée incertaine sous la zone morte ou en cas de patinage. Valider une plage exploitable sur banc et conserver une échéance d’arrêt indépendante de l’odométrie.
- Distance équivalente sans trajectoire identique si le servo atteint son angle avec retard. Vérifier l’écart de trajectoire et la reprise de ligne à deux vitesses avant d’élargir la plage.
- Le freinage et le braquage réels peuvent dépasser le modèle nominal. Valider le déplacement de la bille en simulation puis sur le robot.

## Rejeu de référence à 50 Hz

Le rejeu de la FSM d’origine avec la rampe et la calibration nominale a donné les mesures ci-dessous. Les distances sont estimées à partir de la commande. Le parcours Godot de référence s’est terminé en 24,28 s après 4,95 m, avec retour en suivi de ligne après l’évitement et sans chute de la bille.

| Segment | Durée jusqu’à la transition | Distance estimée signée | Braquage demandé |
| --- | ---: | ---: | ---: |
| Recul | 1,70 s | −0,253 m | 0° |
| Virage de sortie | 1,12 s | +0,106 m | +45° |
| Diagonale | 1,12 s | +0,179 m | 0° |
| Contre-virage | 0,72 s | +0,115 m | −45° |
| Avance parallèle | 1,02 s | +0,163 m | 0° |
| Virage vers la ligne | 0,72 s | +0,115 m | −45° |
| Recherche sans détection | 3,52 s | +0,563 m | 0° |

## Validation après migration

Le virage de retour a été porté de 0,115 m à 0,145 m après un premier échec de reprise à 0,16 m/s. Avec cette géométrie, les trois essais à 50 Hz sur la scène Godot livrée ont exécuté les sept segments, repris le suivi de ligne et conservé la bille.

| SPEED_MPS | Distance du scénario | Durée du scénario | Reprise de ligne |
| ---: | ---: | ---: | --- |
| 0,16 m/s | 4,76 m | 30,62 s | Oui |
| 0,24 m/s | 4,86 m | 21,50 s | Oui |
| 0,32 m/s | 4,96 m | 17,33 s | Oui |

Le moniteur Godot a relevé un pic de 1,764 m/s² dans ces essais (1,795 m/s² dans le rejeu d’origine). La limite de la rampe s’applique au modèle de commande. Le pic simulé dépasse le seuil nominal de la coupelle. Les mesures de vitesse, de trajectoire et de maintien de la bille sur banc et sur piste réelle restent à faire.
