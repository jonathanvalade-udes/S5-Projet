# Design

## Context

L’état de déviation termine le recul sur une distance estimée, puis demande l’avance. Le profil de mouvement passe déjà par zéro lorsqu’on inverse le sens. Le réglage `OBSTACLE_STOP_WAIT_S` s’applique plus tôt, avant de décider du contournement.

## Goals / Non-Goals

**Goals**

Maintenir le braquage du recul pendant le freinage et la pause, puis déclencher le premier virage à partir d’une vitesse profilée nulle.

**Non-Goals**

Le périmètre conserve la vitesse commune, les distances et angles de la manœuvre et les interfaces IPC partagées. Le critère d’arrêt est la vitesse profilée disponible dans la FSM. La validation matérielle doit mesurer l’arrêt réel.

## Decisions

1. **Segment d’attente interne.** Insérer une phase entre `Reverse` et `TurnAway`. Émettre une consigne nulle et conserver le braquage du recul. Au premier zéro de la vitesse profilée, démarrer le minuteur à zéro. Cumuler uniquement les cycles suivants à l’arrêt avec le `dt` de la FSM. Aucun thread ni délai bloquant.
2. **Configuration par manœuvre.** Valider et sauvegarder `AVOID_POST_REVERSE_WAIT_S` auprès des autres réglages d’évitement. Capturer la durée au démarrage de la manœuvre pour qu’une modification TCP ne change pas une pause en cours. Préserver la durée par défaut si la clé est absente. Ajouter le temps configuré à l’échéance globale bornée de la manœuvre, sans réarmer le délai en cas d’arrêt d’urgence.
3. **Chaîne dashboard.** Ajouter l’entrée en secondes au catalogue Évitement. Réutiliser `POST /api/command`, la commande TCP `SetConfigKey` et le traitement de configuration FSM. Le champ suit le comportement des distances d’évitement dont la valeur n’est pas renvoyée dans le JSON de télémétrie. Le dashboard indique l’envoi et son absence de confirmation robot. L’intégration vérifie la valeur via le fichier persisté et par la durée observée.
4. **Validation.** Comparer l’horodatage du premier zéro au premier mouvement avant dans une simulation avec obstacle. Vérifier les angles pendant la pause, le risque de dépasser la zone de recul avec une rampe douce, puis la reprise de ligne avec le scénario déjà utilisé par les changements de mouvement.

## Risks / Trade-offs

- La vitesse profilée peut diverger de la vitesse physique → vérifier le maintien à l’arrêt et l’éventuel recul résiduel sur banc.
- Un compte à rebours commencé pendant le freinage raccourcirait la pause effective → couvrir explicitement ce cas dans les tests de navigation.
- L’interface peut accepter l’envoi alors que le robot rejette l’application → laisser la distinction visible et vérifier la persistance en bout de chaîne.

## Migration Plan

Livrer d’abord la FSM et son fichier de configuration, puis actualiser le dashboard. Régler 0 s pour supprimer le délai ajouté tout en conservant le passage par zéro avant la reprise.

## Résultats des essais

Les essais Godot ont utilisé la scène livrée à 50 Hz avec `SPEED_MPS=0.24`. Le délai est mesuré entre la première vitesse profilée nulle et le premier ordre de virage avant, pour le premier contournement de chaque essai.

| Rampe (m/s²) | Pause réglée (s) | Pause mesurée (s) | Premier contournement | Bille en place |
| ---: | ---: | ---: | --- | --- |
| 0,735 | 0 | 0 | Ligne retrouvée | Oui |
| 0,735 | 0,50 | 0,50 | Ligne retrouvée | Oui |
| 0,40 | 0 | 0 | Ligne retrouvée | Oui |
| 0,40 | 0,50 | 0,50 | Ligne retrouvée | Oui |

Le scénario automatique de Godot annonce un succès après avoir franchi son seuil de distance puis détecté une vitesse nulle. Le résultat du premier évitement a été vérifié séparément avec la transition de la FSM vers le suivi de ligne. Des tentatives au second obstacle ont atteint l’état d’échec dans certains rejeux, y compris avec une pause à 0 s. Ces essais ne valident pas l’enchaînement de plusieurs obstacles ni le mouvement sur le robot réel.

En pile isolée, le réglage de 0,50 s a été envoyé par `POST /api/command`, transmis par TCP et retrouvé dans la configuration et au redémarrage. Une demande de 5,1 s a été transmise et la configuration est restée à 0,50 s. Le test IPC direct a également vérifié le refus d’écriture lorsque le fichier est en lecture seule.
