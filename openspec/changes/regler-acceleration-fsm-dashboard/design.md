# Design

## Context

La FSM rejette actuellement `MAX_ACCELERATION` et publie la limite calculée de la coupelle dans `FSMConfig.max_acceleration`. Le dashboard affiche déjà ce champ. Le client transforme une demande `POST /api/command` en commande TCP `SetConfigKey`, que TelemetryService achemine vers le socket de la FSM.

## Goals / Non-Goals

**Goals**

Utiliser une valeur active cohérente dans le profil et le freinage, avec le même comportement depuis le fichier, la commande TCP et le dashboard.

**Non-Goals**

Le périmètre porte sur le réglage de la rampe et sa validation dans le scénario d’évitement existant. L’interface IPC, la calibration PWM et la géométrie de la coupelle restent les références du changement.

## Decisions

1. **Plafond et valeur active.** Appliquer le plafond demandé de 0,735 m/s², arrondi vers le bas par rapport au calcul géométrique. Proposer 0,05 m/s² comme borne basse, cohérente avec le plancher du profileur existant. Au démarrage, utiliser 0,735 si la clé est absente et diagnostiquer une valeur configurée hors plage. À chaud, refuser les demandes invalides et préserver la vitesse profilée. Publier la valeur active dans `FSMConfig.max_acceleration`.
2. **Rampe et freinage.** Limiter la rampe longitudinale au minimum du réglage opérateur et du budget disponible dans le modèle de la coupelle. Conserver une borne latérale issue de la géométrie. Déduire le plafond d’approche de la décélération disponible avec la marge de réaction du scénario. Vérifier que la distance d’activation du ralentissement ne retarde pas le freinage requis à rampe douce. L’arrêt d’urgence conserve la coupure immédiate.
3. **Trajet d’une demande.** Réutiliser `dashboard → POST /api/command → SetConfigKey TCP → TelemetryService → /tmp/fsm.sock`. Le retour passe par la télémétrie FSM, le JSON du client et le flux du dashboard. L’envoi HTTP ne vaut pas application par le robot. Réutiliser la confirmation sur télémétrie et traiter explicitement le rejet, l’échec de transport et l’expiration, y compris si les trames cessent. Tester les commandes via le dashboard et via le client TCP.
4. **Persistance.** Sauvegarder la valeur validée avec la configuration FSM. Faire remonter un échec de sauvegarde sans confirmer de réglage persistant. Réutiliser la voie de configuration et garder les opérations de fichier hors des calculs déterministes de mouvement. Tester un redémarrage avec valeur enregistrée et un fichier non accessible en écriture.
5. **Évitement.** Conserver les objectifs de distance et la reprise sur détection de ligne. Mesurer le recul résiduel à l’inversion et vérifier la marge avant obstacle, la durée totale et la trajectoire avec 0,40 m/s². Comparer à la référence de 0,735 m/s². Si une rampe très basse rend une manœuvre inaboutie, le délai doit conduire à un arrêt explicite.

## Risks / Trade-offs

- Une rampe plus douce allonge la distance de freinage → vérifier l’approche à vitesse égale et intégrer le délai de détection et de commande dans l’essai.
- La vitesse du robot est estimée depuis le PWM → distinguer les résultats simulés et les mesures sur banc. La limite affichée décrit une commande, pas une mesure d’accélération.
- Le changement de rampe modifie le recul résiduel → mesurer les transitions d’évitement et tester l’absence de reprise lorsque la ligne ne revient pas.

## Migration Plan

1. Livrer et vérifier la FSM avec la valeur par défaut actuelle, le réglage à chaud et la persistance.
2. Livrer ensuite le client dashboard aligné, avec le catalogue, les commandes manuelles, les tests et la documentation.
3. Réconcilier la règle qui retirait `MAX_ACCELERATION` dans le changement OpenSpec précédent avant son archivage. Pour revenir en arrière, restaurer la version FSM et les actifs du dashboard correspondants.


## Résultats de validation

Godot, scène livrée, 50 Hz et `SPEED_MPS=0.24` dans les deux essais. Les distances sonar ci-dessous sont les valeurs brutes observées dans Godot, arrondies au centimètre. Le début du freinage est le premier échantillon d’approche sous 0,239 m/s après établissement de la croisière. L’arrêt est relevé avant le recul.

| Rampe | Sonar au début du freinage | Sonar à l’arrêt | Début de la recherche de ligne dans l’évitement | Résultat |
| --- | ---: | ---: | ---: | --- |
| 0,735 m/s² | 21 cm | 17 cm | 4,74 s | Sept segments, reprise de ligne, bille présente |
| 0,40 m/s² | 24 cm | 17 cm | 5,24 s | Sept segments, reprise de ligne, bille présente |

Le moniteur Godot relève respectivement 1,764 et 0,997 m/s² en pointe. La limite appliquée concerne la commande longitudinale. Ces résultats proviennent de la simulation, les mesures sur banc relèvent de la validation matérielle.

Dans la pile isolée, `POST /api/command` a fait passer la télémétrie de 0,735 à 0,40 m/s². Une demande directe de 0,90 m/s² via TCP a laissé la configuration et la télémétrie à 0,40 m/s². Après redémarrage, la valeur est revenue à 0,40 m/s², avec `SPEED_MPS` à 0,32 m/s pendant les vérifications.
