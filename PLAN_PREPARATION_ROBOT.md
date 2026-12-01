# Plan de préparation du robot (branche `robot-readiness`)

> **But** : arriver aux essais finaux avec un robot qui a été vérifié de bout en bout, en peu de temps.
> **Point de départ** : le robot fonctionnait déjà bien avec l'ancien suivi de ligne. Nouveauté à valider : le suiveur polynomial (`PolynomialLineTracker`, commit `0a7956c`).
> **Règles** (AGENTS.md) : un seul service modifié par tâche, un plan avant chaque modification, `services/libs/` intouchable, aucun `git push` hors de cette branche sans accord.

Légende : `[ ]` à faire · `[x]` fait · **Critère** = ce qui doit être vrai pour passer à la phase suivante.

---

## Décisions prises

| Sujet | Décision |
| :--- | :--- |
| Suivi de ligne | On garde le suiveur polynomial (braquage continu, proportionnel à la position de la ligne). |
| Valeurs de braquage fixes | À éviter : le braquage doit dépendre de la position mesurée de la ligne, pas d'un angle choisi à la main. Voir la section « Perte de ligne » ci-dessous. |
| Distance d'arrêt | Inchangée : `OBSTACLE_STOP_DIST_CM=20`. |
| `fsm.conf` du robot | Pas besoin de le conserver : on envoie celui du dépôt (`HZ=50`). |
| Repli | Les binaires actuellement sur le robot sont la référence qui marche : on les copie dans `/root/known_good/` avant tout déploiement. |

---

## Phase 0 : mise en place (15 min)

- [x] Branche `robot-readiness` créée à partir de `main` (identique à `origin/main`).
- [ ] Démarrer Docker Desktop (arrêté au moment de la rédaction). Contrôle : `docker info` répond.
- [ ] Obtenir l'accès SSH au robot et noter l'adresse IP : `ssh root@<ip> echo ok`.
- [ ] **Sauvegarder l'existant du robot** (avant tout envoi) :
  ```bash
  ssh root@<ip> 'mkdir -p /root/known_good && cp -p /root/init /root/FSM /root/Motors /root/Sensors /root/TelemetryService /root/PeripheralsService /root/*.conf /root/known_good/ 2>/dev/null; ls -l /root/known_good'
  mkdir -p ../robot-backup && scp -r root@<ip>:/root/known_good ../robot-backup/
  scp root@<ip>:'/etc/picar_line_calibration /etc/picar_steering_offset' ../robot-backup/ 2>/dev/null
  ```
  (`deploy.sh` ne garde qu'une seule sauvegarde dans `/root/backup_prev`, écrasée au déploiement suivant : d'où `known_good`.)

**Critère** : Docker répond, SSH fonctionne, `known_good` existe sur le robot et en copie locale hors du dépôt.

---

## Phase 1 : vérifications hors robot (≈ 45 min)

### 1.1 Tests automatiques
- [x] `ctest` (sous WSL) : 8 tests sur 9 passent ; `test_telemetry` échoue (écriture USB désactivée, voir résultats plus bas).
- [ ] `cd services && ./build.sh --test` sous Docker (chemin officiel) : à refaire.
- Repli sans Docker : sous WSL, `cmake -S services -B ~/picar-build && cmake --build ~/picar-build -j && ctest --test-dir ~/picar-build`.

### 1.2 Simulation Godot avec le suiveur polynomial
- [ ] Sous WSL : `./services/run_sim.sh -d droite`, puis dans Godot « Localhost » → Connect → Start FSM.
- [ ] Parcours à passer, avec **et** sans mode réaliste (touche `R`) : `parcours`, `parcours1`, `parcours2` (nouveaux).
- [ ] Obstacle contourné à droite **et** à gauche (`-d gauche`).
- [ ] Arrivée : arrêt sans chute de bille.
- **Critère** : au moins 3 tours complets sans décrochage ni arrêt prématuré, bille jamais tombée. Si le premier virage échoue en mode réaliste (problème déjà noté dans le journal), retoucher `LINE_KP` / `LINE_KD` dans `fsm.conf` avant de continuer.

### 1.3 Modifications proposées du service FSM (à approuver avant de coder)
Tout reste dans le service FSM ; aucune bibliothèque partagée touchée.

| # | Problème constaté | Correction proposée |
| :-: | :--- | :--- |
| a | **Perte de ligne** : le suiveur garde son ancien braquage, qui ne s'atténue qu'avec une constante de temps de 2 s. En plus, la ligne est « détectée » dès que la somme des noirceurs dépasse 0,05, donc un seul capteur bruité compte comme une ligne. | Pas d'angle plafond fixe. (1) Détecter la ligne avec un seuil de noirceur (une valeur de capteur, pas un angle). (2) Faire décroître la dernière position connue avec une constante de temps réglable (`LINE_LOST_DECAY_S` dans `fsm.conf`). Le braquage reste proportionnel à cette position. |
| b | Après un évitement, l'historique du suiveur est périmé : la première commande peut recevoir un à-coup de dérivée (jusqu'à ≈ 16°). | Remettre le suiveur à zéro au retour en suivi de ligne. |
| c | **Capteurs figés** : si le service Sensors se bloque, le FSM lit les anciennes valeurs sans fin ; le chien de garde de 250 ms ne se déclenche jamais. | Compter les cycles où l'horodatage de publication (`getLastRefresh()`) ne change pas, et passer en `Failure` au-delà de 250 ms. |
| d | ~~Reprise après Failure/Abort par le bouton physique~~ | **Abandonné** : le bouton fonctionne, on n'y touche pas. |
| e | Code mort laissé par le changement de suiveur (`m_last_steer_degrees`, `LINE_VISIBLE_THRESHOLD`, `LINE_LOST_MAX_STEER_DEG`, paramètre `reverse_speed`). | Nettoyage à faire avec (a). |

- [ ] Pour chaque correction acceptée : test unitaire dans `services/tests/test_fsm_navigator.cpp`, puis relancer 1.1 et 1.2.

**Critère** : tests verts, trois tours en simulation, aucune régression sur l'évitement.

### Résultats de la phase 1 (1er décembre)

**Tests (WSL)** : 8 tests sur 9 passent. `test_telemetry` échoue (`found_usb_file`) : l'écriture USB est désactivée dans `TelemetryService` depuis le commit `8a638f9` (« cleanup », 5 nov.) alors que le test l'attend encore. Sans lien avec le suivi de ligne ; à régler (réactiver ou adapter le test) avant de parler de « 9 tests verts ».

**Simulation headless** (Godot 4.7.2 `--headless -- --optuna`, scène actuelle : départ sur `parcours2`, deux obstacles) :

| Version du suiveur | Cas | Résultat |
| :--- | :--- | :--- |
| Polynomial `0a7956c` (position amortie, constante de temps 2 s) | droite | **Échec** : l'évitement réussit, mais après la ligne retrouvée le robot la perd, les roues se redressent et il roule droit 60 s sur le sol blanc (14 m) |
| Ancien suiveur `7bc99ce` (plafond 15°) | droite | La ligne est retrouvée, puis arrêt à 2,85 m (barre d'arrivée détectée) |
| Polynomial + dernière position gardée (expérience) | droite, sans réalisme, 3 essais | Évitement et ligne retrouvée à chaque fois, puis 2e obstacle atteint à 4,75 m (2e évitement amorcé) |
| idem | gauche, sans réalisme | Tour complet, arrêt à la barre (4,06 m, 20 s) |
| idem | droite, réalisme, 2 essais | 1 tour complet (4,42 m) ; 1 arrêt à 2,74 m (arrêt précoce probable) |
| idem | gauche, réalisme | **Échec** : ligne retrouvée une fois, puis perdue ; les roues restent à 23,5° et le robot tourne en rond 50 s |

**Ligne perdue trop longtemps : arrêt d'urgence (fait, commit `efc1f66`)** : nouvelle clé `LINE_LOST_TIMEOUT_S` dans `fsm.conf` (10 s par défaut, 0 = désactivé, modifiable à chaud). Au-delà, le FSM passe en `Failure` avec arrêt d'urgence au lieu de rouler ou tourner en rond. Les reprises normales après un évitement durent de 0,5 à 6,7 s en simulation : 10 s laisse de la marge. Le journal du FSM affiche « Ligne retrouvée après X s » à chaque reprise ; sur le robot, utiliser ces valeurs pour ajuster la limite. Ce que ça change dans les essais ci-dessus : le cas « tourne en rond 50 s » (gauche, réalisme) se termine maintenant par un arrêt après 10 s.

**Essais après ce correctif** (simulation) :

| Cas | Résultat |
| :--- | :--- |
| Droite, sans réalisme | Évitement + ligne retrouvée, 2e obstacle atteint à 4,7 m (stable sur 4 essais) |
| Droite, réalisme (6 essais) | Variable : 1 tour complet, 2 arrêts précoces à 2,7–2,8 m, 3 `Failure` « ligne perdue 10 s » vers 4,6 m |
| Gauche, sans réalisme | 1 tour complet, puis 3 échecs : l'évitement abandonne (`7→9`, ruban non retrouvé dans les 3,5 s de l'étape 12), sans toucher l'obstacle |
| Gauche, réalisme | Même échec de l'évitement |

Ces échecs montrent que le problème restant est **la reprise de la ligne après l'évitement** : la voiture recoupe le ruban en biais, le voit à peine, puis roule presque droit. Le suiveur polynomial plafonne à ≈ 26° quand la ligne est au bord (`45° · x² · 0,58`), ce qui est peut-être trop peu pour se réaligner. Piste testée et abandonnée : ignorer la barre d'arrivée après une perte de ligne (l'arrêt précoce disparaît, mais les `Failure` restent). Pistes ouvertes : (1) régler `AVOID_RETURN_TIME_S` / angles pour l'évitement à gauche ; (2) renforcer le braquage à la reprise ; (3) savoir où se trouve la barre d'arrivée sur `parcours2` pour reconnaître un arrêt précoce. À trancher sur le robot, où les capteurs réels se comportent différemment.

### Résultats après réglage (1er décembre, fin de journée)

En traçant la trajectoire du robot sur la carte du ruban (option `--trace` du runner Godot), trois causes sont apparues :

1. **Gain trop faible** : sans aucun obstacle, le suiveur polynomial ratait déjà chaque virage de `parcours2`. `LINE_KP=0.58`
   venait de l'ancien PD ; avec la loi polynomiale il donne au plus 26° de braquage (rayon ≈ 29 cm). Nouveau réglage :
   **`LINE_KP=1.5`, `LINE_KD=0.15`** (le KD amortit les oscillations dues à la latence de 60 ms du mode réaliste).
2. **Correction apprise (« trim ») ajoutée à l'évitement** : elle compte deux fois le biais des roues (déjà compensé par
   `STEERING_OFFSET` dans Motors) et, bornée à ±45°, rendait la manœuvre asymétrique : à gauche, la voiture heurtait le
   premier obstacle. Supprimée.
3. **Fausses arrivées** : recouper le ruban en biais allume 4 capteurs comme la barre d'arrivée. La barre n'est maintenant
   acceptée qu'après **0,5 s de suivi sans perte de ligne**. Aucune fausse arrivée depuis.

Aussi : `AVOID_RETURN_TIME_S=6` (au lieu de 3,5) pour laisser plus de temps pour retrouver le ruban après l'évitement.

| Scénario (`parcours2`) | Avant | Après |
| :--- | :--- | :--- |
| Suivi de ligne seul, sans réalisme | Boucles à chaque virage, pertes de ≈ 5 s | Aucune perte, 21 s |
| Suivi de ligne seul, réalisme (biais des roues calibré) | — | 6/6 arrivées à la vraie barre, 23 s |
| 2 obstacles, sans réalisme, droite et gauche | 0/2 | 3/3 arrivées |
| 2 obstacles, réalisme calibré, droite | 0/2 | 3/4 arrivées |
| 2 obstacles, réalisme calibré, gauche | 0/2 | 1/4 arrivées |

**Seul cas encore fragile** : le 2e obstacle (`obstacle3`) est posé ≈ 16 cm après un virage à 90°. Le robot démarre
l'évitement en plein virage, donc pas aligné avec la ligne ; la manœuvre en boucle ouverte rate le ruban (ou, à gauche,
le rejoint dans le mauvais sens). Un obstacle sur une ligne droite est évité de façon fiable des deux côtés.

« Réalisme calibré » = mode réaliste avec `REALISM_STEER_BIAS_DEG=0`, c'est-à-dire un robot dont le décalage de direction a
été réglé (phase 3, `test_servo.sh`). Avec le biais de 4° non compensé, les résultats sont moins bons : **calibrer
`STEERING_OFFSET` sur le robot est indispensable**.

**Conclusion (première expérience)** : garder la dernière position mesurée quand la ligne est perdue règle le cas nominal (le robot revient vers la ligne au lieu de se redresser), mais « garder pour toujours » fait tourner en rond quand la ligne n'est pas retrouvée. Prochaines pistes, sans angle fixe : (1) limiter le temps de perte (`LINE_LOST_DECAY_S`, puis balayage ou arrêt sûr) ; (2) vérifier l'arrêt précoce après évitement (seuil de la barre d'arrivée).

**Attention WSL** : l'horloge de WSL retarde d'environ 5 h sur Windows, donc `make` peut croire un binaire à jour après une modification de fichier. Après un changement d'en-tête, recompiler avec `cmake --build ~/picar-build --target FSM --clean-first`.

---

## Phase 2 : compilation, déploiement, configuration (≈ 30 min)

- [ ] `./services/build.sh --embedded --static` (Docker). Vérifier que les 6 binaires sont dans `services/build-embedded/`.
- [ ] Comparer la configuration du robot avec le dépôt : `diff ../robot-backup/known_good/fsm.conf fsm.conf` (et `motors.conf`, `sensors.conf`).
- [ ] Déployer : `./services/deploy.sh --host <ip>` (sauvegarde automatique dans `/root/backup_prev`).
- [ ] Envoyer la configuration du dépôt, que `deploy.sh` n'envoie pas : `scp fsm.conf motors.conf sensors.conf root@<ip>:/root/`.
- [ ] Vérifier **`HZ=50`** dans `/root/fsm.conf` (sans la clé, le FSM tourne à 100 Hz et l'évitement échoue).
- [ ] Vérifier le décalage de direction : trois sources existent (valeur compilée −5°, `/etc/picar_steering_offset`, `motors.conf`). C'est `STEERING_OFFSET` de `/root/motors.conf` qui s'applique au final.

**Critère** : `/root/init` démarre les 5 services, aucun redémarrage en boucle dans les journaux.

---

## Phase 3 : banc d'essai, roues décollées du sol (≈ 45 min)

| Contrôle | Comment | Critère |
| :--- | :--- | :--- |
| Services | Client télémétrie (port 91) connecté | FSM, Sensors, Motors, Telemetry vivants, `heartbeat` qui avance |
| Suiveur de ligne | Lire les 5 valeurs ADC sur blanc puis sur le ruban noir | Écart net sur les 5 voies ; sinon refaire `python3 tools/calibrate_line.py` (écrit `/etc/picar_line_calibration`) |
| Sens droite/gauche | Passer le ruban sous le capteur 1 puis le capteur 5 | Braquage vers le bon côté (+ = droite) |
| Direction | `tools/test_servo.sh` | Roues droites à 0° (ajuster `STEERING_OFFSET`) |
| Moteurs | Petit ordre de marche avant puis arrière | Sens correct ; sinon `INVERT` dans `motors.conf` |
| Ultrason | Obstacle à 10, 20, 30, 50 cm au mètre ruban | Écart ≤ 1 cm, pas de valeurs aberrantes |
| Bouton Start | Appui physique | FSM passe de `Armed` à `LineFollowingForward` |
| Arrêt d'urgence | Bouton du client web | Roues coupées immédiatement |
| Panne Sensors | `killall -9 Sensors` pendant le roulage (roues en l'air) | Le robot doit s'arrêter (dépend de la correction 1.3 c) |
| Panne FSM | `killall -9 FSM` | Moteurs coupés en moins de 250 ms (chien de garde de Motors) |

**Critère** : tous les contrôles passent. Un contrôle qui échoue bloque la phase 4.

---

## Phase 4 : essais au sol, dans l'ordre des tests du PRD (le gros du temps)

Enregistrer chaque essai avec l'export CSV du client de télémétrie. Batterie bien chargée : l'évitement est calibré sur 0,16 m/s (25 % de puissance) et dépend de la tension.

| Essai | Contenu | Critère |
| :--- | :--- | :--- |
| T1 | Ligne droite, accélération avec la bille | Bille en place, `a ≤ 0,735 m/s²` (aucune violation dans la télémétrie) |
| T2 | Virage de rayon 120 mm | Pas de décrochage, bille en place |
| Tour complet | Suiveur polynomial, piste d'entraînement | 3 tours de suite sans sortie de ligne |
| T4 | Arrêt devant l'obstacle, 10 essais | Distance finale = 200 mm ± 30 mm au mètre ruban |
| T5 | Recul sur le ruban | Moins de 200 mm, ruban toujours vu |
| S4 | Évitement à droite puis à gauche | Ligne retrouvée, bille en place. Régler les `AVOID_*` depuis le panneau web (valeurs d'essai) |
| Piste inconnue | Autre disposition de ruban et d'obstacles | 3 passages sans faute |
| Arrivée | Barre d'arrivée | Arrêt progressif, pas de faux départ d'arrêt en cours de tour |

**Critère** : tous les essais ci-dessus passent ; chaque réglage modifié est noté.

---

## Phase 5 : verrouillage et répétition générale (≈ 30 min)

- [ ] Récupérer sur le robot les fichiers finaux : `scp root@<ip>:'/root/*.conf /etc/picar_line_calibration /etc/picar_steering_offset' ...`.
- [ ] Décider ensemble de ce qui entre dans le dépôt (calibration et décalage de direction propres à ce robot, réglages `AVOID_*` finaux).
- [ ] Copier les binaires finaux dans `/root/known_good_final/`.
- [ ] Répétition générale : démarrage à froid → bouton Start → parcours complet avec obstacle → arrivée, **3 fois de suite**, dans les conditions de l'épreuve.
- [ ] Ajouter une entrée au journal de bord (`latex/log-book/logs/`).
- [ ] Mettre à jour les documents périmés : `PLAN.md` (mentionne `run_sim.ps1`, qui n'existe pas), `services/README.md` (7 tests au lieu de 9).

**Critère** : 3 répétitions réussies d'affilée, configuration finale sauvegardée.

---

## Ordre de repli si le temps manque

1. Phases 0, 2 et 3 (sans elles, on ne sait pas dans quel état est le robot).
2. Un tour complet, l'arrêt devant l'obstacle, l'évitement (phase 4).
3. Corrections 1.3 a et c.
4. Le reste.
