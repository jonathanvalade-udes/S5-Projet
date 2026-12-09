# FastDrink Telemetry Client & Dashboard Web (C++17)

Outil client TCP avec tableau de bord web interactif pour la télémétrie et le contrôle du robot FastDrink (PiCar-S), conçu pour tourner en **une seule commande** sur n'importe quel ordinateur (**macOS, Linux, Windows**).

---

## 🚀 Fonctionnalités Clés

* **Protocole TCP conforme à 100%** :
  * Connexion au port **TCP 91** de `TelemetryService`.
  * Poignée de main obligatoire **Ping/Pong** avec somme de contrôle **CRC32** IEEE 802.3.
  * Réception et désérialisation du flux continue de [`CarTelemetry`](file:///Users/jonathanvalade/Documents/Github/S5-Projet/services/libs/shared-headers/car/full_packet.hpp).
* **Interface Utilisateur Moderne (Web locale)** :
  * Accessible sur `http://localhost:8080`.
  * Visualisation en direct des 5 capteurs optiques TCRT5000 (S1 à S5).
  * Jauge de distance HC-SR04 avec seuils de danger/sécurité.
  * Affichage des accélérations, papillons PWM gauche/droit et angle de braquage.
  * Badge d'état de la machine d'état FSM (`LineFollowingForward`, `CollisionRisk`, etc.).
* **Panneau de Commandes Interactif** :
  * Boutons d'action rapide : **Départ FSM** (`trigger_start`), **Arrêt d'Urgence** (`emergency_stop`), **Export USB** (`export_usb`).
  * Panneau **Réglages du robot** : 31 réglages en 7 groupes (vitesse, suivi de ligne, obstacle, évitement en 12 étapes, moteurs, capteurs, fréquences). Chaque ligne a un titre clair, une description, la valeur par défaut, la plage conseillée, les limites du robot et la valeur actuelle lue en direct. Recherche, bouton « Appliquer les valeurs modifiées » par groupe. Voir la section *Réglages du robot* plus bas.
  * Console terminal intégrée pour envoyer n'importe quelle commande personnalisée.
* **Respect des règles du projet** :
  * En-têtes [`services/libs/shared-headers`](file:///Users/jonathanvalade/Documents/Github/S5-Projet/services/libs/shared-headers) utilisés **strictement en lecture seule**.

---

## 🐳 Lancement avec Docker (Recommandé)

Aucune dépendance locale (pas besoin de compilateur C++, X11 ou VNC).

### 1. Lancer le client

Depuis la racine du projet ou depuis `tools/telemetryClient` :

```bash
cd tools/telemetryClient
docker compose up --build
```

Ouvrez ensuite votre navigateur sur : **[http://localhost:8080](http://localhost:8080)**

### 2. Se connecter au PiCar physique (Wi-Fi)

Si le robot a une adresse IP sur votre réseau local (ex: `192.168.1.50`) :

```bash
PICAR_HOST=192.168.1.50 docker compose up
```

---

## 💻 Compilation et Exécution Locale (Sans Docker)

Si vous disposez de CMake et d'un compilateur C++17 :

```bash
cd tools/telemetryClient
mkdir -p build && cd build
cmake ..
cmake --build .

# Exécution avec arguments personnalisés
./telemetry_client --ip 127.0.0.1 --port 91 --web-port 8080
```

### Options CLI disponibles :
* `--ip <host>` : Adresse IP de `TelemetryService` (défaut : `127.0.0.1` ou variable `PICAR_HOST`).
* `--port <port>` : Port TCP du robot (défaut : `91` ou variable `PICAR_PORT`).
* `--web-port <port>` : Port du serveur web local (défaut : `8080` ou variable `WEB_PORT`).
* `--web-root <dir>` : Répertoire des fichiers web (défaut : `web`).
* `--no-web` : Désactive le serveur web (mode console pure).

---

## ⚙️ Réglages du robot (panneau web)

Le panneau est **généré** à partir d'un seul catalogue, `PARAMS`, au début de la section « RÉGLAGES DU ROBOT » de `web/app.js`.

| Information affichée | Sens |
| --- | --- |
| **Défaut** | Valeur de `fsm.conf` |
| **Conseillé** | Plage qui marche en pratique. Un avertissement orange, jamais un blocage : on peut saisir n'importe quelle valeur |
| **Limite du robot** | Selon le réglage, le robot borne la valeur ou refuse la demande. Le dashboard bloque les valeurs hors plage pour `SPEED_MPS` |
| **Actuel (robot)** | Valeur renvoyée par le robot dans la télémétrie. Après « Appliquer », l'étiquette indique *Confirmé par le robot*, ou *Le robot a gardé X au lieu de Y* après 4 s |
| *Pas de retour du robot* | Réglage que la télémétrie ne renvoie pas (par exemple la distance de ralentissement et les distances intermédiaires d’évitement) : l'envoi n'est pas confirmé, voir la console du FSM |

Ajouter un réglage : une entrée dans `PARAMS` (champs expliqués dans l'en-tête de la section). Le service concerné doit accepter la clé.

### Vérifier que le catalogue colle au robot

```bash
node tools/telemetryClient/tests/test_params_catalogue.js
```

Le test vérifie, pour chaque réglage : la clé existe dans le code du service ; la valeur « actuelle » existe dans le JSON de `ProtocolHandler.cpp` ; le défaut est celui de `fsm.conf` ; les limites affichées sont celles du code C++ ; et tout réglage accepté par le FSM est présent dans l'interface.

### Vitesse et accélération

`SPEED_MPS` est la seule consigne de vitesse modifiable, de 0,05 à 0,32 m/s. `MAX_ACCELERATION` règle la rampe de 0,05 à 0,735 m/s². Le formulaire envoie la demande à la FSM via le client TCP. La valeur affichée vient de la télémétrie FSM. Le panneau indique une erreur d’envoi ou une demande non confirmée si le robot ne renvoie pas la valeur attendue. Le panneau d’évitement expose les angles et les distances de la manœuvre.

**Distance de freinage au T final** envoie `FINISH_STOP_DIST_M` à la FSM via
TCP. La plage est de 0,03 à 0,60 m (0,20 m par défaut). Au T, la FSM freine à
`vitesse² / (2 × distance)`, plafonné par `MAX_ACCELERATION`. 0,03 m redonne
l’arrêt sec. La valeur est sauvegardée et vaut pour la prochaine arrivée. La
télémétrie ne renvoie pas ce réglage : l’interface confirme l’envoi, pas
l’application.

Dans **Suivi de ligne**, **Ralentissement en courbe** envoie
`CURVE_SLOWDOWN_GAIN` à la FSM via TCP. La plage est de 0 à 0,80 (0 par
défaut : désactivé). La FSM réduit la vitesse de référence selon la position
de la ligne, avec la même courbe que la direction : presque rien au centre,
−40 % sous un capteur extérieur avec 0,40. Si la ligne est perdue, la vitesse
du moment est gardée. La télémétrie ne renvoie pas ce réglage : l’interface
confirme l’envoi, pas l’application.


Dans **Évitement d’obstacle**, **Pause après le recul** envoie
`AVOID_POST_REVERSE_WAIT_S` à la FSM via TCP. La plage est de 0 à 5 s
(0,20 s par défaut). La FSM utilise la valeur sauvegardée à la prochaine
manœuvre et commence à compter lorsque la vitesse profilée du recul est
nulle. La télémétrie ne renvoie pas ce réglage. L’interface indique donc
l’envoi de la demande sans confirmer son application.
