# 🤖 Robot livreur autonome

> **Projet de robotique mobile — prototype en cours de développement**  
> Livraison autonome simulée avec **ROS 2 Jazzy**, **Gazebo Harmonic**, **TurtleBot3 Burger** et **SLAM Toolbox**.

## Vue d'ensemble

Ce projet vise à concevoir un robot mobile capable de livrer un objet dans un environnement simulé. Le robot exploite son odométrie, son LiDAR et une carte de l'espace pour planifier une trajectoire, suivre son chemin et assurer un comportement sécurisé.

Deux algorithmes de recherche sont étudiés : **Dijkstra** et **A\***. L'objectif est de comparer leur temps de calcul, la longueur des chemins et leur efficacité lors de missions de livraison.

## Statut actuel

| Domaine | État |
|---|---|
| Workspace ROS 2 | ✅ Opérationnel |
| Monde Gazebo | ✅ Créé |
| TurtleBot3 Burger | ⚠️ Spawn à finaliser |
| Pont ROS 2 ↔ Gazebo | ⚠️ Données LiDAR à valider |
| SLAM | 🔄 En intégration |
| Planificateur Dijkstra | ✅ Intégré avec Nav2 `FollowPath` |
| Planificateur A* | 🔄 À implémenter |
| Navigation autonome | ✅ Cible RViz suivie par Dijkstra et Nav2 |
| Évitement d'obstacles | ⏳ Prévue |
| Campagne de tests | ⏳ Prévue |

## Fonctionnalités visées

- Déplacement depuis une position initiale vers une destination de livraison
- Construction d'une carte avec SLAM
- Planification de trajectoire avec Dijkstra et A*
- Suivi du chemin et contrôle du robot
- Évitement des obstacles et arrêt sécurisé
- Comparaison reproductible des performances
- Enregistrement des essais avec `rosbag2`

## Technologies

```text
Ubuntu 24.04 • ROS 2 Jazzy • Gazebo Harmonic • TurtleBot3 Burger
RViz2 • SLAM Toolbox • Nav2 • ros_gz_bridge • Python • C++ • rosbag2
```

## Démonstration

Une démonstration vidéo ou des captures de la simulation seront ajoutées dès que le lancement complet et le comportement du robot seront stabilisés.

## Contexte académique

Projet réalisé dans le cadre du **Master 2 Sciences des Données et Intelligence Artificielle**, avec pour objectifs la mise en œuvre d'une architecture robotique autonome, la comparaison d'algorithmes de recherche de chemin et l'analyse expérimentale des performances.

---

# 1. Présentation du projet

Le système représente un robot autonome chargé d'effectuer une livraison dans un environnement connu ou construit à partir de ses observations.

Le robot doit être capable de :

- partir d'un point initial ;
- percevoir les obstacles grâce à son LiDAR ;
- construire ou utiliser une représentation de l'environnement ;
- rechercher un chemin vers le point de livraison ;
- suivre ce chemin ;
- éviter les obstacles ;
- détecter les situations anormales ;
- s'arrêter en sécurité en cas de problème ;
- enregistrer les données nécessaires à l'analyse des performances.

Le projet vise également à **comparer deux algorithmes de recherche de chemin**, principalement :

- **Dijkstra**
- **A\***

La comparaison portera notamment sur la longueur du chemin, le temps de recherche et l'efficacité de la navigation.

---

# 2. Objectifs

## 2.1 Objectif général

Concevoir une architecture simple et maintenable permettant à un robot mobile autonome de réaliser une livraison entre deux positions dans un environnement comportant des obstacles.

## 2.2 Objectifs spécifiques

1. Construire un environnement de simulation dans Gazebo.
2. Faire fonctionner un TurtleBot3 Burger dans cet environnement.
3. Utiliser le LiDAR pour obtenir les informations sur les obstacles.
4. Publier les données du robot dans ROS 2.
5. Construire une carte de l'environnement avec SLAM.
6. Rechercher un chemin avec Dijkstra.
7. Rechercher un chemin avec A*.
8. Comparer les deux algorithmes.
9. Intégrer la navigation et le contrôle du robot.
10. Ajouter un mécanisme d'évitement et d'arrêt sécurisé.
11. Réaliser plusieurs essais afin de mesurer les performances.

---

# 3. Environnement technique

## Matériel

Le développement initial est réalisé sur un ordinateur portable HP OMEN disposant notamment de :

- processeur Intel Core i5 ;
- 8 Go de RAM ;
- carte graphique NVIDIA GeForce GTX 960M ;
- Ubuntu 24.04 LTS.

Le projet est conçu pour rester relativement léger afin de pouvoir être développé sur cette machine puis transféré sur une machine plus performante.

## Logiciels

- Ubuntu 24.04 LTS
- ROS 2 Jazzy
- Gazebo Harmonic
- RViz2
- SLAM Toolbox
- Nav2
- ros_gz_sim
- ros_gz_bridge
- rosbag2
- Git
- Python 3
- C++

---

# 4. Architecture générale

L'architecture du système est organisée autour de plusieurs blocs fonctionnels :

```text
                    ┌──────────────────────┐
                    │      Gazebo          │
                    │  Environnement 3D    │
                    └──────────┬───────────┘
                               │
                               ▼
                    ┌──────────────────────┐
                    │    TurtleBot3        │
                    │       Burger         │
                    └──────────┬───────────┘
                               │
                ┌──────────────┼──────────────┐
                │              │              │
                ▼              ▼              ▼
             LiDAR           Odom           TF
                │              │              │
                └──────────────┼──────────────┘
                               │
                               ▼
                    ┌──────────────────────┐
                    │     ROS 2            │
                    │ Communication        │
                    └──────────┬───────────┘
                               │
                               ▼
                    ┌──────────────────────┐
                    │   SLAM Toolbox       │
                    │ Construction carte   │
                    └──────────┬───────────┘
                               │
                               ▼
                    ┌──────────────────────┐
                    │       Carte           │
                    │     Occupancy Grid    │
                    └──────────┬───────────┘
                               │
                   ┌───────────┴───────────┐
                   ▼                       ▼
          ┌─────────────────┐     ┌─────────────────┐
          │    Dijkstra     │     │       A*        │
          │ Recherche chemin│     │ Recherche chemin│
          └────────┬────────┘     └────────┬────────┘
                   │                       │
                   └───────────┬───────────┘
                               ▼
                    ┌──────────────────────┐
                    │     Navigation       │
                    │  Suivi du chemin     │
                    └──────────┬───────────┘
                               │
                               ▼
                    ┌──────────────────────┐
                    │   Évitement /        │
                    │   sécurité            │
                    └──────────┬───────────┘
                               │
                               ▼
                    ┌──────────────────────┐
                    │   Destination        │
                    │   Point livraison    │
                    └──────────────────────┘
```

---

# 5. Architecture logicielle prévue

L'organisation du projet doit rester simple afin de faciliter la maintenance et l'évolution.

Structure prévue :

```text
robot_livreur/
│
├── config/
│   ├── navigation.yaml
│   └── zones.yaml
│
├── launch/
│   └── simulation.launch.py
│
├── maps/
│   ├── delivery_map.yaml
│   └── delivery_map.pgm
│
├── worlds/
│   └── delivery_world.sdf
│
├── robot_livreur/
│   ├── __init__.py
│   │
│   ├── planner/
│   │   ├── dijkstra.py
│   │   └── astar.py
│   │
│   ├── navigation/
│   │   └── navigator.py
│   │
│   ├── control/
│   │   └── controller.py
│   │
│   └── safety/
│       └── obstacle_checker.py
│
├── bags/
│
├── results/
│
├── scripts/
│
├── package.xml
├── setup.py
└── README.md
```

L'architecture sera complétée progressivement. Les fonctionnalités ne sont pas toutes implémentées à ce stade.

---

# 6. Environnement de simulation actuel

Le monde de simulation est défini dans :

```text
worlds/delivery_world.sdf
```

L'environnement contient actuellement :

```text
                 ┌──────────────────────────┐
                 │                          │
                 │                  🔴 Goal │
                 │                          │
                 │        ┌──────────┐      │
                 │        │Obstacle 1│      │
                 │        └──────────┘      │
                 │                          │
                 │             ┌───┐        │
                 │             │   │        │
                 │             │ O │        │
                 │             │   │        │
                 │             └───┘        │
                 │                          │
                 │  🟢 Start                │
                 │                          │
                 └──────────────────────────┘
```

### Dimensions principales

Le sol possède une dimension de :

```text
20 m × 20 m
```

### Point de départ

```text
X = -4.0 m
Y = 3.0 m
```

### Point de livraison

```text
X = 4.0 m
Y = -3.0 m
```

### Obstacles

Obstacle 1 :

```text
Position : (0, 1)
Taille   : 4 m × 1 m × 1 m
```

Obstacle 2 :

```text
Position : (2, -2)
Taille   : 1 m × 4 m × 1 m
```

Les points de départ et de livraison sont représentés respectivement par un marqueur vert et un marqueur rouge.

---

# 7. TurtleBot3 Burger

Le robot utilisé pour la simulation est :

```text
TurtleBot3 Burger
```

Son modèle contient notamment :

- système de déplacement différentiel ;
- odométrie ;
- transformations TF ;
- capteur LiDAR.

Le LiDAR utilisé dans le modèle est :

```text
Sensor : hls_lfcd_lds
Link   : base_scan
Type   : gpu_lidar
```

Configuration observée :

```text
Portée minimale : 0.12 m
Portée maximale : 3.5 m
Nombre de mesures : 360
Fréquence : 5 Hz
```

---

# 8. Topics ROS 2 utilisés

Les principaux topics utilisés ou prévus sont :

```text
/scan
/odom
/joint_states
/cmd_vel
/cmd_vel_safe
/mission_events
/tf
/tf_static
/map
```

### `/scan`

Données provenant du LiDAR :

```text
sensor_msgs/msg/LaserScan
```

### `/odom`

Informations d'odométrie du robot.

### `/joint_states`

Positions des articulations des roues, pontées depuis Gazebo pour permettre
à `robot_state_publisher` de publier les TF de `wheel_left_link` et
`wheel_right_link`.

### `/cmd_vel`

Commande de vitesse du robot.

### `/cmd_vel_safe`

Commandes validées par le watchdog de sécurité avant leur envoi à Gazebo.

### `/mission_events`

Événements de sécurité et de mission publiés pour le journal CSV et le rosbag.

### `/tf`

Transformations entre les différents repères.

### `/map`

Carte produite par le système SLAM.

---

# 9. Communication Gazebo ↔ ROS 2

La communication entre Gazebo Harmonic et ROS 2 utilise :

```text
ros_gz_bridge
```

Le LiDAR utilise notamment :

```text
Gazebo :
gz.msgs.LaserScan

        ↓ ros_gz_bridge

ROS 2 :
sensor_msgs/msg/LaserScan
```

Cette communication est nécessaire pour permettre à ROS 2 et à SLAM Toolbox d'utiliser les données provenant du LiDAR simulé.

---

# 10. Lancement du projet

Après compilation du workspace :

```bash
cd ~/robotique_ws
colcon build --symlink-install
source install/setup.bash
```

Le lancement principal prévu est :

```bash
ros2 launch robot_livreur simulation.launch.py
```

Ce lancement doit permettre de démarrer l'environnement de simulation avec :

- Gazebo Harmonic ;
- le monde de livraison ;
- le TurtleBot3 Burger ;
- les systèmes nécessaires à la simulation.

Pour démarrer la navigation Dijkstra avec Nav2, utilisez ce lancement à la
place du lancement de simulation seul :

```bash
ros2 launch robot_livreur dijkstra_navigation.launch.py
```

Dans RViz, choisissez une cellule libre connue avec **2D Goal**. Cette cible
est envoyée sur `/goal_pose` (l'ancien topic `/move_base_simple/goal` reste
également accepté). Le chemin calculé apparaît sur `/dijkstra_path`. Le robot
doit être localisé sur la carte et la destination doit être dans une zone
connue et libre. La rotation sur place du contrôleur Pure Pursuit est
désactivée pour éviter qu'il bloque sur l'orientation des chemins courts; la
détection de collision reste active.

Pour démontrer le trajet complet entre les repères du monde Gazebo
(`(-4, 3)` vers `(4, -3)`) sans saisir de cible dans RViz, générez la carte
conservatrice depuis les collisions du monde puis lancez :

```bash
cd ~/robot_livreur_ws/src/robotique
python3 scripts/generate_delivery_world_map.py
cd ~/robot_livreur_ws
colcon build --packages-select robot_livreur --symlink-install
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch robot_livreur dijkstra_delivery.launch.py
```

Cette démonstration utilise la géométrie connue de `delivery_world.sdf`, avec
une marge de sécurité autour des obstacles; le LiDAR et le costmap local
conservent l'évitement des obstacles pendant le suivi. La cible automatique
est positionnelle : son orientation finale suit le dernier segment Dijkstra,
ce qui évite de dépasser le point de livraison lorsque la rotation sur place
est désactivée. Elle est distincte du lancement SLAM en direct, qui attend une
cible RViz.

Pour effectuer la même livraison avec A*, lancez à la place :

```bash
ros2 launch robot_livreur astar_delivery.launch.py
```

Cette commande utilise son propre planificateur et son propre nœud
`astar_navigator`; le chemin est publié sur `/astar_path`. A* et Dijkstra
partagent uniquement la carte, le monde Gazebo et le contrôleur Nav2. Fermez
la simulation précédente avant de lancer l'autre algorithme : ils commandent
le même robot et ne doivent pas publier simultanément sur `/cmd_vel`.

## Sécurité et enregistrement des missions

Chaque simulation passe maintenant les commandes par `safety_monitor`. Le
robot s'arrête si le LiDAR, l'odométrie ou le TF `odom -> base_footprint`
devient indisponible pendant plus d'une seconde. Il s'arrête aussi lorsqu'un
retour LiDAR atteint 0,50 m dans le secteur de déplacement (avant/arrière),
et publie zéro vitesse si les commandes amont cessent pendant 0,5 s. La
reprise est automatique après le retour des données et une seconde sans
obstacle dans le secteur contrôlé. Les événements apparaissent dans le
terminal, le tableau RViz et `/mission_events`.

Les lancements `dijkstra_delivery.launch.py` et `astar_delivery.launch.py`
créent un dossier unique sous `~/robot_livreur_ws/recordings/`. Il contient :

- `bag/` : rosbag2 MCAP avec l'horloge, `/scan`, `/odom`, TF, `/joint_states`,
  les commandes avant/après sécurité, les chemins, la carte, le tableau de
  bord et les événements ;
- `mission_summary.csv` : durée, longueurs, distance LiDAR minimale et pose
  odométrique finale (y compris les missions interrompues) ;
- `events.csv` : événements de sécurité et de mission.

Pour comparer des missions passées :

```bash
source /opt/ros/jazzy/setup.bash
source ~/robot_livreur_ws/install/setup.bash
ros2 run robot_livreur analyze_missions \
  ~/robot_livreur_ws/recordings/dijkstra_... \
  ~/robot_livreur_ws/recordings/astar_...
```

Pour rejouer une mission dans RViz, arrêtez d'abord toute simulation Gazebo.
Dans un premier terminal, démarrez RViz avec l'horloge simulée :

```bash
rviz2 -d "$(ros2 pkg prefix robot_livreur)/share/robot_livreur/config/robot_livreur.rviz" \
  --ros-args -p use_sim_time:=true
```

Dans un second terminal, rejouez le dossier `bag` correspondant. Les deux
topics de commande sont remappés vers des noms inertes pour qu'une relecture ne
puisse pas piloter un robot :

```bash
ros2 bag play ~/robot_livreur_ws/recordings/dijkstra_.../bag \
  --clock \
  --remap /cmd_vel:=/cmd_vel_replay /cmd_vel_safe:=/cmd_vel_safe_replay
```

Les deux lancements de livraison affichent aussi un tableau de bord dans
RViz. Il indique le temps entre la publication du chemin et l'arrivée à moins
de 0,20 m de la cible, la longueur du chemin planifié, la distance parcourue
intégrée depuis `/odom`, la plus petite distance LiDAR observée pendant la
mission et la pose estimée (`x`, `y`, cap) dans le repère d'odométrie. La
distance LiDAR est le plus petit retour valide mesuré dans toutes les
directions; la pose `/odom` n'est pas une mesure de son erreur par rapport à
la position réelle.

---

# 11. Vérification de l'environnement

Pour vérifier les modèles présents dans Gazebo :

```bash
gz model --list
```

Le résultat attendu est notamment :

```text
ground
obstacle_1
obstacle_2
start_point
goal_point
burger
```

Pour vérifier le LiDAR dans le modèle :

```bash
gz model -m burger -l base_scan
```

et :

```bash
gz model -m burger -l base_scan -s hls_lfcd_lds
```

---

# 12. SLAM

La construction de la carte constitue une étape importante du projet.

Le principe est :

```text
LiDAR + Odométrie + TF
             │
             ▼
       SLAM Toolbox
             │
             ▼
       Carte de l'environnement
             │
             ▼
 delivery_map.yaml + delivery_map.pgm
```

La carte pourra ensuite être utilisée pour :

- la planification ;
- l'analyse de l'environnement ;
- la navigation autonome ;
- la comparaison des algorithmes de recherche de chemin.

---

# 13. Recherche de chemin

Deux algorithmes sont retenus pour la comparaison.

## Dijkstra

Dijkstra explore progressivement les nœuds selon leur coût depuis le point de départ.

Avantage :

- garantit un plus court chemin lorsque les coûts sont positifs.

Inconvénient :

- peut explorer beaucoup de nœuds ;
- peut être moins efficace que A* lorsque l'information heuristique est disponible.

## A*

A* utilise :

```text
f(n) = g(n) + h(n)
```

avec :

```text
g(n) : coût réel depuis le départ
h(n) : estimation du coût jusqu'à l'objectif
f(n) : coût total estimé
```

L'heuristique doit être choisie de manière appropriée. Une heuristique qui n'est pas surestimée permet de conserver l'optimalité du chemin dans les conditions appropriées.

---

# 14. Comparaison Dijkstra / A*

Les deux algorithmes seront évalués dans le même environnement.

Les critères envisagés sont :

| Critère | Dijkstra | A* |
|---|---:|---:|
| Temps de calcul | À mesurer | À mesurer |
| Longueur du chemin | À mesurer | À mesurer |
| Nombre de nœuds explorés | À mesurer | À mesurer |
| Efficacité de recherche | À analyser | À analyser |
| Temps de navigation | À mesurer | À mesurer |

L'objectif est de déterminer quel algorithme est le plus adapté au scénario du robot livreur.

---

# 15. Navigation et contrôle

Après la génération d'un chemin, le robot doit suivre la trajectoire calculée.

La chaîne de navigation prévue est :

```text
Carte
  ↓
Planificateur
  ↓
Chemin optimal
  ↓
Contrôleur
  ↓
/cmd_vel
  ↓
TurtleBot3
```

Pour le contrôle et l'évitement, plusieurs approches peuvent être étudiées, notamment :

- DWA ;
- TEB ;
- Pure Pursuit ;
- PID ;
- MPC.

Le choix final sera effectué en fonction de la simplicité, des ressources disponibles et des objectifs du projet.

---

# 16. Sécurité

Le robot doit adopter un comportement sûr lorsque les conditions normales ne sont plus respectées.

Exemples :

```text
Obstacle trop proche
        ↓
Détection
        ↓
Ralentissement / arrêt
        ↓
Nouvelle décision
        ↓
Replanification
```

ou, si la situation ne peut pas être résolue :

```text
Anomalie critique
        ↓
Arrêt sécurisé
```

Le système devra notamment prendre en compte :

- obstacle imprévu ;
- chemin bloqué ;
- perte de localisation ;
- problème de navigation ;
- impossibilité d'atteindre la destination.

---

# 17. Architecture hybride

Une architecture hybride est envisagée pour le fonctionnement global.

Le principe est :

```text
Observer
   ↓
Détecter
   ↓
Décider
   ↓
Naviguer
   ↓
Surveiller
   ↓
┌───────────────┐
│ Situation OK ?│
└───────┬───────┘
        │
    Oui │ Non
        │
        ▼
      Continuer
             ou
        Replanifier
             ou
       Arrêt sécurisé
```

Cette architecture permet de séparer :

- la perception ;
- la planification ;
- la navigation ;
- le contrôle ;
- la sécurité.

---

# 18. Validation

Le système doit être validé dans plusieurs situations.

## Cas nominal

Le robot part du point de départ et atteint le point de livraison sans problème.

```text
Start → chemin → Goal
```

## Cas limite

Exemples :

- passage relativement étroit ;
- obstacle proche ;
- changement de trajectoire ;
- destination difficile à atteindre.

## Cas de défaillance

Exemples :

- obstacle bloquant ;
- perte de localisation ;
- chemin impossible ;
- comportement anormal du capteur.

---

# 19. Campagne de tests

Une campagne de tests est prévue avec au minimum :

```text
10 essais de navigation
```

et :

```text
3 cas particuliers / edge cases
```

Les mesures pourront inclure :

- temps de parcours ;
- longueur du chemin ;
- distance minimale aux obstacles ;
- taux de réussite ;
- précision de localisation ;
- nombre de replanifications ;
- temps de calcul du planificateur.

---

# 20. Enregistrement et rejeu

Les données pourront être enregistrées avec :

```bash
ros2 bag
```

L'utilisation de `rosbag2` permet notamment de :

- reproduire une expérience ;
- analyser les comportements ;
- comparer plusieurs méthodes ;
- déboguer un problème ;
- conserver les résultats des essais.

Principe :

```text
Simulation
    ↓
rosbag2
    ↓
Enregistrement
    ↓
Rejeu
    ↓
Analyse
```

---

# 21. État actuel du projet

## Fonctionnalités réalisées

### ✅ Workspace ROS 2

Le workspace est installé sous :

```text
~/robotique_ws
```

avec le package :

```text
robot_livreur
```

### ✅ Monde Gazebo

Le fichier :

```text
worlds/delivery_world.sdf
```

contient actuellement :

- le sol ;
- deux obstacles ;
- le point de départ ;
- le point de livraison ;
- les systèmes Gazebo nécessaires aux capteurs.

### ✅ TurtleBot3

Le TurtleBot3 Burger est utilisé comme plateforme robotique.

### ✅ LiDAR

Le capteur LiDAR est présent dans le modèle TurtleBot3.

### ✅ ROS 2 topics

Les topics suivants ont été observés :

```text
/scan
/odom
/cmd_vel
/tf
/tf_static
```

### ⚠️ Problème actuellement identifié

Au cours des tests, `/scan` est bien connu par ROS 2 :

```text
Type: sensor_msgs/msg/LaserScan
Publisher: ros_gz_bridge
```

mais Gazebo a indiqué :

```text
No publishers on topic [/scan]
```

Le capteur LiDAR existe bien dans le modèle :

```text
hls_lfcd_lds
```

mais la publication effective des données doit encore être finalisée.

Un autre problème actuel concerne le **spawn du TurtleBot3** dans le monde après modification des plugins du monde : le décor apparaît, mais le robot n'est actuellement pas visible dans la simulation.

Cette partie doit être corrigée avant de poursuivre avec le SLAM.

---

# 22. Prochaines étapes

L'ordre de développement prévu est le suivant :

```text
1. Corriger le spawn du TurtleBot3
            ↓
2. Vérifier le fonctionnement du LiDAR
            ↓
3. Vérifier /scan
            ↓
4. Vérifier /odom et TF
            ↓
5. Lancer SLAM Toolbox
            ↓
6. Construire la carte
            ↓
7. Sauvegarder la carte
            ↓
8. Implémenter Dijkstra
            ↓
9. Implémenter A*
            ↓
10. Comparer les deux algorithmes
            ↓
11. Intégrer la navigation
            ↓
12. Ajouter l'évitement d'obstacles
            ↓
13. Ajouter la sécurité
            ↓
14. Réaliser les essais
            ↓
15. Analyser les résultats
```

---

# 23. Philosophie de développement

Le projet doit rester :

- simple ;
- modulaire ;
- compréhensible ;
- maintenable ;
- progressivement extensible.

Les fonctionnalités doivent être développées et testées une par une.

Avant d'ajouter une nouvelle fonctionnalité, il faut vérifier que la fonctionnalité précédente fonctionne correctement.

Exemple :

```text
Gazebo
  ↓
Robot
  ↓
LiDAR
  ↓
ROS 2
  ↓
SLAM
  ↓
Carte
  ↓
Planification
  ↓
Navigation
  ↓
Sécurité
```

Cette approche permet de localiser rapidement les erreurs et d'éviter de construire plusieurs couches sur une fonctionnalité non fonctionnelle.

---

# 24. Commandes utiles

## Construire le projet

```bash
cd ~/robotique_ws
colcon build --symlink-install
source install/setup.bash
```

## Lancer la simulation

```bash
ros2 launch robot_livreur simulation.launch.py
```

## Vérifier les modèles Gazebo

```bash
gz model --list
```

## Vérifier les topics ROS 2

```bash
ros2 topic list
```

## Vérifier le LiDAR

```bash
ros2 topic info /scan -v
```

```bash
ros2 topic echo /scan --once
```

```bash
ros2 topic hz /scan
```

## Vérifier les topics Gazebo

```bash
gz topic -l
```

```bash
gz topic -i -t /scan
```

## Vérifier le robot

```bash
gz model -m burger -l
```

## Vérifier le capteur

```bash
gz model -m burger -l base_scan -s hls_lfcd_lds
```

---

# 25. Technologies principales

```text
ROS 2 Jazzy
Gazebo Harmonic
TurtleBot3 Burger
RViz2
SLAM Toolbox
Nav2
ros_gz_sim
ros_gz_bridge
rosbag2
Python
C++
Git
```

---

# 26. Résumé

Le projet **Robot livreur autonome** a pour objectif de mettre en œuvre une navigation robotique complète dans un environnement simulé.

Le robot doit être capable de :

```text
Percevoir
   ↓
Construire / utiliser une carte
   ↓
Planifier
   ↓
Choisir un chemin
   ↓
Naviguer
   ↓
Éviter les obstacles
   ↓
Atteindre la livraison
```

Deux algorithmes de planification, **Dijkstra** et **A\***, seront comparés afin d'étudier leurs performances dans le contexte de la navigation d'un robot mobile.

Le développement est réalisé progressivement avec une architecture modulaire afin de faciliter les tests, le débogage, l'analyse des résultats et les évolutions futures.

---

# 27. Auteur

**RANTO Heritina Mano Valery**

Master 2 — Sciences des Données et Intelligence Artificielle

Projet de robotique mobile