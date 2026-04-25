GoPiGo3 Robot – ROS2 Controller & Autonomous Cube Pusher
Description
Ce projet fournit un contrôleur ROS2 pour le robot GoPiGo3, avec :
Une interface web Flask (port 5000) pour piloter le robot et visualiser l’état.
La publication de l’odométrie (/odom) et des transformations TF (odom → base_link).
Des commandes de mouvement (avancer, reculer, rotation).
Un module autonome (AutonomousCubePusher) qui détecte et pousse des cubes colorés grâce à la caméra et OpenCV.
Un outil de calibration pour générer les constantes nécessaires au calcul d’odométrie.
Le projet est conçu pour fonctionner sur un Raspberry Pi avec ROS2 et le robot GoPiGo3.
Installation
1. Cloner le dépôt
bash
git clone https://github.com/Angelin57/ros2_ws.git
cd ros2_ws/src
2. Construire le workspace ROS2
bash
colcon build
source install/setup.bash
3. Dépendances
Assure-toi d’avoir installé :
ROS2 (Foxy/Humble recommandé)
GoPiGo3 Python library
OpenCV (pip install opencv-python)
Flask (pip install flask)
requests (pip install requests)
cv_bridge et sensor_msgs (inclus avec ROS2)
Utilisation
Lancer le contrôleur
bash
ros2 launch gopigo3_robot gopigo3_controller.launch.py
Cela démarre :
Le nœud ROS2 gopigo3_controller
L’interface web sur http://<robot_ip>:5000
Interface Web
Dashboard : http://<robot_ip>:5000
API REST :
GET /api/state → état du robot
GET /api/frame → image caméra
POST /api/command → envoyer des commandes (forward, backward, rotate, stop, etc.)
Lancer le module autonome
bash
ros2 run gopigo3_robot autonomous_cube_pusher
Ce nœud :
Souscrit au flux caméra /camera/image_raw
Détecte les cubes colorés (rouge, vert, bleu, jaune)
Aligne, approche et pousse automatiquement les cubes
Met à jour le compteur via l’API du contrôleur
Calibration
Avant de lancer le contrôleur, il faut calibrer le robot pour générer les constantes d’odométrie.
Lancer la calibration
bash
python3 calibration.py
Le script te demandera :
De placer le robot et de mesurer exactement 1 mètre parcouru → calcule TICKS_PER_METER.
De faire tourner le robot sur 360° complets → calcule TICKS_PER_360.
D’entrer l’écartement des roues en mètres → WHEEL_BASE.
Les constantes sont ensuite sauvegardées dans :
Code
/tmp/gopigo3_calibration.txt
Exemple de contenu :
Code
TICKS_PER_METER = 2150.50
TICKS_PER_360 = 4300.00
WHEEL_BASE = 0.120
Sans ce fichier, le contrôleur ne pourra pas démarrer.
Topics ROS2
/odom → Odometry (nav_msgs/Odometry)
/tf → Transformations (odom → base_link)
/camera/image_raw → Flux caméra (sensor_msgs/Image)
