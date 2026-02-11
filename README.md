# F1 Tenth project

# F1 Tenth 2024/2025

Le dossier `sim_ws/src` contient les 10 packages suivant :

 - **AEB** : Package contenant l'algorithme d'arrêt d'urgence.
 - **custom_msgs** : Package contenant les messages ROS custom que nous avons créé.
 - **f1tenth_gym_ros** : Package contenant le simulateur F1 Tenth fonctionnant sous RVIZ.
 - **f1tenth_system** : Package contenant les drivers de la voiture.
 - **localisation** : Package contenant les algorithmes de localisation.
 - **Mapping** : Package associé à la génération d'une carte du circuit. L'algorithme principal; le SLAM, est déjà inclu avec la distribution ROS2. Suivez le tutoriel sur le rapport technique pour savoir comment l'utiliser.
 - **Planif** : Package de planification permettant de générer une trajectoire optimale avec les données du SLAM.
 - **Simple_algo** : Package contenant les algorithmes complets (fonctionnant seuls en temps réel, et ne dépendant pas d'autre packages).
 - **strategy** : Package contenant les algorithmes de gestion de la stratégie de course.
 - **Waypoints** : Package contenant l'algorithme de guidage qui transmet les ordres aux moteurs permettant de suivre une trajectoire de *waypoints*.

Pour commencer sur le projet, nous vous conseillons de **lire tout
d'abord le rapport PIE Supaero 2024-2025** qui vous détaillera sans
trop rentrer dans les détails le projet F1Tenth et l'état des lieux
actuel. Il sera ensuite indispensable de lire le **rapport technique**
pour comprendre le code rédigé. Nous y avons notamment inclus énormément 
de tutoriels qui devraient vous permettre de démarrer rapidement.
