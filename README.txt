README

Localisation et visualisation d’une source de CO₂ en environnement intérieur

Présentation générale du projet :

Ce projet a pour objectif de localiser une source de gaz, ici le dioxyde de carbone (CO₂) dans un environnement intérieur (volière) à partir de mesures réalisées par un drone (ModalAI). Les données reçues contiennent la position du drone dans l’espace ainsi que la concentration de CO₂ mesurée. À partir de ces informations, le programme estime la position probable de la source, puis génère différentes visualisations tridimensionnelles permettant de comprendre le comportement du modèle et la propagation du CO₂ dans le volume étudié.


Principe de fonctionnement

Le drone envoie en temps réel ses coordonnées spatiales et la concentration de CO₂ mesurée. Le programme suppose l’existence d’une source ponctuelle de CO₂ et utilise un modèle de diffusion isotrope simplifié pour relier la concentration mesurée à la distance à la source. Les paramètres du modèle, incluant la position de la source, sont ajustés automatiquement afin de minimiser l’écart entre les concentrations mesurées et celles prédites par le modèle.
Une fois la source estimée, le programme calcule la concentration de CO₂ dans tout le volume intérieur et génère plusieurs visualisations interactives en trois dimensions.


Prérequis techniques

Le projet nécessite une installation de Python version 3 ou supérieure. Les bibliothèques Python requises sont numpy, scipy, trimesh et plotly. Elles peuvent être installées via pip ou via la commande python -m pip install.
Un fichier de maillage tridimensionnel au format PLY représentant l’environnement intérieur est également requis et retrouvable dans le dossier ZIP. Ce fichier décrit la géométrie de la salle dans laquelle le drone évolue.


Description du fonctionnement du code

Le programme commence par charger le maillage tridimensionnel de la salle à partir du fichier PLY. Ce maillage est ensuite normalisé afin de simplifier les calculs, notamment en repositionnant l’origine du repère. Les limites spatiales du volume sont extraites à partir de ce maillage.

Un modèle mathématique de diffusion isotrope du CO₂ est ensuite défini. Ce modèle repose sur l’hypothèse d’une source ponctuelle et d’une diffusion homogène dans toutes les directions. Il intègre une concentration ambiante constante et plusieurs paramètres physiques qui seront estimés par la suite.

Le programme ouvre ensuite une connexion UDP afin de recevoir en temps réel les données envoyées par le drone. Chaque message contient quatre valeurs correspondant à la position du drone et à la concentration de CO₂ mesurée. Les données reçues pendant une durée limitée qu'on détermine, sont stockées pour être utilisées lors de l’étape d’optimisation.

L’estimation de la source est réalisée à l’aide d’un algorithme d’optimisation globale de type Differential Evolution. L’objectif est de minimiser l’erreur quadratique moyenne entre les concentrations mesurées par le drone et celles calculées par le modèle. Les estimations intermédiaires sont conservées afin de permettre une visualisation de la convergence de l’algorithme.

Une visualisation tridimensionnelle interactive est ensuite générée. Elle affiche le maillage de la salle, les points de mesure du drone, la trajectoire suivie par l’algorithme d’optimisation ainsi que la position finale estimée de la source. Une animation permet d’observer l’évolution progressive de l’estimation.

Le programme construit ensuite une grille tridimensionnelle à l’intérieur du volume représenté par le maillage. Cette grille est utilisée pour calculer la concentration de CO₂ prédite en chaque point de l’espace. Une carte volumique en trois dimensions est alors affichée, où la couleur représente la concentration.

Enfin, une animation de propagation de type gaussienne est produite afin d’illustrer de manière qualitative la diffusion du CO₂ dans le volume. Cette animation a une vocation pédagogique et ne constitue pas un modèle physique rigoureux. Pour obtenir un modèle physiquement réaliste, il serait nécessaire de prendre en compte les conditions aux limites issues de la mécanique des fluides numérique (CFD), les vortex générés par les hélices du drone, ainsi que la température de la salle et des parois, laquelle peut varier dans le temps. Une telle approche impliquerait la mise en place de plusieurs capteurs répartis dans l’ensemble du volume.


Exécution du programme

Avant l’exécution, il est nécessaire de vérifier la présence du fichier de maillage et la disponibilité des données UDP envoyées par le drone ou par un simulateur. Le programme se lance depuis un terminal Python classique. Les visualisations générées s’ouvrent automatiquement dans un navigateur web.

Il existe également un script Python de test contenant une base de données de coordonnées spatiales du drone et de concentrations de CO₂ mesurées. Ce script permet d’exécuter et de valider le fonctionnement du programme lorsque le vol du drone n’est pas possible ou lorsque la réception des données via UDP n’est pas disponible.


Limitations

Le modèle de diffusion utilisé est volontairement simplifié et ne prend pas en compte les effets des parois, de la ventilation ou des flux d’air. Les performances peuvent être limitées par le coût de calcul de l’optimisation, en particulier lorsque le nombre de points de mesure est élevé.

Évolutions possibles

Le projet peut être étendu en intégrant des modèles de diffusion plus réalistes, notamment en tenant compte des obstacles, des conditions de ventilation et des flux d’air. Les performances de l’algorithme d’optimisation pourraient également être améliorées afin de permettre une exploitation plus efficace en temps réel. À ce titre, l’intégration d’un filtre de Kalman étendu permettrait d’estimer dynamiquement la position et l’intensité de la source de CO₂ à partir de mesures successives, en assurant un suivi continu et plus robuste face au bruit et aux incertitudes de mesure. Le développement d’une interface graphique dédiée ainsi que l’ajout de mécanismes de sauvegarde et de rejouabilité des résultats constitueraient également des évolutions intéressantes.