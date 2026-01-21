# 📚 Documentation Technique - Projet Duckie Avoidance

## Table des Matières

1. [Introduction et Objectif](#1-introduction-et-objectif)
2. [Architecture Globale](#2-architecture-globale)
3. [Origine des Fichiers et Modifications](#3-origine-des-fichiers-et-modifications)
4. [Détails Techniques des Composants](#4-détails-techniques-des-composants)
5. [Algorithme de Braitenberg](#5-algorithme-de-braitenberg)
6. [Machine à États](#6-machine-à-états)
7. [Paramètres et Configuration](#7-paramètres-et-configuration)
8. [Flux de Données ROS](#8-flux-de-données-ros)

---

## 1. Introduction et Objectif

### 1.1 Contexte

Le projet **Duckie Avoidance** a été développé dans le cadre du cours PRI (Projet de Recherche et Innovation) pour créer un système d'évitement d'obstacles intelligent sur un robot DuckieBot.

### 1.2 Problématique

Le comportement par défaut du robot avec la détection YOLO était de **s'arrêter** lorsqu'un duckie était détecté. Cette approche pose plusieurs problèmes :
- Le robot reste bloqué indéfiniment
- Pas de comportement réactif
- Impossibilité de continuer la mission

### 1.3 Objectif

Créer un système hybride qui :
1. **Détecte** les duckies avec YOLO (précision)
2. **Évite** les obstacles avec Braitenberg (réactivité)
3. **Continue** à avancer tout en évitant (fluidité)

---

## 2. Architecture Globale

### 2.1 Vue d'Ensemble

```
┌─────────────────────────────────────────────────────────────────┐
│                    DUCKIE AVOIDANCE SYSTEM                       │
├─────────────────────────────────────────────────────────────────┤
│                                                                  │
│  ┌──────────────┐    ┌──────────────┐    ┌──────────────────┐   │
│  │   CAMÉRA     │───▶│    YOLO      │───▶│   BOUNDING       │   │
│  │   (ROS)      │    │   DETECTION  │    │   BOXES          │   │
│  └──────────────┘    └──────────────┘    └────────┬─────────┘   │
│                                                    │             │
│                                                    ▼             │
│                                          ┌──────────────────┐   │
│                                          │ ZONE CRITIQUE ?  │   │
│                                          │  (bottom 1/2)    │   │
│                                          └────────┬─────────┘   │
│                                                   │              │
│                           ┌───────────────────────┼──────────┐  │
│                           │                       │          │  │
│                           ▼                       ▼          │  │
│                  ┌──────────────┐        ┌──────────────┐    │  │
│                  │    CRUISE    │        │    AVOID     │    │  │
│                  │  v=0.4, ω=0  │        │  Braitenberg │    │  │
│                  └──────────────┘        └──────────────┘    │  │
│                           │                       │          │  │
│                           └───────────┬───────────┘          │  │
│                                       ▼                      │  │
│                              ┌──────────────────┐            │  │
│                              │  COMMANDE MOTEUR │            │  │
│                              │     (v, ω)       │            │  │
│                              └──────────────────┘            │  │
│                                                              │  │
└─────────────────────────────────────────────────────────────────┘
```

### 2.2 Structure des Répertoires

```
duckie_avoidance/
├── .dtproject                      # Configuration Duckietown
├── launchers/
│   └── default.sh                  # Point d'entrée
├── packages/
│   ├── fusion_agent/               # [NOUVEAU] Nœud principal
│   │   ├── CMakeLists.txt
│   │   ├── package.xml
│   │   └── src/
│   │       └── fusion_node.py      # Agent de fusion
│   ├── object_detection/           # [RÉCUPÉRÉ + MODIFIÉ]
│   │   ├── CMakeLists.txt
│   │   ├── package.xml
│   │   └── src/
│   │       └── object_detection_node.py
│   ├── solution/                   # [RÉCUPÉRÉ + NOUVEAU]
│   │   ├── __init__.py
│   │   ├── connections.py          # [NOUVEAU] Matrices Braitenberg
│   │   ├── integration_activity.py # [RÉCUPÉRÉ] Filtres YOLO
│   │   └── preprocessing.py        # [NOUVEAU] Masques + Zone critique
│   └── utils/
│       ├── agent.py                # [RÉCUPÉRÉ] PurePursuitPolicy
│       ├── constants.py
│       ├── data_collection.py
│       └── misc.py
└── assets/
    ├── samples/
    └── debug_images/
```

---

## 3. Origine des Fichiers et Modifications

### 3.1 Fichiers Récupérés de `object-detection`

| Fichier | Modifications | Justification |
|---------|---------------|---------------|
| `integration_activity.py` | Ajustement des seuils de filtrage | Meilleure détection des duckies proches |
| `utils/agent.py` | Aucune | Conservé pour compatibilité (non utilisé activement) |
| `utils/misc.py` | Aucune | Fonctions utilitaires |
| `utils/data_collection.py` | Aucune | Collection de données d'entraînement |
| Structure ROS (publishers/subscribers) | Adaptée pour fusion | Intégration des deux algorithmes |

#### Choix technique : Récupération de la structure YOLO
> **Justification** : Le système de détection YOLO existant offre une excellente précision de détection. Plutôt que de réinventer la roue, nous avons conservé toute l'infrastructure de détection et ajouté une couche d'évitement par-dessus.

### 3.2 Concepts Récupérés de `braitenberg`

| Concept | Implémentation | Justification |
|---------|----------------|---------------|
| Matrices moteur | `connections.py` | Comportement réactif naturel |
| Calcul différentiel | `_braitenberg_control()` | Évitement fluide |

#### Choix technique : Braitenberg over Pure Pursuit
> **Justification** : L'algorithme de Braitenberg est :
> - **Simple** : Pas de planification de trajectoire nécessaire
> - **Réactif** : Réponse immédiate aux stimuli
> - **Bio-inspiré** : Comportement naturel et prévisible
> - **Léger** : Faible coût computationnel

### 3.3 Fichiers Nouvellement Créés

| Fichier | Rôle | Justification de la création |
|---------|------|------------------------------|
| `fusion_node.py` | Orchestration YOLO + Braitenberg | Point central de fusion des deux algorithmes |
| `connections.py` | Matrices de connexion moteur | Cœur de l'algorithme Braitenberg |
| `preprocessing.py` | Création masques, zone critique | Pont entre YOLO (boxes) et Braitenberg (masque) |
| `default.sh` modifié | Lancement du fusion_node | Redirection vers le nouveau nœud |

---

## 4. Détails Techniques des Composants

### 4.1 `fusion_node.py` - Agent de Fusion

#### Structure de la classe

```python
class FusionAgentNode(DTROS):
    def __init__(self, node_name):
        # Initialisation ROS
        # Chargement modèle YOLO
        # Initialisation état (CRUISE)
    
    def cb_episode_start(self, msg):
        # Reset sur nouvel épisode
    
    def _init_braitenberg_matrices(self, shape):
        # Création lazy des matrices
    
    def image_cb(self, image_msg):
        # Pipeline principal
    
    def _braitenberg_control(self, bboxes, H, W):
        # Calcul des commandes moteur
    
    def _publish_cmd(self, v, omega, header):
        # Publication ROS
    
    def _publish_debug_image(self, rgb, all_bboxes, critical_bboxes, H, W):
        # Visualisation debug
```

#### Choix techniques dans `fusion_node.py`

| Choix | Valeur | Justification |
|-------|--------|---------------|
| `v_cruise` | 0.4 m/s | Vitesse de croisière équilibrée (pas trop rapide pour la détection) |
| `v_avoid` | 0.25 m/s | Réduction de vitesse pendant l'évitement pour plus de contrôle |
| `gain_omega` | 8.0 | Amplification du signal de rotation pour une réponse suffisante |
| Frame skipping | 1 frame | Équilibre entre charge CPU et réactivité |

### 4.2 `preprocessing.py` - Prétraitement

#### Fonction `create_white_mask()`

```python
def create_white_mask(image_shape: Tuple[int, int], bboxes: List[List[float]]) -> np.ndarray:
    """
    Crée un masque binaire : BLANC (255) où il y a des duckies, NOIR (0) ailleurs.
    """
    H, W = image_shape[:2]
    mask = np.zeros((H, W), dtype=np.uint8)
    
    for bbox in bboxes:
        x1, y1, x2, y2 = map(int, bbox)
        # Clamp aux limites de l'image
        x1 = max(0, min(x1, W))
        x2 = max(0, min(x2, W))
        y1 = max(0, min(y1, H))
        y2 = max(0, min(y2, H))
        # Remplir en blanc
        mask[y1:y2, x1:x2] = 255
    
    return mask
```

#### Choix technique : Masque binaire blanc sur noir
> **Justification** : 
> - Le blanc (255) représente les obstacles à éviter
> - Le noir (0) représente l'espace libre
> - Format simple et efficace pour la multiplication matricielle
> - Compatible avec l'algorithme Braitenberg original

#### Fonction `is_in_critical_zone()`

```python
def is_in_critical_zone(bbox: List[float], image_height: int) -> bool:
    """
    Vérifie si le bounding box est dans la zone critique (moitié inférieure).
    """
    _, _, _, y2 = bbox
    critical_y = image_height / 2
    return y2 > critical_y
```

#### Choix technique : Zone critique = moitié inférieure
> **Justification** :
> - Un duckie en haut de l'image est **loin** → pas de danger immédiat
> - Un duckie en bas de l'image est **proche** → danger, évitement nécessaire
> - Division à 50% : compromis entre réactivité (trop tôt) et sécurité (trop tard)
> - Alternative testée : 1/3 (trop tard, collisions) et 2/3 (trop tôt, évitements inutiles)

### 4.3 `connections.py` - Matrices de Braitenberg

#### Matrice Moteur Gauche

```python
def get_motor_left_matrix(shape: Tuple[int, int]) -> np.ndarray:
    H, W = shape
    res = np.zeros(shape, dtype=np.float32)
    
    critical_zone_start = H // 2
    mid_w = W // 2
    
    # Zone haut (loin) : réponse minimale
    res[:critical_zone_start, :] = 0.1
    
    # Zone bas GAUCHE (duckie à gauche) : RALENTIR moteur gauche
    res[critical_zone_start:, :mid_w] = -1.0
    
    # Zone bas DROITE (duckie à droite) : ACCÉLÉRER moteur gauche
    res[critical_zone_start:, mid_w:] = 0.8
    
    return res
```

#### Choix des valeurs des matrices

| Zone | Valeur Gauche | Valeur Droite | Effet |
|------|---------------|---------------|-------|
| Haut (loin) | 0.1 | 0.1 | Réponse minimale, surveillance |
| Bas-Gauche | -1.0 | +0.8 | Tourner à DROITE |
| Bas-Droite | +0.8 | -1.0 | Tourner à GAUCHE |

> **Justification des valeurs** :
> - **-1.0** : Ralentissement fort pour initier le virage
> - **+0.8** : Accélération légèrement moindre pour un virage contrôlé
> - **0.1** : Réponse faible pour les objets lointains (évite les faux positifs)

### 4.4 `integration_activity.py` - Filtres YOLO

#### Filtres Implémentés

```python
def filter_by_classes(pred_class: int) -> bool:
    """Filtre par classe : seulement les duckies (classe 0)."""
    return pred_class == 0

def filter_by_scores(score: float) -> bool:
    """Filtre par confiance : > 30%."""
    return score > 0.3

def filter_by_bboxes(bbox: Tuple[int, int, int, int]) -> bool:
    """Filtre par taille : aire > 300 pixels."""
    x1, y1, x2, y2 = bbox
    area = (x2 - x1) * (y2 - y1)
    return area > 300
```

#### Justification des seuils

| Filtre | Seuil | Justification |
|--------|-------|---------------|
| Classes | == 0 | Seuls les duckies doivent déclencher l'évitement |
| Score | > 0.3 | Seuil bas pour ne pas rater de détections, mais suffisant pour éliminer le bruit |
| Aire | > 300px² | Ignorer les détections trop petites (objets trop loin ou faux positifs) |

---

## 5. Algorithme de Braitenberg

### 5.1 Principe Théorique

L'algorithme de Braitenberg simule le comportement de véhicules bio-inspirés avec des connexions directes entre capteurs et moteurs.

```
┌─────────────────────────────────────────────────────────────┐
│                    VÉHICULE BRAITENBERG                      │
│                                                              │
│                    ┌───────────────┐                         │
│                    │    CAPTEURS   │                         │
│                    │  LEFT   RIGHT │                         │
│                    └───┬───────┬───┘                         │
│                        │   ╲╱  │                             │
│                        │   ╱╲  │   ← Connexions croisées     │
│                        │  ╱  ╲ │                             │
│                    ┌───▼──────▼───┐                          │
│                    │   MOTEURS    │                          │
│                    │  LEFT  RIGHT │                          │
│                    └──────────────┘                          │
│                                                              │
│   Comportement : ÉVITEMENT (connexions inhibitrices croisées)│
└─────────────────────────────────────────────────────────────┘
```

### 5.2 Adaptation pour YOLO

Dans notre implémentation :
- **Capteurs** = Bounding boxes YOLO transformées en masque blanc
- **Connexions** = Matrices de poids `motor_left_matrix` et `motor_right_matrix`
- **Moteurs** = Commandes (v, ω) envoyées au robot

### 5.3 Flux de Données : YOLO → Masque → Braitenberg

#### Question clé : Que reçoit exactement Braitenberg ?

> **Réponse** : Braitenberg reçoit un **masque binaire blanc/noir**, PAS les coordonnées des bounding boxes directement. Les bounding boxes sont d'abord converties en masque.

#### Pipeline Complet

```
YOLO                        CONVERSION                      BRAITENBERG
──────────────────────────────────────────────────────────────────────────

bboxes = [[x1,y1,x2,y2], ...]  →  create_white_mask()  →  mask (H×W pixels)
                                          │
                                          ▼
                                  ┌────────────────┐
                                  │   ██████       │ ← Blanc (255) = duckie
                                  │   ██████       │
                                  │                │ ← Noir (0) = libre
                                  │          ████  │
                                  └────────────────┘
```

#### Étape 1 : YOLO fournit des Bounding Boxes

```python
# Dans fusion_node.py, ligne 156
bboxes, classes, scores = self.model_wrapper.predict(rgb_resized)

# Exemple de sortie :
# bboxes = [[120, 200, 180, 280], [300, 180, 350, 250]]
#          [x1,  y1,  x2,  y2]    [x1,  y1,  x2,  y2]
#          Premier duckie        Deuxième duckie
```

#### Étape 2 : Conversion en Masque Blanc/Noir

```python
# Dans _braitenberg_control(), ligne 215
mask = create_white_mask((H, W), bboxes)
```

**Fonctionnement de `create_white_mask()`** :

```python
def create_white_mask(image_shape, bboxes):
    H, W = image_shape[:2]
    mask = np.zeros((H, W), dtype=np.uint8)  # Image toute NOIRE (0)
    
    for bbox in bboxes:
        x1, y1, x2, y2 = map(int, bbox)
        mask[y1:y2, x1:x2] = 255  # Rectangle BLANC (255) où est le duckie
    
    return mask
```

**Visualisation** :

```
Image Caméra Originale           Masque Binaire Généré
┌────────────────────────┐       ┌────────────────────────┐
│                        │       │                        │
│      🦆                │       │      ████████          │
│    (duckie)            │  →    │      ████████          │
│                        │       │                        │
│                  🦆    │       │                  ████  │
│               (duckie) │       │                  ████  │
└────────────────────────┘       └────────────────────────┘
   Image RGB 480x640                Masque 480x640 (0/255)
```

#### Étape 3 : Braitenberg utilise le MASQUE (pas les coordonnées)

```python
# 1. Normalisation du masque [0, 1]
mask_norm = mask.astype(np.float32) / 255.0
# Résultat : 0.0 = noir (libre), 1.0 = blanc (duckie)

# 2. Multiplication élément par élément avec matrices moteur
left_signal = np.sum(mask_norm * self.motor_left_matrix)
right_signal = np.sum(mask_norm * self.motor_right_matrix)
```

**Illustration du calcul matriciel** :

```
Masque Normalisé              Matrice Moteur Gauche           Résultat
┌─────────────────────┐       ┌─────────────────────┐         ┌─────────────────────┐
│ 0  0  1  1  0  0  0 │       │ 0.1 0.1 0.1 0.1 ... │         │ 0  0  0.1 0.1  0  0 │
│ 0  0  1  1  0  0  0 │   ×   │-1.0-1.0 0.8 0.8 ... │    =    │ 0  0 -1.0-1.0  0  0 │
│ 0  0  0  0  0  0  0 │       │-1.0-1.0 0.8 0.8 ... │         │ 0  0   0   0   0  0 │
│ 0  0  0  0  0  1  1 │       │-1.0-1.0 0.8 0.8 ... │         │ 0  0   0   0  0.8 0.8│
└─────────────────────┘       └─────────────────────┘         └─────────────────────┘
                                                                        │
                                                                        ▼
                                                               left_signal = Σ(pixels)
```

**Interprétation** :
- Les pixels blancs (1.0) multiplient les valeurs de la matrice
- Les pixels noirs (0.0) n'ont aucun effet
- La **position** du blanc dans l'image détermine le résultat

#### Exemple Concret : Duckie à Gauche

```
Scénario : Un duckie est détecté à GAUCHE de l'image

1. Masque créé avec blanc à gauche
2. Multiplication avec matrices :
   - left_signal  = somme(blanc × [-1.0]) = NÉGATIF
   - right_signal = somme(blanc × [+0.8]) = POSITIF

3. Calcul omega :
   omega = (left_norm - right_norm) * gain
   omega = (négatif - positif) * 8.0
   omega = TRÈS NÉGATIF

4. Résultat :
   omega < 0 → Le robot tourne à DROITE pour éviter le duckie
```

#### Pourquoi utiliser un Masque plutôt que les Coordonnées directement ?

| Critère | Masque (notre choix) | Coordonnées directes |
|---------|----------------------|----------------------|
| **Compatibilité Braitenberg** | ✅ Native | ❌ Nécessite adaptation |
| **Plusieurs duckies** | ✅ Gestion naturelle | ⚠️ Formules complexes |
| **Pondération spatiale** | ✅ Précise au pixel | ⚠️ Approximative |
| **Flexibilité** | ✅ Peut gérer des formes | ❌ Uniquement rectangles |
| **Coût calcul** | ⚠️ Un peu plus lourd | ✅ Plus léger |

> **Justification du choix** : Le masque permet d'utiliser l'algorithme de Braitenberg de manière **native**. Chaque pixel blanc "vote" pour le mouvement selon sa position. C'est exactement comme si le robot avait des capteurs distribués sur toute la surface de l'image.

#### Résumé du Flux en 3 Étapes

```
┌─────────────┐     ┌─────────────────┐     ┌─────────────────┐
│    YOLO     │────▶│   MASQUE        │────▶│   BRAITENBERG   │
│             │     │                 │     │                 │
│  [bboxes]   │     │  [img 480x640]  │     │    [v, omega]   │
│  x1,y1,x2,y2│     │  blanc = duckie │     │  commandes      │
│             │     │  noir = libre   │     │  moteur         │
└─────────────┘     └─────────────────┘     └─────────────────┘
   Détection           Conversion            Évitement
```

### 5.4 Calcul des Commandes Moteur

```python
def _braitenberg_control(self, bboxes, H, W):
    # 1. Créer masque blanc depuis les bounding boxes
    mask = create_white_mask((H, W), bboxes)
    
    # 2. Normaliser le masque [0, 1]
    mask_norm = mask.astype(np.float32) / 255.0
    
    # 3. Multiplication élément par élément + somme
    left_signal = np.sum(mask_norm * self.motor_left_matrix)
    right_signal = np.sum(mask_norm * self.motor_right_matrix)
    
    # 4. Normaliser par la surface blanche totale
    total_white = max(np.sum(mask_norm), 1.0)
    left_norm = left_signal / total_white
    right_norm = right_signal / total_white
    
    # 5. Conversion en drive différentiel
    v = self.v_avoid  # 0.25 m/s
    omega = (left_norm - right_norm) * self.gain_omega
    
    # 6. Limitation de omega
    omega = np.clip(omega, -8.0, 8.0)
    
    return v, omega
```

#### Justification du calcul

| Étape | Justification |
|-------|---------------|
| Normalisation masque | Valeurs entre 0 et 1 pour des calculs stables |
| Multiplication matricielle | Pondération spatiale de la détection |
| Division par surface blanche | Normalisation pour des tailles de duckie variables |
| Différence (left - right) | Conversion en vitesse angulaire |
| Clipping omega | Éviter les rotations excessives |

---

## 6. Machine à États

### 6.1 Diagramme d'États

```
                    ┌─────────────────────────────────────────┐
                    │                                         │
                    ▼                                         │
┌──────────────────────────────────┐                          │
│            CRUISE                │                          │
│  ──────────────────────────────  │                          │
│  • v = 0.4 m/s                   │                          │
│  • ω = 0.0 rad/s                 │                          │
│  • YOLO surveillance active      │                          │
│  • Avance en ligne droite        │                          │
└───────────────┬──────────────────┘                          │
                │                                             │
                │ [Duckie détecté                             │
                │  en zone critique]                          │
                │                                             │
                ▼                                             │
┌──────────────────────────────────┐                          │
│            AVOID                 │                          │
│  ──────────────────────────────  │                          │
│  • v = 0.25 m/s                  │                          │
│  • ω = Braitenberg              │                           │
│  • Création masque blanc         │                          │
│  • Évitement actif               │──────────────────────────┘
└──────────────────────────────────┘   [Zone critique vide]
```

### 6.2 Conditions de Transition

| De | Vers | Condition | Action |
|----|------|-----------|--------|
| CRUISE | AVOID | `len(critical_bboxes) > 0` | Activer Braitenberg |
| AVOID | CRUISE | `len(critical_bboxes) == 0` | Reset ω = 0 |

### 6.3 Gestion des Transitions

```python
# Sauvegarde état précédent
self.prev_state = self.state

if len(critical_bboxes) > 0:
    self.state = "AVOID"
    v, omega = self._braitenberg_control(critical_bboxes, H, W)
else:
    self.state = "CRUISE"
    self.last_omega = 0.0  # RESET EXPLICITE - évite la dérive post-évitement
    
    if self.prev_state == "AVOID":
        self.log("TRANSITION: AVOID -> CRUISE | omega RESET to 0.0")
```

#### Choix technique : Reset explicite de omega à 0
> **Justification** : Sans ce reset, après un évitement, le robot continuait à tourner avec le dernier omega calculé, causant une dérive. Le reset explicite garantit une reprise en ligne droite.

---

## 7. Paramètres et Configuration

### 7.1 Paramètres ROS

| Paramètre | Valeur par défaut | Description |
|-----------|-------------------|-------------|
| `~speed` | 0.4 | Vitesse de croisière (m/s) |
| `~avoid_speed` | 0.25 | Vitesse pendant l'évitement (m/s) |
| `~gain_omega` | 8.0 | Gain multiplicatif pour omega |
| `~debug` | False | Activation de la visualisation debug |
| `~AIDO_eval` | False | Mode évaluation AIDO |

### 7.2 Constantes du Système

| Constante | Valeur | Fichier | Justification |
|-----------|--------|---------|---------------|
| Zone critique | H/2 | `preprocessing.py` | Moitié inférieure = proche |
| Seuil score | 0.3 | `integration_activity.py` | Équilibre précision/rappel |
| Aire minimale | 300 px² | `integration_activity.py` | Ignorer objets lointains |
| Clip omega | [-8.0, 8.0] | `fusion_node.py` | Éviter rotations excessives |

### 7.3 Topics ROS

| Topic | Type | Direction | Rôle |
|-------|------|-----------|------|
| `/{veh}/camera_node/image/compressed` | `CompressedImage` | Entrée | Images caméra |
| `/{veh}/joy_mapper_node/car_cmd` | `Twist2DStamped` | Sortie | Commandes moteur |
| `/{veh}/episode_start` | `EpisodeStart` | Entrée | Reset d'épisode |
| `~image/compressed` | `CompressedImage` | Sortie | Image debug |

---

## 8. Flux de Données ROS

### 8.1 Diagramme de Flux

```
┌────────────────┐     CompressedImage      ┌──────────────────────┐
│  camera_node   │ ─────────────────────▶   │   fusion_node        │
└────────────────┘                          │                      │
                                            │  ┌────────────────┐  │
                                            │  │ YOLO Detection │  │
                                            │  └───────┬────────┘  │
                                            │          │           │
                                            │          ▼           │
                                            │  ┌────────────────┐  │
                                            │  │  Preprocessing │  │
                                            │  └───────┬────────┘  │
                                            │          │           │
                                            │          ▼           │
                                            │  ┌────────────────┐  │
                                            │  │  Braitenberg   │  │
                                            │  └───────┬────────┘  │
                                            │          │           │
                                            └──────────┼───────────┘
                                                       │
                          Twist2DStamped               │
┌────────────────┐◀────────────────────────────────────┘
│ joy_mapper_node│
└───────┬────────┘
        │
        ▼
┌────────────────┐
│   Moteurs      │
│   (v, ω)       │
└────────────────┘
```

### 8.2 Fréquence de Traitement

| Composant | Fréquence approximative |
|-----------|-------------------------|
| Caméra | ~30 Hz |
| YOLO (avec frame skip) | ~15 Hz |
| Publication commandes | ~15 Hz |

---

## 9. Résumé des Choix Techniques

| Domaine | Choix | Alternatives considérées | Justification |
|---------|-------|--------------------------|---------------|
| Détection | YOLO | Couleur HSV, Contours | Précision, robustesse, pré-entraîné |
| Évitement | Braitenberg | Pure Pursuit, PID | Simplicité, réactivité, bio-inspiré |
| Zone critique | 50% bas | 1/3, 2/3 | Équilibre réactivité/faux positifs |
| Masque | Binaire blanc | Niveaux de gris | Simplicité, efficacité |
| Reset omega | Explicite à 0 | Décroissance progressive | Reprise en ligne droite garantie |
| Vitesse évitement | 0.25 m/s | 0.1, 0.4 | Contrôle suffisant, pas trop lent |

---

## 10. Annexes

### A. Commandes Utiles

```bash
# Lancer le simulateur
dts exercises build
dts exercises test --sim

# Visualiser les logs
docker logs -f $(docker ps -q -f name=agent)

# Afficher les topics ROS
docker exec -it $(docker ps -q -f name=agent) rostopic list
```

### B. Dépendances

- ROS Noetic
- Python 3.8+
- OpenCV 4.x
- NumPy
- PyTorch (pour YOLO)
- duckietown-shell

---

**Document rédigé le** : 21 Janvier 2026  
**Projet** : PRI - ISIE 5ème année  
**Auteurs** : Équipe Duckie Avoidance
