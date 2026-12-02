#include "Pathfinding.h"

// ---------------------------------------------------------------
// Données du circuit (tableaux du sujet)
// ---------------------------------------------------------------

// Coordonnées des nœuds (origine = nœud 4, x vers l'Est, y vers le Nord)
// Le point 0 n'a pas de coordonnées fixes : il est au milieu du segment ZERO_A — ZERO_B.
const int8_t COORD[NB_NOEUDS][2] = {
  {0, 0},  // 0  (non utilisé, voir coordonneesX2)
  {2, 4},  // 1
  {0, 4},  // 2
  {0, 2},  // 3
  {0, 0},  // 4
  {2, 0},  // 5
  {2, 2},  // 6
  {5, 0},  // 7
  {5, 2},  // 8
  {7, 0},  // 9
  {7, 2},  // 10
  {7, 4},  // 11
  {5, 4},  // 12
};

// Segments de ligne entre deux nœuds (dans les deux sens)
const uint8_t ARETES[][2] = {
  // ligne du haut
  {2, 1}, {1, 12}, {12, 11},
  // ligne du milieu
  {3, 6}, {6, 8}, {8, 10},
  // ligne du bas
  {4, 5}, {5, 7}, {7, 9},
  // verticales
  {2, 3}, {3, 4},
  {1, 6}, {6, 5},
  {12, 8}, {8, 7},
  {11, 10}, {10, 9},
};
const uint8_t NB_ARETES = sizeof(ARETES) / sizeof(ARETES[0]);

// ---------------------------------------------------------------
// Géométrie
// ---------------------------------------------------------------

// coordonneesX2 : renvoie la position du nœud n sur la grille, multipliée par 2.
// Le point 0 est au milieu du segment ZERO_A — ZERO_B : sa position est la moyenne
// des deux. Multiplier par 2 permet de garder des entiers (pas de 0,5).
// Utilisée uniquement par directionEntre().
static void coordonneesX2(uint8_t n, int &x, int &y) {
  if (n == 0) {
    x = COORD[ZERO_A][0] + COORD[ZERO_B][0];
    y = COORD[ZERO_A][1] + COORD[ZERO_B][1];
  } else {
    x = 2 * COORD[n][0];
    y = 2 * COORD[n][1];
  }
}

// directionEntre : direction à suivre pour aller du nœud a au nœud b voisin.
// Elle se déduit des coordonnées : x qui augmente = EST, y qui augmente = NORD, etc.
// Ainsi, le plan n'a besoin d'aucun tableau de directions.
// Utilisée par voisin(), et par le programme principal pour savoir
// où se trouvent les branches d'un nœud.
Direction directionEntre(uint8_t a, uint8_t b) {
  int xa, ya, xb, yb;
  coordonneesX2(a, xa, ya);
  coordonneesX2(b, xb, yb);
  int dx = xb - xa;
  int dy = yb - ya;
  if (dx == 0 && dy > 0) return NORD;
  if (dx == 0 && dy < 0) return SUD;
  if (dy == 0 && dx > 0) return EST;
  if (dy == 0 && dx < 0) return OUEST;
  return AUCUNE_DIRECTION;     // segments toujours horizontaux ou verticaux
}

// voisin : « depuis le nœud n, si je pars vers la direction d, j'arrive sur quel nœud ? »
// Parcourt la liste des segments, garde ceux qui touchent n et renvoie l'autre
// extrémité si elle est dans la bonne direction. Renvoie -1 s'il n'y a pas de ligne.
// C'est la fonction de base du pathfinding (voisins à explorer) et du programme
// principal (y a-t-il une ligne devant, à gauche, à droite sur ce nœud ?).
int8_t voisin(uint8_t n, Direction d, bool autoriserZero) {
  // Depuis le point 0 : on ne peut aller que vers ZERO_A ou ZERO_B
  if (n == 0) {
    if (!autoriserZero) return -1;
    if (directionEntre(0, ZERO_A) == d) return ZERO_A;
    if (directionEntre(0, ZERO_B) == d) return ZERO_B;
    return -1;
  }
  // Le point 0 n'est jamais un voisin : il n'existe plus après le départ
  for (uint8_t i = 0; i < NB_ARETES; i++) {
    int8_t autre = -1;
    if (ARETES[i][0] == n) autre = ARETES[i][1];
    else if (ARETES[i][1] == n) autre = ARETES[i][0];
    if (autre < 0) continue;
    if (directionEntre(n, autre) == d) return autre;
  }
  return -1;
}

// actionPourVirage : traduit un changement de direction absolue (NORD, EST...)
// en action pour la voiture (GAUCHE, DROITE, TOUT DROIT).
// Les directions sont numérotées dans le sens horaire (N=0, E=1, S=2, O=3) :
//   +1 quart de tour = DROITE, +3 (soit -1) = GAUCHE, 0 = TOUT DROIT.
// Le « + 4 » évite un reste négatif avant le modulo.
Action actionPourVirage(Direction avant, Direction apres) {
  int diff = ((int)apres - (int)avant + 4) % 4;
  if (diff == 1) return DROITE;
  if (diff == 3) return GAUCHE;
  return TOUT_DROIT;            // diff == 2 (demi-tour) n'est jamais demandé
}

// ---------------------------------------------------------------
// Dijkstra sur les états (nœud, direction d'arrivée)
// ---------------------------------------------------------------
// Pourquoi des états (nœud, direction) et pas seulement des nœuds ?
//  - pour compter les virages (il faut savoir d'où on arrive),
//  - pour interdire les demi-tours.
// Coût d'un déplacement : 100 par segment + 1 par virage
//  -> le nombre de nœuds est prioritaire, les virages départagent les égalités.

const uint8_t NB_ETATS   = NB_NOEUDS * 4;
const uint16_t INFINI    = 0xFFFF;
const uint16_t COUT_SEGMENT = 100;
const uint16_t COUT_VIRAGE  = 1;

// Conversions entre un état (un seul numéro, de 0 à 51) et le couple (nœud, direction)
static inline uint8_t etat(uint8_t noeud, Direction d) { return noeud * 4 + (uint8_t)d; }  // (nœud, direction) -> numéro d'état
static inline uint8_t noeudDe(uint8_t e) { return e / 4; }                                  // numéro d'état -> nœud
static inline Direction directionDe(uint8_t e) { return (Direction)(e % 4); }               // numéro d'état -> direction d'arrivée

// calculerItineraire : fonction principale du module, appelée une fois au démarrage.
// Cherche le meilleur trajet de depart à arrivee (Dijkstra sur les états) et remplit
// l'itinéraire : la liste des nœuds traversés et l'action à faire sur chacun.
// Étapes : 1) vérifier les paramètres, 2) imposer le premier segment (direction de
// départ), 3) Dijkstra, 4) remonter le chemin depuis l'arrivée, 5) le traduire en actions.
// Renvoie false si les paramètres sont invalides ou si aucun chemin n'existe.
bool calculerItineraire(uint8_t depart, Direction dirDepart, uint8_t arrivee, Itineraire &it) {
  it.nbNoeuds = 0;
  it.nbVirages = 0;
  it.directionFinale = AUCUNE_DIRECTION;

  if (depart >= NB_NOEUDS || arrivee == 0 || arrivee >= NB_NOEUDS) return false;
  if (dirDepart < NORD || dirDepart > OUEST) return false;

  // Premier segment imposé : la voiture part dans sa direction de départ
  int8_t premier = voisin(depart, dirDepart, depart == 0);
  if (premier < 0) return false;          // pas de ligne dans cette direction

  uint16_t cout[NB_ETATS];
  int8_t   precedent[NB_ETATS];
  bool     traite[NB_ETATS];
  for (uint8_t i = 0; i < NB_ETATS; i++) {
    cout[i] = INFINI;
    precedent[i] = -1;
    traite[i] = false;
  }

  uint8_t etatInitial = etat(premier, dirDepart);
  cout[etatInitial] = COUT_SEGMENT;
  int8_t etatFinal = -1;

  while (true) {
    // État non traité de coût minimal
    int8_t courant = -1;
    for (uint8_t i = 0; i < NB_ETATS; i++) {
      if (!traite[i] && cout[i] != INFINI && (courant < 0 || cout[i] < cout[courant])) courant = i;
    }
    if (courant < 0) break;               // plus rien d'atteignable
    traite[courant] = true;

    uint8_t n = noeudDe(courant);
    Direction dArrivee = directionDe(courant);
    if (n == arrivee) { etatFinal = courant; break; }   // premier atteint = le meilleur

    for (uint8_t k = 0; k < 4; k++) {
      Direction dSortie = (Direction)k;
      if (k == ((uint8_t)dArrivee + 2) % 4) continue;   // demi-tour interdit
      int8_t m = voisin(n, dSortie);
      if (m < 0) continue;

      uint16_t c = cout[courant] + COUT_SEGMENT + (dSortie != dArrivee ? COUT_VIRAGE : 0);
      uint8_t suivant = etat(m, dSortie);
      if (c < cout[suivant]) {
        cout[suivant] = c;
        precedent[suivant] = courant;
      }
    }
  }

  if (etatFinal < 0) return false;

  // Reconstruction du chemin (à l'envers, depuis l'arrivée)
  uint8_t pile[MAX_CHEMIN];
  uint8_t taille = 0;
  for (int8_t e = etatFinal; e >= 0; e = precedent[e]) {
    if (taille >= MAX_CHEMIN - 1) return false;
    pile[taille++] = e;
  }

  it.noeuds[0] = depart;
  it.actions[0] = TOUT_DROIT;              // pas d'action sur le nœud de départ
  it.nbNoeuds = 1;
  for (int8_t i = taille - 1; i >= 0; i--) {
    uint8_t e = pile[i];
    uint8_t idx = it.nbNoeuds++;
    it.noeuds[idx] = noeudDe(e);
    if (i == 0) {
      it.actions[idx] = ARRIVEE;
    } else {
      Action a = actionPourVirage(directionDe(e), directionDe(pile[i - 1]));
      it.actions[idx] = a;
      if (a != TOUT_DROIT) it.nbVirages++;
    }
  }
  it.directionFinale = directionDe(etatFinal);
  return true;
}

// ---------------------------------------------------------------
// Affichage
// ---------------------------------------------------------------

// nomAction : texte d'une action, pour l'afficher dans le moniteur série
const char *nomAction(Action a) {
  switch (a) {
    case TOUT_DROIT: return "TOUT DROIT";
    case GAUCHE:     return "GAUCHE";
    case DROITE:     return "DROITE";
    case ARRIVEE:    return "ARRIVEE";
  }
  return "?";
}

// nomDirection : texte d'une direction, pour l'afficher dans le moniteur série
const char *nomDirection(Direction d) {
  switch (d) {
    case NORD:  return "NORD";
    case EST:   return "EST";
    case SUD:   return "SUD";
    case OUEST: return "OUEST";
    default:    return "?";
  }
}
