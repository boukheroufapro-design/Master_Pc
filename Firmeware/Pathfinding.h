/*
  Pathfinding – calcul d'itinéraire sur le circuit du sujet "City modeling"
  -------------------------------------------------------------------------
  Plan du circuit (numérotation du sujet, Nord = haut du plan) :

      2 ——— 1 ——————————— 12 ——— 11
      |     |              |      |
      3 ——— 6 ——————————— 8 ——— 10
      |     |              |      |
      4 ——— 5 ——— 0 ——— 7 ———  9

  - Le point 0 n'est qu'un point de départ, posé sur le segment ZERO_A — ZERO_B
    (ici entre 5 et 7 pour les essais ; dans le sujet, il est entre 1 et 12).
    Il n'existe plus une fois la voiture partie : il ne peut être ni traversé ni une destination.
  - Critère : le moins de nœuds possible, puis le moins de virages possible.
  - La voiture ne sait pas faire demi-tour : les demi-tours sont interdits.

  Ce module est en C++ pur (aucune dépendance Arduino) pour pouvoir être testé sur PC.
*/
#pragma once
#include <stdint.h>

// Directions absolues sur le plan, dans le sens horaire
enum Direction : int8_t { NORD = 0, EST = 1, SUD = 2, OUEST = 3, AUCUNE_DIRECTION = -1 };

// Action à effectuer en arrivant sur un nœud
enum Action : uint8_t { TOUT_DROIT, GAUCHE, DROITE, ARRIVEE };

const uint8_t NB_NOEUDS  = 13;   // nœuds 0 à 12

// Position du point de départ 0 : sur le segment entre ces deux nœuds voisins
// (sujet : 1 et 12 ; essais : 5 et 7)
const uint8_t ZERO_A = 5;
const uint8_t ZERO_B = 7;
const uint8_t MAX_CHEMIN = 16;   // longueur max d'un itinéraire (largement suffisant)

struct Itineraire {
  uint8_t   noeuds[MAX_CHEMIN];   // noeuds[0] = départ, puis chaque nœud traversé, jusqu'à l'arrivée
  Action    actions[MAX_CHEMIN];  // actions[i] = action à effectuer en arrivant sur noeuds[i] (i >= 1)
  uint8_t   nbNoeuds;             // nombre de cases utilisées dans noeuds[]
  uint8_t   nbVirages;
  Direction directionFinale;      // direction de la voiture à l'arrivée
};

// Calcule l'itinéraire le plus court.
// depart       : nœud de départ (0 à 12). La voiture est posée juste après ce nœud,
//                sur le segment qui part dans la direction dirDepart.
// dirDepart    : direction de la voiture au départ (NORD, EST, SUD, OUEST)
// arrivee      : nœud d'arrivée (1 à 12)
// Renvoie false si les paramètres sont invalides ou s'il n'existe aucun chemin.
bool calculerItineraire(uint8_t depart, Direction dirDepart, uint8_t arrivee, Itineraire &it);

// Nœud voisin de n dans la direction d (ou -1 s'il n'y en a pas).
// Le point 0 n'est renvoyé que si autoriserZero est vrai.
int8_t voisin(uint8_t n, Direction d, bool autoriserZero = false);

// Direction pour aller du nœud a au nœud b (calculée à partir des coordonnées)
Direction directionEntre(uint8_t a, uint8_t b);

// Action à faire pour passer de la direction "avant" à la direction "apres"
Action actionPourVirage(Direction avant, Direction apres);

const char *nomAction(Action a);
const char *nomDirection(Direction d);
