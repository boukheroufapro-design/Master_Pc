/*
  Suiveur de ligne + navigation – Arduino UNO R4 WiFi + Grove Base Shield
  ------------------------------------------------------------------------
  Capteurs : 5 x Grove Line Finder v1.1, de gauche à droite : D2, D5, D6, D7, D8
  Moteurs  : Grove I2C Motor Driver (L298, adresse 0x0F par défaut)
             canal MOTOR1 = roues DROITES, canal MOTOR2 = roues GAUCHES
  Obstacle : capteur IR Sharp GP2Y0A21 sur A0

  Wi-Fi (MODE_WIFI = 1) :
    La voiture crée le réseau "Voiture_Robot" (mot de passe cesi2026). Le PC s'y connecte et
    ouvre une connexion TCP vers 192.168.4.1, port 5000. Le PC envoie :
        MISSION <sequence> <départ> <direction> <arrivée>
    La voiture calcule l'itinéraire elle-même et signale chaque nœud atteint.
    La lecture des commandes Wi-Fi se fait à l'arrêt; seule une courte trame de position est
    envoyée au passage d'un nœud pour ne pas perturber le suivi de ligne.
    Les mêmes commandes peuvent être tapées dans le moniteur série (câble USB).
    Protocole complet : voir la section « PROTOCOLE » plus bas.

  Navigation (voir Pathfinding.h pour le plan et l'algorithme) :
    Avant chaque trajet, la voiture calcule l'itinéraire le plus court entre le départ
    et l'arrivée (le moins de nœuds, puis le moins de virages, sans demi-tour).
    À chaque nœud détecté sur la piste, elle applique l'action prévue
    (tout droit, gauche, droite), et s'arrête sur le nœud d'arrivée.

  Fonctionnement (machine à états) :
    SUIVI     : suivi par table de vérité (voir plus bas), correction douce et ralentissement
    FREIN     : nœud détecté -> impulsion de marche arrière pour casser la vitesse
    APPROCHE  : avance lente jusqu'à amener l'axe des roues au niveau du nœud,
                en notant les branches vues (gauche, droite, ligne devant)
                puis décision selon l'itinéraire
    PIVOT     : rotation sur place jusqu'à retrouver la ligne près du centre
    CONTRE    : brève contre-rotation pour ne pas dépasser la ligne
    RECHERCHE : ligne perdue -> on tourne du dernier côté où on l'a vue
    ARRET     : ligne introuvable ou nœud incohérent -> arrêt de sécurité (nouvelle mission possible)
    ARRIVE    : destination atteinte -> arrêt (nouvelle mission possible)
    ATTENTE   : à l'allumage, en attente d'une mission
*/

#include <Wire.h>
#include <WiFiS3.h>
#include "Pathfinding.h"

// ===================== MODE DE LANCEMENT =====================
// 1 = la voiture attend sa mission envoyée par le PC (Wi-Fi) ou tapée dans le moniteur série
// 0 = comme la V4_1 : elle part 2 s après l'allumage avec la mission par défaut ci-dessous
#define MODE_WIFI 1

// ===================== MISSION PAR DÉFAUT (utilisée seulement si MODE_WIFI = 0) =====================
// Numérotation du sujet. Nord = haut du plan :
//      2 ——— 1 ——————————— 12 ——— 11
//      |     |              |      |
//      3 ——— 6 ——————————— 8 ——— 10
//      |     |              |      |
//      4 ——— 5 ——— 0 ——— 7 ———  9
// Le point 0 est placé entre 5 et 7 pour les essais (réglage ZERO_A / ZERO_B dans Pathfinding.h).
// Départ depuis 0 : poser la voiture sur ce segment, orientée dans la direction DIRECTION_DEPART.
// Départ depuis un autre nœud : poser la voiture JUSTE APRÈS ce nœud, capteurs au-delà
// du croisement, sur le segment qui part dans la direction DIRECTION_DEPART.
const uint8_t   NOEUD_DEPART     = 9;
const Direction DIRECTION_DEPART = NORD;     // NORD, EST, SUD ou OUEST (EST = vers le nœud 7)
const uint8_t   NOEUD_ARRIVEE    = 2;

#define LOG_NOEUDS 1            // 1 = affiche l'itinéraire et chaque nœud franchi (moniteur série)
// Journal détaillé pour le débogage (le câble USB doit rester branché) :
// chaque intersection vue, acceptée ou ignorée (avec la raison), pertes de ligne, pivots, obstacles.
// Chaque message bloque ~1 ms par caractère : mettre 0 pour la démo.
#define LOG_DETAILS 1
// Boîte noire : enregistre en mémoire chaque changement de motif des capteurs (sans ralentir la voiture)
// et l'affiche dans le moniteur série quand la voiture s'arrête (arrivée ou arrêt de sécurité).
// On peut aussi l'afficher à tout moment en tapant d puis Entrée dans le moniteur série.
#define BOITE_NOIRE 1
// Les décisions aux nœuds s'appuient sur le PLAN (ligne devant, branches), pas sur les capteurs.
// true = arrêt de sécurité si les capteurs n'ont vu aucune branche sur un nœud qui en a (faux nœud ?)
const bool VERIFIER_BRANCHES = true;

// ===================== WI-FI =====================
const char SSID_VOITURE[] = "Voiture_Robot";   // nom du réseau créé par la voiture
const char MOT_DE_PASSE[] = "cesi2026";        // 8 caractères minimum
const uint16_t PORT_TCP   = 5000;
const IPAddress IP_VOITURE(192, 168, 4, 1);
const unsigned long PERIODE_WIFI_MS = 20;      // le Wi-Fi est géré au plus toutes les 20 ms (à l'arrêt)

// ===================== MODE =====================
#define DEBUG_CAPTEURS 0   // 1 = affiche l'état des capteurs sur le moniteur série (moteurs à l'arrêt)
#define TEST_MOTEURS 0   // 1 = test : roues gauches 1 s, droites 1 s, tout droit 2 s, courbe légère 2 s, courbe forte 2 s
// En mode DEBUG_CAPTEURS, la valeur du détecteur d'obstacle est aussi affichée (pour régler le seuil)

// ===================== CAPTEURS =====================
const uint8_t PINS[5]       = {2, 5, 6, 7, 8};   // gauche -> droite
const float   POIDS[5]      = {-2, -1, 0, 1, 2};
const bool    NOIR_EST_HIGH = true;              // mettre false si le noir donne LOW

// ===================== DÉTECTEUR D'OBSTACLE (IR analogique) =====================
const int PIN_OBSTACLE       = A0;
// Plus la valeur est grande, plus l'obstacle est proche :
// baisser le seuil = la voiture s'arrête plus loin de l'obstacle
// Valeur à régler avec DEBUG_CAPTEURS : objet posé à ~12 cm devant le capteur
const int SEUIL_OBSTACLE     = 380;  // valeur filtrée > seuil = obstacle
const int HYSTERESIS         = 40;   // l'obstacle est "parti" quand la valeur < SEUIL - HYSTERESIS
const uint8_t CONFIRMATIONS_OBSTACLE = 4;     // lectures consécutives pour valider (anti-parasites)
const uint8_t TAILLE_MOYENNE = 8;             // moyenne glissante sur 8 lectures (~32 ms)
const int PWM_FREIN_OBSTACLE = 150;           // marche arrière brève pour s'arrêter net
const unsigned long T_FREIN_OBSTACLE_MS = 50;
const unsigned long T_REPRISE_MS     = 500;   // délai sans obstacle avant de repartir

// ===================== DRIVER I2C =====================
const uint8_t MOTOR_ADDR = 0x0F;   // dépend des interrupteurs DIP du driver
const uint8_t CMD_SPEED  = 0x82;   // vitesse M1, M2 (0-255)
const uint8_t CMD_DIR    = 0xAA;   // sens des deux moteurs
const uint8_t CMD_FREQ   = 0x84;   // fréquence PWM du driver
// 0x01 = 31 kHz, 0x02 = 3,9 kHz, 0x03 = 490 Hz, 0x04 = 122 Hz
// Une fréquence basse donne plus de couple à faible PWM avec le L298
const uint8_t FREQ_PWM   = 0x03;
const bool INVERSER_GAUCHE = false; // mettre true si les roues gauches tournent à l'envers
const bool INVERSER_DROITE = false; // idem côté droit

// ===================== VITESSES (PWM 0-255) =====================
const int PWM_CIBLE      = 75;   // vitesse de croisière (réduite pour bien détecter les nœuds) -> À CALIBRER
                                 // si la voiture cale ou hésite, remonter vers 80-85
const int PWM_APPROCHE   = 70;   // avance lente vers le coin d'un virage
const int PWM_PIVOT      = 190;  // rotation sur place (4 roues : il faut forcer pour faire riper les pneus)
const int PWM_RECHERCHE  = 130;  // rotation quand la ligne est perdue (lente : on doit pouvoir s'arrêter sur la ligne)
const int PWM_IMPULSION  = 255;  // coup de puissance au début d'une rotation (vaincre l'adhérence)
const unsigned long T_IMPULSION_MS = 60;
const int RAMPE_PAR_CYCLE = 3;   // accélération max par cycle (évite le patinage)

// ===================== SUIVI DE LIGNE : TABLE DE VÉRITÉ =====================
// Capteurs de gauche à droite : G2 G1 C D1 D2   (1 = noir, X = peu importe)
//
//   G2 G1 C  D1 D2  | Situation                     | Correction        | Vitesse
//   ----------------+-------------------------------+-------------------+--------------------
//   X  X  1  X  X   | capteur central sur la ligne  | aucune            | PWM_CIBLE
//   0  1  0  0  0   | léger écart, ligne à gauche   | légère à gauche   | PWM_CORRECTION
//   0  0  0  1  0   | léger écart, ligne à droite   | légère à droite   | PWM_CORRECTION
//   1  X  0  0  0   | gros écart, ligne à gauche    | plus forte gauche | PWM_CORRECTION_FORTE
//   0  0  0  X  1   | gros écart, ligne à droite    | plus forte droite | PWM_CORRECTION_FORTE
//   0  0  0  0  0   | ligne entre deux capteurs     | on garde la correction en cours (pendant T_PERTE_TOLEREE_MS)
//   autre motif     | (ne devrait pas arriver)      | on garde la correction en cours
//   Si la ligne reste décalée du même côté, la correction grandit de CROISSANCE_CORRECTION par seconde
//   (jusqu'à CORR_LEGERE_MAX / CORR_FORTE_MAX) : la voiture finit toujours par se recentrer.
//   >= 3 capteurs noirs (11100, 00111, 11111, 11011...) = INTERSECTION, traitée avant cette table
//
// La correction n'est jamais appliquée d'un coup : elle évolue progressivement
// (RAMPE_CORRECTION par cycle de 4 ms) pour éviter les coups de volant.
// Valeurs relevées par TEST_MOTEURS le 30/11 : avec 12 et 24, la voiture tournait à peine
// (2 cm d'écart en 2 s pour la légère, 7 cm pour la forte) -> la ligne sortait avant d'être rattrapée.
const int CORR_LEGERE          = 21;  // intensité d'une légère correction (voir PART_EXTERIEURE / PART_INTERIEURE) (01/12 : 28 -> 21, corrections trop brusques)
const int CORR_FORTE           = 36;  // idem pour un gros écart (01/12 : 48 -> 36)
const int PWM_CORRECTION       = 58;  // la voiture ralentit pendant une légère correction (01/12 : 65 -> 58)
const int PWM_CORRECTION_FORTE = 52;  // et encore un peu plus pendant une forte correction (01/12 : 60 -> 52)
const float RAMPE_CORRECTION   = 2.0; // la correction augmente au plus de 2 par cycle (~45 ms pour atteindre 21)
const float RAMPE_RETOUR       = 4.0; // et revient vers 0 deux fois plus vite (évite de dépasser la ligne)
// Comment la correction est répartie entre les roues. Avec 4 roues motrices sans direction,
// la voiture tourne en faisant glisser ses pneus : ralentir la roue intérieure ne suffit pas,
// il faut surtout ACCÉLÉRER la roue extérieure (sinon la voiture continue tout droit).
// Exemple : vitesse 65, correction 28 -> roue intérieure 65 - 28*0.5 = 51, extérieure 65 + 28*2 = 121
const float PART_EXTERIEURE    = 2.0;
const float PART_INTERIEURE    = 0.5;
// Si la ligne reste décalée (par ex. un moteur un peu plus fort que l'autre), la correction
// augmente doucement avec le temps jusqu'à ramener la voiture au centre, sans à-coup.
const float CROISSANCE_CORRECTION = 20.0; // + 20 de correction par seconde passée décalée du même côté
const int CORR_LEGERE_MAX      = 30;  // plafond de la correction légère après croissance (01/12 : 40 -> 30)
const int CORR_FORTE_MAX       = 52;  // plafond de la correction forte après croissance (01/12 : 70 -> 52)
// Compensation automatique du déséquilibre des moteurs (la voiture "tire" d'un côté) :
// tant que la ligne est vue décalée d'un côté, un réglage permanent (le "trim") s'ajuste
// lentement. Il reste mémorisé même quand la voiture est recentrée et s'ajoute à toutes
// les commandes en ligne droite : la voiture finit par rouler droit toute seule.
// Attention : le trim ne doit corriger qu'un léger déséquilibre des moteurs. S'il apprend fort,
// c'est plutôt que les capteurs sont mal réglés (ligne vue toujours du même côté) : il faut alors
// régler les capteurs, pas le trim. Le 26/11, des capteurs mal réglés lui ont fait apprendre -35
// alors que les moteurs étaient équilibrés (TEST_MOTEURS : la voiture roule droit).
const float APPRENTISSAGE_TRIM = 3.0;  // vitesse d'apprentissage (PWM par seconde passée décalée)
const float TRIM_MAX           = 12.0; // compensation maximale (petit déséquilibre seulement)
// Valeur de départ du trim. Moteurs équilibrés (TEST_MOTEURS du 26/11) : 0.
const float TRIM_INITIAL       = 0.0;
// Compensation si un côté est plus puissant que l'autre (voir TEST_MOTEURS) :
// ex. 0.95 = côté droit réduit de 5 %
const float COMPENSATION_GAUCHE = 1.0;
const float COMPENSATION_DROITE = 1.0;

// ===================== TEMPORISATIONS (ms) =====================
const unsigned long PERIODE_MS         = 4;    // période de la boucle de régulation
const unsigned long T_FREIN_MS         = 25;   // freinage à vitesse de croisière (réduit si on va moins vite)
const unsigned long T_DEPASSEMENT_MS   = 170;  // avance après le coin pour centrer l'axe des roues
const unsigned long T_APPROCHE_MAX_MS  = 600;
const unsigned long T_PIVOT_MAX_MS     = 1500;
const unsigned long T_CONTRE_MS        = 30;   // contre-rotation pour stopper le pivot sur la ligne
const unsigned long T_LIGNE_QUITTEE_MS = 100;  // ligne absente des capteurs centraux depuis 100 ms = vraiment quittée
const unsigned long T_FIN_INTERSECTION_MS = 40; // plus aucun motif d'intersection (>= 3 capteurs) depuis 40 ms = croisement dépassé
const unsigned long T_QUITTEE_DEVANT_MS = 300; // pivot sur un T ou une croix : 300 ms de rotation (~60°) sans voir la ligne au centre
const unsigned long T_LIGNE_DEVANT_MS  = 100;
const unsigned long T_MARGE_BORD_MS    = 20;
const unsigned long T_BALAYAGE_MS      = 60;   // au nœud : 3 capteurs noirs en 60 ms = la ligne perpendiculaire balaie encore les capteurs   // au nœud : le noir vu juste après le croisement peut encore être son bord  // au nœud : ligne vue par G1, C ou D1 dans les 100 dernières ms = ligne devant
const unsigned long T_INHIBITION_MS    = 400;  // pas de nouvelle détection de virage juste après un virage
const unsigned long T_RECHERCHE_MAX_MS = 2500;
const uint8_t CONFIRMATIONS_NOEUD      = 2;    // nb de lectures consécutives pour valider un nœud
// Intersection = au moins NB_CAPTEURS_INTERSECTION capteurs noirs en même temps, côte à côte ou non
// (ex. 11100, 00111, 11110, 01111, 11111, 11011, 01110...).
// Une ligne seule (3,5 cm de large) ne couvre jamais plus de 2 capteurs (espacés de 3,6 cm) :
// 3 capteurs noirs ou plus = forcément une ligne perpendiculaire, donc une intersection (T ou croix).
const uint8_t NB_CAPTEURS_INTERSECTION = 3;
// Les capteurs sont comptés sur une courte fenêtre de temps, pas seulement à l'instant présent.
// Si la voiture arrive de travers, la ligne perpendiculaire passe sous les capteurs les uns après
// les autres : ils ne sont jamais 3 noirs au même instant, mais ils le sont tous en moins de 100 ms.
// Une ligne normale, elle, ne se déplace jamais de 3 capteurs (7 cm) aussi vite.
const unsigned long FENETRE_INTERSECTION_MS = 150;
// Nœud raté : si la ligne disparaît alors qu'une vraie branche (3 capteurs noirs) a été vue
// dans les T_MEMOIRE_BRANCHE_MS précédentes, c'est qu'on vient de passer un coin ou un T sans le détecter
const unsigned long T_MEMOIRE_BRANCHE_MS = 400;
const unsigned long T_DEPASSEMENT_RATE_MS = 0;   // la voiture a déjà dépassé le nœud (pendant T_PERTE_TOLEREE_MS)
// Ligne invisible pendant moins de T_PERTE_TOLEREE_MS = elle est entre deux capteurs, pas perdue
const unsigned long T_PERTE_TOLEREE_MS = 120;
// En ligne droite (aucune branche vue récemment), la ligne peut rester cachée entre deux capteurs
// plus longtemps : on tolère alors jusqu'à T_PERTE_TOLEREE_LONGUE_MS avant de la déclarer perdue
const unsigned long T_PERTE_TOLEREE_LONGUE_MS = 250;

// ===================== ÉTAT =====================
// ATTENTE est en dernier : la boîte noire code l'état sur 3 bits (0 à 7) et n'enregistre pas l'attente
enum Etat { SUIVI, FREIN, APPROCHE, PIVOT, CONTRE, RECHERCHE, ARRET, ARRIVE, ATTENTE };
unsigned long tDernierVirage = 0;
uint8_t compteurNoeud = 0;

// Navigation
Itineraire itin;
uint8_t indexNoeud = 1;           // indice (dans itin.noeuds) du prochain nœud attendu
bool vuGauche = false;            // branches vues pendant le passage du nœud
bool vuDroite = false;
bool noeudRate = false;           // nœud rattrapé après une perte de ligne
unsigned long tVuGauche = 0;      // dernier instant où le capteur le plus à gauche a vu du noir
unsigned long tVuDroite = 0;      // idem à droite
unsigned long tPerte = 0;         // début de la perte de ligne en cours (0 = ligne visible)
float positionVue = 0;            // dernière position de la ligne vue par les capteurs
Etat etat = ATTENTE;
unsigned long tEtat = 0;          // instant d'entrée dans l'état courant

// Mission en cours (reçue du PC, ou mission par défaut si MODE_WIFI = 0)
uint8_t   noeudDepart     = NOEUD_DEPART;
Direction directionDepart = DIRECTION_DEPART;
uint8_t   noeudArrivee    = NOEUD_ARRIVEE;
uint32_t sequenceMission = 0;
int8_t noeudCourant = -1;
Direction directionCourante = AUCUNE_DIRECTION;
const char *raisonArret = "";     // cause du dernier arrêt de sécurité (envoyée au PC)
bool compteRenduAEnvoyer = false; // fin de trajet (arrivée ou arrêt) pas encore annoncée au PC
unsigned long tFrein = 0;
unsigned long tCoinPasse = 0;
bool coinPasse = false;
bool ligneQuittee = false;        // pendant le pivot : a-t-on quitté la ligne de départ ?
bool sortieVue = false;           // pendant le pivot : la ligne de départ est-elle passée sous le capteur extérieur ?
bool pivotLigneDevant = false;    // le pivot démarre-t-il avec une ligne qui continue tout droit ?
bool contreApresRecherche = false; // la contre-rotation en cours suit-elle une recherche de ligne (et pas un virage) ?
unsigned long tDernierMotifIntersection = 0;  // dernier instant où >= 3 capteurs étaient noirs
unsigned long tCentreVu = 0;      // pendant le pivot : dernier instant où un capteur central voyait la ligne
int  sensVirage = 0;              // -1 = gauche, +1 = droite
int  vitesse = 0;                 // vitesse de base courante (avec rampe)
float erreurPrec = 0;
float correctionCible = 0;        // correction demandée par la table de vérité
float correctionActuelle = 0;     // correction réellement appliquée (suit la cible progressivement)
int vitesseCible = 0;
float derniereErreur = 0;
bool s[5];                        // true = capteur au-dessus du noir
unsigned long tNoir[5] = {0, 0, 0, 0, 0};  // dernier instant où chaque capteur a vu du noir
int coteEcart = 0;                // côté de la dérive en cours (-1 gauche, +1 droite, 0 centré)
float trimMoteurs = TRIM_INITIAL;        // compensation apprise du déséquilibre des moteurs (jamais remise à 0)
unsigned long tDebutEcart = 0;    // début de la dérive en cours

// ---------------------------------------------------------------
// Moteurs : g et d de -255 (arrière) à +255 (avant)
// ---------------------------------------------------------------
uint8_t dirCourante = 0xFF;
int dernierM1 = -1, dernierM2 = -1;   // dernières vitesses envoyées au driver
unsigned long tDernierEnvoi = 0;      // instant du dernier envoi I2C
unsigned long dureeI2CMax = 0;        // mesure : envoi I2C le plus long (µs)

// Le driver moteur est piloté par I2C : chaque envoi prend du temps et bloque la carte
// pendant ce temps. On n'envoie donc une commande que si elle a changé
// (avec un rappel de sécurité toutes les T_RAFRAICHISSEMENT_MS au cas où un envoi se perdrait).
const unsigned long T_RAFRAICHISSEMENT_MS = 200;
// En suivi de ligne, la correction change un peu à chaque cycle : on limite les envois
// à un toutes les T_ENVOI_SUIVI_MS (50 par seconde suffisent largement pour des moteurs).
const unsigned long T_ENVOI_SUIVI_MS = 20;

void moteurs(int g, int d) {
  if (INVERSER_GAUCHE) g = -g;
  if (INVERSER_DROITE) d = -d;
  g = (int)(g * COMPENSATION_GAUCHE);
  d = (int)(d * COMPENSATION_DROITE);
  g = constrain(g, -255, 255);
  d = constrain(d, -255, 255);

  // Câblage : MOTOR1 = roues droites, MOTOR2 = roues gauches
  int m1 = d;
  int m2 = g;

  // bits 0-1 = MOTOR1, bits 2-3 = MOTOR2 ; 0b10 = sens horaire, 0b01 = anti-horaire
  uint8_t dir = (m1 >= 0 ? 0b10 : 0b01) | ((m2 >= 0 ? 0b10 : 0b01) << 2);

  // Commande identique à la précédente : rien à envoyer (sauf rappel périodique)
  unsigned long maintenant = millis();
  bool identique = (dir == dirCourante && abs(m1) == dernierM1 && abs(m2) == dernierM2);
  if (identique && maintenant - tDernierEnvoi < T_RAFRAICHISSEMENT_MS) return;

  unsigned long t0 = micros();
  if (dir != dirCourante) {
    Wire.beginTransmission(MOTOR_ADDR);
    Wire.write(CMD_DIR);
    Wire.write(dir);
    Wire.write(0x01);
    Wire.endTransmission();
    dirCourante = dir;
    delay(1);                     // laisse le temps au microcontrôleur du driver
  }

  Wire.beginTransmission(MOTOR_ADDR);
  Wire.write(CMD_SPEED);
  Wire.write((uint8_t)abs(m1));   // vitesse MOTOR1 (droite)
  Wire.write((uint8_t)abs(m2));   // vitesse MOTOR2 (gauche)
  Wire.endTransmission();

  dernierM1 = abs(m1);
  dernierM2 = abs(m2);
  tDernierEnvoi = maintenant;
  unsigned long duree = micros() - t0;
  if (duree > dureeI2CMax) dureeI2CMax = duree;
}

// Variante pour le suivi de ligne : au plus un envoi toutes les T_ENVOI_SUIVI_MS
void moteursSuivi(int g, int d) {
  if (millis() - tDernierEnvoi < T_ENVOI_SUIVI_MS) return;
  moteurs(g, d);
}

// ---------------------------------------------------------------
// Capteurs
// ---------------------------------------------------------------
int lireCapteurs() {
  int nb = 0;
  for (uint8_t i = 0; i < 5; i++) {
    bool etatPin = digitalRead(PINS[i]);
    s[i] = NOIR_EST_HIGH ? etatPin : !etatPin;
    if (s[i]) { nb++; tNoir[i] = millis(); }
  }
  return nb;
}

// Le capteur i a-t-il vu du noir dans la fenêtre de détection des intersections ?
// Le capteur i a-t-il vu du noir dans les "duree" dernières ms ?
bool noirDepuis(uint8_t i, unsigned long maintenant, unsigned long duree) {
  return tNoir[i] != 0 && (maintenant - tNoir[i] <= duree);
}

bool noirRecent(uint8_t i, unsigned long maintenant) {
  return tNoir[i] != 0 && (maintenant - tNoir[i] <= FENETRE_INTERSECTION_MS);
}

// Nombre de capteurs ayant vu du noir dans la fenêtre (= ce que la voiture a "vu" ces 100 ms)
// Nombre de capteurs ayant vu du noir dans les "duree" dernières ms
uint8_t capteursNoirsDepuis(unsigned long maintenant, unsigned long duree) {
  uint8_t n = 0;
  for (uint8_t i = 0; i < 5; i++) if (noirDepuis(i, maintenant, duree)) n++;
  return n;
}

// La voiture est-elle encore sur le croisement ? Oui si >= 3 capteurs sont noirs en même temps,
// OU si >= 3 capteurs ont vu du noir dans les T_BALAYAGE_MS dernières ms : quand la voiture
// arrive de biais, la ligne perpendiculaire passe sous les capteurs un par un (00001, 00011,
// 00110, 01100, 01000, 10000...) sans jamais en couvrir 3 à la fois (nœud 12, 30/11).
bool encoreSurCroisement(int nb, unsigned long maintenant) {
  return nb >= NB_CAPTEURS_INTERSECTION
      || capteursNoirsDepuis(maintenant, T_BALAYAGE_MS) >= NB_CAPTEURS_INTERSECTION;
}

uint8_t capteursRecents(unsigned long maintenant) {
  uint8_t n = 0;
  for (uint8_t i = 0; i < 5; i++) if (noirRecent(i, maintenant)) n++;
  return n;
}

// Position de la ligne : -2 (tout à gauche) ... +2 (tout à droite)
// Croisement (4 ou 5 capteurs noirs) ou ligne absente -> 0
float positionLigne(int nb) {
  if (nb == 0 || nb >= 4) return 0;
  float p = 0;
  for (uint8_t i = 0; i < 5; i++) if (s[i]) p += POIDS[i];
  return p / nb;
}

int sensRecherche = 1;            // sens de rotation de la recherche en cours, fixé à son début
bool entreeVue = false;           // recherche : la ligne a-t-elle été vue arriver par le côté d'entrée ?
bool rechercheInversee = false;   // recherche : le sens a-t-il déjà été inversé une fois ?
unsigned long tInversion = 0;

void changerEtat(Etat e) {
  // Le sens de la recherche est choisi UNE FOIS, au moment où elle commence, d'après le dernier
  // côté où la ligne a été vue. Pendant la rotation, la ligne passe forcément sous G1 ou D1 :
  // si le sens suivait ces passages, la voiture oscillait sur place (essai du 30/11, 14 h 55).
  if (e == RECHERCHE && etat != RECHERCHE) {
    sensRecherche = (derniereErreur < 0) ? -1 : 1;
    entreeVue = false;
    rechercheInversee = false;
  }
  etat = e;
  tEtat = millis();
}

void reprendreSuivi();            // définie plus bas
void envoyerPosition(uint32_t sequence, uint8_t noeud, Direction direction);
const char *demarrerMission(uint8_t depart, Direction dir, uint8_t arrivee);   // définies plus bas
void demarrerWifi();

// ---------------------------------------------------------------
// Journal (moniteur série) : "temps_ms message [motif capteurs]"
// motif = 5 capteurs de gauche à droite, 1 = noir
// ---------------------------------------------------------------
void journal(const char *message, bool avecMotif) {
#if LOG_DETAILS
  Serial.print(millis());
  Serial.print(' ');
  Serial.print(message);
  if (avecMotif) {
    Serial.print(" [");
    for (uint8_t i = 0; i < 5; i++) Serial.print(s[i] ? '1' : '0');
    Serial.print(']');
  }
  Serial.println();
#endif
}
bool ignoreSignale = false;       // évite de répéter le message "ignoree" à chaque lecture

// ---------------------------------------------------------------
// Boîte noire
// ---------------------------------------------------------------
#if BOITE_NOIRE
// Événement compact sur 4 octets pour en garder un maximum en mémoire
struct Evenement {
  uint16_t t4;       // temps en unités de 4 ms depuis l'allumage (jusqu'à 262 s)
  uint8_t  motifEtat;// bits 7-3 = 5 capteurs (G2 ... D2), bits 2-0 = état de la machine à états
  uint8_t  noeud;    // indice du prochain nœud attendu dans l'itinéraire
};
const uint16_t TAILLE_BOITE = 3000;   // 3000 x 4 octets = 12 Ko (16 Ko ne rentre pas dans la RAM de la carte) ~ 30 s de trajet
Evenement boite[TAILLE_BOITE];
uint16_t indexBoite = 0;
bool boitePleine = false;
bool boiteAffichee = false;
uint8_t dernierMotif = 0xFF, dernierEtatEnregistre = 0xFF;

void enregistrer(unsigned long maintenant, uint8_t etatCourant, uint8_t noeud) {
  uint8_t m = 0;
  for (uint8_t i = 0; i < 5; i++) if (s[i]) m |= (1 << (4 - i));
  if (m == dernierMotif && etatCourant == dernierEtatEnregistre) return;   // rien de nouveau
  dernierMotif = m;
  dernierEtatEnregistre = etatCourant;
  boite[indexBoite] = { (uint16_t)(maintenant / 4), (uint8_t)((m << 3) | (etatCourant & 0x07)), noeud };
  indexBoite++;
  if (indexBoite >= TAILLE_BOITE) { indexBoite = 0; boitePleine = true; }   // on écrase les plus anciens
}

void afficherBoite() {
  const char *noms[] = {"SUIVI", "FREIN", "APPROCHE", "PIVOT", "CONTRE", "RECHERCHE", "ARRET", "ARRIVE"};
  uint16_t n = boitePleine ? TAILLE_BOITE : indexBoite;
  uint16_t debut = boitePleine ? indexBoite : 0;
  Serial.println();
  Serial.print("=== BOITE NOIRE : ");
  Serial.print(n);
  Serial.println(boitePleine ? " evenements (les plus anciens ont ete effaces) ===" : " evenements (trajet complet) ===");
  Serial.println("temps_ms motif(G2 G1 C D1 D2) etat noeud_attendu");
  for (uint16_t k = 0; k < n; k++) {
    const Evenement &e = boite[(debut + k) % TAILLE_BOITE];
    Serial.print((unsigned long)e.t4 * 4);
    Serial.print(' ');
    uint8_t motif = e.motifEtat >> 3;
    for (int8_t b = 4; b >= 0; b--) Serial.print((motif >> b) & 1 ? '1' : '0');
    Serial.print(' ');
    Serial.print(noms[e.motifEtat & 0x07]);
    Serial.print(' ');
    if (e.noeud < itin.nbNoeuds) Serial.println(itin.noeuds[e.noeud]);
    else Serial.println('-');
  }
  Serial.println("=== FIN BOITE NOIRE ===");
}
#endif

// Nœud détecté (coin, embranchement ou croisement) : on freine puis on approche
void demarrerNoeud(bool brancheGauche, bool brancheDroite, bool rate) {
  vuGauche = brancheGauche;
  vuDroite = brancheDroite;
  noeudRate = rate;
  tFrein = (unsigned long)T_FREIN_MS * vitesse / PWM_CIBLE;  // freinage proportionnel à la vitesse
  tDernierMotifIntersection = millis();
  moteurs(-200, -200);
  changerEtat(FREIN);
}

void lancerPivot(int sens, bool ligneDevant) {
  sensVirage = sens;
  // Si la ligne continue devant (embranchement, croisement), il faut d'abord
  // la quitter en tournant avant de chercher la branche
  // On exige TOUJOURS d'avoir quitté la ligne de départ avant d'accepter une nouvelle ligne,
  // même si on croit qu'il n'y a pas de ligne devant (un clignotement du capteur peut tromper).
  // Pour un vrai coin, la condition est remplie au bout de T_LIGNE_QUITTEE_MS.
  pivotLigneDevant = ligneDevant;
  ligneQuittee = false;
  sortieVue = false;
  tCentreVu = millis();
  moteurs(sensVirage * PWM_IMPULSION, -sensVirage * PWM_IMPULSION);
  changerEtat(PIVOT);
}

void arretSecurite(const char *raison) {
  moteurs(0, 0);
  raisonArret = raison;
  compteRenduAEnvoyer = true;
#if LOG_NOEUDS
  Serial.print("ARRET : ");
  Serial.println(raison);
#endif
  changerEtat(ARRET);
}

// Appelée quand l'axe des roues est sur le nœud : applique l'action prévue
void decisionAuNoeud(bool devantCapteurs) {
  if (indexNoeud >= itin.nbNoeuds) { arretSecurite("noeud en trop"); return; }

  uint8_t noeud = itin.noeuds[indexNoeud];
  uint8_t precedent = itin.noeuds[indexNoeud - 1];
  Action action = itin.actions[indexNoeud];
  indexNoeud++;

  // Ce que dit le PLAN sur ce nœud, d'après la direction d'arrivée. C'est fiable, contrairement
  // aux capteurs : une ligne perpendiculaire vue de biais et une ligne qui continue mais passe
  // entre deux capteurs laissent des traces presque identiques (nœuds 8 et 12, 30/11).
  Direction cap = directionEntre(precedent, noeud);                        // direction d'arrivée
  bool devantPlan = voisin(noeud, cap) >= 0;
  bool gauchePlan = voisin(noeud, (Direction)(((int)cap + 3) % 4)) >= 0;
  bool droitePlan = voisin(noeud, (Direction)(((int)cap + 1) % 4)) >= 0;
  noeudCourant = noeud;
  directionCourante = cap;
  envoyerPosition(sequenceMission, noeud, cap);

#if LOG_NOEUDS
  Serial.print("NOEUD ");
  Serial.print(noeud);
  Serial.print(" : ");
  Serial.print(nomAction(action));
  // plan = ce qui existe vraiment ; capteurs = ce que la voiture a vu en passant
  Serial.print("   (plan G=");
  Serial.print(gauchePlan ? 1 : 0);
  Serial.print(" D=");
  Serial.print(droitePlan ? 1 : 0);
  Serial.print(" devant=");
  Serial.print(devantPlan ? 1 : 0);
  Serial.print(" | capteurs G=");
  Serial.print(vuGauche ? 1 : 0);
  Serial.print(" D=");
  Serial.print(vuDroite ? 1 : 0);
  Serial.print(" devant=");
  Serial.print(devantCapteurs ? 1 : 0);
  Serial.println(")");
#endif

  // Vérification facultative : si les capteurs n'ont vu AUCUNE branche alors que le plan en
  // prévoit, la voiture a peut-être compté un nœud en trop (fausse détection) -> arrêt.
  if (VERIFIER_BRANCHES && !vuGauche && !vuDroite && (gauchePlan || droitePlan)) {
    arretSecurite("aucune branche vue : faux noeud ?");
    return;
  }

  switch (action) {
    case ARRIVEE:
      moteurs(0, 0);
      compteRenduAEnvoyer = true;
      changerEtat(ARRIVE);
      break;

    case TOUT_DROIT:
      reprendreSuivi();
      break;

    case GAUCHE:
      lancerPivot(-1, devantPlan);
      break;

    case DROITE:
      lancerPivot(+1, devantPlan);
      break;
  }
}

void reprendreSuivi() {
  // On initialise la mémoire du terme dérivé avec la position actuelle
  // pour éviter un "coup" de correction au redémarrage
  erreurPrec = positionLigne(lireCapteurs());
  correctionCible = correctionActuelle = 0;
  coteEcart = 0;
  vitesseCible = PWM_CIBLE;
  vitesse = PWM_APPROCHE;         // on réaccélère progressivement depuis une vitesse non nulle
  compteurNoeud = 0;
  tDernierVirage = millis();
  tPerte = 0;
  positionVue = erreurPrec;      // la voiture est peut-être encore en biais sur la ligne
  // Si la ligne n'est pas visible à la reprise (entre deux capteurs, ou juste à côté),
  // on part avec une légère correction du côté où elle a été vue en dernier
  if (erreurPrec == 0 && !s[2]) {
    int cote = (derniereErreur < 0) ? -1 : (derniereErreur > 0 ? 1 : 0);
    if (cote != 0) {
      positionVue = derniereErreur;
      correctionCible = cote * CORR_LEGERE;
      coteEcart = cote;
      tDebutEcart = millis();
    }
  }
  changerEtat(SUIVI);
}

// ---------------------------------------------------------------
// Obstacle : la voiture se met en pause, puis reprend exactement là où elle en était
// ---------------------------------------------------------------
bool enPause = false;
bool freinObstacle = false;
uint8_t compteurObstacle = 0;
unsigned long tDebutPause = 0;
unsigned long tDernierObstacle = 0;

// Moyenne glissante : élimine les pics parasites du capteur IR
int lireObstacle() {
  static int tampon[TAILLE_MOYENNE];
  static uint8_t index = 0;
  static long somme = 0;
  static bool rempli = false;

  int v = analogRead(PIN_OBSTACLE);
  if (!rempli) {                         // première lecture : on remplit tout le tampon
    for (uint8_t i = 0; i < TAILLE_MOYENNE; i++) tampon[i] = v;
    somme = (long)v * TAILLE_MOYENNE;
    rempli = true;
  }
  somme += v - tampon[index];
  tampon[index] = v;
  index = (index + 1) % TAILLE_MOYENNE;
  return somme / TAILLE_MOYENNE;
}

// Renvoie true tant que la voiture doit rester à l'arrêt
bool gererObstacle(unsigned long maintenant, int nb) {
  int valeur = lireObstacle();
  bool present = enPause ? (valeur > SEUIL_OBSTACLE - HYSTERESIS)
                         : (valeur > SEUIL_OBSTACLE);

  if (!enPause) {
    compteurObstacle = present ? compteurObstacle + 1 : 0;
    if (compteurObstacle < CONFIRMATIONS_OBSTACLE) return false;   // pas d'obstacle : on roule
    enPause = true;                                                // obstacle confirmé : stop
    tDebutPause = maintenant;
    tDernierObstacle = maintenant;
    freinObstacle = (etat == SUIVI || etat == APPROCHE);           // freinage seulement si on avance
    if (freinObstacle) moteurs(-PWM_FREIN_OBSTACLE, -PWM_FREIN_OBSTACLE);
    else               moteurs(0, 0);
    journal("OBSTACLE -> arret", false);
    return true;
  }

  // Fin du freinage actif
  if (freinObstacle && maintenant - tDebutPause >= T_FREIN_OBSTACLE_MS) {
    freinObstacle = false;
    moteurs(0, 0);
  }
  if (freinObstacle) return true;

  // En pause : on attend que l'obstacle soit parti depuis T_REPRISE_MS
  if (present) tDernierObstacle = maintenant;
  if (maintenant - tDernierObstacle < T_REPRISE_MS) {
    moteurs(0, 0);
    return true;
  }

  // Reprise : on décale les chronomètres de la durée de la pause
  // pour que l'état en cours (virage, pivot...) continue normalement
  unsigned long duree = maintenant - tDebutPause;
  tEtat          += duree;
  tCoinPasse     += duree;
  tDernierVirage += duree;
  enPause = false;
  compteurObstacle = 0;
  journal("obstacle parti -> reprise", false);

  if (etat == SUIVI) {               // redémarrage en douceur, sans coup de correction
    vitesse = PWM_APPROCHE;
    erreurPrec = positionLigne(nb);
    correctionCible = correctionActuelle = 0;
    vitesseCible = PWM_CIBLE;
  }
  return false;
}

// ---------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  Wire.begin();
  for (uint8_t i = 0; i < 5; i++) pinMode(PINS[i], INPUT);

  // Fréquence PWM du driver
  Wire.beginTransmission(MOTOR_ADDR);
  Wire.write(CMD_FREQ);
  Wire.write(FREQ_PWM);
  Wire.write(0x01);
  Wire.endTransmission();
  delay(5);

  moteurs(0, 0);

#if TEST_MOTEURS
  delay(2000);
  moteurs(PWM_CIBLE, 0); delay(1000);   // seules les roues GAUCHES doivent avancer
  moteurs(0, 0);         delay(1000);
  moteurs(0, PWM_CIBLE); delay(1000);   // seules les roues DROITES doivent avancer
  moteurs(0, 0);         delay(1000);
  moteurs(PWM_CIBLE, PWM_CIBLE); delay(2000);  // tout droit : si la voiture dévie, régler COMPENSATION_*
  moteurs(0, 0);         delay(1500);
  // Correction légère à gauche, comme en suivi de ligne : la voiture doit décrire une courbe douce vers la gauche
  moteurs(PWM_CORRECTION - (int)(CORR_LEGERE * PART_INTERIEURE),
          PWM_CORRECTION + (int)(CORR_LEGERE * PART_EXTERIEURE)); delay(2000);
  moteurs(0, 0);         delay(1500);
  // Correction forte à gauche
  moteurs(PWM_CORRECTION_FORTE - (int)(CORR_FORTE * PART_INTERIEURE),
          PWM_CORRECTION_FORTE + (int)(CORR_FORTE * PART_EXTERIEURE)); delay(2000);
  moteurs(0, 0);
  while (true) {}
#endif

#if MODE_WIFI
  demarrerWifi();
  changerEtat(ATTENTE);
  Serial.println("En attente d'une mission (Wi-Fi ou moniteur serie). Exemple : MISSION 9 N 2");
#else
  delay(2000);                    // 2 s après l'interrupteur (capteur central sur la ligne)
  // Sécurité au départ : on ne démarre pas tant qu'aucun capteur ne voit la ligne
  // (voiture mal posée, ou capteurs mal réglés). On attend qu'elle soit replacée.
  if (lireCapteurs() == 0) {
    Serial.println("ATTENTION : aucun capteur ne voit la ligne. Placer le capteur central sur la ligne.");
    while (lireCapteurs() == 0) delay(50);
    delay(1000);                  // laisse le temps de lâcher la voiture
  }
  const char *erreur = demarrerMission(NOEUD_DEPART, DIRECTION_DEPART, NOEUD_ARRIVEE);
  if (erreur) {
    Serial.print("ERREUR ");
    Serial.println(erreur);
    changerEtat(ATTENTE);         // on ne démarre pas
  }
#endif
}

// =====================================================================
//  MISSION
// =====================================================================
// Prépare et lance un trajet. Renvoie NULL si la voiture part, sinon la raison du refus.
// Toutes les mémoires du trajet précédent sont remises à zéro (la voiture peut enchaîner
// plusieurs missions sans être redémarrée).
const char *demarrerMission(uint8_t depart, Direction dir, uint8_t arrivee) {
  Itineraire nouveau;
  if (!calculerItineraire(depart, dir, arrivee, nouveau)) return "ITINERAIRE_IMPOSSIBLE";
  if (lireCapteurs() == 0) return "LIGNE_NON_VUE";   // voiture mal posée : on ne part pas

  itin = nouveau;
  noeudDepart = depart;
  directionDepart = dir;
  noeudArrivee = arrivee;
  indexNoeud = 1;

  // Remise à zéro des mémoires du trajet précédent
  for (uint8_t i = 0; i < 5; i++) tNoir[i] = 0;
  tVuGauche = tVuDroite = 0;
  vuGauche = vuDroite = noeudRate = false;
  coinPasse = false;
  derniereErreur = 0;
  ignoreSignale = false;
  enPause = false;
  compteurObstacle = 0;
  raisonArret = "";
  compteRenduAEnvoyer = false;
#if BOITE_NOIRE
  indexBoite = 0;
  boitePleine = false;
  boiteAffichee = false;
  dernierMotif = dernierEtatEnregistre = 0xFF;
#endif

#if LOG_NOEUDS
  Serial.print("ITINERAIRE : ");
  for (uint8_t i = 0; i < itin.nbNoeuds; i++) {
    Serial.print(itin.noeuds[i]);
    if (i > 0) { Serial.print(" ("); Serial.print(nomAction(itin.actions[i])); Serial.print(")"); }
    if (i < itin.nbNoeuds - 1) Serial.print(" -> ");
  }
  Serial.println();
#endif

  reprendreSuivi();
  // Départ depuis le point 0 : aucun croisement sous les capteurs,
  // donc la détection des nœuds est active tout de suite
  if (depart == 0) tDernierVirage = millis() - T_INHIBITION_MS;
  return NULL;
}

// La voiture roule-t-elle ? (sinon : attente, arrivée ou arrêt de sécurité)
bool enRoute() {
  return etat != ATTENTE && etat != ARRIVE && etat != ARRET;
}

// =====================================================================
//  PROTOCOLE (une ligne de texte par message, majuscules ou minuscules)
// =====================================================================
//  PC -> voiture
//    PING                          -> PONG
//    WELCOME                       -> position connue éventuelle : POSITION 0 <noeud> <dir>
//    MISSION <seq> <dép> <dir> <arr> dir = N, E, S, O
//                                  -> OK <nœuds de l'itinéraire>   puis la voiture part
//                                  -> ERREUR <raison>              et elle ne part pas
//    ARRIVED_ACK <seq>             -> ACK
//  voiture -> PC
//    READY                         à la connexion
//    POSITION <seq> <noeud> <dir>  position courante (seq 0 hors mission)
//    ARRIVED <seq> <noeud>         destination atteinte
//    FAULT <seq> <noeud> <raison>  arrêt de sécurité
//  Raisons d'erreur : FORMAT, DIRECTION, NOEUD, ITINERAIRE_IMPOSSIBLE, LIGNE_NON_VUE, COMMANDE_INCONNUE
//  Les commandes ne sont lues que voiture arrêtée : envoyées pendant un trajet, elles sont
//  traitées à l'arrivée.

// Direction écrite en lettres -> Direction (AUCUNE_DIRECTION si inconnue)
Direction lireDirection(const String &mot) {
  if (mot == "N" || mot == "NORD")  return NORD;
  if (mot == "E" || mot == "EST")   return EST;
  if (mot == "S" || mot == "SUD")   return SUD;
  if (mot == "O" || mot == "OUEST" || mot == "W") return OUEST;
  return AUCUNE_DIRECTION;
}

// Nombre entier écrit en lettres -> valeur (-1 si ce n'est pas un nombre)
int lireNombre(const String &mot) {
  if (mot.length() == 0 || mot.length() > 3) return -1;
  for (unsigned i = 0; i < mot.length(); i++) if (!isDigit(mot[i])) return -1;
  return mot.toInt();
}

long lireSequence(const String &mot) {
  if (mot.length() == 0 || mot.length() > 10) return -1;
  long sequence = 0;
  for (unsigned i = 0; i < mot.length(); i++) {
    if (!isDigit(mot[i])) return -1;
    long chiffre = mot[i] - '0';
    if (sequence > (2147483647L - chiffre) / 10L) return -1;
    sequence = sequence * 10L + chiffre;
  }
  return sequence > 0 ? sequence : -1;
}

// Découpe la ligne en mots séparés par des espaces (au plus 'max' mots). Renvoie le nombre de mots.
uint8_t decouper(const String &ligne, String mots[], uint8_t max) {
  uint8_t n = 0;
  int i = 0;
  while (i < (int)ligne.length() && n < max) {
    while (i < (int)ligne.length() && ligne[i] == ' ') i++;
    int debut = i;
    while (i < (int)ligne.length() && ligne[i] != ' ') i++;
    if (i > debut) mots[n++] = ligne.substring(debut, i);
  }
  return n;
}

// Envoie une réponse en UNE seule écriture : sur le Wi-Fi, chaque print() est un échange
// avec le module Wi-Fi (quelques ms), on évite donc de découper les messages.
void repondre(Print &sortie, String message) {
  message += "\r\n";
  sortie.print(message);
}

// Compte rendu de l'état de la voiture (réponse à ETAT, et message de fin de trajet)
void envoyerEtat(Print &sortie, bool finDeTrajet) {
  String m = finDeTrajet ? "" : "ETAT ";
  if (etat == ARRIVE) {
    m += "ARRIVE ";
    m += String(noeudArrivee);
  } else if (etat == ARRET) {
    m += "ARRET ";
    if (indexNoeud < itin.nbNoeuds) m += String(itin.noeuds[indexNoeud]);
    else                            m += "-";
    m += " ";
    m += raisonArret;
  } else if (etat == ATTENTE) {
    m += "ATTENTE";
  } else {
    m += "EN_ROUTE";
  }
  repondre(sortie, m);
}

// Traite une commande reçue (du PC par Wi-Fi, ou du moniteur série) et répond sur 'sortie'
void traiterCommande(String ligne, Print &sortie) {
  ligne.trim();
  ligne.toUpperCase();
  if (ligne.length() == 0) return;

  String mots[5];
  uint8_t n = decouper(ligne, mots, 5);

  if (mots[0] == "WELCOME") {
    if (noeudCourant >= 0 && directionCourante != AUCUNE_DIRECTION) {
      envoyerPosition(0, (uint8_t)noeudCourant, directionCourante);
    }
    return;
  }

  if (mots[0] == "PING") { repondre(sortie, "PONG"); return; }
  if (mots[0] == "ETAT") { envoyerEtat(sortie, false); return; }
  if (mots[0] == "POSITION_ACK") return;

  if (mots[0] == "ARRIVED_ACK") {
    if (n != 2) return;
    long sequence = lireSequence(mots[1]);
    if (sequence > 0 && (uint32_t)sequence == sequenceMission && etat == ARRIVE) {
      sequenceMission = 0;
      noeudCourant = noeudArrivee;
      directionCourante = itin.directionFinale;
      repondre(sortie, "ACK");
      envoyerPosition(0, noeudArrivee, directionCourante);
    }
    return;
  }

  if (mots[0] == "MISSION") {
    if (n != 4 && n != 5) { repondre(sortie, "ERREUR FORMAT"); return; }
    uint8_t decalage = n == 5 ? 1 : 0;
    uint32_t sequence = 0;
    if (decalage) {
      long lue = lireSequence(mots[1]);
      if (lue < 1) { repondre(sortie, "ERREUR SEQUENCE"); return; }
      sequence = (uint32_t)lue;
    }
    int depart = lireNombre(mots[1 + decalage]);
    Direction dir = lireDirection(mots[2 + decalage]);
    int arrivee = lireNombre(mots[3 + decalage]);
    if (dir == AUCUNE_DIRECTION) { repondre(sortie, "ERREUR DIRECTION"); return; }
    if (depart < 0 || depart > 12 || arrivee < 1 || arrivee > 12) { repondre(sortie, "ERREUR NOEUD"); return; }

    sequenceMission = sequence;
    noeudCourant = depart;
    directionCourante = dir;
    const char *erreur = demarrerMission(depart, dir, arrivee);
    if (erreur) {
      sequenceMission = 0;
      repondre(sortie, String("ERREUR ") + erreur);
      return;
    }
    String m = "OK";
    for (uint8_t i = 0; i < itin.nbNoeuds; i++) { m += " "; m += String(itin.noeuds[i]); }
    repondre(sortie, m);
    return;
  }

  repondre(sortie, "ERREUR COMMANDE_INCONNUE");
}

// ---------------- Moniteur série ----------------
// d (puis Entrée) = afficher la boîte noire, à tout moment.
// Les autres commandes (MISSION, ETAT, PING) ne sont traitées que voiture arrêtée.
String ligneSerie = "";
void gererSerie() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') {
      if (ligneSerie.length() < 40) ligneSerie += c;
      continue;
    }
    String ligne = ligneSerie;
    ligneSerie = "";
    ligne.trim();
    if (ligne.length() == 0) continue;
#if BOITE_NOIRE
    if (ligne == "d" || ligne == "D") { afficherBoite(); continue; }
#endif
    if (enRoute()) Serial.println("OCCUPE : commande refusee pendant un trajet");
    else           traiterCommande(ligne, Serial);
  }
}

// ---------------- Wi-Fi ----------------
#if MODE_WIFI
WiFiServer serveur(PORT_TCP);
WiFiClient client;
bool clientConnecte = false;
String ligneWifi = "";

const char *codeDirection(Direction direction) {
  switch (direction) {
    case NORD:  return "N";
    case EST:   return "E";
    case SUD:   return "S";
    case OUEST: return "O";
    default:    return "?";
  }
}

void envoyerPosition(uint32_t sequence, uint8_t noeud, Direction direction) {
  if (!clientConnecte || !client.connected() || direction == AUCUNE_DIRECTION) return;
  repondre(client, String("POSITION ") + String(sequence) + " " + String(noeud) + " " + codeDirection(direction));
}

void demarrerWifi() {
  if (WiFi.status() == WL_NO_MODULE) {
    Serial.println("ERREUR : module Wi-Fi introuvable (commandes possibles par le moniteur serie)");
    return;
  }
  WiFi.config(IP_VOITURE);
  if (WiFi.beginAP(SSID_VOITURE, MOT_DE_PASSE) != WL_AP_LISTENING) {
    Serial.println("ERREUR : impossible de creer le reseau Wi-Fi (commandes possibles par le moniteur serie)");
    return;
  }
  delay(1000);
  serveur.begin();
  Serial.print("Reseau Wi-Fi ");
  Serial.print(SSID_VOITURE);
  Serial.print(" pret : ");
  Serial.print(WiFi.localIP());
  Serial.print(" port ");
  Serial.println(PORT_TCP);
}

// Appelée seulement voiture arrêtée : chaque passage bloque la carte ~11 ms
void gererWifi() {
  // Connexion TCP fermée par le PC
  if (clientConnecte && !client.connected()) {
    client.stop();
    clientConnecte = false;
    Serial.println("PC deconnecte");
  }
  // Nouvelle connexion
  if (!clientConnecte) {
    WiFiClient nouveau = serveur.accept();
    if (!nouveau) return;
    client = nouveau;
    clientConnecte = true;
    ligneWifi = "";
    Serial.println("PC connecte");
    repondre(client, "READY");
  }
  // Fin de trajet pas encore annoncée
  if (compteRenduAEnvoyer) {
    if (sequenceMission > 0) {
      if (etat == ARRIVE) {
        repondre(client, String("ARRIVED ") + String(sequenceMission) + " " + String(noeudArrivee));
      } else {
        int attendu = indexNoeud < itin.nbNoeuds ? itin.noeuds[indexNoeud] : -1;
        repondre(client, String("FAULT ") + String(sequenceMission) + " " + String(attendu) + " " + raisonArret);
      }
    } else {
      envoyerEtat(client, true);
    }
    compteRenduAEnvoyer = false;
  }
  // Lecture des commandes, ligne par ligne
  while (client.available()) {
    char c = client.read();
    if (c != '\n' && c != '\r') {
      if (ligneWifi.length() < 40) ligneWifi += c;
      continue;
    }
    String ligne = ligneWifi;
    ligneWifi = "";
#if LOG_NOEUDS
    ligne.trim();
    if (ligne.length() > 0) { Serial.print("PC : "); Serial.println(ligne); }
#endif
    traiterCommande(ligne, client);
    if (enRoute()) return;        // mission lancée : on rend la main au suivi de ligne tout de suite
  }
}
#else
void envoyerPosition(uint32_t sequence, uint8_t noeud, Direction direction) {
  (void)sequence;
  (void)noeud;
  (void)direction;
}
#endif

void loop() {
  static unsigned long tPrec = 0;
  static unsigned long tPerf = 0, perfBoucles = 0, perfEcartMax = 0;
  unsigned long maintenant = millis();
  if (maintenant - tPrec < PERIODE_MS) return;
  unsigned long ecart = maintenant - tPrec;   // temps réel entre deux tours de boucle
  tPrec = maintenant;

#if LOG_DETAILS
  // Mesure de performance : toutes les 2 s, nombre de tours de boucle et pire écart.
  // Normal : ~500 tours en 2 s, écart max 4 à 6 ms. Un écart de 100 ms = la carte est bloquée.
  perfBoucles++;
  if (ecart > perfEcartMax && perfBoucles > 1) perfEcartMax = ecart;
  if (maintenant - tPerf >= 2000) {
    Serial.print("PERF 2s : ");
    Serial.print(perfBoucles);
    Serial.print(" tours, ecart max ");
    Serial.print(perfEcartMax);
    Serial.print(" ms, i2c max ");
    Serial.print(dureeI2CMax);
    Serial.print(" us, trim ");
    Serial.println((int)trimMoteurs);
    tPerf = millis();
    perfBoucles = 0;
    perfEcartMax = 0;
    dureeI2CMax = 0;
    tPrec = millis();             // le message lui-même ne doit pas fausser la mesure suivante
    return;
  }
#endif

  int nb = lireCapteurs();

  // Dernier côté où la ligne a été vue, quel que soit l'état (suivi, rotation, recherche...).
  // Sert à choisir le sens de la recherche et la correction de départ quand la ligne disparaît.
  // (Avant, il n'était mis à jour qu'en ligne droite : après un virage, il datait d'avant le nœud
  //  et la recherche pouvait tourner du mauvais côté -> demi-tour, essai du 30/11.)
  if (nb > 0 && nb < NB_CAPTEURS_INTERSECTION) {
    float p = positionLigne(nb);
    if (p != 0) derniereErreur = p;
  }
  unsigned long dt = maintenant - tEtat;

#if BOITE_NOIRE
  if (etat != ATTENTE) enregistrer(maintenant, (uint8_t)etat, indexNoeud);
#endif
  gererSerie();                   // commandes tapées dans le moniteur série (d = boîte noire)

#if DEBUG_CAPTEURS
  for (uint8_t i = 0; i < 5; i++) Serial.print(s[i] ? '#' : '.');
  Serial.print("   obstacle = ");
  Serial.print(analogRead(PIN_OBSTACLE));
  Serial.print("   filtree = ");
  Serial.println(lireObstacle());
  moteurs(0, 0);
  delay(100);
  return;
#endif

  // Voiture arrêtée (attente, arrivée, arrêt de sécurité) : on écoute le PC.
  // Jamais pendant un trajet : un passage Wi-Fi bloque la carte ~11 ms.
#if MODE_WIFI
  static unsigned long tWifi = 0;
  if (!enRoute() && maintenant - tWifi >= PERIODE_WIFI_MS) {
    tWifi = maintenant;
    gererWifi();
    if (enRoute()) { tPrec = millis(); return; }   // mission lancée : le suivi commence au tour suivant
  }
#endif

  // Obstacle devant : on reste à l'arrêt sans toucher au reste du programme
  if (enRoute() && gererObstacle(maintenant, nb)) return;

  switch (etat) {

    // ---------------- SUIVI DE LIGNE ----------------
    case SUIVI: {
      // Intersection (coin, T ou croix) : au moins 3 capteurs noirs en même temps.
      // Le côté des branches est donné par le capteur extérieur : G2 noir = branche à gauche,
      // D2 noir = branche à droite (les deux pour un T traversant ou une croix).
      // (comptés sur les 100 dernières ms pour tolérer une arrivée de travers)
      bool intersection  = (capteursRecents(maintenant) >= NB_CAPTEURS_INTERSECTION);
      bool brancheGauche = intersection && noirRecent(0, maintenant);
      bool brancheDroite = intersection && noirRecent(4, maintenant);

      // Juste après un virage, on ignore les intersections : la voiture n'est peut-être
      // pas encore réalignée et elle compterait le nœud qu'elle vient de quitter.
      bool horsInhibition = (maintenant - tDernierVirage >= T_INHIBITION_MS);
      bool detectionPermise = horsInhibition;

      compteurNoeud = (intersection && detectionPermise) ? compteurNoeud + 1 : 0;
      if (compteurNoeud >= CONFIRMATIONS_NOEUD) {
        demarrerNoeud(brancheGauche, brancheDroite, false);   // les moteurs freinent déjà
        journal("INTERSECTION DETECTEE", true);
        break;
      }

      // Intersection vue mais refusée : on dit pourquoi (une seule fois par passage)
      if (intersection && !detectionPermise) {
        if (!ignoreSignale) {
          journal("intersection ignoree : juste apres un virage", true);
          ignoreSignale = true;
        }
      } else if (!intersection) {
        ignoreSignale = false;
      }

      // Mémoire des branches vues (pour rattraper un nœud raté).
      // On ne retient qu'une VRAIE branche (au moins 3 capteurs noirs, ligne perpendiculaire),
      // pas un capteur extérieur seul qui voit la ligne quand la voiture dérive.
      if (brancheGauche) tVuGauche = maintenant;
      if (brancheDroite) tVuDroite = maintenant;

      float erreur;
      if (nb > 0) {
        tPerte = 0;
        erreur = positionLigne(nb);
        positionVue = erreur;
        if (erreur != 0) derniereErreur = erreur;
      } else {
        // Aucun capteur ne voit la ligne. Le plus souvent, elle est juste ENTRE deux capteurs :
        // on continue avec la dernière position connue, un peu décalée vers l'extérieur.
        if (tPerte == 0) tPerte = maintenant;

        bool gaucheRecente = (maintenant - tVuGauche <= T_MEMOIRE_BRANCHE_MS);
        bool droiteRecente = (maintenant - tVuDroite <= T_MEMOIRE_BRANCHE_MS);
        unsigned long tolerance = (gaucheRecente || droiteRecente) ? T_PERTE_TOLEREE_MS
                                                                   : T_PERTE_TOLEREE_LONGUE_MS;
        if (maintenant - tPerte >= tolerance) {
          // Vraie perte de ligne
          tPerte = 0;
          if (horsInhibition && (gaucheRecente || droiteRecente)) {
            // Sur ce circuit, une ligne qui s'arrête juste après une branche = un coin ou un T
            // non détecté : on applique l'action prévue pour ce nœud au lieu de chercher au hasard
            demarrerNoeud(gaucheRecente, droiteRecente, true);
            journal(gaucheRecente ? "NOEUD RATE (branche gauche), rattrape" : "NOEUD RATE (branche droite), rattrape", false);
          } else {
            changerEtat(RECHERCHE);
            journal("ligne perdue -> recherche", false);
          }
          break;
        }

        if (positionVue > 0.1)       erreur = positionVue + 0.5;
        else if (positionVue < -0.1) erreur = positionVue - 0.5;
        else                         erreur = 0;
      }

      erreurPrec = erreur;   // sert à vérifier que la voiture est centrée en arrivant sur un nœud

      // ----- Table de vérité (voir en haut du fichier) -----
      int cote = 2;                 // 2 = motif sans décision : on garde la correction en cours
      int base = 0, maxi = 0, vit = vitesseCible;
      if (s[2])                 { cote = 0; }                         // X X 1 X X : centré
      else if (s[1] && !s[3])   { cote = -1; base = CORR_LEGERE; maxi = CORR_LEGERE_MAX; vit = PWM_CORRECTION; }       // 0 1 0 0 0
      else if (s[3] && !s[1])   { cote = +1; base = CORR_LEGERE; maxi = CORR_LEGERE_MAX; vit = PWM_CORRECTION; }       // 0 0 0 1 0
      else if (s[0] && !s[4])   { cote = -1; base = CORR_FORTE;  maxi = CORR_FORTE_MAX;  vit = PWM_CORRECTION_FORTE; } // 1 X 0 0 0
      else if (s[4] && !s[0])   { cote = +1; base = CORR_FORTE;  maxi = CORR_FORTE_MAX;  vit = PWM_CORRECTION_FORTE; } // 0 0 0 X 1

      if (cote == 0) {
        correctionCible = 0;
        vitesseCible = PWM_CIBLE;
        coteEcart = 0;
      } else if (cote != 2) {
        // Apprentissage du déséquilibre des moteurs (voir APPRENTISSAGE_TRIM)
        trimMoteurs += cote * APPRENTISSAGE_TRIM * PERIODE_MS / 1000.0;
        trimMoteurs = constrain(trimMoteurs, -TRIM_MAX, TRIM_MAX);
        // Plus la voiture reste décalée du même côté, plus la correction grandit (doucement)
        if (cote != coteEcart) { coteEcart = cote; tDebutEcart = maintenant; }
        float bonus = CROISSANCE_CORRECTION * (maintenant - tDebutEcart) / 1000.0;
        correctionCible = cote * min((float)maxi, base + bonus);
        vitesseCible = vit;
      }
      // sinon (0 0 0 0 0 ou motif bizarre) : on garde la correction et la vitesse en cours

      // ----- Correction progressive (pas de coup de volant) -----
      float ecart = correctionCible - correctionActuelle;
      bool versZero = (abs(correctionCible) < abs(correctionActuelle));
      float pas = versZero ? RAMPE_RETOUR : RAMPE_CORRECTION;
      correctionActuelle += constrain(ecart, -pas, pas);

      // ----- Vitesse : ralentit tout de suite, réaccélère progressivement -----
      if (vitesse < vitesseCible) vitesse = min(vitesse + RAMPE_PAR_CYCLE, vitesseCible);
      else                        vitesse = vitesseCible;

      // correction < 0 : ligne à gauche -> roue gauche plus lente que la droite
      float c = correctionActuelle + trimMoteurs;   // < 0 : tourner à gauche, > 0 : à droite
      int g, d;
      if (c < 0) {            // à gauche : roue gauche (intérieure) un peu plus lente, droite nettement plus rapide
        g = vitesse + (int)(c * PART_INTERIEURE);
        d = vitesse - (int)(c * PART_EXTERIEURE);
      } else {                // à droite : l'inverse
        g = vitesse + (int)(c * PART_EXTERIEURE);
        d = vitesse - (int)(c * PART_INTERIEURE);
      }
      moteursSuivi(g, d);
      break;
    }

    // ---------------- FREINAGE AVANT LE NŒUD ----------------
    case FREIN:
      if (encoreSurCroisement(nb, maintenant)) tDernierMotifIntersection = maintenant;
      if (s[0] && capteursRecents(maintenant) >= NB_CAPTEURS_INTERSECTION) vuGauche = true;
      if (s[4] && capteursRecents(maintenant) >= NB_CAPTEURS_INTERSECTION) vuDroite = true;
      if (dt >= tFrein) {
        // Nœud rattrapé : les capteurs ont déjà dépassé les branches
        coinPasse = noeudRate;
        tCoinPasse = maintenant;
        moteurs(PWM_APPROCHE + (int)trimMoteurs, PWM_APPROCHE - (int)trimMoteurs);
        changerEtat(APPROCHE);
      }
      break;

    // ---------------- APPROCHE DU NŒUD ----------------
    case APPROCHE: {
      // On note toutes les branches vues pendant le passage
      if (s[0] && capteursRecents(maintenant) >= NB_CAPTEURS_INTERSECTION) vuGauche = true;
      if (s[4] && capteursRecents(maintenant) >= NB_CAPTEURS_INTERSECTION) vuDroite = true;

      // Croisement dépassé = plus aucun motif d'intersection (>= 3 capteurs noirs) depuis 40 ms.
      // (Avant, un seul instant sans capteur extérieur noir suffisait : un motif 01110 au milieu
      //  du croisement faisait croire qu'il était dépassé et la voiture tournait trop tôt.)
      if (encoreSurCroisement(nb, maintenant)) tDernierMotifIntersection = maintenant;
      if (!coinPasse && maintenant - tDernierMotifIntersection >= T_FIN_INTERSECTION_MS) {
        coinPasse = true;
        tCoinPasse = tDernierMotifIntersection;   // le dépassement se compte depuis la fin du croisement
      }

      unsigned long depassement = noeudRate ? T_DEPASSEMENT_RATE_MS : T_DEPASSEMENT_MS;
      bool fini = coinPasse && (maintenant - tCoinPasse >= depassement);
      if (fini || dt >= T_APPROCHE_MAX_MS) {
        // L'axe des roues est sur le nœud : on applique l'itinéraire
        // Ligne devant : un capteur (n'importe lequel, la voiture peut être décalée) a vu du noir
        // à n'importe quel moment DEPUIS LA SORTIE DU CROISEMENT (fin de la ligne perpendiculaire,
        // + une petite marge pour son bord arrière). Ce noir ne peut être que la ligne qui continue.
        // (Avant : seulement les 100 dernières ms. Le 30/11, la ligne vue 130 ms avant la décision
        //  puis cachée entre deux capteurs a fait arrêter la voiture au nœud 8.)
        bool ligneDevant = false;
        unsigned long finCroisement = tDernierMotifIntersection + T_MARGE_BORD_MS;
        for (uint8_t i = 0; i < 5; i++) {
          if (tNoir[i] > finCroisement) ligneDevant = true;
          if (noirDepuis(i, maintenant, T_LIGNE_DEVANT_MS)) ligneDevant = true;
        }
        decisionAuNoeud(ligneDevant);
      } else {
        moteurs(PWM_APPROCHE + (int)trimMoteurs, PWM_APPROCHE - (int)trimMoteurs);
      }
      break;
    }

    // ---------------- PIVOT SUR PLACE ----------------
    case PIVOT:
      // Embranchement ou croisement : on commence sur la ligne qui continue tout droit.
      // On tourne d'abord jusqu'à l'avoir VRAIMENT quittée. Attention : la ligne peut passer
      // un court instant entre deux capteurs, ce qui ne veut pas dire qu'on l'a quittée.
      // On considère la ligne quittée si :
      //  - elle est passée sous le capteur extérieur opposé au virage (en tournant à gauche,
      //    la ligne de départ sort par la droite), puis a disparu des capteurs centraux,
      //  - ou elle a disparu des capteurs centraux depuis au moins T_LIGNE_QUITTEE_MS.
      if (!ligneQuittee) {
        bool centre = s[1] || s[2] || s[3];
        if (centre) tCentreVu = maintenant;
        if (s[2 - 2 * sensVirage]) sortieVue = true;   // gauche (-1) -> D2 ; droite (+1) -> G2
        // Si une ligne continue tout droit, il faut la voir sortir par le capteur extérieur opposé
        // (ou 300 ms de rotation, ~60°). Le simple délai de 100 ms ne suffit pas : si la voiture
        // est décalée, cette ligne n'est pas sous les capteurs centraux au départ du pivot.
        unsigned long delaiQuittee = pivotLigneDevant ? T_QUITTEE_DEVANT_MS : T_LIGNE_QUITTEE_MS;
        if (!centre && (sortieVue || maintenant - tCentreVu >= delaiQuittee)) {
          ligneQuittee = true;
          journal("pivot : ligne de depart quittee", true);
        }
      }

      // On s'arrête quand la nouvelle ligne atteint le capteur CENTRAL (ou vient de le dépasser,
      // si elle est passée entre deux lectures). S'arrêter dès le capteur voisin laissait la voiture
      // repartir de travers (essai du 30/11 : la ligne s'échappait ensuite sans cesse par G2).
      if (ligneQuittee && (s[2] || s[2 - sensVirage])) {
        moteurs(-sensVirage * PWM_PIVOT, sensVirage * PWM_PIVOT);   // contre-rotation
        contreApresRecherche = false;
        changerEtat(CONTRE);
        journal("pivot termine, ligne trouvee", true);
      } else if (dt >= T_PIVOT_MAX_MS) {
        changerEtat(RECHERCHE);
        journal("pivot trop long -> recherche", true);
      } else {
        int p = (dt < T_IMPULSION_MS) ? PWM_IMPULSION : PWM_PIVOT;
        moteurs(sensVirage * p, -sensVirage * p);
      }
      break;

    // ---------------- ARRÊT DE LA ROTATION ----------------
    case CONTRE:
      if (dt >= T_CONTRE_MS) {
        reprendreSuivi();
        if (contreApresRecherche) {
          // Après une simple recherche de ligne (pas un virage à un nœud), on ne bloque PAS
          // la détection des intersections : sinon, si la voiture repasse souvent en recherche,
          // elle ne détecte presque plus aucun nœud. On efface seulement la mémoire des capteurs,
          // pour que le balayage de la rotation ne soit pas pris pour une intersection.
          tDernierVirage = millis() - T_INHIBITION_MS;
          for (uint8_t i = 0; i < 5; i++) tNoir[i] = 0;
          contreApresRecherche = false;
        }
      }
      break;

    // ---------------- LIGNE PERDUE ----------------
    case RECHERCHE: {
      int sens = sensRecherche;
      // En tournant, la ligne traverse les capteurs dans un seul sens : en tournant à gauche,
      // elle ENTRE par la gauche (G2, G1), passe au centre, puis SORT par la droite (D1, D2).
      uint8_t entreeExt  = (sens < 0) ? 0 : 4;
      uint8_t entreeVois = (sens < 0) ? 1 : 3;
      uint8_t sortieVois = (sens < 0) ? 3 : 1;
      uint8_t sortieExt  = (sens < 0) ? 4 : 0;
      if (s[entreeExt] || s[entreeVois]) entreeVue = true;

      // Ligne qui apparaît du côté de SORTIE sans être passée par l'entrée : elle était de ce
      // côté-là et s'éloigne -> on tourne dans le mauvais sens. On inverse (une seule fois).
      // (30/11, 15 h 45 : la recherche a continué dans le mauvais sens -> demi-tour entre 12 et 1.)
      if (!entreeVue && !rechercheInversee && !s[2] && (s[sortieVois] || s[sortieExt])) {
        sensRecherche = -sens;
        rechercheInversee = true;
        entreeVue = true;            // la ligne est maintenant du côté d'entrée du nouveau sens
        tInversion = maintenant;
        journal("recherche : mauvais sens, on inverse", true);
        break;
      }

      // On ne s'arrête que quand la ligne atteint le capteur central (ou vient de le dépasser
      // entre deux lectures, après être entrée du bon côté).
      if (s[2] || (entreeVue && s[sortieVois])) {
        // Ligne retrouvée : on freine la rotation (contre-rotation) avant de repartir,
        // sinon la voiture continue de tourner sur son élan et reperd la ligne aussitôt
        sensVirage = sens;
        moteurs(-sens * PWM_RECHERCHE, sens * PWM_RECHERCHE);
        contreApresRecherche = true;
        changerEtat(CONTRE);
        journal("ligne retrouvee", true);
        break;
      }
      if (dt >= T_RECHERCHE_MAX_MS) { arretSecurite("ligne introuvable"); break; }
      bool impulsion = (dt < T_IMPULSION_MS) || (rechercheInversee && maintenant - tInversion < T_IMPULSION_MS);
      int p = impulsion ? PWM_IMPULSION : PWM_RECHERCHE;
      moteurs(sens * p, -sens * p);
      break;
    }

    // ---------------- EN ATTENTE D'UNE MISSION ----------------
    case ATTENTE:
      moteurs(0, 0);
      break;

    // ---------------- ARRÊT DE SÉCURITÉ ----------------
    case ARRET:
      moteurs(0, 0);                        // replacer la voiture puis envoyer une nouvelle mission
#if BOITE_NOIRE
      if (!boiteAffichee) { boiteAffichee = true; afficherBoite(); }
#endif
      break;

    // ---------------- DESTINATION ATTEINTE ----------------
    case ARRIVE:
      moteurs(0, 0);
#if BOITE_NOIRE
      if (!boiteAffichee) { boiteAffichee = true; afficherBoite(); }
#endif
      break;
  }
}
