// Zone autorisée de la monture (protection contre les collisions du tube), sans INDI.
//
// Les positions sont en coordonnées mécaniques du driver, en degrés :
//   ha : angle horaire mécanique, ramené dans -270..90 (wrapMech). Contrepoids en bas à -90 ; méridien
//        à 0 (pilier Ouest) et à -180 (pilier Est) ; la coupure, à +90 = -270, est le contrepoids tout
//        en haut, jamais autorisé : le contour peut ainsi dépasser le méridien des deux côtés sans la
//        traverser ;
//   de : déclinaison mécanique, -90..270 (> 90 : pilier Est).
// Un degré sur chaque axe est un degré de rotation de cet axe : la distance euclidienne dans le plan
// (ha, de) mesure donc un écart mécanique, ce qui compte pour une collision.
//
// La zone autorisée est l'intérieur d'un contour (polygone relevé point par point), intersecté avec
// une altitude minimale (calculée à partir de ha, de et de la latitude).

#pragma once

#include <string>
#include <vector>

namespace lim
{

struct Point
{
    double ha = 0; // deg
    double de = 0; // deg
};

using Contour = std::vector<Point>;

double wrap180(double deg);
// Angle horaire mécanique ramené dans -270..90 (coupure au contrepoids tout en haut)
double wrapMech(double deg);
// Déplacement (deg, signé) de l'axe DE mécanique de from à to. Les retournements passent par le pôle
// visible pour ne jamais pointer le sol : le pôle Nord (DE mécanique 90) si north, sinon le pôle Sud.
double deTravel(double from, double to, bool north);

// Texte de la propriété LIMITS_POINTS : « HA_h DE_deg » séparés par « ; » (HA en heures, -18..6, comme
// dans Ekos à 24 h près). Accepte aussi les virgules et les retours à la ligne comme séparateurs de points.
bool parse(const std::string &text, Contour &contour, std::string &err);
std::string format(const Contour &contour);

bool selfIntersecting(const Contour &contour);
bool inside(const Contour &contour, Point p);
double distanceToEdges(const Contour &contour, Point p);

// Distance au bord du contour : positive à l'intérieur, négative à l'extérieur
double contourClearance(const Contour &contour, Point p);

// Altitude (deg) du point visé par la position mécanique p, à la latitude lat_deg
double altitude(double lat_deg, Point p);

struct Limits
{
    Contour contour;
    bool use_contour = false;  // au moins 3 points
    double lat_deg = 0;
    double min_alt_deg = -15;
};

// Distance (deg) à la limite la plus proche : positive dans la zone autorisée, négative hors de la zone.
// Pour l'altitude, la distance est l'écart d'altitude (même ordre de grandeur qu'un écart mécanique).
double clearance(const Limits &limits, Point p);

// Trajet d'un GOTO de from à to, échantillonné tous les step degrés : les deux axes partent à la même
// vitesse (diagonale), puis l'axe qui a le plus de chemin finit seul. HA par le plus court chemin, DE par deTravel,
// comme processGoto (points ramenés par wrapMech). Le premier point est from, le dernier to.
std::vector<Point> gotoPath(Point from, Point to, double step, bool north = true);

// Vérifie un trajet : il doit finir à au moins margin de la limite. Il peut partir de plus près (monture
// arrêtée sur la marge) à condition de s'en éloigner d'abord, sans jamais s'en rapprocher ensuite
// tant qu'il n'a pas atteint la marge. index : premier point refusé.
bool pathAllowed(const Limits &limits, const std::vector<Point> &path, double margin, size_t *index = nullptr);

}
