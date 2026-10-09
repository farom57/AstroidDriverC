/*******************************************************************************
 Calcul de la position d'un satellite artificiel pour le suivi par la monture.

 Indépendant d'INDI (testable seul avec tools/sat_check) : lecture des éléments orbitaux (TLE ou
 OMM CCSDS en KVN, XML ou JSON), propagation SGP4/SDP4 (third_party/sgp4), conversion en angle
 horaire / déclinaison topocentriques, recherche des passages.
*******************************************************************************/

#pragma once

#include <string>
#include <vector>

#include "SGP4.h"

namespace sat
{

// Dates en jour julien UTC (UT1 confondu avec UTC : écart < 1 s, soit < 15" en angle horaire)
double jdFromUnix(double unix_s);
double jdNow();
// « 2026-10-09T21:15:00 », avec ou sans fraction de seconde et « Z »
bool parseIsoUtc(const std::string &s, double &jd);
std::string formatIsoUtc(double jd);

struct Site
{
    double lat_deg = 0;
    double lon_deg = 0;   // positive à l'est
    double elev_m = 0;
    bool refraction = false; // position apparente (réfraction moyenne) au lieu de géométrique
};

struct Look
{
    double ha_deg = 0;    // angle horaire topocentrique, -180..180, positif à l'ouest
    double de_deg = 0;    // déclinaison topocentrique
    double alt_deg = 0;   // hauteur (avec la réfraction si Site::refraction)
    double az_deg = 0;    // azimut, depuis le nord vers l'est
    double range_km = 0;  // distance observateur - satellite
};

struct Pass
{
    double rise_jd = 0, set_jd = 0;      // hauteur > 0 entre les deux
    bool rise_found = false;             // false : déjà levé au début de la recherche (1 jour en arrière)
    bool set_found = false;              // false : encore levé 1 jour après jd_from (objet toujours visible)
    std::vector<double> meridian_jd;     // passages au méridien supérieur (HA = 0, dans un sens ou l'autre)
    double max_alt_deg = -90, max_alt_jd = 0;
};

class Orbit
{
    public:
        // Lit un TLE (2 lignes, ou 3 avec le nom) ou un OMM (KVN, XML ou JSON CelesTrak ; le premier
        // objet si le texte en contient plusieurs). Renvoie false et un message si le texte est invalide.
        bool parse(const std::string &text, std::string &err);

        bool valid() const
        {
            return ok;
        }
        const std::string &name() const
        {
            return m_name;
        }
        const std::string &format() const
        {
            return m_format;
        }
        double epochJd() const
        {
            return rec.jdsatepoch + rec.jdsatepochF;
        }

        // Position (km) et vitesse (km/s) TEME, tsince minutes après l'époque des éléments
        bool teme(double tsince_min, double r[3], double v[3]) const;

        // Position vue du site à la date jd. clock_s avance (> 0) la position le long de l'orbite,
        // plane_km la déplace perpendiculairement au plan de l'orbite (vers r × v).
        // Renvoie false si la propagation échoue (orbite dégénérée, satellite retombé...).
        bool look(double jd, const Site &site, Look &out, double clock_s = 0, double plane_km = 0) const;

        // Premier passage (hauteur > 0) qui finit après jd_from et commence avant jd_to.
        // Renvoie false s'il n'y en a pas ou si la propagation échoue.
        bool findPass(double jd_from, double jd_to, const Site &site, Pass &out,
                      double clock_s = 0, double plane_km = 0) const;

    private:
        bool parseTle(const std::string &text, std::string &err);
        bool parseOmm(const std::string &text, int fmt, std::string &err);

        mutable elsetrec rec {}; // sgp4() met à jour des champs de travail
        bool ok = false;
        std::string m_name, m_format;
};

// Angle ramené dans [-180, 180[
double wrap180(double deg);

}
