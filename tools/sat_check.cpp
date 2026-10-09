// Outil de vérification du module satellite (satellite.cpp), sans INDI.
//
//   sat_check verify <SGP4-VER.TLE> <tcppver.out>
//       propage les TLE de vérification de Vallado et compare au résultat de référence
//   sat_check same <orbite1> <orbite2> [...]
//       écart maximal de position entre plusieurs fichiers décrivant le même objet (TLE / OMM)
//   sat_check look <orbite> <lat> <lon> <alt_m> [<date ISO UTC>]
//       angle horaire, déclinaison, hauteur, azimut et distance vus du site (maintenant par défaut)
//   -r (après la commande look ou pass) : position apparente, avec la réfraction, comme le driver
//   sat_check pass <orbite> <lat> <lon> <alt_m> [<début ISO> [<fin ISO>]]
//       premier passage dans la fenêtre (24 h à partir de maintenant par défaut)
//   sat_check site-for-pass <orbite> <secondes> <écart_lat_deg>
//       lieu (lat lon) où le satellite passe au méridien environ <secondes> après maintenant,
//       à <écart_lat_deg> de sa trace au sol vers le pôle (3° : culmen vers 50° pour une orbite
//       basse). Le satellite passe alors du côté de l'équateur, loin du pôle céleste, où l'axe AH
//       d'une monture équatoriale devrait tourner trop vite.
//
// Les dates JSON des sorties sont en ISO UTC, les angles en degrés.

#include "satellite.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

static bool readFile(const char *path, std::string &out)
{
    std::ifstream in(path);
    if (!in)
        return false;
    std::stringstream ss;
    ss << in.rdbuf();
    out = ss.str();
    return true;
}

static bool loadOrbit(const char *path, sat::Orbit &orbit)
{
    std::string text, err;
    if (!readFile(path, text))
    {
        fprintf(stderr, "%s: lecture impossible\n", path);
        return false;
    }
    if (!orbit.parse(text, err))
    {
        fprintf(stderr, "%s: %s\n", path, err.c_str());
        return false;
    }
    return true;
}

static int verify(const char *tle_path, const char *ref_path)
{
    // TLE de vérification : les lignes 2 portent en plus début, fin et pas (ignorés ici)
    std::ifstream tle(tle_path);
    std::map<std::string, std::pair<std::string, std::string>> tles;
    std::string line, l1;
    while (std::getline(tle, line))
    {
        if (!line.empty() && line.back() == '\r')
            line.pop_back();
        if (line.compare(0, 2, "1 ") == 0)
            l1 = line.substr(0, 69);
        else if (line.compare(0, 2, "2 ") == 0 && !l1.empty())
        {
            tles[line.substr(2, 5)] = {l1, line.substr(0, 69)};
            l1.clear();
        }
    }

    std::ifstream ref(ref_path);
    sat::Orbit orbit;
    bool have = false;
    int nsat = 0, npts = 0, nskip = 0;
    double max_err = 0;
    std::string max_where;
    while (std::getline(ref, line))
    {
        char id[16];
        double t, r[3], v[3];
        if (sscanf(line.c_str(), "%15s xx", id) == 1 && line.find("xx") != std::string::npos)
        {
            char key[8];
            snprintf(key, sizeof(key), "%5s", id);
            for (char *p = key; *p == ' '; p++)
                *p = '0';
            have = false;
            auto it = tles.find(key);
            std::string err;
            if (it == tles.end())
            {
                fprintf(stderr, "%s : TLE introuvable\n", key);
                continue;
            }
            // certains TLE de vérification ont une somme de contrôle fausse : on la corrige
            std::string a = it->second.first, b = it->second.second;
            for (std::string *s : {&a, &b})
            {
                int sum = 0;
                for (int i = 0; i < 68; i++)
                    sum += isdigit((unsigned char)(*s)[i]) ? (*s)[i] - '0' : ((*s)[i] == '-');
                (*s)[68] = '0' + sum % 10;
            }
            if (!orbit.parse(a + "\n" + b, err))
            {
                nskip++;   // cas d'erreur volontaires du jeu de vérification
                continue;
            }
            have = true;
            nsat++;
            continue;
        }
        if (!have || sscanf(line.c_str(), "%lf %lf %lf %lf %lf %lf %lf", &t, &r[0], &r[1], &r[2], &v[0], &v[1], &v[2]) != 7)
            continue;
        double rr[3], vv[3];
        if (!orbit.teme(t, rr, vv))
            continue;
        npts++;
        for (int i = 0; i < 3; i++)
        {
            double e = std::fabs(rr[i] - r[i]);
            if (e > max_err)
            {
                max_err = e;
                max_where = std::to_string(t) + " min";
            }
        }
    }
    printf("verify: %d satellites, %d points, %d ignorés, écart max %.3g km (%s)\n", nsat, npts, nskip, max_err,
           max_where.c_str());
    return (nsat > 20 && npts > 400 && max_err < 1e-6) ? 0 : 1;
}

static int same(int n, char **paths)
{
    std::vector<sat::Orbit> orbits(n);
    for (int i = 0; i < n; i++)
    {
        if (!loadOrbit(paths[i], orbits[i]))
            return 2;
        printf("%s : %s « %s »\n", paths[i], orbits[i].format().c_str(), orbits[i].name().c_str());
    }
    double max_err = 0;
    double ep = orbits[0].epochJd();
    for (double jd = ep - 1; jd <= ep + 1; jd += 1. / 144)
    {
        double r0[3], v[3], r[3];
        orbits[0].teme((jd - ep) * 1440., r0, v);
        for (int i = 1; i < n; i++)
        {
            orbits[i].teme((jd - orbits[i].epochJd()) * 1440., r, v);
            double d = std::sqrt((r[0] - r0[0]) * (r[0] - r0[0]) + (r[1] - r0[1]) * (r[1] - r0[1]) + (r[2] - r0[2]) * (r[2] - r0[2]));
            max_err = std::max(max_err, d);
        }
    }
    printf("same: écart max %.3f m sur ±1 jour\n", max_err * 1000.);
    return max_err < 1e-3 ? 0 : 1;
}

static bool readSite(char **argv, sat::Site &site)
{
    site.lat_deg = atof(argv[0]);
    site.lon_deg = atof(argv[1]);
    site.elev_m = atof(argv[2]);
    return true;
}

static bool readDate(int argc, char **argv, int i, double def, double &jd)
{
    if (argc <= i)
    {
        jd = def;
        return true;
    }
    if (!sat::parseIsoUtc(argv[i], jd))
    {
        fprintf(stderr, "date invalide : %s\n", argv[i]);
        return false;
    }
    return true;
}

int main(int argc, char **argv)
{
    std::string cmd = argc > 1 ? argv[1] : "";
    bool refraction = false;
    if (argc > 2 && strcmp(argv[2], "-r") == 0)
    {
        refraction = true;
        for (int i = 2; i < argc - 1; i++)
            argv[i] = argv[i + 1];
        argc--;
    }

    if (cmd == "verify" && argc == 4)
        return verify(argv[2], argv[3]);

    if (cmd == "same" && argc >= 4)
        return same(argc - 2, argv + 2);

    if ((cmd == "look" || cmd == "pass") && argc >= 6)
    {
        sat::Orbit orbit;
        sat::Site site;
        if (!loadOrbit(argv[2], orbit) || !readSite(argv + 3, site))
            return 2;
        site.refraction = refraction;
        double now = sat::jdNow(), jd, jd2;
        if (!readDate(argc, argv, 6, now, jd))
            return 2;
        if (cmd == "look")
        {
            sat::Look l;
            if (!orbit.look(jd, site, l))
                return 1;
            // RA (h) : temps sidéral moyen local - HA, à moins d'une seconde de l'ascension droite vraie
            double ra = std::fmod((SGP4Funcs::gstime_SGP4(jd) * 180. / M_PI + site.lon_deg - l.ha_deg) / 15. + 48., 24.);
            printf("ha=%.6f de=%.6f alt=%.6f az=%.6f range=%.3f ra=%.6f\n", l.ha_deg, l.de_deg, l.alt_deg, l.az_deg,
                   l.range_km, ra);
            return 0;
        }
        if (!readDate(argc, argv, 7, jd + 1, jd2))
            return 2;
        sat::Pass p;
        if (!orbit.findPass(jd, jd2, site, p))
        {
            printf("aucun passage\n");
            return 1;
        }
        printf("rise=%s%s set=%s%s max_alt=%.1f at %s\n", sat::formatIsoUtc(p.rise_jd).c_str(), p.rise_found ? "" : "(déjà levé)",
               sat::formatIsoUtc(p.set_jd).c_str(), p.set_found ? "" : "(toujours levé)", p.max_alt_deg,
               sat::formatIsoUtc(p.max_alt_jd).c_str());
        printf("rise_s=%.1f set_s=%.1f", (p.rise_jd - now) * 86400., (p.set_jd - now) * 86400.);
        for (double m : p.meridian_jd)
            printf(" meridian_s=%.1f", (m - now) * 86400.);
        printf("\n");
        return 0;
    }

    if (cmd == "site-for-pass" && argc == 5)
    {
        sat::Orbit orbit;
        if (!loadOrbit(argv[2], orbit))
            return 2;
        double jd = sat::jdNow() + atof(argv[3]) / 86400.;
        double r[3], v[3];
        if (!orbit.teme((jd - orbit.epochJd()) * 1440., r, v))
            return 1;
        // Trace au sol (sphérique, suffisant ici) : on se place sur la même longitude, décalé en
        // latitude ; le satellite est alors près du méridien du lieu à cet instant
        double gmst = SGP4Funcs::gstime_SGP4(jd);
        double lon = std::atan2(r[1], r[0]) - gmst;
        double lat = std::asin(r[2] / std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]));
        double lat_deg = lat * 180. / M_PI;
        lat_deg += (lat_deg >= 0 ? 1 : -1) * atof(argv[4]);
        double lon_deg = std::remainder(lon * 180. / M_PI, 360.);
        if (lon_deg < 0)
            lon_deg += 360.;   // convention INDI : 0..360 vers l'est
        printf("%.4f %.4f\n", lat_deg, lon_deg);
        return 0;
    }

    fprintf(stderr, "usage : voir l'en-tête de tools/sat_check.cpp\n");
    return 2;
}
