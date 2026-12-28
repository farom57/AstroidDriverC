// Tests du module de la zone autorisée (mount_limits.cpp), sans INDI : limits_check
// Affiche OK/ÉCHEC pour chaque vérification ; code de sortie 1 en cas d'échec.

#include "mount_limits.h"

#include <cmath>
#include <cstdio>
#include <string>

static int fails = 0;

static void check(const char *what, bool ok)
{
    printf("   %-7s %s\n", ok ? "OK" : "ÉCHEC", what);
    if (!ok)
        fails++;
}

static bool near(double a, double b, double tol = 1e-6)
{
    return std::fabs(a - b) <= tol;
}

int main()
{
    printf("== Lecture et écriture du contour\n");
    lim::Contour c;
    std::string err;
    check("4 points lus", lim::parse("-6 0; -1 0; -1 80; -6 80", c, err) && c.size() == 4);
    check("HA en heures converti en degrés", near(c[0].ha, -90) && near(c[1].ha, -15) && near(c[2].de, 80));
    lim::Contour c2;
    check("relecture de format()", lim::parse(lim::format(c), c2, err) && c2.size() == 4 && near(c2[2].ha, c[2].ha, 1e-3));
    check("séparateurs virgule et retour à la ligne", lim::parse("-6 0,\n-1 0\n-1 80;;", c2, err) && c2.size() == 3);
    check("texte vide : contour vide", lim::parse("  ", c2, err) && c2.empty());
    check("DEC manquante refusée", !lim::parse("-6 0; -1", c2, err));
    check("HA hors de -18..6 refusé", !lim::parse("7 0", c2, err) && !lim::parse("-19 0", c2, err));
    check("HA -13 h accepté (pilier Est après le méridien)", lim::parse("-13 100; -11 100; -11 150", c2, err));
    check("texte en trop refusé", !lim::parse("-6 0 x", c2, err));

    printf("== Coupure de l'angle horaire au contrepoids en haut (+6 h)\n");
    check("wrapMech(179) = -181", near(lim::wrapMech(179), -181));
    check("wrapMech(89) = 89, wrapMech(91) = -269", near(lim::wrapMech(89), 89) && near(lim::wrapMech(91), -269));
    {
        // Pilier Est, 10° de part et d'autre du méridien (HA mécanique -180)
        lim::Limits l;
        l.lat_deg = 45.;
        l.min_alt_deg = -90;
        l.use_contour = lim::parse("-12.6667 100; -11.3333 100; -11.3333 170; -12.6667 170", l.contour, err);
        check("contour à cheval sur le méridien côté Est", l.use_contour);
        check("point 5° après le méridien (HA mécanique +175) dedans", lim::clearance(l, {175, 135}) > 4.9);
        check("point 15° après le méridien dehors", lim::clearance(l, {165, 135}) < 0);
        std::vector<lim::Point> path = lim::gotoPath({-170, 135}, {175, 135}, 0.5);
        check("trajet à travers le méridien Est sans coupure", lim::pathAllowed(l, path, 1.));
    }

    {
        // Retournement sur un objet à AH -2 h, DE -10° : par le pôle Nord dans l'hémisphère nord
        check("deTravel nord : -10 -> 190 = +200", near(lim::deTravel(-10, 190, true), 200));
        check("deTravel sud : -10 -> 190 = -160", near(lim::deTravel(-10, 190, false), -160));
        check("deTravel nord : 260 -> -80 = -340 (jamais par -90)", near(lim::deTravel(260, -80, true), -340));
        std::vector<lim::Point> path = lim::gotoPath({-30, -10}, {-210, 190}, 0.5);
        bool south = false, north = false;
        for (const lim::Point &q : path)
        {
            south |= q.de < -80 || q.de > 260;
            north |= q.de > 80 && q.de < 100;
        }
        check("retournement à DE négative : trajet par le pôle Nord", north && !south);
        check("dernier point = cible (DE 190)", near(path.back().de, 190));
        lim::Limits l;
        l.lat_deg = 45.;
        l.min_alt_deg = -15;
        check("ce trajet reste au-dessus de l'horizon : accepté", lim::pathAllowed(l, path, 1.));
        std::vector<lim::Point> sp = lim::gotoPath({-30, -10}, {-210, 190}, 0.5, false);
        check("par le pôle Sud (hémisphère sud) : sous l'horizon à 45° N, refusé", !lim::pathAllowed(l, sp, 1.));
    }

    printf("== Intérieur, distance au bord\n");
    check("centre dedans", lim::inside(c, {-50, 40}));
    check("point dehors", !lim::inside(c, {0, 40}));
    check("distance au bord (dedans, +)", near(lim::contourClearance(c, {-50, 40}), 35));
    check("distance au bord (dehors, -)", near(lim::contourClearance(c, {-5, 40}), -10));
    check("contour en papillon détecté", lim::selfIntersecting({{-90, 0}, {-15, 80}, {-15, 0}, {-90, 80}}));
    check("rectangle sans croisement", !lim::selfIntersecting(c));

    printf("== Altitude\n");
    const double lat = 45.;
    check("pôle : altitude = latitude", near(lim::altitude(lat, {0, 90}), lat, 1e-9));
    check("méridien, DEC 45, pilier Ouest", near(lim::altitude(lat, {0, 45}), 90 - (45 - lat), 1e-9));
    check("même point vu du pilier Est (HA - 180, 180 - DEC)", near(lim::altitude(lat, {-180, 135}), 90 - (45 - lat), 1e-9));
    check("horizon nord sous le pôle", near(lim::altitude(lat, {180, 0}), -90 + lat, 1e-9));

    lim::Limits L;
    L.lat_deg = lat;
    L.min_alt_deg = -15;
    check("sans contour : seule l'altitude compte", near(lim::clearance(L, {0, 45}), 90 - (45 - lat) + 15, 1e-9));
    L.contour = c;
    L.use_contour = true;
    check("avec contour : la limite la plus proche", near(lim::clearance(L, {-50, 40}), 35));
    check("HA hors de -180..180 ramené", near(lim::clearance(L, {-50 + 360, 40}), 35));

    printf("== Trajet d'un GOTO\n");
    auto path = lim::gotoPath({-80, 10}, {-20, 30}, 0.5);
    check("part du départ, finit à la cible", near(path.front().ha, -80) && near(path.back().ha, -20) && near(path.back().de, 30));
    bool diag = true;
    for (auto &p : path)
        if (p.ha < -60 && !near(p.de - 10, p.ha + 80, 1e-9))
            diag = false;
    check("diagonale d'abord (les deux axes à la même vitesse)", diag);
    auto wrap = lim::gotoPath({170, 0}, {-170, 0}, 0.5);
    check("HA par le plus court chemin (à travers ±180)", wrap.size() < 50 && near(wrap.back().ha, -170));

    printf("== Vérification d'un trajet\n");
    lim::Limits Z;
    Z.lat_deg = lat;
    Z.min_alt_deg = -90;
    lim::parse("-6 0; -1 0; -1 80; -6 80", Z.contour, err);
    Z.use_contour = true;
    check("trajet intérieur accepté", lim::pathAllowed(Z, lim::gotoPath({-80, 10}, {-30, 60}, 0.5), 1.));
    size_t i = 0;
    check("cible hors de la zone refusée", !lim::pathAllowed(Z, lim::gotoPath({-80, 10}, {0, 40}, 0.5), 1., &i));
    check("cible dans la marge refusée", !lim::pathAllowed(Z, lim::gotoPath({-80, 10}, {-15.5, 40}, 0.5), 1., &i));
    lim::parse("-6 0; -1 0; -1 80; -3.5 80; -3.5 30; -4.5 30; -4.5 80; -6 80", Z.contour, err);
    check("trajet qui traverse une encoche refusé", !lim::pathAllowed(Z, lim::gotoPath({-80, 60}, {-30, 60}, 0.5), 1., &i));
    check("point refusé dans l'encoche", path.size() > 0 && Z.contour.size() == 8 && lim::clearance(Z, lim::gotoPath({-80, 60}, {-30, 60}, 0.5)[i]) < 1.);
    lim::parse("-6 0; -1 0; -1 80; -6 80", Z.contour, err);
    check("départ dans la marge, en s'éloignant : accepté", lim::pathAllowed(Z, lim::gotoPath({-15.5, 40}, {-50, 40}, 0.5), 1.));
    check("départ dans la marge, vers la limite : refusé", !lim::pathAllowed(Z, lim::gotoPath({-15.5, 40}, {-15.2, 40}, 0.1), 1.));

    printf("\n%s\n", fails ? "ÉCHECS" : "Tous les tests sont passés");
    return fails ? 1 : 0;
}
