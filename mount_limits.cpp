#include "mount_limits.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

namespace lim
{

static const double DEG = M_PI / 180.;

double wrap180(double deg)
{
    double r = std::fmod(deg + 180., 360.);
    if (r < 0)
        r += 360.;
    return r - 180.;
}

double wrapMech(double deg)
{
    return wrap180(deg + 90.) - 90.;
}

double deTravel(double from, double to, bool north)
{
    // Coupure de l'axe DE au pôle invisible : -90 = 270 (pôle Sud) dans l'hémisphère nord, 90 sinon
    double base = north ? -90. : 90.;
    auto norm = [base](double x) {
        double r = std::fmod(x - base, 360.);
        if (r < 0)
            r += 360.;
        return base + r;
    };
    return norm(to) - norm(from);
}

bool parse(const std::string &text, Contour &contour, std::string &err)
{
    Contour out;
    std::string item;
    auto flush = [&](void) -> bool {
        // espaces autour : ignorés ; un élément vide (double séparateur, fin de texte) aussi
        size_t a = item.find_first_not_of(" \t\r");
        if (a == std::string::npos)
        {
            item.clear();
            return true;
        }
        const char *s = item.c_str() + a;
        char *end = nullptr;
        double ha = std::strtod(s, &end);
        if (end == s)
        {
            err = "point " + std::to_string(out.size() + 1) + ": HA expected in \"" + item + "\"";
            return false;
        }
        s = end;
        double de = std::strtod(s, &end);
        if (end == s)
        {
            err = "point " + std::to_string(out.size() + 1) + ": DEC expected in \"" + item + "\"";
            return false;
        }
        while (*end == ' ' || *end == '\t' || *end == '\r')
            end++;
        if (*end != '\0')
        {
            err = "point " + std::to_string(out.size() + 1) + ": unexpected text in \"" + item + "\"";
            return false;
        }
        if (!(ha >= -18 && ha <= 6 && de >= -90 && de <= 270))
        {
            err = "point " + std::to_string(out.size() + 1) + ": HA must be within -18..6 h and DEC within -90..270°";
            return false;
        }
        out.push_back({ha * 15., de});
        item.clear();
        return true;
    };
    for (char c : text)
    {
        if (c == ';' || c == ',' || c == '\n')
        {
            if (!flush())
                return false;
        }
        else
            item += c;
    }
    if (!flush())
        return false;
    contour = out;
    return true;
}

std::string format(const Contour &contour)
{
    std::string s;
    char buf[48];
    for (const Point &p : contour)
    {
        snprintf(buf, sizeof(buf), "%s%.4f %.3f", s.empty() ? "" : "; ", p.ha / 15., p.de);
        s += buf;
    }
    return s;
}

static double cross(Point o, Point a, Point b)
{
    return (a.ha - o.ha) * (b.de - o.de) - (a.de - o.de) * (b.ha - o.ha);
}

// Segments [a, b] et [c, d] qui se coupent en dehors de leurs extrémités communes
static bool segmentsCross(Point a, Point b, Point c, Point d)
{
    double d1 = cross(c, d, a), d2 = cross(c, d, b), d3 = cross(a, b, c), d4 = cross(a, b, d);
    return ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0));
}

bool selfIntersecting(const Contour &contour)
{
    size_t n = contour.size();
    if (n < 4)
        return false;
    for (size_t i = 0; i < n; i++)
    {
        for (size_t j = i + 1; j < n; j++)
        {
            // segments voisins : ils partagent une extrémité
            if (j == i + 1 || (i == 0 && j == n - 1))
                continue;
            if (segmentsCross(contour[i], contour[(i + 1) % n], contour[j], contour[(j + 1) % n]))
                return true;
        }
    }
    return false;
}

bool inside(const Contour &contour, Point p)
{
    bool in = false;
    size_t n = contour.size();
    for (size_t i = 0, j = n - 1; i < n; j = i++)
    {
        const Point &a = contour[i], &b = contour[j];
        if ((a.de > p.de) != (b.de > p.de) && p.ha < (b.ha - a.ha) * (p.de - a.de) / (b.de - a.de) + a.ha)
            in = !in;
    }
    return in;
}

static double segmentDistance(Point p, Point a, Point b)
{
    double dx = b.ha - a.ha, dy = b.de - a.de;
    double len2 = dx * dx + dy * dy;
    double t = len2 > 0 ? ((p.ha - a.ha) * dx + (p.de - a.de) * dy) / len2 : 0;
    t = std::max(0., std::min(1., t));
    return std::hypot(p.ha - (a.ha + t * dx), p.de - (a.de + t * dy));
}

double distanceToEdges(const Contour &contour, Point p)
{
    double d = std::numeric_limits<double>::infinity();
    size_t n = contour.size();
    for (size_t i = 0; i < n; i++)
        d = std::min(d, segmentDistance(p, contour[i], contour[(i + 1) % n]));
    return d;
}

double contourClearance(const Contour &contour, Point p)
{
    double d = distanceToEdges(contour, p);
    return inside(contour, p) ? d : -d;
}

double altitude(double lat_deg, Point p)
{
    // Pilier Est (DE mécanique > 90) : le tube vise HA + 180, déclinaison 180 - DE
    double ha = p.ha, de = p.de;
    if (de > 90)
    {
        ha += 180.;
        de = 180. - de;
    }
    double s = std::sin(lat_deg * DEG) * std::sin(de * DEG) + std::cos(lat_deg * DEG) * std::cos(de * DEG) * std::cos(ha * DEG);
    return std::asin(std::max(-1., std::min(1., s))) / DEG;
}

double clearance(const Limits &limits, Point p)
{
    p.ha = wrapMech(p.ha);
    double c = altitude(limits.lat_deg, p) - limits.min_alt_deg;
    if (limits.use_contour)
        c = std::min(c, contourClearance(limits.contour, p));
    return c;
}

std::vector<Point> gotoPath(Point from, Point to, double step, bool north)
{
    // DE par le pôle visible, comme processGoto et processSatellite (deTravel)
    double dha = wrap180(to.ha - from.ha), dde = deTravel(from.de, to.de, north);
    // Diagonale jusqu'à ce que l'axe le plus court ait fini, puis l'autre axe seul
    double diag = std::min(std::fabs(dha), std::fabs(dde));
    Point corner {from.ha + std::copysign(diag, dha), from.de + std::copysign(diag, dde)};
    std::vector<Point> path;
    auto leg = [&](Point a, Point b, bool last) {
        double len = std::hypot(b.ha - a.ha, b.de - a.de);
        int n = std::max(1, static_cast<int>(std::ceil(len / step)));
        for (int i = 0; i < n + (last ? 1 : 0); i++)
        {
            double t = static_cast<double>(i) / n;
            path.push_back({wrapMech(a.ha + t * (b.ha - a.ha)), wrapMech(a.de + t * (b.de - a.de) - 180.) + 180.}); // DE dans -90..270
        }
    };
    Point end {from.ha + dha, from.de + dde};
    leg(from, corner, false);
    leg(corner, end, true);
    return path;
}

bool pathAllowed(const Limits &limits, const std::vector<Point> &path, double margin, size_t *index)
{
    bool escaping = true; // la monture part peut-être de la marge : elle doit d'abord s'en éloigner
    double prev = -std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < path.size(); i++)
    {
        double c = clearance(limits, path[i]);
        bool ok;
        if (c >= margin)
        {
            escaping = false;
            ok = true;
        }
        else
            ok = escaping && c >= prev - 1e-9;
        if (!ok)
        {
            if (index)
                *index = i;
            return false;
        }
        prev = c;
    }
    // Fin du trajet encore dans la marge (cible trop près de la limite)
    if (!path.empty() && escaping)
    {
        if (index)
            *index = path.size() - 1;
        return false;
    }
    return true;
}

}
