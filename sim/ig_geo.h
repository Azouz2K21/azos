/**
 * @file ig_geo.h
 * @brief Geodetic position of the simulator's flat world, for the image generator link.
 *
 * Same conventions as groundstation/js/geo.js: simulator (north, east) in metres is the
 * azimuthal-equidistant projection about the origin on a sphere of the Gaussian radius of
 * curvature of WGS84 at the origin; altitude is height above the origin's elevation, so height
 * above mean sea level = origin elevation + simulator altitude.
 *
 * Test equipment: not airborne software.
 */
#ifndef SIM_IG_GEO_H
#define SIM_IG_GEO_H

/** Geographic origin of the simulator's north and east. */
typedef struct {
    double lat;     /**< deg, WGS84. */
    double lon;     /**< deg, WGS84. */
    double elev;    /**< m above mean sea level. */
    double radius;  /**< Gaussian radius of curvature at lat, m (set by ig_geo_set_origin). */
} ig_geo_origin_t;

/** Gaussian (mean) radius of curvature of the WGS84 ellipsoid at a latitude, m. */
double ig_geo_gaussian_radius(double lat_deg);
/** Fill an origin and its radius. */
void ig_geo_set_origin(ig_geo_origin_t *o, double lat_deg, double lon_deg, double elev_m);
/** Simulator north and east (m) to latitude and longitude (deg). */
void ig_geo_to_geo(const ig_geo_origin_t *o, double n, double e, double *lat_deg, double *lon_deg);
/** Latitude and longitude (deg) to simulator north and east (m). */
void ig_geo_to_local(const ig_geo_origin_t *o, double lat_deg, double lon_deg, double *n, double *e);
/**
 * True bearing (deg) of the simulator's north axis at (n, e): add it to a simulator heading to
 * get the true heading there (0 at the origin; about 0.1 deg 10 km east of it at 52 deg N).
 */
double ig_geo_grid_convergence(const ig_geo_origin_t *o, double n, double e);

#endif /* SIM_IG_GEO_H */
