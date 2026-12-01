// Constants of the real-world display (satellite and Google 3D worlds, elevation, origin
// picker), each with its unit and meaning. The lead moves these into the central parameter
// database after merging; keep every new constant of groundstation/js/world/ here.

/** World modes, in the order of the selector. */
export const WORLD_MODES = Object.freeze(['satellite', 'google', 'procedural']);
/** Mode labels on the WORLD card. */
export const WORLD_LABELS = Object.freeze({ satellite: 'SATELLITE', google: 'GOOGLE 3D', procedural: 'PROCEDURAL' });
/** Mode when nothing is stored: real imagery on real terrain, no key needed. */
export const DEFAULT_WORLD = 'satellite';

// ------------------------------------------------------------------------- settings storage

/** localStorage key of the selected world mode. */
export const LS_WORLD = 'azos.world.mode';
/** localStorage key of a Google Map Tiles API key entered in the ground station (this browser only). */
export const LS_GOOGLE_KEY = 'azos.world.googleKey';
/** Optional local settings file, gitignored, served by the simulator on loopback. */
export const LOCAL_CONFIG_URL = 'local_config.json';
/** Field of LOCAL_CONFIG_URL holding the Google Map Tiles API key. */
export const LOCAL_CONFIG_KEY_FIELD = 'googleMapTilesKey';
/** Placeholder value of the key field that means "no key". */
export const KEY_PLACEHOLDER = 'PASTE_YOUR_KEY_HERE';
/** Characters of the key shown in the user interface (the end of it), never more. */
export const KEY_SHOWN_CHARS = 4;

// ------------------------------------------------------------------------- tile services

/** Imagery: Esri World Imagery, XYZ tiles {z}/{y}/{x}, 256 px JPEG. */
export const IMAGERY_URL = 'https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}';
/** Where Esri has no imagery at a zoom it sends a grey "Map data not yet available" JPEG: this
    size, bytes, and this FNV-1a 32-bit hash of its bytes. Such a tile shows its parent's imagery. */
export const IMAGERY_PLACEHOLDER_BYTES = 2521;
export const IMAGERY_PLACEHOLDER_FNV = 0x92d9118f;
/** Imagery attribution required by Esri. */
export const IMAGERY_ATTRIBUTION = 'Imagery: Esri, Maxar, Earthstar Geographics, and the GIS User Community';
/** Deepest imagery zoom requested (Esri has 19 almost everywhere people live; deeper is patchy). */
export const IMAGERY_MAX_ZOOM = 19;
/** Elevation: AWS Terrain Tiles (Mapzen terrarium encoding), 256 px PNG, open data. */
export const ELEVATION_URL = 'https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{z}/{x}/{y}.png';
/** Elevation attribution (Terrain Tiles on AWS; the sources are listed in THIRD_PARTY.md). */
export const ELEVATION_ATTRIBUTION = 'Elevation: Terrain Tiles (Mapzen, AWS Open Data): SRTM, GMTED2010, ETOPO1, NED and others';
/** Deepest elevation zoom available, about 4.8 m per pixel at the equator. */
export const ELEVATION_MAX_ZOOM = 15;
/** Shallowest elevation zoom requested. */
export const ELEVATION_MIN_ZOOM = 5;
/** Elevation tile used by a terrain tile of zoom z: z - this (32 pixels across the tile, 2 per
    cell), but not deeper than ELEVATION_MAX_ZOOM. */
export const ELEVATION_ZOOM_OFFSET = 3;
/** Tile size of both services, pixels. */
export const TILE_PX = 256;
/** Terrarium decoding: height (m) = R * 256 + G + B / 256 - this. */
export const TERRARIUM_OFFSET_M = 32768;
/** Below mean sea level is water: heights are raised to 0 m, unless the origin itself is
    lower than this (m above MSL), as tools/build_terrain.py does. */
export const SEA_ORIGIN_MIN_M = -1;
/** With an origin below sea level, the lowest ground kept: this far below the origin, m. */
export const SEA_DEPRESSION_DEPTH_M = 50;

// ------------------------------------------------------------------------- satellite terrain

/** Cells along a terrain tile side (17 x 17 vertices; 3.3 m apart on the finest tiles at 47 deg). */
export const TILE_SEGMENTS = 16;
/** Zoom of the root tiles laid around the camera. */
export const ROOT_ZOOM = 9;
/** Root tiles out of range are freed after this many frames unused. */
export const ROOT_KEEP_FRAMES = 600;
/** Web Mercator tiles stop at this latitude, deg. */
export const MAX_TILE_LAT = 85.0511;
/** Ground colour where no imagery exists at all (sRGB hex). */
export const NO_IMAGERY_COLOR = 0x6b7560;
/** Terrain is drawn out to this distance from the camera, m (the haze hides the edge). */
export const VIEW_RANGE_M = 120000;
/** Split a tile when one of its imagery texels covers more than this on screen, pixels. */
export const SSE_THRESHOLD_PX = 1.2;
/** Tiles closer than this are refined even when out of view (no blur when the camera turns), m. */
export const PREFETCH_RADIUS_M = 600;
/** Skirt depth hanging from tile edges to hide cracks: this fraction of the tile width ... */
export const SKIRT_FRACTION = 0.03;
/** ... plus this, m, and at most SKIRT_MAX_M. */
export const SKIRT_MIN_M = 2;
export const SKIRT_MAX_M = 800;
/** Tile meshes kept in memory (GPU textures and geometry), most recently used first. */
export const MESH_CACHE_TILES = 420;
/** Elevation tiles kept decoded (256 x 256 floats, 256 kB each). */
export const ELEVATION_CACHE_TILES = 160;
/** Imagery downloads at once. */
export const MAX_IMAGERY_REQUESTS = 8;
/** Elevation downloads at once. */
export const MAX_ELEVATION_REQUESTS = 4;
/** Time per frame spent building tile meshes on the main thread, ms (the rest waits). */
export const BUILD_BUDGET_MS = 4;
/** Tile requests that fail in a row before the world reports the service unreachable. */
export const FAILS_BEFORE_OFFLINE = 12;
/** Console warnings about failed tiles: at most one per this many ms. */
export const WARN_INTERVAL_MS = 5000;
/** A tile that failed to download is tried again after this, ms. */
export const RETRY_AFTER_MS = 20000;
/** Tile meshes built per frame at most (each also uploads a texture when first drawn). */
export const MAX_BUILDS_PER_FRAME = 6;
/** Texture anisotropy wanted for oblique views (limited by the GPU) ... */
export const ANISOTROPY = 16;
/** ... and on a software renderer (no GPU: anisotropic filtering costs a third of the frame rate). */
export const ANISOTROPY_SOFTWARE = 1;
/** WebGL renderer names of software renderers. */
export const SOFTWARE_RENDERER = /SwiftShader|llvmpipe|softpipe|Software/i;

// ------------------------------------------------------------------------- atmosphere

/** Haze: Koschmieder, contrast falls to 2 % at the visibility: extinction = this / visibility. */
export const KOSCHMIEDER = 3.912;
/** Visibility used before the simulator reports one, m. */
export const DEFAULT_VISIBILITY_M = 20000;
/** Reported visibility is a lower bound in clear air (10 km and more means "clear"): from
    HAZE_CLEAR_FROM_M up to HAZE_CLEAR_FULL_M the haze thins until the visibility used is
    HAZE_CLEAR_GAIN times the reported one, so distant mountains stay faintly visible. */
export const HAZE_CLEAR_FROM_M = 5000;
export const HAZE_CLEAR_FULL_M = 20000;
export const HAZE_CLEAR_GAIN = 5;
/** Daylight on the imagery (photographs carry their own shading, so they are drawn unlit):
    (hemisphere intensity + sun intensity x sun height) / this, i.e. 1 in the default weather
    of scene3d.js (noon, a quarter cloud cover). */
export const DAYLIGHT_REFERENCE = 3.2;
/** Brightest the imagery gets (fraction of its own colour). */
export const DAYLIGHT_MAX = 1.1;
/** Darkest the imagery gets at night (fraction of its daylight colour). */
export const DAYLIGHT_MIN = 0.06;
/** Mean Earth radius for the curvature of distant ground, m. */
export const EARTH_RADIUS_M = 6371008.8;

// ------------------------------------------------------------------------- camera

/** Far plane while a real world is shown, m (logarithmic depth buffer). */
export const CAMERA_FAR_M = 160000;
/** Far plane of the procedural world, m (as scene3d.js had it). */
export const CAMERA_FAR_PROCEDURAL_M = 6000;

// ------------------------------------------------------------------------- Google 3D

/** Google Photorealistic 3D Tiles root (Map Tiles API). */
export const GOOGLE_ROOT_URL = 'https://tile.googleapis.com/v1/3dtiles/root.json';
/** Screen-space error target of the 3D tiles, pixels (larger: coarser and lighter). */
export const GOOGLE_ERROR_TARGET = 20;
/** Draco decoder folder for the compressed tile meshes (vendored). */
export const DRACO_PATH = new URL('../../vendor/draco/', import.meta.url).href;
/** Words Google requires next to its tiles, before the data copyrights. */
export const GOOGLE_ATTRIBUTION_PREFIX = 'Google';
/** Time to wait for the root tileset before giving up, ms. */
export const GOOGLE_TIMEOUT_MS = 15000;
/** Height alignment: rays cast down this far round the origin, m, after the tiles there load ... */
export const GOOGLE_ALIGN_RADIUS_M = 15;
/** ... and the tiles are moved to the measured ground only when it is within this of the
    expected height (larger: probably a roof or a tree, so the geoid model is kept), m. */
export const GOOGLE_ALIGN_MAX_M = 12;
/** Height the alignment rays start from, m above the origin. */
export const GOOGLE_ALIGN_RAY_TOP_M = 3000;
/** Rays (of 5) that must hit the tiles for an alignment. */
export const GOOGLE_ALIGN_MIN_HITS = 3;
/** Alignment is tried only with the camera within this of the origin (detailed tiles there), m ... */
export const GOOGLE_ALIGN_NEAR_M = 3000;
/** ... after at most this many bursts of tile loads. */
export const GOOGLE_ALIGN_TRIES = 4;
/** Characters of Google's error message shown. */
export const GOOGLE_DETAIL_CHARS = 220;
/** The attribution line is refreshed every this many frames. */
export const ATTRIBUTION_EVERY_FRAMES = 30;

// ------------------------------------------------------------------------- Google 3D budget
// Google bills Map Tiles requests beyond a free monthly allowance: every request is counted in
// one file shared with the Unreal IG and capped (tile_budget.js, docs/design/google-tiles-budget.md).

/** Host of every Google Map Tiles request: each one is counted and checked against the caps. */
export const GOOGLE_TILES_HOST = 'tile.googleapis.com';
/** The simulator's shared counter (sim/gtiles.c): GET the totals and caps, POST {"delta": n}. */
export const GOOGLE_TILES_API_URL = 'api/google-tiles';
/** Requests counted are posted at most this often, ms (and at once when the page is hidden). */
export const GOOGLE_TILES_FLUSH_MS = 2000;
/** While GOOGLE 3D is selected the shared totals are read again this often (the IG adds to them), ms. */
export const GOOGLE_TILES_REFRESH_MS = 15000;
/** Monthly cap when local_config.json sets none: below Google's 1,000 free requests a month. */
export const GOOGLE_TILES_MONTHLY_CAP_DEFAULT = 900;
/** Fields of LOCAL_CONFIG_URL with the caps: whole numbers >= 0, 0 disables Google 3D. Monthly
    absent: GOOGLE_TILES_MONTHLY_CAP_DEFAULT; daily absent: no daily limit. */
export const LOCAL_CONFIG_MONTHLY_CAP_FIELD = 'googleTilesMonthlyCap';
export const LOCAL_CONFIG_DAILY_CAP_FIELD = 'googleTilesDailyCap';
/** localStorage key of this browser's own count, used while the simulator's counter is unavailable
    (same format as the shared file). */
export const LS_GOOGLE_TILES = 'azos.world.googleTilesUsage';
/** UTC days and months kept in that count, as in the shared file. */
export const GOOGLE_TILES_KEEP_DAYS = 62;
export const GOOGLE_TILES_KEEP_MONTHS = 24;
/** Characters of an ISO 8601 UTC day "YYYY-MM-DD" and month "YYYY-MM". */
export const ISO_DAY_CHARS = 10;
export const ISO_MONTH_CHARS = 7;
/** The counts on the WORLD card are redrawn at most this often, ms. */
export const GOOGLE_TILES_UI_MS = 500;
/** Status messages shown on the 3D view at most (the WORLD card lists them all). */
export const OVERLAY_MESSAGES = 3;

// ------------------------------------------------------------------------- ground height

/** Elevation zoom kept loaded under the aircraft and the camera for heightAt (finest). */
export const HEIGHT_ZOOM = 15;
/** The tile under the aircraft is requested at most every this many heightAt calls. */
export const HEIGHT_WANT_EVERY = 30;

// ------------------------------------------------------------------------- origin picker

/** Results shown for an airport search. */
export const SEARCH_RESULTS = 8;
/** Elevation zoom sampled for the origin's elevation (about 10 m per pixel). */
export const ORIGIN_ELEVATION_ZOOM = 14;
/** Wait after the last key press before searching, ms. */
export const SEARCH_DEBOUNCE_MS = 150;
/** The origin from the simulator is new when it moved by more than this, deg or m. */
export const ORIGIN_EPS_DEG = 1e-7;
export const ORIGIN_EPS_M = 0.05;
