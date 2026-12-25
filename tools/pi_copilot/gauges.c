/* Flight gauges drawn straight on the Pi's screen (/dev/fb0), no desktop needed.
 *
 *   gcc -O3 -ffast-math -o gauges gauges.c -lm
 * pi_screen.py starts it and feeds it: "name value" lines, then "end" draws one picture and
 * answers with an empty line. With a file name it writes the pictures there (PPM) instead.
 * Everything is laid out for 2048 x 1080 and scaled to the real screen.
 */
#include <fcntl.h>
#include <linux/fb.h>
#include <math.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#define BG 0x0c1217
#define CARD 0x161f27
#define FACE 0x0a0e12
#define RIM 0x3a4854
#define DIM 0x8fa0ae
#define WHITE 0xf2f6f9
#define GREEN 0x35c274
#define AMBER 0xffc043
#define RED 0xff5a48
#define BLUE 0x5fb4ff
#define TRAIL 4000

static int W = 2048, H = 1080;
static float S = 1;
static uint32_t *px, *back;
static int cx0, cy0, cx1, cy1; /* nothing is drawn outside this (screen pixels) */

/* ---- drawing: coordinates are in the 2048 x 1080 layout ---- */
static inline void dot(int x, int y, uint32_t c, float a)
{
    if (x < cx0 || y < cy0 || x >= cx1 || y >= cy1 || a <= 0) return;
    uint32_t *p = &px[y * W + x], o = *p;
    int k = a >= 1 ? 256 : (int)(a * 256), i = 256 - k;
    *p = ((((c & 0xff00ff) * k + (o & 0xff00ff) * i) >> 8) & 0xff00ff) |
         ((((c & 0x00ff00) * k + (o & 0x00ff00) * i) >> 8) & 0x00ff00);
}

static void box(float x, float y, float w, float h, uint32_t c)
{
    int x0 = x * S, y0 = y * S, x1 = (x + w) * S, y1 = (y + h) * S;
    for (int j = y0 < 0 ? 0 : y0; j < y1 && j < H; j++)
        for (int i = x0 < 0 ? 0 : x0; i < x1 && i < W; i++) px[j * W + i] = c;
}

static void line(float x0, float y0, float x1, float y1, float w, uint32_t c)
{
    x0 *= S, y0 *= S, x1 *= S, y1 *= S, w *= S / 2;
    float dx = x1 - x0, dy = y1 - y0, l2 = dx * dx + dy * dy + 1e-6f;
    for (int y = fminf(y0, y1) - w - 1; y <= fmaxf(y0, y1) + w + 1; y++)
        for (int x = fminf(x0, x1) - w - 1; x <= fmaxf(x0, x1) + w + 1; x++) {
            float t = ((x - x0) * dx + (y - y0) * dy) / l2;
            t = t < 0 ? 0 : t > 1 ? 1 : t;
            dot(x, y, c, w + 0.5f - hypotf(x - x0 - t * dx, y - y0 - t * dy));
        }
}

static void disc(float x, float y, float r, uint32_t c)
{
    x *= S, y *= S, r *= S;
    for (int j = y - r - 1; j <= y + r + 1; j++)
        for (int i = x - r - 1; i <= x + r + 1; i++) dot(i, j, c, r + 0.5f - hypotf(i - x, j - y));
}

/* part of a ring; angles in degrees clockwise from the top */
static void arc(float x, float y, float r, float w, float a0, float a1, uint32_t c)
{
    x *= S, y *= S, r *= S, w *= S / 2;
    for (int j = y - r - w - 1; j <= y + r + w + 1; j++)
        for (int i = x - r - w - 1; i <= x + r + w + 1; i++) {
            float d = w + 0.5f - fabsf(hypotf(i - x, j - y) - r);
            if (d <= 0) continue;
            float a = atan2f(i - x, y - j) * 57.29578f - a0;
            a -= 360 * floorf(a / 360);
            if (a <= a1 - a0) dot(i, j, c, d);
        }
}

static void tri(float ax, float ay, float bx, float by, float cx, float cy, uint32_t c)
{
    float v[3][2] = {{ax * S, ay * S}, {bx * S, by * S}, {cx * S, cy * S}};
    float x0 = fminf(v[0][0], fminf(v[1][0], v[2][0])), x1 = fmaxf(v[0][0], fmaxf(v[1][0], v[2][0]));
    float y0 = fminf(v[0][1], fminf(v[1][1], v[2][1])), y1 = fmaxf(v[0][1], fmaxf(v[1][1], v[2][1]));
    float turn = (v[1][0] - v[0][0]) * (v[2][1] - v[0][1]) - (v[1][1] - v[0][1]) * (v[2][0] - v[0][0]);
    for (int y = y0 - 1; y <= y1 + 1; y++)
        for (int x = x0 - 1; x <= x1 + 1; x++) {
            float in = 9;
            for (int k = 0; k < 3; k++) {
                float *p = v[k], *q = v[(k + 1) % 3], ex = q[0] - p[0], ey = q[1] - p[1];
                float d = (ex * (y - p[1]) - ey * (x - p[0])) / (hypotf(ex, ey) + 1e-6f);
                in = fminf(in, turn > 0 ? d : -d);
            }
            dot(x, y, c, in + 0.5f);
        }
}

/* ---- letters: the console fonts that come with the Pi ---- */
typedef struct { int w, h, n, size; uint8_t *bits; } font;
static font small, mid, large;

static int load(font *f, const char *name)
{
    char cmd[200];
    static uint8_t d[200000];
    snprintf(cmd, sizeof cmd, "zcat /usr/share/consolefonts/Lat15-Terminus%s.psf.gz 2>/dev/null", name);
    FILE *p = popen(cmd, "r");
    if (!p) return 0;
    size_t n = fread(d, 1, sizeof d, p);
    pclose(p);
    uint32_t *u = (uint32_t *)d;
    if (n > 32 && u[0] == 0x864ab572) {
        f->n = u[4], f->size = u[5], f->h = u[6], f->w = u[7];
        size_t at = u[2], len = (size_t)f->n * f->size;
        if (at + len > n || f->n < 128) return 0;
        f->bits = malloc(len);
        memcpy(f->bits, d + at, len);
        return 1;
    }
    if (n > 4 + 256 * 14 && d[0] == 0x36 && d[1] == 0x04) {
        f->n = 256, f->size = f->h = d[3], f->w = 8;
        f->bits = malloc(256 * f->h);
        memcpy(f->bits, d + 4, 256 * f->h);
        return 1;
    }
    return 0;
}

/* where: 0 left, 1 middle, 2 right of x; y is the middle of the line; k is a whole-number zoom */
static void text(const font *f, int k, float x, float y, int where, uint32_t c, const char *s)
{
    int n = strlen(s), row = (f->w + 7) / 8;
    int x0 = x * S - (where == 1 ? n * f->w * k / 2 : where == 2 ? n * f->w * k : 0), y0 = y * S - f->h * k / 2;
    for (int i = 0; i < n; i++, x0 += f->w * k) {
        const uint8_t *g = f->bits + (uint8_t)(s[i] & 127) * f->size;
        for (int r = 0; r < f->h; r++)
            for (int b = 0; b < f->w; b++)
                if (g[r * row + b / 8] & (0x80 >> (b & 7)))
                    for (int m = 0; m < k * k; m++) dot(x0 + b * k + m % k, y0 + r * k + m / k, c, 1);
    }
}

/* ---- what Python sends ---- */
enum { MPH, ALT, CLIMB, ROLL, PITCH, HDG, ROTOR, TQ1, TQ2, TEMP1, TEMP2, FUEL, BATT, HYD1, HYD2, WIND, TOGO, DONE, NVAL };
static const char *const names[NVAL] = {"mph", "alt", "climb", "roll", "pitch", "hdg", "rotor", "tq1", "tq2",
    "temp1", "temp2", "fuel", "batt", "hyd1", "hyd2", "wind", "togo", "done"};
static float v[NVAL], area[4] = {-500, 1500, -700, 1800}, pos[2], trail[TRAIL][2];
static char now[80], info[80], warn[4][48], lines[8][120], pad_name[8][24];
static float pad_at[8][2];
static int nwarn, nlines, npad, pad_on[8], has_pos, ntrail;

typedef struct { float x, y, r, lo, hi; int id, step, per; const char *name, *unit; float g0, g1, a0, a1; } dial;
/* g0..g1 is the green range, a0..a1 the amber one, red above it */
static const dial dials[] = {
    {250, 345, 215, 0, 120, MPH, 20, 2, "SPEED", "mph", 0, 0, 0, 0},
    {1250, 345, 215, 0, 200, ALT, 20, 2, "HEIGHT", "metres", 0, 0, 0, 0},
    {440, 765, 125, -10, 10, CLIMB, 5, 5, "CLIMB", "m/s", 0, 0, 0, 0},
    {730, 765, 125, 0, 120, TQ1, 20, 2, "ENGINE 1", "% power", 0, 100, 100, 110},
    {1020, 765, 125, 0, 120, TQ2, 20, 2, "ENGINE 2", "% power", 0, 100, 100, 110},
    {1310, 765, 125, 60, 120, ROTOR, 10, 2, "ROTOR", "% speed", 95, 105, 105, 110},
};
#define NDIAL (int)(sizeof dials / sizeof *dials)

static float at(const dial *d, float x)
{
    float f = (x - d->lo) / (d->hi - d->lo);
    return -135 + 270 * (f < 0 ? 0 : f > 1 ? 1 : f);
}
#define PX(d, a, r) ((d)->x + (r) * sinf((a) / 57.29578f))
#define PY(d, a, r) ((d)->y - (r) * cosf((a) / 57.29578f))

static void face(float x, float y, float r)
{
    disc(x, y, r + 7, RIM);
    disc(x, y, r, FACE);
}

static void still(void) /* everything that never changes, drawn once */
{
    box(0, 0, 2048, 1080, BG);
    box(0, 0, 2048, 84, CARD);
    text(&large, 1, 30, 42, 0, BLUE, "PI COPILOT");
    for (int i = 0; i < NDIAL; i++) {
        const dial *d = &dials[i];
        int big = d->r > 150;
        face(d->x, d->y, d->r);
        if (d->g1 > d->g0) {
            arc(d->x, d->y, d->r - 7, 8, at(d, d->g0), at(d, d->g1), GREEN);
            arc(d->x, d->y, d->r - 7, 8, at(d, d->a0), at(d, d->a1), AMBER);
            arc(d->x, d->y, d->r - 7, 8, at(d, d->a1), at(d, d->hi), RED);
        }
        int n = (int)(d->hi - d->lo) / d->step * d->per;
        for (int k = 0; k <= n; k++) {
            float val = d->lo + k * (float)d->step / d->per, a = at(d, val);
            int major = k % d->per == 0;
            float in = d->r - (major ? (big ? 34 : 24) : (big ? 22 : 17));
            line(PX(d, a, d->r - 12), PY(d, a, d->r - 12), PX(d, a, in), PY(d, a, in), major ? 4 : 2, major ? WHITE : DIM);
            if (major) {
                char t[16];
                snprintf(t, sizeof t, "%d", abs((int)val));
                text(big ? &mid : &small, 1, PX(d, a, d->r - (big ? 60 : 42)), PY(d, a, d->r - (big ? 60 : 42)), 1, WHITE, t);
            }
        }
        text(big ? &mid : &small, 1, d->x, d->y + d->r * 0.27f, 1, DIM, d->name);
        text(&small, 1, d->x, d->y + d->r * (big ? 0.80f : 0.86f), 1, DIM, d->unit);
    }
    face(750, 345, 235);
    face(150, 765, 125);
    box(1500, 104, 528, 466, CARD);
    box(1500, 586, 528, 160, CARD);
    text(&small, 1, 1516, 606, 0, DIM, "ALERTS (CAS)");
    box(1500, 762, 528, 304, CARD);
    text(&small, 1, 1516, 782, 0, DIM, "WHAT THE PI DECIDED");
    box(20, 920, 1460, 146, CARD);
}

static void horizon(float x, float y, float r)
{
    float cx = x * S, cy = y * S, rr = r * S, a = v[ROLL] / 57.29578f, ca = cosf(a), sa = sinf(a), k = rr / 28;
    for (int j = cy - rr; j <= cy + rr; j++)
        for (int i = cx - rr; i <= cx + rr; i++) {
            float dx = i - cx, dy = j - cy, in = rr + 0.5f - sqrtf(dx * dx + dy * dy);
            if (in <= 0) continue;
            float below = dx * sa + dy * ca - v[PITCH] * k, ax = fabsf(dx * ca - dy * sa); /* in the horizon's frame */
            uint32_t c = below > 0 ? 0x7a4a22 : 0x2f7fc4;
            if (fabsf(below) < 2 * S) c = WHITE;
            for (int p = -20; p <= 20; p += 5)
                if (p && fabsf(below + p * k) < 1.3f * S && ax < (p % 10 ? 30 : 62) * S) c = WHITE;
            dot(i, j, c, in);
        }
    for (int b = -60; b <= 60; b += b < -30 || b >= 30 ? 30 : 10) {
        float s = sinf(b / 57.29578f), c = cosf(b / 57.29578f), in = b % 30 ? 16 : 26;
        line(x + (r - 3) * s, y - (r - 3) * c, x + (r - in) * s, y - (r - in) * c, 3, WHITE);
    }
    float s = sinf(-a), c = cosf(-a);
    tri(x + (r - 28) * s, y - (r - 28) * c, x + (r - 52) * s - 12 * c, y - (r - 52) * c - 12 * s,
        x + (r - 52) * s + 12 * c, y - (r - 52) * c + 12 * s, AMBER);
    line(x - 105, y, x - 42, y, 8, AMBER);
    line(x + 42, y, x + 105, y, 8, AMBER);
    line(x - 42, y, x - 42, y + 16, 8, AMBER);
    line(x + 42, y, x + 42, y + 16, 8, AMBER);
    disc(x, y, 7, AMBER);
}

static void compass(float x, float y, float r)
{
    static const char *const l[12] = {"N", "3", "6", "E", "12", "15", "S", "21", "24", "W", "30", "33"};
    char t[16];
    for (int d = 0; d < 360; d += 10) {
        float a = (d - v[HDG]) / 57.29578f, s = sinf(a), c = cosf(a), in = d % 30 ? 14 : 20;
        line(x + (r - 4) * s, y - (r - 4) * c, x + (r - in) * s, y - (r - in) * c, d % 30 ? 2 : 3, WHITE);
        if (d % 30 == 0) text(&small, 1, x + (r - 36) * s, y - (r - 36) * c, 1, d % 90 ? WHITE : AMBER, l[d / 30]);
    }
    tri(x, y - r + 2, x - 10, y - r - 14, x + 10, y - r - 14, AMBER);
    tri(x, y - 52, x - 16, y - 16, x + 16, y - 16, BLUE);
    snprintf(t, sizeof t, "%03d", ((int)lroundf(v[HDG]) % 360 + 360) % 360);
    text(&mid, 1, x, y + 10, 1, WHITE, t);
    text(&small, 1, x, y + 38, 1, DIM, "HEADING");
}

static void bar(float x, float y, const char *name, const char *unit, float val, float hi, float low, float high)
{
    char t[40];
    float f = val / hi;
    f = f < 0 ? 0 : f > 1 ? 1 : f;
    uint32_t c = val < low || val > high ? RED : GREEN;
    text(&small, 1, x, y, 0, DIM, name);
    box(x + 100, y - 11, 210, 22, FACE);
    box(x + 100, y - 11, 210 * f, 22, c);
    snprintf(t, sizeof t, "%.0f %s", val, unit);
    text(&small, 1, x + 322, y, 0, c == RED ? RED : WHITE, t);
}

static void map(float x, float y, float w, float h)
{
    float k = fminf(w / (area[3] - area[2]), h / (area[1] - area[0]));
    float ox = x + w / 2 - k * (area[2] + area[3]) / 2, oy = y + h / 2 + k * (area[0] + area[1]) / 2;
#define MX(e) (ox + k * (e))
#define MY(n) (oy - k * (n))
    for (int g = -500; g <= 1500; g += 500) line(MX(area[2]), MY(g), MX(area[3]), MY(g), 1, 0x26323c);
    for (int g = -500; g <= 1500; g += 500) line(MX(g), MY(area[0]), MX(g), MY(area[1]), 1, 0x26323c);
    for (int i = 1; i < ntrail; i++) line(MX(trail[i - 1][1]), MY(trail[i - 1][0]), MX(trail[i][1]), MY(trail[i][0]), 3, BLUE);
    for (int i = 0; i < npad; i++) {
        float px_ = MX(pad_at[i][1]), py = MY(pad_at[i][0]);
        if (pad_on[i] && has_pos) line(MX(pos[1]), MY(pos[0]), px_, py, 1.5f, AMBER);
        disc(px_, py, 9, pad_on[i] ? AMBER : 0x7d8d9b);
        text(&small, 1, px_, py + 22, 1, pad_on[i] ? AMBER : WHITE, pad_name[i]);
    }
    if (has_pos) {
        float a = v[HDG] / 57.29578f, s = sinf(a), c = cosf(a), mx = MX(pos[1]), my = MY(pos[0]);
        mx = fmaxf(x + 14, fminf(x + w - 14, mx)), my = fmaxf(y + 14, fminf(y + h - 14, my));
        tri(mx + 18 * s, my - 18 * c, mx - 12 * s - 11 * c, my + 12 * c - 11 * s, mx - 12 * s + 11 * c, my + 12 * c + 11 * s, WHITE);
    }
}

static int fd = -1, stride, bpp = 16;
static uint8_t *out;

static void draw(void)
{
    char t[120];
    memcpy(px, back, (size_t)W * H * 4);
    text(&large, 1, 1024, 42, 1, WHITE, now);
    text(&mid, 1, 2018, 42, 2, DIM, info);
    horizon(750, 345, 235);
    compass(150, 765, 125);
    for (int i = 0; i < NDIAL; i++) {
        const dial *d = &dials[i];
        int big = d->r > 150;
        float a = at(d, v[d->id]), n = d->r - (big ? 40 : 28), b = big ? 11 : 7;
        uint32_t c = d->g1 > d->g0 && (v[d->id] > d->a0 || v[d->id] < d->g0) ? (v[d->id] > d->a1 || v[d->id] < d->g0 ? RED : AMBER) : WHITE;
        tri(PX(d, a, n), PY(d, a, n), PX(d, a + 90, b), PY(d, a + 90, b), PX(d, a - 90, b), PY(d, a - 90, b), c);
        disc(d->x, d->y, big ? 17 : 11, RIM);
        snprintf(t, sizeof t, d->id == CLIMB ? "%+.1f" : "%.0f", v[d->id]);
        text(big ? &large : &mid, big ? 2 : 1, d->x, d->y + d->r * (big ? 0.52f : 0.55f), 1, c, t);
    }
    bar(40, 957, "FUEL", "kg", v[FUEL], 600, 100, 1e9f);
    bar(40, 1027, "BATTERY", "%", v[BATT], 100, 50, 1e9f);
    bar(530, 957, "ENG 1", "C", v[TEMP1], 1000, 300, 900);
    bar(530, 1027, "ENG 2", "C", v[TEMP2], 1000, 300, 900);
    bar(1010, 957, "HYD 1", "bar", v[HYD1], 250, 150, 1e9f);
    bar(1010, 1027, "HYD 2", "bar", v[HYD2], 250, 150, 1e9f);
    cx0 = 1500 * S, cy0 = 104 * S, cx1 = 2028 * S, cy1 = 524 * S;
    map(1508, 112, 512, 410);
    cx0 = cy0 = 0, cx1 = W, cy1 = H;
    if (v[TOGO] >= 0) snprintf(t, sizeof t, "TO GO %.0f m", v[TOGO]);
    else strcpy(t, "TO GO -");
    text(&mid, 1, 1516, 546, 0, AMBER, t);
    snprintf(t, sizeof t, "WIND %.0f mph", v[WIND]);
    text(&mid, 1, 2012, 546, 2, DIM, t);
    if (!nwarn) text(&mid, 1, 1516, 644, 0, GREEN, "NO ALERTS");
    for (int i = 0; i < nwarn; i++) {
        uint32_t c = warn[i][0] == 'W' ? RED : AMBER;
        box(1500, 622 + i * 30, 8, 26, c);
        text(&mid, 1, 1520, 635 + i * 30, 0, c, warn[i] + 2);
    }
    /* newest first, wrapped to the card */
    float y = 812;
    int wide = 496 * S / small.w;
    for (int i = nlines - 1; i >= 0 && y < 1050; i--) {
        const char *s = lines[i];
        for (int first = 1; *s && y < 1056; first = 0) {
            int n = strlen(s);
            if (n > wide - !first * 2) {
                n = wide - !first * 2;
                while (n > 1 && s[n] != ' ') n--;
            }
            snprintf(t, sizeof t, "%s%.*s", first ? "" : "  ", n, s);
            text(&small, 1, 1516, y, 0, i == nlines - 1 ? WHITE : DIM, t);
            for (s += n; *s == ' '; s++) {}
            y += 24;
        }
        y += 6;
    }
}

/* the picture to the screen, or to a file */
static int put(const char *file)
{
    if (file) {
        FILE *f = fopen(file, "wb");
        if (!f) return 0;
        fprintf(f, "P6 %d %d 255\n", W, H);
        for (int i = 0; i < W * H; i++) fputc(px[i] >> 16 & 255, f), fputc(px[i] >> 8 & 255, f), fputc(px[i] & 255, f);
        fclose(f);
        return 1;
    }
    for (int y = 0; y < H; y++) {
        uint32_t *s = px + y * W;
        if (bpp == 32) memcpy(out + y * stride, s, W * 4);
        else {
            uint16_t *d = (uint16_t *)(out + y * stride);
            for (int x = 0; x < W; x++) d[x] = (s[x] >> 8 & 0xf800) | (s[x] >> 5 & 0x07e0) | (s[x] >> 3 & 0x1f);
        }
    }
    return pwrite(fd, out, (size_t)stride * H, 0) > 0;
}

int main(int argc, char **argv)
{
    signal(SIGINT, SIG_IGN); /* the end of the input stops it, after a last picture */
    signal(SIGHUP, SIG_IGN);
    signal(SIGPIPE, SIG_IGN);
    if (argc < 2) {
        struct fb_var_screeninfo vi;
        struct fb_fix_screeninfo fi;
        if ((fd = open("/dev/fb0", O_RDWR)) < 0 || ioctl(fd, FBIOGET_VSCREENINFO, &vi) || ioctl(fd, FBIOGET_FSCREENINFO, &fi)) return 2;
        W = vi.xres, H = vi.yres, bpp = vi.bits_per_pixel, stride = fi.line_length;
        if ((bpp != 16 && bpp != 32) || (out = malloc((size_t)stride * H)) == NULL) return 2;
    }
    S = fminf(W / 2048.0f, H / 1080.0f);
    cx1 = W, cy1 = H;
    px = malloc((size_t)W * H * 4), back = malloc((size_t)W * H * 4);
    if (!px || !back || !load(&small, "Bold20x10") || !load(&mid, "Bold28x14") || !load(&large, "Bold32x16")) return 3;
    memset(px, 0, (size_t)W * H * 4);
    still();
    memcpy(back, px, (size_t)W * H * 4);

    char l[256];
    while (fgets(l, sizeof l, stdin)) {
        l[strcspn(l, "\r\n")] = 0;
        char *a = strchr(l, ' ');
        if (a) *a++ = 0;
        else a = l + strlen(l);
        if (!strcmp(l, "begin")) nwarn = nlines = npad = has_pos = 0;
        else if (!strcmp(l, "now")) snprintf(now, sizeof now, "%s", a);
        else if (!strcmp(l, "info")) snprintf(info, sizeof info, "%s", a);
        else if (!strcmp(l, "warn") && nwarn < 4) snprintf(warn[nwarn++], sizeof *warn, "%s", a);
        else if (!strcmp(l, "log") && nlines < 8) snprintf(lines[nlines++], sizeof *lines, "%s", a);
        else if (!strcmp(l, "area")) sscanf(a, "%f %f %f %f", area, area + 1, area + 2, area + 3);
        else if (!strcmp(l, "clear")) ntrail = 0;
        else if (!strcmp(l, "pad") && npad < 8) {
            if (sscanf(a, "%f %f %d %23[^\n]", &pad_at[npad][0], &pad_at[npad][1], &pad_on[npad], pad_name[npad]) == 4) npad++;
        } else if (!strcmp(l, "pos") && sscanf(a, "%f %f", pos, pos + 1) == 2) {
            has_pos = 1;
            float *q = ntrail ? trail[ntrail - 1] : NULL;
            if (!q || hypotf(q[0] - pos[0], q[1] - pos[1]) > 10) {
                if (ntrail == TRAIL) memmove(trail, trail + 1, sizeof *trail * --ntrail);
                trail[ntrail][0] = pos[0], trail[ntrail++][1] = pos[1];
            }
        } else if (!strcmp(l, "end")) {
            draw();
            if (!put(argc > 1 ? argv[1] : NULL)) return 5;
            puts("");
            fflush(stdout);
        } else
            for (int i = 0; i < NVAL; i++)
                if (!strcmp(l, names[i])) v[i] = strtof(a, NULL);
    }
    if (argc < 2) {
        snprintf(now, sizeof now, "STOPPED. START fly.cmd ON THE PC");
        draw();
        put(NULL);
    }
    return 0;
}
