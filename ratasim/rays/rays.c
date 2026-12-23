/* How far the maze's walls and posts are along a ray: what every IR sensor's beam is made of (ratasim/ir.py).
 *
 * MuJoCo's mj_ray goes through every geom of the scene for each ray: thousands of boxes for the two or three a beam
 * can reach, and a robot casts tens of thousands of rays a simulated second. Here the maze's boxes are kept by the
 * squares of a grid they are in, and a ray only looks at those of the squares it crosses. The arithmetic for a box is
 * mj_ray's own: the lengths are the same, bit for bit (tests/quick.py checks it).
 *
 * What moves (a hand over the sensors) is not in the grid: a ray that may touch it is left to MuJoCo (ASK).
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define MINVAL 1e-15        /* mjMINVAL: a direction smaller than this along an axis never reaches that axis' faces */
#define SLACK 1e-6          /* m: a box is also in the squares it nearly touches */

enum { NOTHING = -1, ASK = -2 };

typedef struct { double pos[3], half[3]; } box;

typedef struct {
    int n, nx, ny, moving;
    double x0, y0, square;
    box *boxes;             /* in their geoms' order: of two at the same length, the first counts, as in mj_ray */
    int *first, *list;      /* the square k's boxes: list[first[k]] to list[first[k + 1] - 1] */
    int *mover;             /* the geoms that move ... */
    const double *xpos;     /* ... every geom's position now (MuJoCo's own array) ... */
    double *reach;          /* ... and their bounding spheres' radii */
} rays;

void rays_free(rays *r) {
    if (r) {
        free(r->boxes); free(r->first); free(r->list); free(r->mover); free(r->reach); free(r);
    }
}

static int square_of(double v, double origin, double square, int n) {
    int i = (int)floor((v - origin) / square);
    return i < 0 ? 0 : i >= n ? n - 1 : i;
}

/* n boxes (their centres and half sizes, along the world's axes), in a grid of squares this wide (m); and the moving
 * geoms, by number, with their bounding radii. */
rays *rays_new(int n, const double *pos, const double *half, double square, int moving, const int *mover,
               const double *reach, const double *xpos) {
    rays *r = calloc(1, sizeof *r);
    double x1 = -INFINITY, y1 = -INFINITY;
    r->n = n;
    r->square = square;
    r->x0 = r->y0 = INFINITY;
    r->boxes = malloc((n + 1) * sizeof *r->boxes);
    for (int i = 0; i < n; i++) {
        memcpy(r->boxes[i].pos, pos + 3 * i, 3 * sizeof(double));
        memcpy(r->boxes[i].half, half + 3 * i, 3 * sizeof(double));
        r->x0 = fmin(r->x0, pos[3 * i] - half[3 * i] - SLACK);
        r->y0 = fmin(r->y0, pos[3 * i + 1] - half[3 * i + 1] - SLACK);
        x1 = fmax(x1, pos[3 * i] + half[3 * i] + SLACK);
        y1 = fmax(y1, pos[3 * i + 1] + half[3 * i + 1] + SLACK);
    }
    r->nx = n ? (int)ceil((x1 - r->x0) / square) : 0;
    r->ny = n ? (int)ceil((y1 - r->y0) / square) : 0;
    r->first = calloc((size_t)r->nx * r->ny + 2, sizeof(int));
    for (int fill = 0; fill < 2; fill++) {      /* how many in each square, then which */
        for (int i = 0; i < n; i++) {
            const box *b = &r->boxes[i];
            int i0 = square_of(b->pos[0] - b->half[0] - SLACK, r->x0, square, r->nx);
            int i1 = square_of(b->pos[0] + b->half[0] + SLACK, r->x0, square, r->nx);
            int j0 = square_of(b->pos[1] - b->half[1] - SLACK, r->y0, square, r->ny);
            int j1 = square_of(b->pos[1] + b->half[1] + SLACK, r->y0, square, r->ny);
            for (int j = j0; j <= j1; j++)
                for (int k = j * r->nx + i0; k <= j * r->nx + i1; k++) {
                    if (fill)
                        r->list[r->first[k + 1]] = i;
                    r->first[k + (fill ? 1 : 2)]++;
                }
        }
        if (!fill) {
            for (int k = 2; k <= r->nx * r->ny + 1; k++)
                r->first[k] += r->first[k - 1];
            r->list = malloc((r->first[r->nx * r->ny + 1] + 1) * sizeof(int));
        }
    }
    r->moving = moving;
    r->xpos = xpos;
    r->mover = malloc((moving + 1) * sizeof(int));
    r->reach = malloc((moving + 1) * sizeof(double));
    memcpy(r->mover, mover, moving * sizeof(int));
    memcpy(r->reach, reach, moving * sizeof(double));
    return r;
}

typedef struct { double len; int box, axis; } hit;

/* A box against the ray, if it may be nearer than what is reached so far: mj_ray's arithmetic (its ray_box). */
static void try_box(const rays *r, int i, const double *o, const double *v, const double *inv, hit *best) {
    const box *b = &r->boxes[i];
    double p[3], enter = 0, leave = INFINITY;
    for (int k = 0; k < 3; k++) {       /* most boxes are out of its way: out quickly, with room for the rounding */
        p[k] = o[k] - b->pos[k];
        if (inv[k]) {
            double mid = -p[k] * inv[k], half = fabs(b->half[k] * inv[k]);
            enter = fmax(enter, mid - half);
            leave = fmin(leave, mid + half);
        } else if (fabs(p[k]) > b->half[k] + SLACK) {
            return;
        }
    }
    if (enter > leave + SLACK || (best->box >= 0 && enter > best->len + SLACK))
        return;
    double len = -1;
    int axis = 0;
    for (int k = 0; k < 3; k++) {
        if (fabs(v[k]) <= MINVAL)
            continue;
        int a = k == 0, c = k == 2 ? 1 : 2;     /* the other two axes: the face's */
        for (int side = -1; side <= 1; side += 2) {
            double t = (side * b->half[k] - p[k]) / v[k];
            if (t >= 0 && fabs(p[a] + t * v[a]) <= b->half[a] && fabs(p[c] + t * v[c]) <= b->half[c] &&
                (len < 0 || t < len)) {
                len = t;
                axis = k;
            }
        }
    }
    if (len >= 0 && (best->box < 0 || len < best->len || (len == best->len && i < best->box)))
        *best = (hit){len, i, axis};
}

static hit cast(const rays *r, const double *o, const double *v) {
    hit best = {-1, NOTHING, 0};
    double inv[3];
    for (int k = 0; k < 3; k++)
        inv[k] = fabs(v[k]) > MINVAL ? 1 / v[k] : 0;
    double x = (o[0] - r->x0) / r->square, y = (o[1] - r->y0) / r->square;
    if (!(x >= 0 && y >= 0 && x < r->nx && y < r->ny) || (!inv[0] && !inv[1])) {    /* from outside, or straight up */
        for (int i = 0; i < r->n; i++)
            try_box(r, i, o, v, inv, &best);
    } else {
        int i = (int)x, j = (int)y, di = v[0] > 0 ? 1 : -1, dj = v[1] > 0 ? 1 : -1;
        double tx = inv[0] ? ((i + (di > 0)) - x) * r->square * inv[0] : INFINITY;      /* to the next squares */
        double ty = inv[1] ? ((j + (dj > 0)) - y) * r->square * inv[1] : INFINITY;
        double dtx = r->square * fabs(inv[0]), dty = r->square * fabs(inv[1]);
        while (i >= 0 && j >= 0 && i < r->nx && j < r->ny) {
            int k = j * r->nx + i;
            for (int m = r->first[k]; m < r->first[k + 1]; m++)
                try_box(r, r->list[m], o, v, inv, &best);
            if (best.box >= 0 && best.len <= fmin(tx, ty))
                break;
            if (tx < ty) {
                i += di;
                tx += dtx;
            } else {
                j += dj;
                ty += dty;
            }
        }
    }
    for (int m = 0; m < r->moving; m++) {
        const double *c = r->xpos + 3 * r->mover[m];
        double d[3] = {c[0] - o[0], c[1] - o[1], c[2] - o[2]}, vv = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
        double along = (d[0] * v[0] + d[1] * v[1] + d[2] * v[2]) / vv, reach = r->reach[m] + SLACK;
        double off = d[0] * d[0] + d[1] * d[1] + d[2] * d[2] - along * along * vv;
        if (off <= reach * reach && along * sqrt(vv) >= -reach && (best.box < 0 || along * sqrt(vv) - reach <= best.len * sqrt(vv)))
            best.box = ASK;
    }
    return best;
}

/* One ray: its length (m; -1 nothing) and the cosine between it and the face it meets. ASK: only MuJoCo can say. */
int rays_cast(const rays *r, const double *o, const double *v, double *len, double *cosine) {
    hit h = cast(r, o, v);
    *len = h.len;
    *cosine = h.box >= 0 ? fabs(v[h.axis]) : 1;
    return h.box == ASK ? ASK : 0;
}

static hit cast_at(const rays *r, const double *o, const double *rot, double angle, double *v) {
    double c = cos(angle), s = sin(angle);
    for (int k = 0; k < 3; k++)
        v[k] = rot[3 * k] * c + rot[3 * k + 1] * s;
    return cast(r, o, v);
}

/* A fan of rays in a sensor's plane: from o, its frame's rot, at axis + deg[i] (axis in rad from its +x). Their
 * lengths (mm; far: nothing) and cosines. ASK (nothing said then): MuJoCo's. */
int rays_fan(const rays *r, const double *o, const double *rot, double axis, const double *deg, int n, double far,
             double *mm, double *cosine) {
    double v[3];
    for (int i = 0; i < n; i++) {
        hit h = cast_at(r, o, rot, axis + deg[i] * (M_PI / 180), v);
        if (h.box == ASK)
            return ASK;
        mm[i] = h.box >= 0 ? h.len / 0.001 : far;
        cosine[i] = h.box >= 0 ? fabs(v[h.axis]) : 1;
    }
    return 0;
}

/* Where between two angles (deg, as rays_fan's) a ray's length goes past cut (mm): by bisection. near_first: it is
 * under it at lo. NAN: MuJoCo's. */
double rays_edge(const rays *r, const double *o, const double *rot, double axis, double lo, double hi, double cut,
                 int near_first, double far, int steps) {
    double v[3];
    for (int i = 0; i < steps; i++) {
        double mid = (lo + hi) / 2;
        hit h = cast_at(r, o, rot, axis + mid * (M_PI / 180), v);
        if (h.box == ASK)
            return NAN;
        if (((h.box >= 0 ? h.len / 0.001 : far) < cut) == near_first)
            lo = mid;
        else
            hi = mid;
    }
    return (lo + hi) / 2;
}
