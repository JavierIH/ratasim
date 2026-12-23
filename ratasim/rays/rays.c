/* How far the maze's walls and posts are along a ray: what every IR sensor's beam is made of (ratasim/ir.py).
 *
 * MuJoCo's mj_ray goes through every geom of the scene for each ray: thousands of boxes for the two or three a beam
 * can reach, and a robot casts tens of thousands of rays a simulated second. Here the maze's boxes are kept by the
 * squares of a grid they are in, and a ray only looks at those of the squares it crosses. The arithmetic for a box is
 * mj_ray's own: the lengths are the same, bit for bit (tests/quick.py checks it).
 *
 * What moves (a hand over the sensors) is not in the grid: MuJoCo's own function for one geom (mju_rayGeom) looks at it.
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define MINVAL 1e-15        /* mjMINVAL: a direction smaller than this along an axis never reaches that axis' faces */
#define SLACK 1e-6          /* m: a box is also in the squares it nearly touches */

#define EDGE_MM 15.0        /* two neighbouring rays' lengths this far apart ... */
#define EDGE_SHARE 0.1      /* ... and this share of the nearer: an edge between them (a wall's end, a post's side) */
#define EDGE_STEPS 8        /* its angle, found to their spacing / 2^EDGE_STEPS */

typedef struct { double pos[3], half[3]; } box;

/* The geoms that move: their numbers, and MuJoCo's own arrays by geom (its model's, its data's: where they are now). */
typedef struct {
    int n;
    const int *geom, *type;
    const double *size, *reach, *pos, *rot;     /* reach: their bounding spheres' radii */
    double (*ray)(const double *pos, const double *rot, const double *size, const double *from, const double *dir,
                  int type, double *normal);    /* mju_rayGeom */
} movers;

typedef struct {
    int n, nx, ny;
    double x0, y0, square;
    box *boxes;             /* in their geoms' order: of two at the same length, the first counts, as in mj_ray */
    int *first, *list;      /* the square k's boxes: list[first[k]] to list[first[k + 1] - 1] */
    movers moving;
} rays;

void rays_free(rays *r) {
    if (r) {
        free(r->boxes); free(r->first); free(r->list); free(r);
    }
}

static int square_of(double v, double origin, double square, int n) {
    int i = (int)floor((v - origin) / square);
    return i < 0 ? 0 : i >= n ? n - 1 : i;
}

/* n boxes (their centres and half sizes, along the world's axes), in a grid of squares this wide (m), and what moves. */
rays *rays_new(int n, const double *pos, const double *half, double square, const movers *moving) {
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
    r->moving = *moving;
    return r;
}

typedef struct { double len, cosine; int box; } hit;    /* len < 0: nothing; its cosine with the face it meets */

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
    if (enter > leave + SLACK || (best->len >= 0 && enter > best->len + SLACK))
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
    if (len >= 0 && (best->len < 0 || len < best->len || (len == best->len && i < best->box)))
        *best = (hit){len, fabs(v[axis]), i};
}

static double dot(const double *a, const double *b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

/* What moves, if it may be nearer than what is reached so far. */
static void try_movers(const movers *m, const double *o, const double *v, hit *best) {
    double vv = dot(v, v), speed = sqrt(vv);
    for (int i = 0; i < m->n; i++) {
        int g = m->geom[i];
        const double *c = m->pos + 3 * g;
        double d[3] = {c[0] - o[0], c[1] - o[1], c[2] - o[2]}, normal[3];
        double along = dot(d, v) / speed, reach = m->reach[g] + SLACK;
        if (dot(d, d) - along * along > reach * reach || along < -reach ||      /* its sphere is out of the ray's way */
            (best->len >= 0 && along - reach > best->len * speed))
            continue;
        double len = m->ray(c, m->rot + 9 * g, m->size + 3 * g, o, v, m->type[g], normal);
        if (len >= 0 && (best->len < 0 || len < best->len))
            *best = (hit){len, fabs(dot(normal, v)), 0};
    }
}

static hit cast(const rays *r, const double *o, const double *v) {
    hit best = {-1, 1, 0};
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
            if (best.len >= 0 && best.len <= fmin(tx, ty))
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
    try_movers(&r->moving, o, v, &best);
    return best;
}

/* One ray: its length (mm; far: nothing) and the cosine between it and the face it meets. */
double rays_cast(const rays *r, const double *o, const double *v, double far, double *cosine) {
    hit h = cast(r, o, v);
    *cosine = h.cosine;
    return h.len >= 0 ? h.len / 0.001 : far;
}

/* The same at an angle (rad from its +x) in the x-y plane of a sensor's frame. */
static double cast_at(const rays *r, const double *o, const double *rot, double angle, double far, double *cosine) {
    double c = cos(angle), s = sin(angle), v[3];
    for (int k = 0; k < 3; k++)
        v[k] = rot[3 * k] * c + rot[3 * k + 1] * s;
    return rays_cast(r, o, v, far, cosine);
}

/* A fan of n rays in a sensor's plane: from o, its frame's rot, at axis + deg[i] (axis in rad from its +x): their
 * lengths and cosines. */
void rays_fan(const rays *r, const double *o, const double *rot, double axis, const double *deg, int n, double far,
              double *mm, double *cosine) {
    for (int i = 0; i < n; i++)
        mm[i] = cast_at(r, o, rot, axis + deg[i] * (M_PI / 180), far, &cosine[i]);
}

static int far_apart(double a, double b) {
    return fabs(a - b) >= fmax(EDGE_MM, EDGE_SHARE * fmin(a, b));
}

/* The same; but if an edge is between two of them, the fan at the fine angles instead (m of them; 0: never), and the
 * angle (deg) of the edge between its ray i and the next, by bisection (NAN: none there): 1. mm, cosine, edge: room for
 * the larger of n and m. */
int rays_spot(const rays *r, const double *o, const double *rot, double axis, const double *deg, int n,
              const double *fine, int m, double far, double *mm, double *cosine, double *edge) {
    int straddled = 0;
    rays_fan(r, o, rot, axis, deg, n, far, mm, cosine);
    for (int i = 0; m && i + 1 < n; i++)
        straddled |= far_apart(mm[i], mm[i + 1]);
    if (!straddled)
        return 0;
    rays_fan(r, o, rot, axis, fine, m, far, mm, cosine);
    for (int i = 0; i < m; i++) {
        edge[i] = NAN;
        if (i + 1 == m || !far_apart(mm[i], mm[i + 1]))
            continue;
        double lo = fine[i], hi = fine[i + 1], cut = (mm[i] + mm[i + 1]) / 2, any;
        for (int k = 0; k < EDGE_STEPS; k++) {
            double mid = (lo + hi) / 2;
            if ((cast_at(r, o, rot, axis + mid * (M_PI / 180), far, &any) < cut) == (mm[i] < mm[i + 1]))
                lo = mid;
            else
                hi = mid;
        }
        edge[i] = (lo + hi) / 2;
    }
    return 1;
}
