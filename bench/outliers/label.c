/* Connected-component labelling of a mask (4- or 8-connectivity): labels[i] = 0 outside, 1..n inside */
#include <stdint.h>
#include <stdlib.h>
static int32_t find(int32_t *p, int32_t x) { while (p[x] != x) { p[x] = p[p[x]]; x = p[x]; } return x; }
static void unite(int32_t *p, int32_t a, int32_t b) { a = find(p, a); b = find(p, b); if (a != b) { if (a < b) p[b] = a; else p[a] = b; } }
int32_t label(const uint8_t *mask, int32_t h, int32_t w, int32_t conn8, int32_t *labels) {
    int32_t *parent = malloc(sizeof(int32_t) * ((size_t)h * w + 2));
    int32_t next = 1; parent[0] = 0;
    for (int32_t y = 0; y < h; y++) for (int32_t x = 0; x < w; x++) {
        size_t i = (size_t)y * w + x; labels[i] = 0;
        if (!mask[i]) continue;
        int32_t nb[4]; int n = 0;
        if (x > 0 && labels[i - 1]) nb[n++] = labels[i - 1];
        if (y > 0 && labels[i - w]) nb[n++] = labels[i - w];
        if (conn8 && y > 0 && x > 0 && labels[i - w - 1]) nb[n++] = labels[i - w - 1];
        if (conn8 && y > 0 && x < w - 1 && labels[i - w + 1]) nb[n++] = labels[i - w + 1];
        if (n == 0) { parent[next] = next; labels[i] = next++; continue; }
        int32_t m = nb[0]; for (int k = 1; k < n; k++) if (nb[k] < m) m = nb[k];
        labels[i] = m; for (int k = 0; k < n; k++) unite(parent, m, nb[k]);
    }
    int32_t *remap = calloc((size_t)next, sizeof(int32_t)); int32_t count = 0;
    for (int32_t l = 1; l < next; l++) { int32_t r = find(parent, l); if (!remap[r]) remap[r] = ++count; remap[l] = remap[r]; }
    for (size_t i = 0; i < (size_t)h * w; i++) if (labels[i]) labels[i] = remap[labels[i]];
    free(parent); free(remap); return count;
}

/* Regions of equal non-zero value (8-connectivity) of a 32-bit image: labels 1..n, 0 for zero */
int32_t label_eq(const uint32_t *img, int32_t h, int32_t w, int32_t *labels) {
    int32_t *parent = malloc(sizeof(int32_t) * ((size_t)h * w + 2));
    int32_t next = 1; parent[0] = 0;
    for (int32_t y = 0; y < h; y++) for (int32_t x = 0; x < w; x++) {
        size_t i = (size_t)y * w + x; labels[i] = 0;
        uint32_t v = img[i];
        if (!v) continue;
        int32_t nb[4]; int n = 0;
        if (x > 0 && img[i - 1] == v) nb[n++] = labels[i - 1];
        if (y > 0 && img[i - w] == v) nb[n++] = labels[i - w];
        if (y > 0 && x > 0 && img[i - w - 1] == v) nb[n++] = labels[i - w - 1];
        if (y > 0 && x < w - 1 && img[i - w + 1] == v) nb[n++] = labels[i - w + 1];
        if (n == 0) { parent[next] = next; labels[i] = next++; continue; }
        int32_t m = nb[0]; for (int k = 1; k < n; k++) if (nb[k] < m) m = nb[k];
        labels[i] = m; for (int k = 0; k < n; k++) unite(parent, m, nb[k]);
    }
    int32_t *remap = calloc((size_t)next, sizeof(int32_t)); int32_t count = 0;
    for (int32_t l = 1; l < next; l++) { int32_t r = find(parent, l); if (!remap[r]) remap[r] = ++count; remap[l] = remap[r]; }
    for (size_t i = 0; i < (size_t)h * w; i++) if (labels[i]) labels[i] = remap[labels[i]];
    free(parent); free(remap); return count;
}

/* The squared distance from each anchor (non-zero pixel of `a`) to its k-th nearest other anchor within a
   Chebyshev box of `search` (0 when fewer), as the rasterizer measures it */
void kth_d2(const uint8_t *a, int32_t h, int32_t w, int32_t k, int32_t search, int32_t *out) {
    int32_t best[32];
    for (int32_t y = 0; y < h; y++) for (int32_t x = 0; x < w; x++) {
        size_t i = (size_t)y * w + x; out[i] = 0;
        if (!a[i]) continue;
        int found = 0;
        for (int32_t r = 1; r <= search; r++) {
            for (int32_t dy = -r; dy <= r; dy++) for (int32_t dx = -r; dx <= r; dx++) {
                if (dx > -r && dx < r && dy > -r && dy < r) continue;
                int32_t xx = x + dx, yy = y + dy;
                if (xx < 0 || yy < 0 || xx >= w || yy >= h || !a[(size_t)yy * w + xx]) continue;
                int32_t d2 = dx * dx + dy * dy;
                if (found == k && d2 >= best[k - 1]) continue;
                int j = found < k ? found++ : k - 1;
                for (; j > 0 && best[j - 1] > d2; j--) best[j] = best[j - 1];
                best[j] = d2;
            }
            if (found == k && best[k - 1] <= (r + 1) * (r + 1)) break;
        }
        out[i] = found == k ? best[k - 1] : 0;
    }
}

/* Draws the discs dx^2 + dy^2 <= r^2 of n anchors into mask */
void draw_discs(uint8_t *mask, int32_t h, int32_t w, const int32_t *xs, const int32_t *ys, const int32_t *rs, int32_t n) {
    for (int32_t i = 0; i < n; i++) {
        int32_t r = rs[i];
        for (int32_t dy = -r; dy <= r; dy++) for (int32_t dx = -r; dx <= r; dx++) {
            if (dx * dx + dy * dy > r * r) continue;
            int32_t x = xs[i] + dx, y = ys[i] + dy;
            if (x >= 0 && y >= 0 && x < w && y < h) mask[(size_t)y * w + x] = 1;
        }
    }
}
