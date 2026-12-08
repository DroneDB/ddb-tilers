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
