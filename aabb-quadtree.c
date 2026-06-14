/*
 * aabb-quadtree.c — Pure-C AABB quadtree implementation.
 *
 * CRITICAL: never cache a local node pointer across any call that may grow
 * the node pool (pool_alloc, elements_grow, recursive insert). Always re-index
 * from tree->node_pool[ni]. Read-only query functions may cache const pointers.
 */

#include "aabb-quadtree.h"
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <limits.h>

#if defined(AABB_QT_HAS_SSE2)
  #include <emmintrin.h>
#endif
#if defined(AABB_QT_HAS_NEON)
  #include <arm_neon.h>
#endif

#define ELEMENTS_INIT_CAP   4
#define POOL_INIT_CAP      16
#define SPLIT_CHILD_COUNT   4

static inline bool aabb_intersects(float ax1, float ay1, float ax2, float ay2,
                                   float bx1, float by1, float bx2, float by2) {
    return (ax1 <= bx2 && ax2 >= bx1 && ay1 <= by2 && ay2 >= by1);
}

static inline bool aabb_contains(float bx, float by, float bw, float bh,
                                 float ax1, float ay1, float ax2, float ay2) {
    return (ax1 >= bx && ay1 >= by && ax2 <= bx + bw && ay2 <= by + bh);
}

static void elements_destroy(NodeElements* elems);

static bool elements_init(NodeElements* elems) {
    elems->capacity = 0;
    elems->count    = 0;
    elems->ids      = NULL;
    elems->minXs    = NULL;
    elems->minYs    = NULL;
    elems->maxXs    = NULL;
    elems->maxYs    = NULL;

    elems->ids   = (uint64_t*)malloc(sizeof(uint64_t) * ELEMENTS_INIT_CAP);
    if (!elems->ids)   goto _oom;
    elems->minXs = (float*)   malloc(sizeof(float)    * ELEMENTS_INIT_CAP);
    if (!elems->minXs) goto _oom;
    elems->minYs = (float*)   malloc(sizeof(float)    * ELEMENTS_INIT_CAP);
    if (!elems->minYs) goto _oom;
    elems->maxXs = (float*)   malloc(sizeof(float)    * ELEMENTS_INIT_CAP);
    if (!elems->maxXs) goto _oom;
    elems->maxYs = (float*)   malloc(sizeof(float)    * ELEMENTS_INIT_CAP);
    if (!elems->maxYs) goto _oom;

    elems->capacity = ELEMENTS_INIT_CAP;
    return true;

_oom:
    elements_destroy(elems);
    return false;
}

static void elements_destroy(NodeElements* elems) {
    free(elems->ids);   elems->ids   = NULL;
    free(elems->minXs); elems->minXs = NULL;
    free(elems->minYs); elems->minYs = NULL;
    free(elems->maxXs); elems->maxXs = NULL;
    free(elems->maxYs); elems->maxYs = NULL;
    elems->count    = 0;
    elems->capacity = 0;
}

static bool elements_grow(NodeElements* elems) {
    /* Cap at INT_MAX/2 to avoid overflow on pathological inputs. */
    if (elems->capacity > INT_MAX / 2) return false;
    int new_cap = elems->capacity > 0 ? elems->capacity * 2 : ELEMENTS_INIT_CAP;
    size_t id_bytes = sizeof(uint64_t) * (size_t)new_cap;
    size_t f_bytes  = sizeof(float)    * (size_t)new_cap;

    /* Allocate all new arrays before touching old ones — atomic. */
    uint64_t* new_ids = (uint64_t*)malloc(id_bytes);
    float*    new_mnx = (float*)   malloc(f_bytes);
    float*    new_mny = (float*)   malloc(f_bytes);
    float*    new_mxx = (float*)   malloc(f_bytes);
    float*    new_mxy = (float*)   malloc(f_bytes);

    if (!new_ids || !new_mnx || !new_mny || !new_mxx || !new_mxy) {
        free(new_ids); free(new_mnx); free(new_mny);
        free(new_mxx); free(new_mxy);
        return false;
    }

    size_t old_count = (size_t)elems->count;
    memcpy(new_ids, elems->ids,   sizeof(uint64_t) * old_count);
    memcpy(new_mnx, elems->minXs, sizeof(float)    * old_count);
    memcpy(new_mny, elems->minYs, sizeof(float)    * old_count);
    memcpy(new_mxx, elems->maxXs, sizeof(float)    * old_count);
    memcpy(new_mxy, elems->maxYs, sizeof(float)    * old_count);

    free(elems->ids);   free(elems->minXs);
    free(elems->minYs); free(elems->maxXs);
    free(elems->maxYs);

    elems->ids      = new_ids;
    elems->minXs    = new_mnx;
    elems->minYs    = new_mny;
    elems->maxXs    = new_mxx;
    elems->maxYs    = new_mxy;
    elems->capacity = new_cap;
    return true;
}

static bool elements_add(NodeElements* elems,
                         uint64_t id, float minX, float minY, float maxX, float maxY) {
    if (elems->count >= elems->capacity) {
        if (!elements_grow(elems)) return false;
    }
    int i = elems->count;
    elems->ids[i]   = id;
    elems->minXs[i] = minX;
    elems->minYs[i] = minY;
    elems->maxXs[i] = maxX;
    elems->maxYs[i] = maxY;
    elems->count++;
    return true;
}

/* Remove by ID — swap-with-last compaction across all 5 SoA arrays. */
static bool elements_remove_by_id(NodeElements* elems, uint64_t id) {
    for (int i = 0; i < elems->count; i++) {
        if (elems->ids[i] == id) {
            int last = elems->count - 1;
            if (i != last) {
                elems->ids[i]   = elems->ids[last];
                elems->minXs[i] = elems->minXs[last];
                elems->minYs[i] = elems->minYs[last];
                elems->maxXs[i] = elems->maxXs[last];
                elems->maxYs[i] = elems->maxYs[last];
            }
            elems->count--;
            return true;
        }
    }
    return false;
}

/* ─── Node pool (contiguous bump allocator) ───────────────────────────── */

static bool pool_ensure_capacity(AABBQuadTree* tree, uint32_t additional) {
    uint32_t needed = tree->pool_size + additional;
    if (needed <= tree->pool_capacity) return true;

    uint32_t new_cap = tree->pool_capacity;
    if (new_cap == 0) new_cap = POOL_INIT_CAP;
    while (new_cap < needed) {
        if (new_cap > UINT32_MAX / 2) return false;
        new_cap *= 2;
    }

    QuadTreeNode* new_pool = (QuadTreeNode*)realloc(
        tree->node_pool, sizeof(QuadTreeNode) * new_cap);
    if (!new_pool) return false;

    tree->node_pool     = new_pool;
    tree->pool_capacity = new_cap;
    return true;
}

static uint32_t pool_alloc(AABBQuadTree* tree) {
    if (!pool_ensure_capacity(tree, 1)) return AABB_QT_NULL_IDX;

    uint32_t idx = tree->pool_size++;
    QuadTreeNode* node = &tree->node_pool[idx];
    node->x = 0; node->y = 0; node->width = 0; node->height = 0;
    node->elements.count    = 0;
    node->elements.capacity = 0;
    node->elements.ids      = NULL;
    node->elements.minXs    = NULL;
    node->elements.minYs    = NULL;
    node->elements.maxXs    = NULL;
    node->elements.maxYs    = NULL;
    for (int c = 0; c < 4; c++) {
        node->child_indices[c] = AABB_QT_NULL_IDX;
    }
    return idx;
}

/* Returns child quadrant (0=NW,1=NE,2=SW,3=SE) that fully contains the AABB,
   or -1 if the AABB straddles split lines. */
static int get_fitting_child(const QuadTreeNode* node,
                             float minX, float minY, float maxX, float maxY) {
    float midX  = node->x + node->width  * 0.5f;
    float midY  = node->y + node->height * 0.5f;
    float halfW = node->width  * 0.5f;
    float halfH = node->height * 0.5f;

    if (aabb_contains(node->x, node->y, halfW, halfH, minX, minY, maxX, maxY))
        return 0; /* NW */
    if (aabb_contains(midX, node->y, halfW, halfH, minX, minY, maxX, maxY))
        return 1; /* NE */
    if (aabb_contains(node->x, midY, halfW, halfH, minX, minY, maxX, maxY))
        return 2; /* SW */
    if (aabb_contains(midX, midY, halfW, halfH, minX, minY, maxX, maxY))
        return 3; /* SE */

    return -1; /* straddles split lines */
}

/* ─── SIMD-accelerated batch AABB intersection ─────────────────────────── */

#if defined(AABB_QT_HAS_SSE2)

/* Process 4 elements at elems[base] against query AABB.
   Returns 4-bit mask: bit i set iff elems[base+i] intersects. */
static inline uint32_t soa_intersect_4way(const NodeElements* elems, int base,
                                          float qminx, float qminy,
                                          float qmaxx, float qmaxy) {
    __m128 qx1 = _mm_set1_ps(qminx);
    __m128 qy1 = _mm_set1_ps(qminy);
    __m128 qx2 = _mm_set1_ps(qmaxx);
    __m128 qy2 = _mm_set1_ps(qmaxy);

    __m128 ex1 = _mm_loadu_ps(&elems->minXs[base]);
    __m128 ey1 = _mm_loadu_ps(&elems->minYs[base]);
    __m128 ex2 = _mm_loadu_ps(&elems->maxXs[base]);
    __m128 ey2 = _mm_loadu_ps(&elems->maxYs[base]);

    /* AABB intersect: ex1<=qx2 && ex2>=qx1 && ey1<=qy2 && ey2>=qy1 */
    __m128 c1 = _mm_cmple_ps(ex1, qx2);
    __m128 c2 = _mm_cmpge_ps(ex2, qx1);
    __m128 c3 = _mm_cmple_ps(ey1, qy2);
    __m128 c4 = _mm_cmpge_ps(ey2, qy1);

    __m128 res = _mm_and_ps(_mm_and_ps(c1, c2), _mm_and_ps(c3, c4));
    return (uint32_t)_mm_movemask_ps(res);
}

#define AABB_QT_SIMD_WIDTH  4
#define AABB_QT_SIMD_TAIL(i, count)  ((i) + 3 < (count))

#elif defined(AABB_QT_HAS_NEON)

static inline uint32_t soa_intersect_4way(const NodeElements* elems, int base,
                                          float qminx, float qminy,
                                          float qmaxx, float qmaxy) {
    float32x4_t qx1 = vdupq_n_f32(qminx);
    float32x4_t qy1 = vdupq_n_f32(qminy);
    float32x4_t qx2 = vdupq_n_f32(qmaxx);
    float32x4_t qy2 = vdupq_n_f32(qmaxy);

    float32x4_t ex1 = vld1q_f32(&elems->minXs[base]);
    float32x4_t ey1 = vld1q_f32(&elems->minYs[base]);
    float32x4_t ex2 = vld1q_f32(&elems->maxXs[base]);
    float32x4_t ey2 = vld1q_f32(&elems->maxYs[base]);

    uint32x4_t c1 = vcleq_f32(ex1, qx2);
    uint32x4_t c2 = vcgeq_f32(ex2, qx1);
    uint32x4_t c3 = vcleq_f32(ey1, qy2);
    uint32x4_t c4 = vcgeq_f32(ey2, qy1);

    uint32x4_t res = vandq_u32(vandq_u32(c1, c2), vandq_u32(c3, c4));

    /* NEON has no native movemask; shift sign bits down and store. */
    uint32x4_t shifted = vshrq_n_u32(res, 31);
#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
    _Alignas(16) uint32_t bits[4];
#else
    __attribute__((aligned(16))) uint32_t bits[4];
#endif
    vst1q_u32(bits, shifted);
    return bits[0] | (bits[1] << 1) | (bits[2] << 2) | (bits[3] << 3);
}

#define AABB_QT_SIMD_WIDTH  4
#define AABB_QT_SIMD_TAIL(i, count)  ((i) + 3 < (count))

#else
/* Scalar fallback — unused, kept for compilation. */
#define AABB_QT_SIMD_WIDTH 1
#define AABB_QT_SIMD_TAIL(i, count)  (false)
static inline uint32_t soa_intersect_4way(const NodeElements* elems, int base,
                                          float qminx, float qminy,
                                          float qmaxx, float qmaxy) {
    (void)elems; (void)base; (void)qminx; (void)qminy; (void)qmaxx; (void)qmaxy;
    return 0;
}

#endif /* SIMD selection */

/* ─── count-trailing-zeros ────────────────────────────────────────────── */

#if defined(__GNUC__) || defined(__clang__)
  #define AABB_CTZ(x)  ((int)__builtin_ctz(x))
#elif defined(_MSC_VER)
  #include <intrin.h>
  #define AABB_CTZ(x)  ({ unsigned long _idx; _BitScanForward(&_idx, (unsigned long)(x)); (int)_idx; })
#else
  static inline int aabb_ctz_fallback(uint32_t x) {
      int n = 0;
      if (!(x & 0xFFFF)) { n += 16; x >>= 16; }
      if (!(x & 0x00FF)) { n +=  8; x >>=  8; }
      if (!(x & 0x000F)) { n +=  4; x >>=  4; }
      if (!(x & 0x0003)) { n +=  2; x >>=  2; }
      if (!(x & 0x0001)) { n +=  1; }
      return n;
  }
  #define AABB_CTZ(x)  aabb_ctz_fallback((uint32_t)(x))
#endif

/* ─── Split and redistribute ──────────────────────────────────────────── */

static void split_and_redistribute(AABBQuadTree* tree, uint32_t ni,
                                   int maxElements, int maxDepth, int depth);

static void split_and_redistribute(AABBQuadTree* tree, uint32_t ni,
                                   int maxElements, int maxDepth, int depth) {
    if (tree->node_pool[ni].child_indices[0] != AABB_QT_NULL_IDX) return;
    if (tree->node_pool[ni].elements.count <= maxElements) return;
    if (depth >= maxDepth) return;

    /* Pre-grow pool so the 4 child allocs are pointer-stable. */
    if (!pool_ensure_capacity(tree, 4)) return;

    float nx = tree->node_pool[ni].x;
    float ny = tree->node_pool[ni].y;
    float halfW = tree->node_pool[ni].width  * 0.5f;
    float halfH = tree->node_pool[ni].height * 0.5f;

    uint32_t c0 = pool_alloc(tree);
    uint32_t c1 = pool_alloc(tree);
    uint32_t c2 = pool_alloc(tree);
    uint32_t c3 = pool_alloc(tree);

    if (c0 == AABB_QT_NULL_IDX || c1 == AABB_QT_NULL_IDX ||
        c2 == AABB_QT_NULL_IDX || c3 == AABB_QT_NULL_IDX) return;

    tree->node_pool[c0].x = nx;          tree->node_pool[c0].y = ny;
    tree->node_pool[c0].width = halfW;   tree->node_pool[c0].height = halfH;

    tree->node_pool[c1].x = nx + halfW;  tree->node_pool[c1].y = ny;
    tree->node_pool[c1].width = halfW;   tree->node_pool[c1].height = halfH;

    tree->node_pool[c2].x = nx;          tree->node_pool[c2].y = ny + halfH;
    tree->node_pool[c2].width = halfW;   tree->node_pool[c2].height = halfH;

    tree->node_pool[c3].x = nx + halfW;  tree->node_pool[c3].y = ny + halfH;
    tree->node_pool[c3].width = halfW;   tree->node_pool[c3].height = halfH;

    if (!elements_init(&tree->node_pool[c0].elements)) goto _split_cleanup;
    if (!elements_init(&tree->node_pool[c1].elements)) goto _split_cleanup_c1;
    if (!elements_init(&tree->node_pool[c2].elements)) goto _split_cleanup_c2;
    if (!elements_init(&tree->node_pool[c3].elements)) goto _split_cleanup_c3;

    tree->node_pool[ni].child_indices[0] = c0;
    tree->node_pool[ni].child_indices[1] = c1;
    tree->node_pool[ni].child_indices[2] = c2;
    tree->node_pool[ni].child_indices[3] = c3;

    /* Redistribute existing elements into children. */
    int writeIdx = 0;
    int elemCount = tree->node_pool[ni].elements.count;

    for (int i = 0; i < elemCount; i++) {
        uint64_t eid   = tree->node_pool[ni].elements.ids[i];
        float    eminx = tree->node_pool[ni].elements.minXs[i];
        float    eminy = tree->node_pool[ni].elements.minYs[i];
        float    emaxx = tree->node_pool[ni].elements.maxXs[i];
        float    emaxy = tree->node_pool[ni].elements.maxYs[i];

        int childIdx = get_fitting_child(&tree->node_pool[ni],
                                         eminx, eminy, emaxx, emaxy);
        if (childIdx >= 0) {
            /* elements_add may realloc child arrays but never the node pool. */
            if (!elements_add(&tree->node_pool[tree->node_pool[ni].child_indices[childIdx]].elements,
                             eid, eminx, eminy, emaxx, emaxy)) {
                /* OOM in child — keep in parent as if straddling. */
                if (writeIdx != i) {
                    tree->node_pool[ni].elements.ids[writeIdx]   = eid;
                    tree->node_pool[ni].elements.minXs[writeIdx] = eminx;
                    tree->node_pool[ni].elements.minYs[writeIdx] = eminy;
                    tree->node_pool[ni].elements.maxXs[writeIdx] = emaxx;
                    tree->node_pool[ni].elements.maxYs[writeIdx] = emaxy;
                }
                writeIdx++;
            }
        } else {
            /* Straddling — keep in parent. */
            if (writeIdx != i) {
                tree->node_pool[ni].elements.ids[writeIdx]   = eid;
                tree->node_pool[ni].elements.minXs[writeIdx] = eminx;
                tree->node_pool[ni].elements.minYs[writeIdx] = eminy;
                tree->node_pool[ni].elements.maxXs[writeIdx] = emaxx;
                tree->node_pool[ni].elements.maxYs[writeIdx] = emaxy;
            }
            writeIdx++;
        }
    }
    tree->node_pool[ni].elements.count = writeIdx;

    /* Recurse into children — read indices before recursion (pool may grow). */
    int nextDepth = depth + 1;
    if (nextDepth < maxDepth) {
        uint32_t child[4];
        child[0] = tree->node_pool[ni].child_indices[0];
        child[1] = tree->node_pool[ni].child_indices[1];
        child[2] = tree->node_pool[ni].child_indices[2];
        child[3] = tree->node_pool[ni].child_indices[3];

        for (int c = 0; c < 4; c++) {
            split_and_redistribute(tree, child[c], maxElements, maxDepth, nextDepth);
        }
    }
    return;

_split_cleanup_c3:
    elements_destroy(&tree->node_pool[c3].elements);
_split_cleanup_c2:
    elements_destroy(&tree->node_pool[c2].elements);
_split_cleanup_c1:
    elements_destroy(&tree->node_pool[c1].elements);
_split_cleanup:
    elements_destroy(&tree->node_pool[c0].elements);
    return;
}

/* Recursive insert. Never caches a local node pointer — all access through
   tree->node_pool[ni] directly. If a child accepts the element we stop;
   otherwise it stays in the current node and may trigger a split. */
static bool insert_recursive(AABBQuadTree* tree, uint32_t ni,
                             uint64_t id,
                             float minX, float minY, float maxX, float maxY,
                             int maxElements, int maxDepth, int depth) {
    /* Try to descend into a fitting child. */
    if (tree->node_pool[ni].child_indices[0] != AABB_QT_NULL_IDX) {
        int childIdx = get_fitting_child(&tree->node_pool[ni],
                                         minX, minY, maxX, maxY);
        if (childIdx >= 0) {
            uint32_t ci = tree->node_pool[ni].child_indices[childIdx];
            if (insert_recursive(tree, ci, id, minX, minY, maxX, maxY,
                                 maxElements, maxDepth, depth + 1))
                return true;
            /* Child insert failed (e.g. OOM) — fall through to store locally. */
        }
    }

    if (!elements_add(&tree->node_pool[ni].elements, id, minX, minY, maxX, maxY))
        return false;

    split_and_redistribute(tree, ni, maxElements, maxDepth, depth);
    return true;
}

static bool remove_recursive(AABBQuadTree* tree, uint32_t ni,
                             uint64_t id,
                             float minX, float minY, float maxX, float maxY) {
    if (ni == AABB_QT_NULL_IDX) return false;

    if (tree->node_pool[ni].child_indices[0] != AABB_QT_NULL_IDX) {
        int childIdx = get_fitting_child(&tree->node_pool[ni],
                                         minX, minY, maxX, maxY);
        if (childIdx >= 0) {
            uint32_t ci = tree->node_pool[ni].child_indices[childIdx];
            if (remove_recursive(tree, ci, id, minX, minY, maxX, maxY))
                return true;
        }
    }

    return elements_remove_by_id(&tree->node_pool[ni].elements, id);
}

/* When bit_mask==0, all intersecting elements pass (pure range query). */
static void query_recursive_internal(const AABBQuadTree* tree, uint32_t ni,
                                     float qMinX, float qMinY,
                                     float qMaxX, float qMaxY,
                                     int bit_off, uint64_t bit_mask, uint64_t bit_val,
                                     uint64_t* outIds, int maxResults,
                                     int* resultCount) {
    if (ni == AABB_QT_NULL_IDX || *resultCount >= maxResults) return;

    const QuadTreeNode* node = &tree->node_pool[ni];

    /* Coarse cull: node bbox vs query bbox. */
    if (!aabb_intersects(node->x, node->y,
                         node->x + node->width,
                         node->y + node->height,
                         qMinX, qMinY, qMaxX, qMaxY))
        return;

    int i = 0;
    int n = node->elements.count;

#if defined(AABB_QT_HAS_SSE2) || defined(AABB_QT_HAS_NEON)
    /* SIMD 4-way batch */
    for (; AABB_QT_SIMD_TAIL(i, n) && *resultCount < maxResults; i += AABB_QT_SIMD_WIDTH) {
        uint32_t mask = soa_intersect_4way(&node->elements, i,
                                           qMinX, qMinY, qMaxX, qMaxY);
        while (mask && *resultCount < maxResults) {
            int bit = AABB_CTZ(mask);
            uint64_t eid = node->elements.ids[i + bit];
            bool pass = true;
            if (bit_mask != 0) {
                pass = (((eid >> bit_off) & bit_mask) == bit_val);
            }
            if (pass) {
                outIds[(*resultCount)++] = eid;
            }
            mask &= mask - 1; /* clear lowest set bit */
        }
    }
#endif

    /* Scalar tail (or full scalar path when no SIMD). */
    for (; i < n && *resultCount < maxResults; i++) {
        if (aabb_intersects(node->elements.minXs[i], node->elements.minYs[i],
                            node->elements.maxXs[i], node->elements.maxYs[i],
                            qMinX, qMinY, qMaxX, qMaxY)) {
            uint64_t eid = node->elements.ids[i];
            bool pass = true;
            if (bit_mask != 0) {
                pass = (((eid >> bit_off) & bit_mask) == bit_val);
            }
            if (pass) {
                outIds[(*resultCount)++] = eid;
            }
        }
    }

    for (int c = 0; c < 4; c++) {
        uint32_t ci = node->child_indices[c];
        if (ci != AABB_QT_NULL_IDX) {
            query_recursive_internal(tree, ci,
                                     qMinX, qMinY, qMaxX, qMaxY,
                                     bit_off, bit_mask, bit_val,
                                     outIds, maxResults, resultCount);
        }
    }
}

AABBQuadTree* aabb_quadtree_create(float x, float y, float width, float height,
                                   int maxElements, int maxDepth) {
    if (width <= 0.0f || height <= 0.0f) return NULL;
    if (maxElements < 1) return NULL;
    if (maxDepth < 0)    return NULL;

    AABBQuadTree* tree = (AABBQuadTree*)malloc(sizeof(AABBQuadTree));
    if (!tree) return NULL;

    tree->node_pool     = NULL;
    tree->pool_capacity = 0;
    tree->pool_size     = 0;
    tree->root_index    = AABB_QT_NULL_IDX;
    tree->maxElements   = maxElements;
    tree->maxDepth      = maxDepth;
    tree->totalElements = 0;

    uint32_t ri = pool_alloc(tree);
    if (ri == AABB_QT_NULL_IDX) {
        free(tree);
        return NULL;
    }
    tree->root_index = ri;

    QuadTreeNode* root = &tree->node_pool[ri];
    root->x      = x;
    root->y      = y;
    root->width  = width;
    root->height = height;
    if (!elements_init(&root->elements)) {
        elements_destroy(&root->elements);
        free(tree->node_pool);
        free(tree);
        return NULL;
    }

    return tree;
}

void aabb_quadtree_destroy(AABBQuadTree* tree) {
    if (!tree) return;

    for (uint32_t i = 0; i < tree->pool_size; i++) {
        elements_destroy(&tree->node_pool[i].elements);
    }

    free(tree->node_pool);
    tree->node_pool     = NULL;
    tree->pool_capacity = 0;
    tree->pool_size     = 0;
    tree->root_index    = AABB_QT_NULL_IDX;
    tree->totalElements = 0;

    free(tree);
}

bool aabb_quadtree_insert(AABBQuadTree* tree,
                          uint64_t id,
                          float minX, float minY, float maxX, float maxY) {
    if (!tree || tree->root_index == AABB_QT_NULL_IDX) return false;
    /* NaN-safe: !(min<=max) rejects NaN (<= returns false when either operand is NaN). */
    if (!(minX <= maxX) || !(minY <= maxY)) return false;

    if (!insert_recursive(tree, tree->root_index,
                          id, minX, minY, maxX, maxY,
                          tree->maxElements, tree->maxDepth, 0))
        return false;

    tree->totalElements++;
    return true;
}

bool aabb_quadtree_remove(AABBQuadTree* tree,
                          uint64_t id,
                          float minX, float minY, float maxX, float maxY) {
    if (!tree || tree->root_index == AABB_QT_NULL_IDX) return false;
    if (!(minX <= maxX) || !(minY <= maxY)) return false;

    if (remove_recursive(tree, tree->root_index,
                         id, minX, minY, maxX, maxY)) {
        tree->totalElements--;
        return true;
    }
    return false;
}

int aabb_quadtree_query_range(AABBQuadTree* tree,
                              float qMinX, float qMinY, float qMaxX, float qMaxY,
                              uint64_t* outIds, int maxResults) {
    if (!tree || tree->root_index == AABB_QT_NULL_IDX || !outIds || maxResults <= 0)
        return 0;

    int resultCount = 0;
    query_recursive_internal(tree, tree->root_index,
                             qMinX, qMinY, qMaxX, qMaxY,
                             0, 0, 0,
                             outIds, maxResults, &resultCount);
    return resultCount;
}

int aabb_quadtree_query_predicate_bits(AABBQuadTree* tree,
                                       float qMinX, float qMinY, float qMaxX, float qMaxY,
                                       int bit_offset, uint64_t bit_mask, uint64_t expected_value,
                                       uint64_t* outIds, int maxResults) {
    if (!tree || tree->root_index == AABB_QT_NULL_IDX || !outIds || maxResults <= 0)
        return 0;
    if (bit_mask == 0) return 0;
    if (bit_offset < 0 || bit_offset > 63) return 0;

    int resultCount = 0;
    query_recursive_internal(tree, tree->root_index,
                             qMinX, qMinY, qMaxX, qMaxY,
                             bit_offset, bit_mask, expected_value,
                             outIds, maxResults, &resultCount);
    return resultCount;
}

bool aabb_quadtree_optimize(AABBQuadTree* tree) {
    if (!tree || tree->root_index == AABB_QT_NULL_IDX) return false;
    if (tree->totalElements == 0) return false;

    int count = (int)tree->totalElements;

    /* Snapshot all live elements. */
    struct {
        uint64_t id;
        float minX, minY, maxX, maxY;
    } *snapshots = (void*)malloc((size_t)count * sizeof(*snapshots));
    if (!snapshots) return false;

    int idx = 0;
    for (uint32_t ni = 0; ni < tree->pool_size && idx < count; ni++) {
        const QuadTreeNode* node = &tree->node_pool[ni];
        for (int i = 0; i < node->elements.count && idx < count; i++) {
            snapshots[idx].id   = node->elements.ids[i];
            snapshots[idx].minX = node->elements.minXs[i];
            snapshots[idx].minY = node->elements.minYs[i];
            snapshots[idx].maxX = node->elements.maxXs[i];
            snapshots[idx].maxY = node->elements.maxYs[i];
            idx++;
        }
    }

    int actual_count = idx;

    /* Save config and old pool for rollback on failure. */
    float rootX = tree->node_pool[tree->root_index].x;
    float rootY = tree->node_pool[tree->root_index].y;
    float rootW = tree->node_pool[tree->root_index].width;
    float rootH = tree->node_pool[tree->root_index].height;
    int   maxE  = tree->maxElements;
    int   maxD  = tree->maxDepth;

    QuadTreeNode* old_pool     = tree->node_pool;
    uint32_t      old_capacity = tree->pool_capacity;
    uint32_t      old_size     = tree->pool_size;
    uint32_t      old_root     = tree->root_index;
    int           old_total    = (int)tree->totalElements;

    /* Initialize fresh pool. */
    tree->node_pool     = NULL;
    tree->pool_capacity = 0;
    tree->pool_size     = 0;
    tree->root_index    = AABB_QT_NULL_IDX;
    tree->totalElements = 0;
    tree->maxElements   = maxE;
    tree->maxDepth      = maxD;

    uint32_t ri = pool_alloc(tree);
    if (ri == AABB_QT_NULL_IDX) goto _rollback;

    tree->root_index = ri;
    tree->node_pool[ri].x      = rootX;
    tree->node_pool[ri].y      = rootY;
    tree->node_pool[ri].width  = rootW;
    tree->node_pool[ri].height = rootH;

    if (!elements_init(&tree->node_pool[ri].elements)) goto _rollback;

    /* Reinsert all snapshots into the new pool. */
    bool all_ok = true;
    for (int i = 0; i < actual_count; i++) {
        if (!aabb_quadtree_insert(tree,
                                  snapshots[i].id,
                                  snapshots[i].minX, snapshots[i].minY,
                                  snapshots[i].maxX, snapshots[i].maxY)) {
            all_ok = false;
            break;
        }
    }

    if (all_ok) {
        /* Destroy old pool, keep new one. */
        for (uint32_t i = 0; i < old_size; i++) {
            elements_destroy(&old_pool[i].elements);
        }
        free(old_pool);
        free(snapshots);
        return true;
    }

_rollback:
    /* New pool failed — destroy it and restore the old one. */
    for (uint32_t i = 0; i < tree->pool_size; i++) {
        elements_destroy(&tree->node_pool[i].elements);
    }
    free(tree->node_pool);

    tree->node_pool     = old_pool;
    tree->pool_capacity = old_capacity;
    tree->pool_size     = old_size;
    tree->root_index    = old_root;
    tree->totalElements = old_total;
    tree->maxElements   = maxE;
    tree->maxDepth      = maxD;

    free(snapshots);
    return false;
}

/* Statistics */

int aabb_quadtree_get_total_elements(const AABBQuadTree* tree) {
    if (!tree) return 0;
    return tree->totalElements;
}

uint32_t aabb_quadtree_get_node_count(const AABBQuadTree* tree) {
    if (!tree) return 0;
    return tree->pool_size;
}

size_t aabb_quadtree_get_pool_memory(const AABBQuadTree* tree) {
    if (!tree) return 0;
    size_t total = sizeof(QuadTreeNode) * tree->pool_capacity;
    for (uint32_t i = 0; i < tree->pool_size; i++) {
        const NodeElements* elems = &tree->node_pool[i].elements;
        total += sizeof(uint64_t) * (size_t)elems->capacity;
        total += sizeof(float)    * (size_t)elems->capacity * (size_t)4;
    }
    return total;
}
