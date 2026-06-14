#ifndef AABB_QUADTREE_H
#define AABB_QUADTREE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* SIMD detection */
#if defined(__SSE2__)
  #define AABB_QT_HAS_SSE2 1
#elif (defined(__ARM_NEON) && __ARM_NEON) || defined(__ARM_NEON__)
  #define AABB_QT_HAS_NEON 1
#endif

#define AABB_QT_NULL_IDX  UINT32_MAX   /* sentinel for no child / invalid index */

/* ─── Data structures ─────────────────────────────────────────────────── */

typedef struct {
    uint64_t* ids;
    float*    minXs;
    float*    minYs;
    float*    maxXs;
    float*    maxYs;
    int       count;
    int       capacity;
} NodeElements;

typedef struct QuadTreeNode {
    float       x, y, width, height;
    uint32_t    child_indices[4];    /* NW:0 NE:1 SW:2 SE:3 */
    NodeElements elements;           /* straddling elements */
} QuadTreeNode;

typedef struct {
    QuadTreeNode* node_pool;         /* contiguous node array */
    uint32_t      pool_capacity;
    uint32_t      pool_size;         /* bump-allocated live count */
    uint32_t      root_index;
    int           maxElements;       /* split threshold per node */
    int           maxDepth;          /* root = depth 0 */
    uint32_t      totalElements;
} AABBQuadTree;

/* ═══════════════════════════════════════════════════════════════════════
   Public API
   ═══════════════════════════════════════════════════════════════════════ */

AABBQuadTree* aabb_quadtree_create(float x, float y, float width, float height,
                                   int maxElements, int maxDepth);

void aabb_quadtree_destroy(AABBQuadTree* tree);

bool aabb_quadtree_insert(AABBQuadTree* tree, uint64_t id,
                          float minX, float minY, float maxX, float maxY);

bool aabb_quadtree_remove(AABBQuadTree* tree, uint64_t id,
                          float minX, float minY, float maxX, float maxY);

/**
 * Range query — collects IDs whose AABB intersects the query rect.
 *
 * GC note for Lua binding: this allocates a temp buffer (~totalElements*8 bytes)
 * plus a new result table. For high-frequency queries (AI pathfinding, collision
 * detection, radar scans), use query_range_reuse() instead to eliminate GC pressure.
 */
int  aabb_quadtree_query_range(AABBQuadTree* tree,
                               float qMinX, float qMinY, float qMaxX, float qMaxY,
                               uint64_t* outIds, int maxResults);

/**
 * Predicate query — like query_range, but only returns elements satisfying:
 *   ((id >> bit_offset) & bit_mask) == expected_value
 *
 * Pure-C bitwise filter, zero Lua callback overhead. Ideal for entity-type
 * or alliance filtering in SLG fire-control.
 *
 * GC note: same allocation pattern as query_range. Use query_predicate_bits_reuse()
 * for high-frequency calls.
 */
int  aabb_quadtree_query_predicate_bits(AABBQuadTree* tree,
                                        float qMinX, float qMinY, float qMaxX, float qMaxY,
                                        int bit_offset, uint64_t bit_mask, uint64_t expected_value,
                                        uint64_t* outIds, int maxResults);

/**
 * Rebuild tree from scratch to compact the node pool.
 * Call periodically (e.g. every few seconds), NOT every frame.
 */
bool aabb_quadtree_optimize(AABBQuadTree* tree);

/* Statistics */

int      aabb_quadtree_get_total_elements(const AABBQuadTree* tree);
uint32_t aabb_quadtree_get_node_count(const AABBQuadTree* tree);
size_t   aabb_quadtree_get_pool_memory(const AABBQuadTree* tree);

#ifdef __cplusplus
}
#endif

#endif /* AABB_QUADTREE_H */
