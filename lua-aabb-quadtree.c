#include <lua.h>
#include <lauxlib.h>
#include <stdlib.h>
#include "aabb-quadtree.h"

#define QUADTREE_METATABLE "LUA_AABB_QUADTREE_MT"

static AABBQuadTree* check_quadtree(lua_State* L, int index) {
    AABBQuadTree** tree_ptr = (AABBQuadTree**)luaL_checkudata(L, index, QUADTREE_METATABLE);
    if (*tree_ptr == NULL) {
        luaL_error(L, "Attempt to use a destroyed or invalid QuadTree.");
    }
    return *tree_ptr;
}

static int l_quadtree_new(lua_State* L) {
    float x           = (float)luaL_checknumber(L, 1);
    float y           = (float)luaL_checknumber(L, 2);
    float width       = (float)luaL_checknumber(L, 3);
    float height      = (float)luaL_checknumber(L, 4);
    int   maxElements = (int)luaL_checkinteger(L, 5);
    int   maxDepth    = (int)luaL_checkinteger(L, 6);

    /* Allocate userdata first — if it fails, no C tree to leak. */
    AABBQuadTree** ud = (AABBQuadTree**)lua_newuserdata(L, sizeof(AABBQuadTree*));

    AABBQuadTree* tree = aabb_quadtree_create(x, y, width, height,
                                              maxElements, maxDepth);
    if (!tree) {
        return luaL_error(L, "Failed to create C QuadTree.");
    }

    *ud = tree;

    luaL_getmetatable(L, QUADTREE_METATABLE);
    lua_setmetatable(L, -2);

    return 1;
}

static int l_quadtree_insert(lua_State* L) {
    AABBQuadTree* tree = check_quadtree(L, 1);
    uint64_t id    = (uint64_t)luaL_checkinteger(L, 2);
    float    minX  = (float)luaL_checknumber(L, 3);
    float    minY  = (float)luaL_checknumber(L, 4);
    float    maxX  = (float)luaL_checknumber(L, 5);
    float    maxY  = (float)luaL_checknumber(L, 6);

    bool ok = aabb_quadtree_insert(tree, id, minX, minY, maxX, maxY);
    lua_pushboolean(L, ok);
    return 1;
}

static int l_quadtree_remove(lua_State* L) {
    AABBQuadTree* tree = check_quadtree(L, 1);
    uint64_t id    = (uint64_t)luaL_checkinteger(L, 2);
    float    minX  = (float)luaL_checknumber(L, 3);
    float    minY  = (float)luaL_checknumber(L, 4);
    float    maxX  = (float)luaL_checknumber(L, 5);
    float    maxY  = (float)luaL_checknumber(L, 6);

    bool ok = aabb_quadtree_remove(tree, id, minX, minY, maxX, maxY);
    lua_pushboolean(L, ok);
    return 1;
}

/*
 * query_range — returns a new table {id1, id2, ...}.
 *
 * GC note: allocates a temp buffer (~totalElements*8 bytes) plus a new result
 * table each call. For high-frequency queries (AI, collision, radar), use
 * query_range_reuse() to eliminate GC pressure.
 */
static int l_quadtree_query_range(lua_State* L) {
    AABBQuadTree* tree = check_quadtree(L, 1);
    float qMinX = (float)luaL_checknumber(L, 2);
    float qMinY = (float)luaL_checknumber(L, 3);
    float qMaxX = (float)luaL_checknumber(L, 4);
    float qMaxY = (float)luaL_checknumber(L, 5);

    int bufSize = tree->totalElements > 0 ? tree->totalElements : 64;
    uint64_t* ids = (uint64_t*)lua_newuserdata(L, sizeof(uint64_t) * (size_t)bufSize);

    int count = aabb_quadtree_query_range(tree, qMinX, qMinY, qMaxX, qMaxY,
                                          ids, bufSize);

    lua_createtable(L, count, 0);
    int table_idx = lua_gettop(L);
    for (int i = 0; i < count; i++) {
        lua_pushinteger(L, (lua_Integer)ids[i]);
        lua_rawseti(L, table_idx, i + 1);
    }

    lua_remove(L, table_idx - 1);
    return 1;
}

/* Zero-GC range query — fills an existing table, returns count. */
static int l_quadtree_query_range_reuse(lua_State* L) {
    AABBQuadTree* tree = check_quadtree(L, 1);
    float qMinX = (float)luaL_checknumber(L, 2);
    float qMinY = (float)luaL_checknumber(L, 3);
    float qMaxX = (float)luaL_checknumber(L, 4);
    float qMaxY = (float)luaL_checknumber(L, 5);
    luaL_checktype(L, 6, LUA_TTABLE);

    int bufSize = tree->totalElements > 0 ? tree->totalElements : 64;
    uint64_t* ids = (uint64_t*)lua_newuserdata(L, sizeof(uint64_t) * (size_t)bufSize);

    int count = aabb_quadtree_query_range(tree, qMinX, qMinY, qMaxX, qMaxY,
                                          ids, bufSize);

    int table_idx = lua_gettop(L) - 1;
    for (int i = 0; i < count; i++) {
        lua_pushinteger(L, (lua_Integer)ids[i]);
        lua_rawseti(L, table_idx, i + 1);
    }

    /* Clear trailing entries when result set shrank. */
    int old_len = (int)luaL_len(L, table_idx);
    if (count < old_len) {
        for (int i = count + 1; i <= old_len; i++) {
            lua_pushnil(L);
            lua_rawseti(L, table_idx, i);
        }
    }

    lua_pop(L, 1);
    lua_pushinteger(L, count);
    return 1;
}

/*
 * Predicate query — returns elements whose ID satisfies:
 *   ((id >> bit_offset) & bit_mask) == expected_value
 *
 * Filtering happens entirely in C during traversal (zero Lua callback overhead).
 *
 * GC note: same allocation pattern as query_range. Use query_predicate_bits_reuse()
 * for high-frequency calls.
 */
static int l_quadtree_query_predicate_bits(lua_State* L) {
    AABBQuadTree* tree = check_quadtree(L, 1);
    float    qMinX    = (float)luaL_checknumber(L, 2);
    float    qMinY    = (float)luaL_checknumber(L, 3);
    float    qMaxX    = (float)luaL_checknumber(L, 4);
    float    qMaxY    = (float)luaL_checknumber(L, 5);
    int      bit_off  = (int)luaL_checkinteger(L, 6);
    uint64_t bit_mask = (uint64_t)luaL_checkinteger(L, 7);
    uint64_t expected = (uint64_t)luaL_checkinteger(L, 8);

    int bufSize = tree->totalElements > 0 ? tree->totalElements : 64;
    uint64_t* ids = (uint64_t*)lua_newuserdata(L, sizeof(uint64_t) * (size_t)bufSize);

    int count = aabb_quadtree_query_predicate_bits(tree,
                        qMinX, qMinY, qMaxX, qMaxY,
                        bit_off, bit_mask, expected,
                        ids, bufSize);

    lua_createtable(L, count, 0);
    int table_idx = lua_gettop(L);
    for (int i = 0; i < count; i++) {
        lua_pushinteger(L, (lua_Integer)ids[i]);
        lua_rawseti(L, table_idx, i + 1);
    }

    lua_remove(L, table_idx - 1);
    return 1;
}

/* Zero-GC predicate query — fills an existing table, returns count. */
static int l_quadtree_query_predicate_bits_reuse(lua_State* L) {
    AABBQuadTree* tree = check_quadtree(L, 1);
    float    qMinX    = (float)luaL_checknumber(L, 2);
    float    qMinY    = (float)luaL_checknumber(L, 3);
    float    qMaxX    = (float)luaL_checknumber(L, 4);
    float    qMaxY    = (float)luaL_checknumber(L, 5);
    int      bit_off  = (int)luaL_checkinteger(L, 6);
    uint64_t bit_mask = (uint64_t)luaL_checkinteger(L, 7);
    uint64_t expected = (uint64_t)luaL_checkinteger(L, 8);
    luaL_checktype(L, 9, LUA_TTABLE);

    int bufSize = tree->totalElements > 0 ? tree->totalElements : 64;
    uint64_t* ids = (uint64_t*)lua_newuserdata(L, sizeof(uint64_t) * (size_t)bufSize);

    int count = aabb_quadtree_query_predicate_bits(tree,
                        qMinX, qMinY, qMaxX, qMaxY,
                        bit_off, bit_mask, expected,
                        ids, bufSize);

    int table_idx = lua_gettop(L) - 1;
    for (int i = 0; i < count; i++) {
        lua_pushinteger(L, (lua_Integer)ids[i]);
        lua_rawseti(L, table_idx, i + 1);
    }

    /* Clear trailing entries when result set shrank. */
    int old_len = (int)luaL_len(L, table_idx);
    if (count < old_len) {
        for (int i = count + 1; i <= old_len; i++) {
            lua_pushnil(L);
            lua_rawseti(L, table_idx, i);
        }
    }

    lua_pop(L, 1);
    lua_pushinteger(L, count);
    return 1;
}

/* Rebuild tree from scratch to compact the node pool. Call periodically. */
static int l_quadtree_optimize(lua_State* L) {
    AABBQuadTree* tree = check_quadtree(L, 1);
    bool ok = aabb_quadtree_optimize(tree);
    lua_pushboolean(L, ok);
    return 1;
}

static int l_quadtree_total_elements(lua_State* L) {
    AABBQuadTree* tree = check_quadtree(L, 1);
    lua_pushinteger(L, (lua_Integer)aabb_quadtree_get_total_elements(tree));
    return 1;
}

static int l_quadtree_node_count(lua_State* L) {
    AABBQuadTree* tree = check_quadtree(L, 1);
    lua_pushinteger(L, (lua_Integer)aabb_quadtree_get_node_count(tree));
    return 1;
}

static int l_quadtree_pool_memory(lua_State* L) {
    AABBQuadTree* tree = check_quadtree(L, 1);
    lua_pushinteger(L, (lua_Integer)aabb_quadtree_get_pool_memory(tree));
    return 1;
}

static int l_quadtree_newindex(lua_State* L) {
    return luaL_error(L, "QuadTree is read-only. Use methods like tree:insert() instead.");
}

static int l_quadtree_gc(lua_State* L) {
    AABBQuadTree** tree_ptr = (AABBQuadTree**)luaL_checkudata(L, 1, QUADTREE_METATABLE);
    if (*tree_ptr) {
        aabb_quadtree_destroy(*tree_ptr);
        *tree_ptr = NULL;
    }
    return 0;
}

static const struct luaL_Reg quadtree_methods[] = {
    {"insert",                        l_quadtree_insert},
    {"remove",                        l_quadtree_remove},
    {"query_range",                   l_quadtree_query_range},
    {"query_range_reuse",             l_quadtree_query_range_reuse},
    {"query_predicate_bits",          l_quadtree_query_predicate_bits},
    {"query_predicate_bits_reuse",    l_quadtree_query_predicate_bits_reuse},
    {"optimize",                      l_quadtree_optimize},
    {"total_elements",                l_quadtree_total_elements},
    {"node_count",                    l_quadtree_node_count},
    {"pool_memory",                   l_quadtree_pool_memory},
    {NULL, NULL}
};

static const struct luaL_Reg quadtree_funcs[] = {
    {"new", l_quadtree_new},
    {NULL, NULL}
};

LUAMOD_API int luaopen_aabb_quadtree(lua_State* L) {
    luaL_newmetatable(L, QUADTREE_METATABLE);

    lua_pushcfunction(L, l_quadtree_gc);
    lua_setfield(L, -2, "__gc");

    lua_pushcfunction(L, l_quadtree_newindex);
    lua_setfield(L, -2, "__newindex");

    lua_pushvalue(L, -1);
    lua_setfield(L, -2, "__index");    /* obj:method() via metatable */

    luaL_setfuncs(L, quadtree_methods, 0);

    lua_pop(L, 1);
    luaL_newlib(L, quadtree_funcs);

    return 1;
}
