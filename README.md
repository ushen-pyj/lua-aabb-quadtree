# aabb-quadtree — Lua 使用手册

基于 AABB 的四叉树空间索引，纯 C 实现，通过 `require("aabb_quadtree")` 加载。适用于游戏中的碰撞检测、视野裁剪、雷达扫描等高频空间查询场景。

## 构建

```bash
make              # 生成 aabb_quadtree.so
make LUA_VERSION=5.3   # 指定 Lua 版本
make test         # 运行全部测试
```

生成物 `aabb_quadtree.so` 即可被 Lua 加载。

---

## 加载模块

```lua
local qtree = require("aabb_quadtree")
```

---

## API 参考

### `qtree.new(x, y, width, height, maxElements, maxDepth)`

创建一个新的四叉树实例。

| 参数 | 类型 | 含义 |
|------|------|------|
| `x` | number | 根节点区域的左上角 X 坐标 |
| `y` | number | 根节点区域的左上角 Y 坐标 |
| `width` | number | 根节点区域的宽度 |
| `height` | number | 根节点区域的高度 |
| `maxElements` | integer | 单个节点容纳元素数量的上限。超过此值且未达到最大深度时触发分裂 |
| `maxDepth` | integer | 树的最大深度。达到此深度后即使 `maxElements` 也满不再分裂 |

- **返回值**: 四叉树 userdata 对象。
- 当参数非法或内存分配失败时抛出 Lua error。

```lua
-- 世界坐标 (0,0) ~ (10000,10000)，每个节点最多 8 个元素，最多 10 层
local tree = qtree.new(0, 0, 10000, 10000, 8, 10)
```

---

### `tree:insert(id, minX, minY, maxX, maxY)`

向树中插入一个元素的 AABB 包围盒。

| 参数 | 类型 | 含义 |
|------|------|------|
| `id` | integer | 元素唯一标识（uint64_t 范围），建议使用位打包编码（见下文） |
| `minX` | number | 包围盒最小 X 坐标 |
| `minY` | number | 包围盒最小 Y 坐标 |
| `maxX` | number | 包围盒最大 X 坐标 |
| `maxY` | number | 包围盒最大 Y 坐标 |

- **返回值**: `true` 插入成功，`false` 表示插入失败（参数无效或内存不足）。

```lua
tree:insert(entity_id, entity.x, entity.y, entity.x + entity.w, entity.y + entity.h)
```

> **注意**: 同一个 `id` 不可以重复插入。如果已存在相同 `id` 的元素，需要先 `remove` 再 `insert`。

---

### `tree:remove(id, minX, minY, maxX, maxY)`

从树中移除一个元素。

| 参数 | 类型 | 含义 |
|------|------|------|
| `id` | integer | 要移除的元素 ID |
| `minX` | number | 包围盒最小 X 坐标（需与插入时一致，用于定位元素所在节点） |
| `minY` | number | 包围盒最小 Y 坐标 |
| `maxX` | number | 包围盒最大 X 坐标 |
| `maxY` | number | 包围盒最大 Y 坐标 |

- **返回值**: `true` 找到并移除，`false` 未找到该元素。

> **注意**: 移除操作采用"懒收缩"策略——只删除元素，不合并空子节点。节点池不会被释放，以节省高频删除-重新插入场景下的反复分配开销。定期调用 `optimize()` 进行压缩。

---

### `tree:query_range(minX, minY, maxX, maxY)`

范围查询，返回与查询矩形相交的所有元素 ID。

| 参数 | 类型 | 含义 |
|------|------|------|
| `minX` | number | 查询矩形的最小 X 坐标 |
| `minY` | number | 查询矩形的最小 Y 坐标 |
| `maxX` | number | 查询矩形的最大 X 坐标 |
| `maxY` | number | 查询矩形的最大 Y 坐标 |

- **返回值**: `table` — 包含所有匹配元素 ID 的数组（1-indexed），如 `{42, 107, 333}`。
- 每次调用会**创建新的 Lua table**，产生 GC 压力。高频查询（雷达、碰撞）请使用 `query_range_reuse`。

```lua
local ids = tree:query_range(camera.minX, camera.minY, camera.maxX, camera.maxY)
for _, id in ipairs(ids) do
    -- 处理可见实体
end
```

---

### `tree:query_range_reuse(minX, minY, maxX, maxY, reuseTable)`

零 GC 范围查询——将结果填入调用方预先创建的表中，不产生新对象。

| 参数 | 类型 | 含义 |
|------|------|------|
| `minX` | number | 查询矩形的最小 X 坐标 |
| `minY` | number | 查询矩形的最小 Y 坐标 |
| `maxX` | number | 查询矩形的最大 X 坐标 |
| `maxY` | number | 查询矩形的最大 Y 坐标 |
| `reuseTable` | table | 复用表，旧内容会被清空并填入本次查询结果 |

- **返回值**: `integer` — 匹配元素的个数。
- `reuseTable` 的数组部分会被重写：`reuseTable[1]` ~ `reuseTable[count]` 为本次结果 ID，`reuseTable[count+1]` 及之后被置为 `nil`。

```lua
-- 初始化一次

local radar_reuse = {}

-- 每帧调用，不产生 GC 垃圾
local count = tree:query_range_reuse(cx - r, cy - r, cx + r, cy + r, radar_reuse)
for i = 1, count do
    process_enemy(radar_reuse[i])
end
```

---

### `tree:query_predicate_bits(minX, minY, maxX, maxY, bitOffset, bitMask, expectedValue)`

带 ID 位过滤的范围查询。过滤逻辑在 C 层完成，零 Lua 回调开销。

**过滤规则**: 只返回满足 `((id >> bitOffset) & bitMask) == expectedValue` 的元素。

| 参数 | 类型 | 含义 |
|------|------|------|
| `minX` | number | 查询矩形的最小 X 坐标 |
| `minY` | number | 查询矩形的最小 Y 坐标 |
| `maxX` | number | 查询矩形的最大 X 坐标 |
| `maxY` | number | 查询矩形的最大 Y 坐标 |
| `bitOffset` | integer | ID 中目标字段的起始位（从 0 开始） |
| `bitMask` | integer | 目标字段的位掩码 |
| `expectedValue` | integer | 期望匹配的值 |

- **返回值**: `table` — 满足空间 + 位过滤条件的元素 ID 数组。

```lua
-- 查询范围内所有怪物（entity_type=1 位于 bits 0~7）
local monsters = tree:query_predicate_bits(
    rx, ry, rx + rw, ry + rh,
    0,      -- bitOffset: entity_type 从 bit 0 开始
    0xFF,   -- bitMask:   占 8 bits
    1)      -- expected:  1 = monster

-- 查询范围内联盟 ID = 7 的所有实体（alliance_id 位于 bits 8~31）
local ally = tree:query_predicate_bits(0, 0, 5000, 5000, 8, 0xFFFFFF, 7)
```

---

### `tree:query_predicate_bits_reuse(minX, minY, maxX, maxY, bitOffset, bitMask, expectedValue, reuseTable)`

零 GC 版本的位过滤范围查询。

| 参数 | 类型 | 含义 |
|------|------|------|
| `minX, minY, maxX, maxY` | number | 查询矩形（同上） |
| `bitOffset` | integer | ID 中目标字段的起始位 |
| `bitMask` | integer | 目标字段的位掩码 |
| `expectedValue` | integer | 期望匹配的值 |
| `reuseTable` | table | 复用表，旧内容会被清空 |

- **返回值**: `integer` — 匹配元素的个数。

```lua
local reuse = {}
local count = tree:query_predicate_bits_reuse(
    rx, ry, rx + rw, ry + rh,
    0, 0xFF, 1,    -- 只要怪物
    reuse
)
```

---

### `tree:optimize()`

重建整棵树，压缩节点池。适用于大量元素被移除后的内存回收。

- **返回值**: `true` 重建成功，`false` 表示无需压缩（树为空或无变化）。

> **使用建议**: 不要在每帧调用。每隔几秒或树中元素数大幅下降时调用一次。

```lua
-- 经历一次大战后，战场实体大幅减少
if tree:total_elements() < previous_count * 0.5 then
    tree:optimize()
end
```

---

### `tree:total_elements()`

返回当前树中的元素总数。

```lua
print(tree:total_elements())  --> 1024
```

---

### `tree:node_count()`

返回当前树中的节点总数（含根节点）。

```lua
print(tree:node_count())  --> 37
```

---

### `tree:pool_memory()`

返回节点池当前占用的内存字节数。

```lua
print(string.format("四叉树占用 %.1f KB", tree:pool_memory() / 1024))
```

---

## ID 位打包（Bit-Packing）设计

`uint64_t` 的 `id` 可以承载丰富的元数据，无需额外查表即可在 C 层完成过滤。推荐方案（适用于 SLG 游戏）：

```
Bit 0 ~ 7   (8 bits):  实体类型  (0=士兵, 1=怪物, 2=旗帜, 3=城堡, ...)
Bit 8 ~ 31 (24 bits):  联盟 ID
Bit 32 ~ 63 (32 bits): 实体短 ID
```

**Lua 端打包函数**:

```lua
local function pack_id(entity_type, alliance_id, entity_id)
    return ((entity_id   & 0xFFFFFFFF) << 32)
         | ((alliance_id & 0xFFFFFF)   << 8)
         | (entity_type  & 0xFF)
end

-- 使用
local id = pack_id(TYPE_MONSTER, my_alliance, next_uid())
tree:insert(id, x, y, x + w, y + h)
```

**查询时按字段过滤**:

```lua
-- 雷达范围内所有怪物
tree:query_predicate_bits(radar_x, radar_y, radar_x + r, radar_y + r,
                          0, 0xFF, TYPE_MONSTER)

-- 视野内所有敌对联盟实体
tree:query_predicate_bits(vx, vy, vx + vw, vy + vh,
                          8, 0xFFFFFF, enemy_alliance_id)

-- 按短 ID 精确查找某个实体
tree:query_predicate_bits(0, 0, MAP_W, MAP_H,
                          32, 0xFFFFFFFF, target_short_id)
```

---

## GC 与生命周期

- 四叉树对象在 Lua 端被 GC 回收时，自动调用 `__gc` 释放 C 层内存，**无需手动 destroy**。
- 唯一需要关注的是高频查询产生的 table 垃圾——请使用 `_reuse` 系列方法消除。

---

## 查询方法选择指南

| 场景 | 推荐方法 | 原因 |
|------|---------|------|
| 编辑器框选、客户端裁剪 | `query_range` | 低频，简单直接 |
| AI 感知、技能范围（每帧） | `query_range_reuse` | 零 GC |
| 雷达扫描 + 实体类型过滤 | `query_predicate_bits_reuse` | 零 GC + C 层过滤 |
| 雷达扫描 + 联盟过滤 | `query_predicate_bits_reuse` | 同上 |

---

## 完整示例

```lua
local qtree = require("aabb_quadtree")

-- 1. 创建世界级四叉树
local TYPES = { SOLDIER = 0, MONSTER = 1, FLAG = 2 }
local function pack(etype, ally, uid)
    return ((uid & 0xFFFFFFFF) << 32) | ((ally & 0xFFFFFF) << 8) | (etype & 0xFF)
end

local tree = qtree.new(0, 0, 10240, 10240, 8, 12)

-- 2. 插入实体
tree:insert(pack(TYPES.MONSTER, 2, 1001), 500, 600, 510, 615)
tree:insert(pack(TYPES.SOLDIER, 1, 2001), 800, 900, 812, 920)
tree:insert(pack(TYPES.FLAG,    1, 3001), 120, 340, 135, 360)

-- 3. 零 GC 雷达扫描（只搜怪物）
local reuse = {}
local RADAR_R = 300
local count = tree:query_predicate_bits_reuse(
    490, 590, 490 + RADAR_R, 590 + RADAR_R,
    0, 0xFF, TYPES.MONSTER,
    reuse
)
for i = 1, count do
    print("雷达发现怪物:", reuse[i])
end

-- 4. 实体移动：先移除再插入
tree:remove(pack(TYPES.MONSTER, 2, 1001), 500, 600, 510, 615)
tree:insert(pack(TYPES.MONSTER, 2, 1001), 520, 620, 530, 635)

-- 5. 定期压缩
if tree:total_elements() % 100 == 0 then
    tree:optimize()
end

print(string.format("树状态 — 元素: %d  节点: %d  内存: %d bytes",
    tree:total_elements(), tree:node_count(), tree:pool_memory()))
```
