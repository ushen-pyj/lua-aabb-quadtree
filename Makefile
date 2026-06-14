CC        = gcc
LUA_VERSION ?= 5.4
LUAI       = $(shell pkg-config --cflags lua$(LUA_VERSION) 2>/dev/null || echo "-I/usr/include/lua$(LUA_VERSION)")
LUALIB     = $(shell pkg-config --libs lua$(LUA_VERSION) 2>/dev/null || echo "-llua$(LUA_VERSION)")
LUA_BIN   ?= lua$(LUA_VERSION)

CFLAGS    = -std=c99 -Wall -Wextra -pedantic -O2 -fPIC

ifeq ($(DEBUG),1)
    CFLAGS += -g -O0 -fsanitize=address,undefined
    LDFLAGS_ASAN = -fsanitize=address,undefined
endif

CORE_SRC   = aabb-quadtree.c
CORE_HDR   = aabb-quadtree.h

LUA_SRC    = lua-aabb-quadtree.c
TARGET_SO  = aabb_quadtree.so

TEST_C_SRC = test_core.c
TEST_C_BIN = test_core
TEST_LUA   = test_lua.lua

.PHONY: all clean test test-c test-lua

all: $(TARGET_SO) $(TEST_C_BIN)

$(TARGET_SO): $(CORE_SRC) $(LUA_SRC) $(CORE_HDR)
	$(CC) -shared $(CFLAGS) $(LUAI) $(LDFLAGS_ASAN) -o $@ $(CORE_SRC) $(LUA_SRC) $(LUALIB)

$(TEST_C_BIN): $(TEST_C_SRC) $(CORE_SRC) $(CORE_HDR)
	$(CC) $(CFLAGS) $(LDFLAGS_ASAN) -o $@ $(TEST_C_SRC) $(CORE_SRC) -lm

test: test-c test-lua
	@echo "========================================"
	@echo "  All tests PASSED"
	@echo "========================================"

test-c: $(TEST_C_BIN)
	@echo "── Running C core tests ──"
	./$(TEST_C_BIN)

test-lua: $(TARGET_SO)
	@echo "── Running Lua binding tests ──"
	$(LUA_BIN) $(TEST_LUA)

clean:
	rm -f $(TARGET_SO) $(TEST_C_BIN)
