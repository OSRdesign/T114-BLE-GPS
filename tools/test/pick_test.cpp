// Host test of the waypoint picker order (navlink::pickOrder).
#include <stdio.h>
#include <string.h>
#include "navlink.h"

static int g_fail = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); g_fail++; } } while (0)
using namespace navlink;

static void add(WaypointStore &s, uint32_t id, const char *name, double lat, double lon, uint8_t flags = 0)
{
    Waypoint w;
    w.id = id;
    w.lat = (int32_t)(lat * 1e7);
    w.lon = (int32_t)(lon * 1e7);
    w.flags = flags;
    strncpy(w.name, name, 24);
    CHECK(s.put(w) == S_OK);
}

static void names(const WaypointStore &s, const uint16_t *o, size_t n, char out[][25])
{
    for (size_t i = 0; i < n; i++) strcpy(out[i], s.at(o[i])->name);
}

int main()
{
    WaypointStore s;
    uint16_t o[NAVLINK_MAX_WP];
    CHECK(pickOrder(s, false, 0, 0, o, NAVLINK_MAX_WP) == 0);
    add(s, 5, "zulu", 48.0, 2.0);
    add(s, 0x80000002u, "Mark 2", 48.5, 2.5);
    add(s, 6, "Alpha", 49.0, 3.0);
    add(s, 0x80000001u, "Mark 1", 48.6, 2.6);
    add(s, 7, "hidden", 48.0, 2.0, 1);
    add(s, 0x80000009u, "Mark 9", 10.0, 10.0);
    add(s, 8, "bravo", 47.0, 1.0);
    char nm[16][25];
    size_t n = pickOrder(s, false, 0, 0, o, NAVLINK_MAX_WP);
    names(s, o, n, nm);
    CHECK(n == 6);
    // marks newest first, then by name without regard to case; the hidden one is not listed
    CHECK(!strcmp(nm[0], "Mark 9") && !strcmp(nm[1], "Mark 2") && !strcmp(nm[2], "Mark 1"));
    CHECK(!strcmp(nm[3], "Alpha") && !strcmp(nm[4], "bravo") && !strcmp(nm[5], "zulu"));
    // with a position the others are nearest first (marks stay on top, by number)
    n = pickOrder(s, true, 47.1, 1.1, o, NAVLINK_MAX_WP);
    names(s, o, n, nm);
    CHECK(n == 6 && !strcmp(nm[0], "Mark 9") && !strcmp(nm[2], "Mark 1"));
    CHECK(!strcmp(nm[3], "bravo") && !strcmp(nm[4], "zulu") && !strcmp(nm[5], "Alpha"));
    // the capacity limits the list
    n = pickOrder(s, false, 0, 0, o, 2);
    CHECK(n == 2);
    // a full store sorts without trouble
    WaypointStore big;
    for (int i = 0; i < NAVLINK_MAX_WP; i++) {
        char b[25];
        snprintf(b, sizeof b, "wp%03d", (i * 37) % NAVLINK_MAX_WP);
        add(big, 100 + i, b, 48 + (i % 7) * 0.01, 2 + (i % 5) * 0.01);
    }
    n = pickOrder(big, false, 0, 0, o, NAVLINK_MAX_WP);
    CHECK(n == NAVLINK_MAX_WP);
    for (size_t i = 1; i < n; i++) CHECK(strcmp(big.at(o[i - 1])->name, big.at(o[i])->name) <= 0);
    n = pickOrder(big, true, 48.0, 2.0, o, NAVLINK_MAX_WP);
    CHECK(n == NAVLINK_MAX_WP);
    if (g_fail) { printf("%d check(s) failed\n", g_fail); return 1; }
    printf("pick order checks passed\n");
    return 0;
}
