/*
 * Host unit test for the mesh routing decision (mesh_route.cpp): link-cost
 * mapping, "prefer an extra reliable hop over a weak link", hysteresis and
 * tie-breaking.
 *
 * Build:
 *   g++ -std=c++17 -Wall -Wextra -I. test/mesh_route_test.cpp mesh_route.cpp -o /tmp/mesh_route_test
 */

#include <cstdio>
#include <cstring>
#include "mesh_route.h"

static int g_failures = 0;

#define CHECK(cond)                                                        \
    do {                                                                   \
        if (!(cond)) {                                                     \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);    \
            g_failures++;                                                  \
        }                                                                  \
    } while (0)

#define NEIGH_MAX MESH_NEIGHBOR_MAX

static void put(mesh_route_neighbor_t n[NEIGH_MAX], int i, uint8_t addr,
                int16_t snr_x10, uint8_t cost, uint8_t hops)
{
    n[i].addr      = addr;
    n[i].snr_x10   = snr_x10;
    n[i].rssi      = -100;
    n[i].cost      = cost;
    n[i].hops      = hops;
    n[i].link_cost    = mesh_route_link_cost(snr_x10, 7);
    n[i].reverse_cost = MESH_ROUTE_REVERSE_UNKNOWN;
    n[i].last_ms      = 0;
}

int main(void)
{
    mesh_route_neighbor_t n[NEIGH_MAX];
    mesh_route_t cur, out;

    /* --- link-cost mapping: SF7 (floor -7.5 dB) -- margin
     * >= 8.0/6.0/4.5/3.5/2.5/1.5/0.5 dB -> cost 0/1/2/3/4/5/6, below that -> 9. */
    CHECK(mesh_route_link_cost(90, 7)   == 0);  /* well above             */
    CHECK(mesh_route_link_cost(5, 7)    == 0);  /* margin 8.0 exactly     */
    CHECK(mesh_route_link_cost(4, 7)    == 1);  /* margin 7.9             */
    CHECK(mesh_route_link_cost(-15, 7)  == 1);  /* margin 6.0 exactly     */
    CHECK(mesh_route_link_cost(-16, 7)  == 2);  /* margin 5.9             */
    CHECK(mesh_route_link_cost(-30, 7)  == 2);  /* margin 4.5 exactly     */
    CHECK(mesh_route_link_cost(-31, 7)  == 3);  /* margin 4.4             */
    CHECK(mesh_route_link_cost(-40, 7)  == 3);  /* margin 3.5 exactly     */
    CHECK(mesh_route_link_cost(-41, 7)  == 4);  /* margin 3.4             */
    CHECK(mesh_route_link_cost(-50, 7)  == 4);  /* margin 2.5 exactly     */
    CHECK(mesh_route_link_cost(-51, 7)  == 5);  /* margin 2.4             */
    CHECK(mesh_route_link_cost(-60, 7)  == 5);  /* margin 1.5 exactly     */
    CHECK(mesh_route_link_cost(-61, 7)  == 6);  /* margin 1.4             */
    CHECK(mesh_route_link_cost(-70, 7)  == 6);  /* margin 0.5 exactly     */
    CHECK(mesh_route_link_cost(-71, 7)  == 9);  /* margin 0.4, below the floor's usable range */
    CHECK(mesh_route_link_cost(-200, 7) == 9);

    /* --- thresholds shift with the SF's demodulation floor -------------- */
    /* SF5 floor -2.5 dB: cost0 >= +5.5, cost6 floor at -2.0, cost9 below -2.1. */
    CHECK(mesh_route_link_cost(55, 5)  == 0);   /* margin 8.0 exactly */
    CHECK(mesh_route_link_cost(54, 5)  == 1);   /* margin 7.9 */
    CHECK(mesh_route_link_cost(-20, 5) == 6);   /* margin 0.5 exactly */
    CHECK(mesh_route_link_cost(-21, 5) == 9);   /* below usable range */
    /* SF8 floor -10.0 dB: cost0 >= -2.0, cost6 floor at -9.5, cost9 below -9.6. */
    CHECK(mesh_route_link_cost(-20, 8)  == 0);  /* margin 8.0 exactly */
    CHECK(mesh_route_link_cost(-21, 8)  == 1);  /* margin 7.9 */
    CHECK(mesh_route_link_cost(-95, 8)  == 6);  /* margin 0.5 exactly */
    CHECK(mesh_route_link_cost(-96, 8)  == 9);  /* below usable range */

    /* --- the physical SNR-meter ceiling (+7 dB) always reads as cost 0, but
     * via the margin test alone at every SF this mesh runs at: 8.0 dB margin
     * added to the SF5 floor, the least negative one, is only +5.5 dB,
     * already comfortably below +7 dB -- so the `snr_x10 >= 70` override
     * clause can never be the deciding term here (it would need a margin
     * below 80 at a snr_x10 of 70 or more, which no floor in this set allows). */
    CHECK(mesh_route_link_cost(70, 8) == 0);

    /* --- prefer a good 2-hop path over a weak (but not worst) direct link,
     * via the "+1 per hop" charge: total = link_cost + 1 + neighbour.cost -- */
    std::memset(n, 0, sizeof(n));
    put(n, 0, MESH_ROOT_ADDR, -65, 0, 0);   /* root, weak link: cost6, 6+1+0 = 7 */
    put(n, 1, 5, 80, 1, 1);                 /* relay, good link: cost0, 0+1+1 = 2 */
    std::memset(&cur, 0, sizeof(cur));
    cur.parent_addr = MESH_ADDR_NONE;
    mesh_route_select(n, NEIGH_MAX, &cur, 9, MESH_PARENT_HYSTERESIS, &out);
    CHECK(out.parent_addr == 5);
    CHECK(out.self_cost == 2);
    CHECK(out.self_hops == 2);

    /* --- no neighbours clears the route --------------------------------- */
    std::memset(n, 0, sizeof(n));
    mesh_route_select(n, NEIGH_MAX, &cur, 9, MESH_PARENT_HYSTERESIS, &out);
    CHECK(out.parent_addr == MESH_ADDR_NONE);
    CHECK(out.self_cost == 0);

    /* --- self is never selected ----------------------------------------- */
    std::memset(n, 0, sizeof(n));
    put(n, 0, 9, 100, 0, 0);
    mesh_route_select(n, NEIGH_MAX, &cur, 9, MESH_PARENT_HYSTERESIS, &out);
    CHECK(out.parent_addr == MESH_ADDR_NONE);

    /* --- hysteresis: a tie does not move the parent --------------------- */
    std::memset(n, 0, sizeof(n));
    put(n, 0, 3, 80, 1, 1);    /* cost0, 0+1+1 = 2 */
    put(n, 1, 4, 80, 1, 1);    /* cost0, 0+1+1 = 2 */
    cur.parent_addr = 3;
    cur.self_cost   = 2;
    cur.self_hops   = 2;
    mesh_route_select(n, NEIGH_MAX, &cur, 9, MESH_PARENT_HYSTERESIS, &out);
    CHECK(out.parent_addr == 3);            /* kept: no strict improvement */

    /* --- hysteresis keeps the parent but must still refresh its live cost,
     * not freeze self_cost at whatever it was the last time this parent was
     * actually (re)selected: a stale struct copy here previously let an
     * improving or worsening link go unreported indefinitely. */
    std::memset(n, 0, sizeof(n));
    put(n, 0, 3, -50, 0, 1);  /* same parent, link now poor: cost4, 4+1+0 = 5 */
    cur.parent_addr = 3;
    cur.self_cost   = 1;      /* stale: was cost 1 when last (re)selected */
    cur.self_hops   = 2;
    mesh_route_select(n, NEIGH_MAX, &cur, 9, MESH_PARENT_HYSTERESIS, &out);
    CHECK(out.parent_addr == 3);
    CHECK(out.self_cost == 5);              /* refreshed, not frozen at 1 */
    CHECK(out.self_hops == 2);

    /* --- a strictly better path (by >= margin) does move the parent ----- */
    std::memset(n, 0, sizeof(n));
    put(n, 0, 3, 80, 3, 2);    /* cost0, 0+1+3 = 4 (current) */
    put(n, 1, 4, 80, 1, 1);    /* cost0, 0+1+1 = 2 (better)  */
    cur.parent_addr = 3;
    cur.self_cost   = 4;
    cur.self_hops   = 3;
    mesh_route_select(n, NEIGH_MAX, &cur, 9, MESH_PARENT_HYSTERESIS, &out);
    CHECK(out.parent_addr == 4);
    CHECK(out.self_cost == 2);
    CHECK(out.self_hops == 2);

    /* --- hysteresis boundary: 1 better is enough, 0 (tie) is not -------- */
    std::memset(n, 0, sizeof(n));
    put(n, 0, 3, 80, 1, 1);    /* cost0, 0+1+1 = 2 (current) */
    put(n, 1, 4, 80, 0, 1);    /* cost0, 0+1+0 = 1 (one better) */
    cur.parent_addr = 3;
    cur.self_cost   = 2;
    cur.self_hops   = 2;
    mesh_route_select(n, NEIGH_MAX, &cur, 9, MESH_PARENT_HYSTERESIS, &out);
    CHECK(out.parent_addr == 4);

    /* --- tie-break: equal cost -> fewer hops wins ----------------------- */
    std::memset(n, 0, sizeof(n));
    put(n, 0, 3, 80, 2, 3);    /* cost0, 0+1+2 = 3, hops 3 */
    put(n, 1, 4, 80, 2, 1);    /* cost0, 0+1+2 = 3, hops 1 */
    cur.parent_addr = MESH_ADDR_NONE;
    mesh_route_select(n, NEIGH_MAX, &cur, 9, MESH_PARENT_HYSTERESIS, &out);
    CHECK(out.parent_addr == 4);

    /* --- tie-break: equal cost & hops -> stronger (higher) RSSI wins (final
     * tie-break; no intermediate SNR step -- cost already reflects SNR,
     * coarsely) --------------------------------------------------------- */
    std::memset(n, 0, sizeof(n));
    put(n, 0, 3, 80, 1, 1);
    n[0].rssi = -90;           /* weaker */
    put(n, 1, 4, 80, 1, 1);
    n[1].rssi = -40;           /* stronger */
    cur.parent_addr = MESH_ADDR_NONE;
    mesh_route_select(n, NEIGH_MAX, &cur, 9, MESH_PARENT_HYSTERESIS, &out);
    CHECK(out.parent_addr == 4);

    /* --- effective cost: a known-bad reverse cost overrides an excellent
     * forward one, and can flip the actual parent pick -- not just the
     * reported number. A: forward cost0 (great) but reverse_cost6 (bad) ->
     * effective 6, total 6+1+0=7. B: forward cost3, reverse unknown ->
     * effective 3, total 3+1+0=4. B must win despite A's better forward
     * SNR, because A's own uplink to it would be the one that actually
     * matters and is reported poor. -------------------------------------- */
    std::memset(n, 0, sizeof(n));
    put(n, 0, 3, 80, 0, 1);     /* forward cost0 */
    n[0].reverse_cost = 6;      /* but a bad reverse cost */
    put(n, 1, 4, -31, 0, 1);    /* forward cost3, reverse unknown */
    cur.parent_addr = MESH_ADDR_NONE;
    mesh_route_select(n, NEIGH_MAX, &cur, 9, MESH_PARENT_HYSTERESIS, &out);
    CHECK(out.parent_addr == 4);
    CHECK(out.self_cost == 4);

    /* --- effective cost is the *worse* of the two directions, not simply
     * "prefer reverse": a good reverse cost must not mask a poor forward
     * one. Forward cost5 (poor), reverse_cost0 (great) -> effective must
     * stay 5, not drop to 0. ----------------------------------------------- */
    std::memset(n, 0, sizeof(n));
    put(n, 0, 3, -51, 0, 1);    /* forward cost5 */
    n[0].reverse_cost = 0;      /* excellent reverse -- must not win out */
    cur.parent_addr = MESH_ADDR_NONE;
    mesh_route_select(n, NEIGH_MAX, &cur, 9, MESH_PARENT_HYSTERESIS, &out);
    CHECK(out.parent_addr == 3);
    CHECK(out.self_cost == 6);  /* 5 + 1 + 0, not 0 + 1 + 0 */

    /* --- a neighbour already at the hop limit is not a usable parent ----- */
    std::memset(n, 0, sizeof(n));
    put(n, 0, 3, 100, 0, MESH_DEFAULT_TTL);
    cur.parent_addr = MESH_ADDR_NONE;
    mesh_route_select(n, NEIGH_MAX, &cur, 9, MESH_PARENT_HYSTERESIS, &out);
    CHECK(out.parent_addr == MESH_ADDR_NONE);

    /* --- one hop below the limit still is, and puts us exactly at it ----- */
    std::memset(n, 0, sizeof(n));
    put(n, 0, 3, 100, 0, MESH_DEFAULT_TTL - 1);
    cur.parent_addr = MESH_ADDR_NONE;
    mesh_route_select(n, NEIGH_MAX, &cur, 9, MESH_PARENT_HYSTERESIS, &out);
    CHECK(out.parent_addr == 3);
    CHECK(out.self_hops == MESH_DEFAULT_TTL);

    /* --- hysteresis must not grandfather an over-deep current parent ----- */
    std::memset(n, 0, sizeof(n));
    put(n, 0, 3, 100, 0, MESH_DEFAULT_TTL);   /* current parent, now too deep */
    put(n, 1, 4, 20,  3, 1);                  /* valid but costly */
    cur.parent_addr = 3;
    cur.self_cost   = 1;
    cur.self_hops   = MESH_DEFAULT_TTL + 1;
    mesh_route_select(n, NEIGH_MAX, &cur, 9, MESH_PARENT_HYSTERESIS, &out);
    CHECK(out.parent_addr == 4);              /* abandoned, not kept */

    if (g_failures == 0) {
        std::printf("ALL TESTS PASSED\n");
        return 0;
    }
    std::printf("%d FAILURE(S)\n", g_failures);
    return 1;
}
