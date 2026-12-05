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
    n[i].link_cost = mesh_route_link_cost(snr_x10, 7);
    n[i].last_ms   = 0;
}

int main(void)
{
    mesh_route_neighbor_t n[NEIGH_MAX];
    mesh_route_t cur, out;

    /* --- link-cost mapping: SF7 (floor -7.5 dB), 2.5 dB steps, shifted down
     * one step from the original "classic" bands -- margin
     * >=10.0/7.5/5.0/2.5/0.0/-2.5 dB -> cost 1/2/3/4/5/6, below that -> 9. */
    CHECK(mesh_route_link_cost(90, 7)   == 1);  /* well above             */
    CHECK(mesh_route_link_cost(25, 7)   == 1);  /* margin 10.0 exactly    */
    CHECK(mesh_route_link_cost(24, 7)   == 2);  /* margin 9.9             */
    CHECK(mesh_route_link_cost(0, 7)    == 2);  /* margin 7.5 exactly     */
    CHECK(mesh_route_link_cost(-1, 7)   == 3);  /* margin 7.4             */
    CHECK(mesh_route_link_cost(-25, 7)  == 3);  /* margin 5.0 exactly     */
    CHECK(mesh_route_link_cost(-26, 7)  == 4);  /* margin 4.9             */
    CHECK(mesh_route_link_cost(-50, 7)  == 4);  /* margin 2.5 exactly     */
    CHECK(mesh_route_link_cost(-51, 7)  == 5);  /* margin 2.4             */
    CHECK(mesh_route_link_cost(-75, 7)  == 5);  /* margin 0.0, at the floor */
    CHECK(mesh_route_link_cost(-76, 7)  == 6);  /* margin -0.1            */
    CHECK(mesh_route_link_cost(-100, 7) == 6);  /* margin -2.5 exactly    */
    CHECK(mesh_route_link_cost(-101, 7) == 9);  /* margin -2.6, well below floor */
    CHECK(mesh_route_link_cost(-200, 7) == 9);

    /* --- thresholds shift with the SF's demodulation floor -------------- */
    /* SF5 floor -2.5 dB: cost1 >= +7.5, floor (cost5) at -2.5, cost9 below -5.0. */
    CHECK(mesh_route_link_cost(75, 5)  == 1);   /* margin 10.0 exactly */
    CHECK(mesh_route_link_cost(69, 5)  == 2);   /* margin 9.4, below snr override */
    CHECK(mesh_route_link_cost(-25, 5) == 5);   /* margin 0.0, at the floor */
    CHECK(mesh_route_link_cost(-50, 5) == 6);   /* margin -2.5 exactly */
    CHECK(mesh_route_link_cost(-51, 5) == 9);   /* below floor */
    /* SF8 floor -10.0 dB: cost1 >= 0.0, floor (cost5) at -10.0, cost9 below -12.5. */
    CHECK(mesh_route_link_cost(0, 8)    == 1);  /* margin 10.0 exactly */
    CHECK(mesh_route_link_cost(-1, 8)   == 2);  /* margin 9.9 */
    CHECK(mesh_route_link_cost(-100, 8) == 5);  /* margin 0.0, at the floor */
    CHECK(mesh_route_link_cost(-125, 8) == 6);  /* margin -2.5 exactly */
    CHECK(mesh_route_link_cost(-126, 8) == 9);  /* below floor */

    /* --- prefer a good 2-hop path over a weak direct link to the root --- */
    std::memset(n, 0, sizeof(n));
    put(n, 0, MESH_ROOT_ADDR, -100, 0, 0);   /* root, weak link: 6+0 = 6  */
    put(n, 1, 5, 80, 1, 1);                     /* relay, good, cost 1: 1+1=2  */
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
    put(n, 0, 3, 80, 1, 1);    /* 1 + 1 = 2 */
    put(n, 1, 4, 80, 1, 1);    /* 1 + 1 = 2 */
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
    put(n, 0, 3, -50, 0, 1);  /* same parent, link now poor: 4 + 0 = 4 */
    cur.parent_addr = 3;
    cur.self_cost   = 1;      /* stale: was cost 1 when last (re)selected */
    cur.self_hops   = 2;
    mesh_route_select(n, NEIGH_MAX, &cur, 9, MESH_PARENT_HYSTERESIS, &out);
    CHECK(out.parent_addr == 3);
    CHECK(out.self_cost == 4);              /* refreshed, not frozen at 1 */
    CHECK(out.self_hops == 2);

    /* --- a strictly better path (by >= margin) does move the parent ----- */
    std::memset(n, 0, sizeof(n));
    put(n, 0, 3, 80, 3, 2);    /* 1 + 3 = 4 (current) */
    put(n, 1, 4, 80, 1, 1);    /* 1 + 1 = 2 (better)  */
    cur.parent_addr = 3;
    cur.self_cost   = 4;
    cur.self_hops   = 3;
    mesh_route_select(n, NEIGH_MAX, &cur, 9, MESH_PARENT_HYSTERESIS, &out);
    CHECK(out.parent_addr == 4);
    CHECK(out.self_cost == 2);
    CHECK(out.self_hops == 2);

    /* --- hysteresis boundary: 1 better is enough, 0 (tie) is not -------- */
    std::memset(n, 0, sizeof(n));
    put(n, 0, 3, 80, 1, 1);    /* 1 + 1 = 2 (current) */
    put(n, 1, 4, 80, 0, 1);    /* 1 + 0 = 1 (one better) */
    cur.parent_addr = 3;
    cur.self_cost   = 2;
    cur.self_hops   = 2;
    mesh_route_select(n, NEIGH_MAX, &cur, 9, MESH_PARENT_HYSTERESIS, &out);
    CHECK(out.parent_addr == 4);

    /* --- tie-break: equal cost -> fewer hops wins ----------------------- */
    std::memset(n, 0, sizeof(n));
    put(n, 0, 3, 80, 2, 3);    /* 1 + 2 = 3, hops 3 */
    put(n, 1, 4, 80, 2, 1);    /* 1 + 2 = 3, hops 1 */
    cur.parent_addr = MESH_ADDR_NONE;
    mesh_route_select(n, NEIGH_MAX, &cur, 9, MESH_PARENT_HYSTERESIS, &out);
    CHECK(out.parent_addr == 4);

    /* --- tie-break: equal cost & hops -> higher SNR wins ---------------- */
    std::memset(n, 0, sizeof(n));
    put(n, 0, 3, 50, 2, 1);    /* 1 + 2 = 3, snr 50 */
    put(n, 1, 4, 90, 2, 1);    /* 1 + 2 = 3, snr 90 */
    cur.parent_addr = MESH_ADDR_NONE;
    mesh_route_select(n, NEIGH_MAX, &cur, 9, MESH_PARENT_HYSTERESIS, &out);
    CHECK(out.parent_addr == 4);

    /* --- tie-break: SNR saturated (equal) -> higher RSSI wins ----------- */
    std::memset(n, 0, sizeof(n));
    put(n, 0, 3, 70, 1, 1);
    n[0].rssi = -80;
    put(n, 1, 4, 70, 1, 1);
    n[1].rssi = -40;
    cur.parent_addr = MESH_ADDR_NONE;
    mesh_route_select(n, NEIGH_MAX, &cur, 9, MESH_PARENT_HYSTERESIS, &out);
    CHECK(out.parent_addr == 4);

    /* --- SNR stays primary: worse RSSI does not overrule a better SNR -- */
    std::memset(n, 0, sizeof(n));
    put(n, 0, 3, 80, 1, 1);
    n[0].rssi = -90;
    put(n, 1, 4, 70, 1, 1);
    n[1].rssi = -40;
    cur.parent_addr = MESH_ADDR_NONE;
    mesh_route_select(n, NEIGH_MAX, &cur, 9, MESH_PARENT_HYSTERESIS, &out);
    CHECK(out.parent_addr == 3);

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
