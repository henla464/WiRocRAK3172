/*
 * mesh_route.cpp - link-quality metric + parent selection (see mesh_route.h).
 */

#include <stddef.h>
#include "mesh_route.h"

/* LoRa demodulation floor (0.1 dB units) per spreading factor.  These are the
 * SNRs at which the PHY still decodes; the bandwidth does not change them. */
int16_t mesh_route_snr_floor_x10(uint8_t sf)
{
    switch (sf) {
    case 5:  return -25;    /* -2.5 dB  */
    case 6:  return -50;    /* -5.0 dB  */
    case 7:  return -75;    /* -7.5 dB  */
    case 8:  return -100;   /* -10.0 dB */
    default: return -75;    /* outside the narrowband set: treat as SF7 */
    }
}

/* Cost = f(margin over the SF's demod floor).  Field-retuned bands: the top
 * band now starts at 8.0 dB margin (was 10.0), and everything from there down
 * to 0.5 dB margin is split into six closer (mostly 1.0 dB) steps instead of
 * five 2.5 dB ones, so the metric actually distinguishes "good" from
 * "usable" instead of lumping a wide SNR range into one band.  Below 0.5 dB
 * margin is WORST -- a narrower "still usable" range than before (which
 * extended to -2.5 dB), so a link at or just below the floor now loses to an
 * extra hop rather than still ranking as a plain, costed link.
 *
 * The `snr_x10 >= 70` override (the SX126x's observed ~+7 dB SNR-meter
 * ceiling) is kept from the original design but is now provably redundant at
 * every SF this mesh runs at: the top band's margin threshold (8.0 dB) added
 * to the lowest floor here (SF5, -2.5 dB) is only +5.5 dB, already below the
 * meter's ceiling, so the margin test alone always resolves the top band
 * first.  Left in for robustness against a future floor/threshold change
 * that could make it bind again. */
uint8_t mesh_route_link_cost(int16_t snr_x10, uint8_t sf)
{
    int32_t margin = (int32_t)snr_x10 - (int32_t)mesh_route_snr_floor_x10(sf);

    if (margin >= 80 || snr_x10 >= 70) return 0;  /* >= 8.0 dB margin (good) */
    if (margin >= 60)  return 1;                   /* >=  6.0 dB margin */
    if (margin >= 45)  return 2;                   /* >=  4.5 dB margin */
    if (margin >= 35)  return 3;                   /* >=  3.5 dB margin */
    if (margin >= 25)  return 4;                   /* >=  2.5 dB margin */
    if (margin >= 15)  return 5;                   /* >=  1.5 dB margin */
    if (margin >= 5)   return 6;                    /* >=  0.5 dB margin */
    return MESH_LINK_COST_WORST;                   /* below 0.5 dB margin: avoid */
}

uint8_t mesh_route_effective_cost(const mesh_route_neighbor_t *c)
{
    if (c->reverse_cost != MESH_ROUTE_REVERSE_UNKNOWN &&
        c->reverse_cost > c->link_cost) {
        return c->reverse_cost;
    }
    return c->link_cost;
}

static void mesh_route_clear(mesh_route_t *r)
{
    r->parent_addr = MESH_ADDR_NONE;
    r->parent_cost = 0;
    r->self_cost   = 0;
    r->self_hops   = 0;
}

/* A neighbour may be our parent only if taking it keeps us inside the hop
 * limit: our own depth becomes its advertised hop-count plus one, so a
 * neighbour already at the limit cannot be one. */
static bool mesh_parent_eligible(const mesh_route_neighbor_t *c, uint8_t self_addr)
{
    return c->addr != MESH_ADDR_NONE && c->addr != self_addr &&
           c->hops < MESH_DEFAULT_TTL;
}

void mesh_route_select(const mesh_route_neighbor_t *n, uint8_t count,
                       const mesh_route_t *cur, uint8_t self_addr,
                       uint8_t hysteresis, mesh_route_t *out)
{
    const mesh_route_neighbor_t *best = NULL;
    const mesh_route_neighbor_t *cur_n = NULL;
    uint8_t best_total = 0xFF;
    uint8_t cur_total = 0xFF;
    uint8_t i;

    for (i = 0; i < count; i++) {
        const mesh_route_neighbor_t *c = &n[i];
        uint8_t total;

        if (!mesh_parent_eligible(c, self_addr)) {
            continue;
        }
        /* +1 per hop: this link's own contribution to the path is its
         * effective cost (worse of forward/reverse, see
         * mesh_route_effective_cost()) plus a flat hop charge, on top of
         * whatever the neighbour itself already advertises (which already
         * carries one +1 for each of its own hops to the root). */
        total = (uint8_t)(mesh_route_effective_cost(c) + 1 + c->cost);
        if (best == NULL ||
            total < best_total ||
            (total == best_total && c->hops < best->hops) ||
            /* Final tie-break, equal cost and hops: stronger (higher) RSSI wins. */
            (total == best_total && c->hops == best->hops &&
             c->rssi > best->rssi)) {
            best = c;
            best_total = total;
        }
    }

    if (best == NULL) {
        mesh_route_clear(out);
        return;
    }

    if (cur->parent_addr != MESH_ADDR_NONE) {
        for (i = 0; i < count; i++) {
            if (n[i].addr == cur->parent_addr) {
                /* An ineligible current parent is left at 0xFF so the
                 * hysteresis below cannot keep us attached to it. */
                if (mesh_parent_eligible(&n[i], self_addr)) {
                    cur_total = (uint8_t)(mesh_route_effective_cost(&n[i]) + 1 + n[i].cost);
                    cur_n     = &n[i];
                }
                break;
            }
        }
    }
    /* Keep the current parent unless the new best beats it by the margin --
     * but still refresh cost/hops from the live neighbour entry. Copying
     * *cur* verbatim would freeze self_cost at whatever it was the last time
     * a parent was actually (re)selected, never tracking real SNR swings on
     * an otherwise-stable link. */
    if (cur->parent_addr != MESH_ADDR_NONE && cur_total != 0xFF &&
        (uint8_t)(best_total + hysteresis) > cur_total) {
        out->parent_addr = cur_n->addr;
        out->parent_cost = cur_n->cost;
        out->self_cost   = cur_total;
        out->self_hops   = (uint8_t)(cur_n->hops + 1);
        return;
    }

    out->parent_addr = best->addr;
    out->parent_cost = best->cost;
    out->self_cost   = (uint8_t)(mesh_route_effective_cost(best) + 1 + best->cost);
    out->self_hops   = (uint8_t)(best->hops + 1);   /* <= the hop limit, by eligibility */
}
