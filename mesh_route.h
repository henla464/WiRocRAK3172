/*
 * mesh_route.h
 *
 *  Link-quality metric and parent selection for the convergecast tree.
 *
 *  Pure code (stdint/stdbool only, no Arduino/RUI dependency) so the routing
 *  decision can be unit-tested on the host: a node picks the neighbour that
 *  minimises (effective link cost + 1 + neighbour's advertised path cost) --
 *  the "+1" is a flat per-hop charge, so a path is never free just because
 *  every link on it is excellent -- preferring an extra reliable hop over
 *  one weak link. The effective link cost is the worse of the forward cost
 *  (what we hear from the neighbour) and the reverse cost (what it reports
 *  hearing from us, once known -- see mesh_route_effective_cost()), so an
 *  asymmetric link is not judged on its better direction alone. Switching
 *  parent requires a hysteresis margin to avoid flapping. Ties are broken,
 *  in order: fewer hops, then stronger (higher) RSSI.
 *
 *  The link cost is a margin over the LoRa demodulation floor, which depends on
 *  the spreading factor (not the bandwidth): SF5 ~ -2.5 dB .. SF8 ~ -10 dB.
 *  Working in margin keeps the metric meaningful when the datarate is retuned.
 */

#ifndef INC_MESH_ROUTE_H_
#define INC_MESH_ROUTE_H_

#include <stdint.h>
#include "mesh.h"

/* One tracked neighbour (as maintained from its beacons). */
typedef struct {
    uint8_t  addr;          /* neighbour address (0 == free slot)             */
    int16_t  snr_x10;       /* smoothed SNR in 0.1 dB units (feeds link_cost) */
    int16_t  rssi;          /* smoothed RSSI, dBm; final tie-break, higher wins */
    uint8_t  cost;          /* neighbour's advertised path cost               */
    uint8_t  hops;          /* neighbour's advertised hop-count to the root */
    uint8_t  link_cost;     /* cost of our link to this neighbour (forward)   */
    uint8_t  reverse_cost;  /* raw cost this neighbour reports hearing from us,
                             * MESH_ROUTE_REVERSE_UNKNOWN until learned       */
    uint32_t last_ms;       /* time of the last beacon from this neighbour    */
    uint32_t ivl_ms;        /* cadence it beacons at, measured (0 = unknown)  */
} mesh_route_neighbor_t;

/* Our route to the root. */
typedef struct {
    uint8_t parent_addr;    /* next hop (0 = none)                            */
    uint8_t parent_cost;    /* parent's advertised cost                       */
    uint8_t self_cost;      /* our cost to the root                         */
    uint8_t self_hops;      /* our hop-count to the root                    */
} mesh_route_t;

/* The worst/"avoid" band: below the demodulation floor, or a neighbour gone
 * quiet long enough to be suspect (see mesh_check_parent_staleness()) but not
 * yet stale enough to evict outright. */
#define MESH_LINK_COST_WORST    9

/* reverse_cost sentinel: no reverse-direction report has been overheard yet
 * for this neighbour (see mesh_route_effective_cost()). */
#define MESH_ROUTE_REVERSE_UNKNOWN 0xFF

/* Map a smoothed SNR (0.1 dB units) to a small integer link cost, given the
 * active spreading factor `sf` (its demodulation floor sets the reference).
 * At SF7 this reproduces margin >= 8.0/6.0/4.5/3.5/2.5/1.5/0.5 dB -> cost
 * 0/1/2/3/4/5/6, worse than that -> cost 9 (see MESH_LINK_COST_WORST). */
uint8_t mesh_route_link_cost(int16_t snr_x10, uint8_t sf);

/* The cost actually used for routing: the worse of what we hear from this
 * neighbour (forward) and what it reports hearing from us (reverse, once
 * known) -- a link is only as good as its weaker direction, since our own
 * uplink traffic needs the reverse direction to work just as much as a
 * beacon needs the forward one. */
uint8_t mesh_route_effective_cost(const mesh_route_neighbor_t *c);

/* The LoRa demodulation floor (0.1 dB units) for spreading factor `sf` --
 * the reference mesh_route_link_cost() computes its margin against. Exposed
 * so a host can see the actual threshold behind a reported link cost. */
int16_t mesh_route_snr_floor_x10(uint8_t sf);

/* Pick the parent from `count` neighbours, honouring `hysteresis` against the
 * current route `cur` (which may have `parent_addr == 0`).  `self_addr` is
 * never chosen.  The result is written to `out`.  Ties on total cost are
 * broken by fewer hops, then by stronger (higher) RSSI. */
void mesh_route_select(const mesh_route_neighbor_t *n, uint8_t count,
                       const mesh_route_t *cur, uint8_t self_addr,
                       uint8_t hysteresis, mesh_route_t *out);

#endif /* INC_MESH_ROUTE_H_ */
