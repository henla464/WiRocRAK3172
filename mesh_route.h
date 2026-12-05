/*
 * mesh_route.h
 *
 *  Link-quality metric and parent selection for the convergecast tree.
 *
 *  Pure code (stdint/stdbool only, no Arduino/RUI dependency) so the routing
 *  decision can be unit-tested on the host: a node picks the neighbour that
 *  minimises (link cost + neighbour's advertised path cost), so an extra
 *  reliable hop is preferred over one weak link.  Switching parent requires a
 *  hysteresis margin to avoid flapping.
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
    int16_t  snr_x10;       /* smoothed SNR in 0.1 dB units                   */
    int16_t  rssi;          /* smoothed RSSI, dBm; tie-break only (see .cpp)  */
    uint8_t  cost;          /* neighbour's advertised path cost               */
    uint8_t  hops;          /* neighbour's advertised hop-count to the root */
    uint8_t  link_cost;     /* cost of our link to this neighbour             */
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

/* Map a smoothed SNR (0.1 dB units) to a small integer link cost, given the
 * active spreading factor `sf` (its demodulation floor sets the reference).
 * At SF7 this reproduces margin >= 10.0/7.5/5.0/2.5/0.0/-2.5 dB -> cost
 * 1/2/3/4/5/6, worse than that -> cost 9 (see MESH_LINK_COST_WORST). */
uint8_t mesh_route_link_cost(int16_t snr_x10, uint8_t sf);

/* Pick the parent from `count` neighbours, honouring `hysteresis` against the
 * current route `cur` (which may have `parent_addr == 0`).  `self_addr` is
 * never chosen.  The result is written to `out`. */
void mesh_route_select(const mesh_route_neighbor_t *n, uint8_t count,
                       const mesh_route_t *cur, uint8_t self_addr,
                       uint8_t hysteresis, mesh_route_t *out);

#endif /* INC_MESH_ROUTE_H_ */
