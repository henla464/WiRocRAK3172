
#include "app.h"
#include "radio.h"
#include "radio_driver.h"
#include "service_runtimeConfig.h"
#include "service_lora_p2p.h"
#include "MessageQueue.h"

/** Custom flash parameters */
#define AT_PRINTF(sPort, ...)              \
	do                              \
	{                               \
		sPort->printf(__VA_ARGS__); \
		sPort->printf("\r\n");      \
	} while (0);                    \
	delay(100)


int status_handler(SERIAL_PORT port, char *cmd, stParam *param);
int features_handler(SERIAL_PORT port, char *cmd, stParam *param);
int fwversion_handler(SERIAL_PORT port, char *cmd, stParam *param);
int send_handler(SERIAL_PORT port, char *cmd, stParam *param);
int config_handler(SERIAL_PORT port, char *cmd, stParam *param);
int config_handler_legacy(SERIAL_PORT port, char *cmd, stParam *param);
int receive_handler(SERIAL_PORT port, char *cmd, stParam *param);
int mesh_handler(SERIAL_PORT port, char *cmd, stParam *param);
int activeroot_handler(SERIAL_PORT port, char *cmd, stParam *param);
int standbyroot_handler(SERIAL_PORT port, char *cmd, stParam *param);
int meshstate_handler(SERIAL_PORT port, char *cmd, stParam *param);
int meshtopo_handler(SERIAL_PORT port, char *cmd, stParam *param);
int meshtopodiag_handler(SERIAL_PORT port, char *cmd, stParam *param);
int meshackdiag_handler(SERIAL_PORT port, char *cmd, stParam *param);
int meshclaim_handler(SERIAL_PORT port, char *cmd, stParam *param);
int meshtoposend_handler(SERIAL_PORT port, char *cmd, stParam *param);
int meshbeacon_handler(SERIAL_PORT port, char *cmd, stParam *param);
int meshnodedeviceid_handler(SERIAL_PORT port, char *cmd, stParam *param);
int lbt_handler(SERIAL_PORT port, char *cmd, stParam *param);
void send_cb(void);
void receive_cb(rui_lora_p2p_recv_t recv_data_pkg);
void turn_off_receive_led(void *);
void send_pending_ack(void *);
static bool init_one_shot_timers(void);
static void p2p_printf_hex(uint8_t *pdata, uint16_t len);

unsigned long start_send;

/* Case-insensitive match against a fixed AT parameter keyword (e.g.
 * "meshwide"), without depending on strcasecmp()'s availability on this
 * toolchain. */
static bool at_param_is(const char *arg, const char *keyword)
{
    while (*arg && *keyword)
    {
        char a = *arg++, k = *keyword++;
        if (a >= 'A' && a <= 'Z') a = (char)(a - 'A' + 'a');
        if (k >= 'A' && k <= 'Z') k = (char)(k - 'A' + 'a');
        if (a != k)
        {
            return false;
        }
    }
    return *arg == *keyword;    /* both exhausted at the same time */
}

/* A config write stops reception and re-applies the radio settings, which also
 * aborts any transmission in flight -- the auto-ACK can start from the RX
 * interrupt while the write is running.  That TX never completes, so release
 * the busy indication here instead of waiting for a callback that won't come. */
static void release_tx_indicator(void)
{
    digitalWrite(LORA_AUX, HIGH);
    digitalWrite(LED_RED_TRANSMIT, HIGH);
}


bool init_status_at(void)
{
	bool ok = true;
	ok &= api.system.atMode.add((char *)"STATUS",
								 (char *)"Get device information",
								 (char *)"STATUS", status_handler,
								 RAK_ATCMD_PERM_READ);
	ok &= api.system.atMode.add((char *)"FEATURES",
								 (char *)"Get firmware capabilities. Usage: ATC+FEATURES=?",
								 (char *)"FEATURES", features_handler,
								 RAK_ATCMD_PERM_READ);
	ok &= api.system.atMode.add((char *)"FWVERSION",
								 (char *)"Get this WiRocRAK3172 build's own firmware version (distinct from the RUI3 SDK version ATC+STATUS reports). Usage: ATC+FWVERSION=?",
								 (char *)"FWVERSION", fwversion_handler,
								 RAK_ATCMD_PERM_READ);
	return ok;
}

bool init_config_at(void)
{
	bool ok = true;

	// P2PM: mesh-aware P2P config.  This is NOT wire-compatible with the
	// ATC+P2P command: the runtime-config selector is the first
	// parameter and an optional mesh tail may follow.  New hosts use this.
	ok &= api.system.atMode.add((char *)"P2PM",
								 (char *)"Configure in P2P mesh mode. Usage: ATC+P2PM=<runtime config 0|1>:<frequency>:<spreading factor>:<bandwidth>:<coding rate>:<preamble length>:<tx power>:<low data rate optimize>:<crc on>:<rx gain>:<drf1268dscompatmode>:<sendack>:<payload length>[:<mesh>:<root>:<standby>:<deviceid>]",
								 (char *)"P2PM", config_handler,
								 RAK_ATCMD_PERM_READ | RAK_ATCMD_PERM_WRITE);

	// P2P: the original P2P config command, kept for old hosts.  It has the
	// same layout as the pre-mesh firmware on main.
	ok &= api.system.atMode.add((char *)"P2P",
								 (char *)"Configure in P2P mode. Usage: ATC+P2P=<frequency>:<spreading factor>:<bandwidth>:<coding rate>:<preamble length>:<tx power>:<low data rate optimize>:<crc on>:<rx gain>:<drf1268dscompatmode>:<sendack>:<payload length>",
								 (char *)"P2P", config_handler_legacy,
								 RAK_ATCMD_PERM_READ | RAK_ATCMD_PERM_WRITE);
	return ok;
}

bool init_send_at(void)
{

	api.lora.registerPSendCallback(send_cb);
	return api.system.atMode.add((char *)"SEND",
								 (char *)"Send data in P2P mode. Usage: ATC+SEND=<payload>",
								 (char *)"SEND", send_handler,
								 RAK_ATCMD_PERM_WRITE);
}

bool init_receive_at(void)
{
    api.lora.registerPRecvCallback(receive_cb);
    if (!init_one_shot_timers()) {
        return false;
    }
	return api.system.atMode.add((char *)"REC",
								 (char *)"Get a received message. Usage ATC+REC or ATC+REC=? to get data in binary (first two chars OK). ATC+REC=H to get data returned in hex. \
                        Returned message 'OK<binary data, rssi, snr, status>' or 'OK<hex data>:rssi:snr:status'. When no data to fetch 'EM' is returned",
								 (char *)"REC", receive_handler,
								 RAK_ATCMD_PERM_READ| RAK_ATCMD_PERM_WRITE);
}

bool init_mesh_at(void)
{
	bool ok = true;
	ok &= api.system.atMode.add((char *)"MESH",
								(char *)"Enable/disable LoRa mesh mode. Usage: ATC+MESH=<0|1>",
								(char *)"MESH", mesh_handler,
								RAK_ATCMD_PERM_READ | RAK_ATCMD_PERM_WRITE);
	ok &= api.system.atMode.add((char *)"ACTIVEROOT",
								(char *)"Set this node as the mesh root/gateway. Usage: ATC+ACTIVEROOT=<0|1>",
								(char *)"ACTIVEROOT", activeroot_handler,
								RAK_ATCMD_PERM_READ | RAK_ATCMD_PERM_WRITE);
	ok &= api.system.atMode.add((char *)"STANDBYROOT",
								(char *)"Set this node as a passive standby root (listens, forwards rootward frames to the host and takes over if the active root dies). Usage: ATC+STANDBYROOT=<0|1>",
								(char *)"STANDBYROOT", standbyroot_handler,
								RAK_ATCMD_PERM_READ | RAK_ATCMD_PERM_WRITE);
	ok &= api.system.atMode.add((char *)"MESHSTATE",
								(char *)"Get mesh state. Usage: ATC+MESHSTATE=?",
								(char *)"MESHSTATE", meshstate_handler,
								RAK_ATCMD_PERM_READ);
	ok &= api.system.atMode.add((char *)"MESHTOPO",
								(char *)"Get the topology map this node knows. Usage: ATC+MESHTOPO=?",
								(char *)"MESHTOPO", meshtopo_handler,
								RAK_ATCMD_PERM_READ);
	ok &= api.system.atMode.add((char *)"MESHTOPODIAG",
								(char *)"Read back the last topology frame that arrived malformed (length/count mismatch or out-of-range link cost); empty when none since the last read. Usage: ATC+MESHTOPODIAG=?",
								(char *)"MESHTOPODIAG", meshtopodiag_handler,
								RAK_ATCMD_PERM_READ);
	ok &= api.system.atMode.add((char *)"MESHACKDIAG",
								(char *)"Read back why the last DATA_ROOTWARD auto-ACK was or was not sent. Usage: ATC+MESHACKDIAG=?",
								(char *)"MESHACKDIAG", meshackdiag_handler,
								RAK_ATCMD_PERM_READ);
	ok &= api.system.atMode.add((char *)"MESHNODEDEVICEID",
								(char *)"Set the 6-byte mesh node device id (12 hex chars). Usage: ATC+MESHNODEDEVICEID=<12 hex> / ATC+MESHNODEDEVICEID=?",
								(char *)"MESHNODEDEVICEID", meshnodedeviceid_handler,
								RAK_ATCMD_PERM_READ | RAK_ATCMD_PERM_WRITE);
	ok &= api.system.atMode.add((char *)"MESHCLAIM",
								(char *)"Force an immediate address claim (or join request, if not yet addressed) instead of waiting for the normal schedule. =meshwide also asks every other attached node to do the same. Usage: ATC+MESHCLAIM[=meshwide]",
								(char *)"MESHCLAIM", meshclaim_handler,
								RAK_ATCMD_PERM_WRITE);
	ok &= api.system.atMode.add((char *)"MESHTOPOSEND",
								(char *)"Force an immediate topology report instead of waiting for the next event or the slow backstop. =meshwide also asks every other attached node to do the same. Usage: ATC+MESHTOPOSEND[=meshwide]",
								(char *)"MESHTOPOSEND", meshtoposend_handler,
								RAK_ATCMD_PERM_WRITE);
	ok &= api.system.atMode.add((char *)"MESHBEACON",
								(char *)"Force an immediate beacon instead of waiting for the adaptive schedule. =meshwide also asks every other attached node to do the same. Usage: ATC+MESHBEACON[=meshwide]",
								(char *)"MESHBEACON", meshbeacon_handler,
								RAK_ATCMD_PERM_WRITE);
	ok &= api.system.atMode.add((char *)"LBT",
								(char *)"Listen-before-talk RSSI threshold in dBm (negative); the channel is busy when the sampled RSSI is above it. 0 selects the adaptive threshold, which starts from the measured noise floor. The optional second value sets how close it may come to that floor. Usage: ATC+LBT=<dBm|0>[:<delta_min dB>] / ATC+LBT=? reports <threshold>:<instantaneous RSSI>:<noise floor>:<min delta>",
								(char *)"LBT", lbt_handler,
								RAK_ATCMD_PERM_READ | RAK_ATCMD_PERM_WRITE);
	return ok;
}

// STATUS //

/** Network modes as text array*/
char *nwm_list[] = {"P2P", "LoRaWAN", "FSK"};

/**
 * @brief Print device status over Serial
 *
 * @param port Serial port used
 * @param cmd char array with the received AT command
 * @param param char array with the received AT command parameters
 * @return int result of command parsing
 * 			AT_OK AT command & parameters valid
 * 			AT_PARAM_ERROR command or parameters invalid
 */
int status_handler(SERIAL_PORT port, char *cmd, stParam *param)
{
	String value_str = "";
	int nw_mode = 0;
    HardwareSerial* serialX;
    if (port == SERIAL_UART1)
    {
        serialX = &Serial1;
    }
    else if (port == SERIAL_UART2)
    {
        serialX = &Serial;
    }

    if ((param->argc == 1 && !strcmp(param->argv[0], "?")) || (param->argc == 0))
	{
		AT_PRINTF(serialX, "Device Status:");
		value_str = api.system.hwModel.get();
		value_str.toUpperCase();
		AT_PRINTF(serialX, "Module: %s", value_str.c_str());
		AT_PRINTF(serialX, "Version: %s", api.system.firmwareVer.get().c_str());
        nw_mode = api.lora.nwm.get();
		AT_PRINTF(serialX, "Network mode %s", nwm_list[nw_mode]);
        AT_PRINTF(serialX, "Frequency = %d", api.lora.pfreq.get());
        AT_PRINTF(serialX, "SF = %d", api.lora.psf.get());
        AT_PRINTF(serialX, "BW = %d", api.lora.pbw.get());
        AT_PRINTF(serialX, "CR = %d", api.lora.pcr.get());
        AT_PRINTF(serialX, "Preamble length = %d", api.lora.ppl.get());
        AT_PRINTF(serialX, "TX power = %d", api.lora.ptp.get());
        AT_PRINTF(serialX, "Low datarate optimization = %s", api.lora.lowDataRateOptimize.get() ? "ON" : "OFF");
        AT_PRINTF(serialX, "CRC = %s", api.lora.crc.get() ? "ON" : "OFF");
        AT_PRINTF(serialX, "Rx Gain %s", api.lora.rxgain.get() ? "ON" : "OFF");
        AT_PRINTF(serialX, "Fixed length payload = %s", api.lora.fixLengthPayload.get() ? "ON" : "OFF");
		AT_PRINTF(serialX, "Payload length = %d", api.lora.payloadLength.get());
	}
	else 
	{
		return AT_PARAM_ERROR;
	}
	return AT_OK;
}

// FEATURES //

/**
 * @brief Report firmware capabilities. Usage: ATC+FEATURES=?
 *        Reply: 'ATC+FEATURES=<p2p>:<widechannels>:<narrowchannels>:<mesh>'
 *          - <p2p>            1 when classic ATC+P2P is available
 *          - <widechannels>   1 when the wide channels (BW index 7) work
 *          - <narrowchannels> 1 when the narrow channels (BW index 4) work
 *          - <mesh>           1 when the LoRa P2P mesh is present
 *        New capabilities are appended as extra fields; hosts parse the
 *        first four and ignore the rest.
 */
int features_handler(SERIAL_PORT port, char *cmd, stParam *param)
{
	if ((param->argc == 1 && !strcmp(param->argv[0], "?")) || param->argc == 0)
	{
		atcmd_printf("%s=1:1:1:1", cmd);
		return AT_NO_STATUS;
	}
	return AT_PARAM_ERROR;
}

/**
 * @brief Report this WiRocRAK3172 build's own firmware version (WIROC_FW_VERSION,
 *        app.h), bumped on any change to this firmware at all, not just a
 *        host-visible one. Distinct from api.system.firmwareVer.get() (the
 *        underlying RUI3 SDK/base build, reported by ATC+STATUS), which does
 *        not change when this repo's own firmware does.
 *        Usage: ATC+FWVERSION=?
 */
int fwversion_handler(SERIAL_PORT port, char *cmd, stParam *param)
{
	if ((param->argc == 1 && !strcmp(param->argv[0], "?")) || param->argc == 0)
	{
		atcmd_printf("%s=%d", cmd, WIROC_FW_VERSION);
		return AT_NO_STATUS;
	}
	return AT_PARAM_ERROR;
}


// MESH //

/**
 * @brief Enable/disable mesh mode. Usage: ATC+MESH=<0|1> / ATC+MESH=?
 */
int mesh_handler(SERIAL_PORT port, char *cmd, stParam *param)
{
	if (param->argc == 1 && !strcmp(param->argv[0], "?"))
	{
		atcmd_printf("%s=%d", cmd, mesh_is_enabled() ? 1 : 0);
		return AT_NO_STATUS;
	}
	else if (param->argc == 1)
	{
		uint32_t enabled;
		if (0 != at_check_digital_uint32_t(param->argv[0], &enabled))
			return AT_PARAM_ERROR;
		if (enabled > 1)
			return AT_PARAM_ERROR;
		mesh_set_enabled(enabled != 0);
		mesh_config_save();
		return AT_OK;
	}
	return AT_PARAM_ERROR;
}

/**
 * @brief Listen-before-talk RSSI threshold and its minimum margin over the
 *        noise floor.  Usage: ATC+LBT=<dBm|0>[:<delta_min dB>] / ATC+LBT=?
 */
int lbt_handler(SERIAL_PORT port, char *cmd, stParam *param)
{
	if (param->argc == 1 && !strcmp(param->argv[0], "?"))
	{
		/* <threshold>:<instantaneous RSSI>:<noise floor>:<min delta> */
		atcmd_printf("%s=%d:%d:%d:%d", cmd, lbt_get_threshold(), lbt_get_rssi(),
					 lbt_get_noise_floor(), lbt_get_delta_min());
		return AT_NO_STATUS;
	}
	else if (param->argc == 1 || param->argc == 2)
	{
		char *end;
		long limit = strtol(param->argv[0], &end, 10);
		long delta = lbt_get_delta_min();
		if (end == param->argv[0] || *end != '\0' || limit < -128 || limit > 0)
			return AT_PARAM_ERROR;
		if (param->argc == 2)
		{
			delta = strtol(param->argv[1], &end, 10);
			if (end == param->argv[1] || *end != '\0' ||
				delta < 1 || delta > LBT_DELTA_MAX_DB)
				return AT_PARAM_ERROR;
		}
		/* Both parsed before either applies: a bad delta must not leave a
		 * half-applied threshold behind. */
		lbt_set_rssi_limit((int16_t)limit);       /* persists */
		lbt_set_delta_min((int16_t)delta);        /* persists */
		return AT_OK;
	}
	return AT_PARAM_ERROR;
}

/**
 * @brief Set this node as the mesh root/gateway.
 *        Usage: ATC+ACTIVEROOT=<0|1> / ATC+ACTIVEROOT=?
 */
int activeroot_handler(SERIAL_PORT port, char *cmd, stParam *param)
{
	if (param->argc == 1 && !strcmp(param->argv[0], "?"))
	{
		atcmd_printf("%s=%d", cmd, mesh_is_root() ? 1 : 0);
		return AT_NO_STATUS;
	}
	else if (param->argc == 1)
	{
		uint32_t root;
		if (0 != at_check_digital_uint32_t(param->argv[0], &root))
			return AT_PARAM_ERROR;
		if (root > 1)
			return AT_PARAM_ERROR;
		mesh_set_root(root != 0);
		mesh_config_save();
		return AT_OK;
	}
	return AT_PARAM_ERROR;
}

/**
 * @brief Set this node as a passive standby root.  It transmits nothing: it
 *        mirrors the rootward frames it overhears to its host (ATC+REC) and promotes
 *        itself to active root if the active root stops answering.
 *        Usage: ATC+STANDBYROOT=<0|1> / ATC+STANDBYROOT=?
 */
int standbyroot_handler(SERIAL_PORT port, char *cmd, stParam *param)
{
	if (param->argc == 1 && !strcmp(param->argv[0], "?"))
	{
		atcmd_printf("%s=%d", cmd, mesh_is_standby() ? 1 : 0);
		return AT_NO_STATUS;
	}
	else if (param->argc == 1)
	{
		uint32_t standby;
		if (0 != at_check_digital_uint32_t(param->argv[0], &standby))
			return AT_PARAM_ERROR;
		if (standby > 1)
			return AT_PARAM_ERROR;
		mesh_set_standby(standby != 0);
		mesh_config_save();
		return AT_OK;
	}
	return AT_PARAM_ERROR;
}

/**
 * @brief Set/read the 6-byte mesh node device id (12 hex chars).
 *        Usage: ATC+MESHNODEDEVICEID=<12 hex> / ATC+MESHNODEDEVICEID=?
 *
 *        The node device id is host-provisioned (from the host's own Bluetooth
 *        address) and persisted in flash.  Without one the mesh neither starts
 *        nor joins.
 */
int meshnodedeviceid_handler(SERIAL_PORT port, char *cmd, stParam *param)
{
	if (param->argc == 1 && !strcmp(param->argv[0], "?"))
	{
		uint8_t device_id[MESH_NODE_DEVICE_ID_LEN];
		mesh_get_node_device_id(device_id);
		atcmd_printf("%s=", cmd);
		for (uint8_t i = 0; i < MESH_NODE_DEVICE_ID_LEN; i++)
		{
			atcmd_printf("%02X", device_id[i]);
		}
		return AT_NO_STATUS;
	}
	else if (param->argc == 1)
	{
		uint8_t device_id[MESH_NODE_DEVICE_ID_LEN];
		uint32_t len = (uint32_t)strlen(param->argv[0]);
		if (len != MESH_NODE_DEVICE_ID_LEN * 2)
			return AT_PARAM_ERROR;
		if (0 != at_check_hex_param(param->argv[0], len, device_id))
			return AT_PARAM_ERROR;
		mesh_set_node_device_id(device_id);
		mesh_config_save();
		return AT_OK;
	}
	return AT_PARAM_ERROR;
}

/**
 * @brief Get mesh state. Usage: ATC+MESHSTATE=?
 *        Returns
 *        '<enabled>:<is root>:<own addr>:<txq>:<state>:<alloc>:<alloc ver>:<parent addr>:<hops>:<path cost>:<demod floor x10>:<parent snr x10>:<neighbour-count>:<epoch>:<overhead%>:<ackms>:<standby>'
 *        with fields:
 *          - <enabled>          1 when mesh mode is on
 *          - <is root>        1 on the gateway
 *          - <own addr>         this node's mesh address (0 = unassigned)
 *          - <txq>              mesh transmit-queue depth -- module-generated frames
 *                               still queued for the radio, 0..8 (0 = idle; 8 = full,
 *                               so new frames are dropped)
 *          - <state>            0=unassigned 1=joining 2=joined
 *          - <alloc>            number of addresses the root has allocated
 *          - <alloc ver>        bumped on every real change to the allocation table --
 *                               compare across two polls (or against MESHTOPO's own
 *                               read) to tell a real table change from two snapshots
 *                               just landing on different sides of one
 *          - <parent addr>      current parent address (0 = none)
 *          - <hops>/<path cost> route to the root
 *          - <demod floor x10>  LoRa demodulation floor for the active spreading
 *                               factor, 0.1 dB units (negative) -- the reference
 *                               <parent snr x10> is a margin over, see mesh_route_link_cost()
 *          - <parent snr x10>   smoothed SNR of the link to the current parent, 0.1 dB
 *                               units -- the value <path cost> was last computed from;
 *                               0 when there is no parent
 *          - <neighbour-count>  live neighbour count
 *          - <epoch>            root's boot number (incremented on every boot; only
 *                               its low 3 bits ride the beacon) as last seen by this node
 *          - <overhead%>        control-plane share of the airtime transmitted,
 *                               0..100 (100 == no data frames at all)
 *          - <ackms>            derived per-hop ACK timeout (datarate dependent)
 *          - <standby>          1 when this node is a passive standby root (M7)
 *        ...followed by the usual tx/rx counters, then a trailing
 *        '<devid>' -- this node's own 6-byte device id as 12 hex chars (the
 *        same value ATC+MESHNODEDEVICEID reports), so a host that only polls
 *        MESHSTATE can still self-identify without a second command.
 */
int meshstate_handler(SERIAL_PORT port, char *cmd, stParam *param)
{
	if ((param->argc == 1 && !strcmp(param->argv[0], "?")) || param->argc == 0)
	{
		mesh_counters_t c;
		uint8_t device_id[MESH_NODE_DEVICE_ID_LEN];
		mesh_get_counters(&c);
		mesh_get_node_device_id(device_id);
		atcmd_printf("%s=%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:", cmd,
					 mesh_is_enabled() ? 1 : 0,
					 mesh_is_root() ? 1 : 0,
					 mesh_get_address(),
					 mesh_tx_queue_count(),
					 (int)mesh_get_state(),
					 mesh_root_alloc_count(),
					 mesh_root_alloc_version(),
					 mesh_get_parent(),
					 mesh_get_hops(),
					 mesh_get_path_cost(),
					 (int)mesh_get_demod_floor_x10(),
					 (int)mesh_get_parent_snr_x10(),
					 mesh_get_neighbor_count(),
					 mesh_get_epoch(),
					 mesh_get_overhead_pct(),
					 (int)mesh_get_link_ack_timeout_ms(),
					 mesh_is_standby() ? 1 : 0,
					 c.tx_ok,
					 c.tx_busy,
					 c.tx_assign,
					 c.rx_any,
					 c.rx_assign,
					 c.adopt,
					 c.tx_host,
					 c.rx_downlink,
					 (int)c.last_type);
		p2p_printf_hex(device_id, sizeof(device_id));
		{
			/* TEMP: last unknown-device-id frame as type:src:plen:devid:last_hop:rssi:snr:age_ms. */
			uint8_t t = 0, usrc = 0, uplen = 0, lh = 0, ud[MESH_NODE_DEVICE_ID_LEN] = {0};
			int16_t urssi = 0;
			int8_t usnr = 0;
			uint32_t uage = 0;
			if (mesh_unknown_devid_report(&t, &usrc, &uplen, ud, &lh, &urssi, &usnr, &uage)) {
				atcmd_printf(":%d:%d:%d:", t, usrc, uplen);
				p2p_printf_hex(ud, sizeof(ud));
				atcmd_printf(":%d:%d:%d:%lu", lh, urssi, usnr, (unsigned long)uage);
			} else {
				atcmd_printf(":0:0:0:000000000000:0:0:0:0");
			}
		}
		return AT_NO_STATUS;
	}
	return AT_PARAM_ERROR;
}


/**
 * @brief Get the topology map this node knows: one line, rows separated by '|'.
 *        Usage: ATC+MESHTOPO=?
 *
 *        Every node serves what it knows: its own row (live from the neighbour
 *        table) plus a row for each descendant whose report it has passed
 *        rootward.  The root node, being the root, covers the whole network;
 *        any other node sees only the part of the tree it is on the path for.
 *        Each row is
 *        '<node addr>:<parent addr>:<btaddr>:<age ms>:<neighbour addr>=<effective cost>/<raw cost>,...'
 *        with fields:
 *          - <node addr>    the node the row describes (your own address, or a
 *                           descendant's whose report passed through you)
 *          - <parent addr>  that node's parent address (0 = none)
 *          - <btaddr>       that node's full 6-byte device id as 12 hex chars
 *                           (resolved for its own row by any node and for every row
 *                           by the root; six zero bytes when unknown)
 *          - <age ms>       how long ago this row was last refreshed by a claim,
 *                           topology report or beacon depth-match; 0 for your own
 *                           row (always live); 4294967295 (UINT32_MAX) for an
 *                           address that is allocated but has never reported in
 *          - trailing list  the neighbours this node hears, each with two costs
 *                           (omitted when none): <effective cost> is the worse
 *                           of the forward cost this node measures and the
 *                           reverse cost that neighbour itself reports hearing
 *                           from it -- what is actually used for routing (see
 *                           mesh_route_effective_cost()); <raw cost> is this
 *                           node's own one-directional (forward) measurement
 *                           alone, included for diagnosing asymmetric links
 *        Successive rows are joined with '|' on one output line; a node that
 *        knows no rows prints the empty reply 'ATC+MESHTOPO='.  A row ages out
 *        after MESH_TOPO_HOLD_MS; the reports are best-effort, refreshed
 *        event-driven and by a slow backstop.
 *
 *        LORA_IRQ also goes HIGH when a tree-edge, link-membership, or
 *        reported-cost change lands in this map, so the host can wait for
 *        the pin instead of polling.  Reading this command clears that
 *        condition (though the pin stays HIGH if a host message is still
 *        queued too).  For MESH_TOPO_FORCE_NOTIFY_MS (20 s) after a
 *        mesh-wide topology trigger (ATC+MESHTOPOSEND=meshwide), sent or
 *        received, it asserts on every incoming report regardless of
 *        whether anything changed, so the refresh is visibly confirmed.
 */
int meshtopo_handler(SERIAL_PORT port, char *cmd, stParam *param)
{
	if ((param->argc == 1 && !strcmp(param->argv[0], "?")) || param->argc == 0)
	{
		mesh_topo_row_t row;
		uint8_t n = mesh_topo_row_count();
		bool first = true;
		atcmd_printf("%s=", cmd);
		for (uint8_t i = 0; i < n; i++)
		{
			if (!mesh_topo_row(i, &row))
				continue;
			uint8_t bt[MESH_NODE_DEVICE_ID_LEN] = {0};
			mesh_lookup_device_id(row.addr, bt);
			atcmd_printf("%s%d:%d:", first ? "" : "|", row.addr, row.parent);
			p2p_printf_hex(bt, sizeof(bt));
			atcmd_printf(":%lu", (unsigned long)row.age_ms);
			first = false;
			for (uint8_t j = 0; j < row.count; j++)
			{
				atcmd_printf("%s%d=%d/%d", (j == 0) ? ":" : ",",
							 row.neighbor[j], row.cost[j], row.raw_cost[j]);
			}
		}
		atcmd_printf("\r\n");
		MessageQueue_setTopoDirty(false); /* host has the latest map now */
		return AT_NO_STATUS;
	}
	return AT_PARAM_ERROR;
}

/**
 * @brief Read back the last topology frame that arrived malformed.
 *
 * Empty (just the command echo) when no bad frame has been captured since the
 * last read; otherwise `src:plen:count:rssi:snr:gap_ms:<raw payload hex>`. The
 * payload is the received bytes (parent | count | {addr<<4|cost}...), so the
 * host can see whether the length was inflated or the bytes clobbered.
 * `rssi`/`snr` are this frame's own radio metrics and `gap_ms` is how long
 * since the previous frame of any type arrived (0 = none seen yet since
 * boot) -- together they tell weak-signal noise apart from two receptions
 * landing close enough together to suspect the continuous-RX buffer race.
 */
int meshtopodiag_handler(SERIAL_PORT port, char *cmd, stParam *param)
{
	if ((param->argc == 1 && !strcmp(param->argv[0], "?")) || param->argc == 0)
	{
		mesh_topo_diag_t d;
		atcmd_printf("%s=", cmd);
		if (mesh_topo_diag_take(&d))
		{
			atcmd_printf("%d:%d:%d:%d:%d:%lu:", d.src, d.plen, d.count,
						 d.rssi, d.snr, (unsigned long)d.gap_ms);
			for (uint8_t i = 0; i < d.payload_len; i++)
			{
				atcmd_printf("%02X", d.payload[i]);
			}
		}
		atcmd_printf("\r\n");
		return AT_NO_STATUS;
	}
	return AT_PARAM_ERROR;
}

/**
 * @brief Read back why the last DATA_ROOTWARD auto-ACK was or was not sent.
 *
 * Empty when no ack attempt has been seen since the last read; otherwise
 * `<src>:<reason>` with reason 0 = ack sent, 1 = wiroc_ack_requested() false,
 * 2 = dst < 2, 3 = LBT busy, 4 = psend refused.
 */
int meshackdiag_handler(SERIAL_PORT port, char *cmd, stParam *param)
{
	if ((param->argc == 1 && !strcmp(param->argv[0], "?")) || param->argc == 0)
	{
		uint8_t src, reason;
		atcmd_printf("%s=", cmd);
		if (mesh_ack_diag_take(&src, &reason))
		{
			atcmd_printf("%d:%d", src, reason);
		}
		atcmd_printf("\r\n");
		return AT_NO_STATUS;
	}
	return AT_PARAM_ERROR;
}

/**
 * @brief Force an immediate address claim (already addressed) or join
 *        request (not yet addressed), instead of waiting for the normal
 *        event/backstop schedule. AT_PARAM_ERROR when not applicable: this
 *        node is root/standby, or mesh is not running.
 *        With =meshwide, every other attached node is asked to do the same
 *        (flooded; see MESH_TYPE_TRIGGER).
 *        Usage: ATC+MESHCLAIM / ATC+MESHCLAIM=meshwide
 */
int meshclaim_handler(SERIAL_PORT port, char *cmd, stParam *param)
{
	if (param->argc == 0)
	{
		return mesh_request_claim() ? AT_OK : AT_PARAM_ERROR;
	}
	if (param->argc == 1 && at_param_is(param->argv[0], "meshwide"))
	{
		return mesh_request_all(MESH_TRIGGER_CLAIM) ? AT_OK : AT_PARAM_ERROR;
	}
	return AT_PARAM_ERROR;
}

/**
 * @brief Force an immediate topology report, instead of waiting for the
 *        next attach/parent-change event or the slow backstop.
 *        AT_PARAM_ERROR when not applicable: this node is root/standby, has
 *        no parent yet, or mesh is not running.
 *        With =meshwide, every other attached node is asked to do the same
 *        (flooded; see MESH_TYPE_TRIGGER), and every node -- including this
 *        one -- asserts LORA_IRQ on every TOPOLOGY report it absorbs for the
 *        next MESH_TOPO_FORCE_NOTIFY_MS, so the refresh is visibly confirmed
 *        on ATC+MESHTOPO even where nothing actually changed.
 *        Usage: ATC+MESHTOPOSEND / ATC+MESHTOPOSEND=meshwide
 */
int meshtoposend_handler(SERIAL_PORT port, char *cmd, stParam *param)
{
	if (param->argc == 0)
	{
		return mesh_request_topology_report() ? AT_OK : AT_PARAM_ERROR;
	}
	if (param->argc == 1 && at_param_is(param->argv[0], "meshwide"))
	{
		return mesh_request_all(MESH_TRIGGER_TOPOLOGY) ? AT_OK : AT_PARAM_ERROR;
	}
	return AT_PARAM_ERROR;
}

/**
 * @brief Force an immediate beacon, instead of waiting for the adaptive
 *        schedule (which can back off as far as MESH_BEACON_MAX_MS). Valid
 *        on the root too. AT_PARAM_ERROR when not applicable: standby
 *        (never beacons), a non-root node with no address/parent yet, or
 *        mesh is not running.
 *        With =meshwide, every other attached node is asked to do the same
 *        (flooded; see MESH_TYPE_TRIGGER).
 *        Usage: ATC+MESHBEACON / ATC+MESHBEACON=meshwide
 */
int meshbeacon_handler(SERIAL_PORT port, char *cmd, stParam *param)
{
	if (param->argc == 0)
	{
		return mesh_request_beacon() ? AT_OK : AT_PARAM_ERROR;
	}
	if (param->argc == 1 && at_param_is(param->argv[0], "meshwide"))
	{
		return mesh_request_all(MESH_TRIGGER_BEACON) ? AT_OK : AT_PARAM_ERROR;
	}
	return AT_PARAM_ERROR;
}


/**
 * @brief Configures the P2P parameters of the device
 * Including lowDataRateOptimization, crc and payload length.
 *
 * @param port Serial port used
 * @param cmd char array with the received AT command
 * @param param char array with the received AT command parameters
 * @return int result of command parsing
 * 			AT_OK AT command & parameters valid
 * 			AT_PARAM_ERROR command or parameters invalid
 * 
 * Note: This is almost a copy of the orginal AT config command, only with some added paramters.
 * Original found in RAK-STM32-RUI/cores/STM32WLE/component/service/mode/cli/atcmd_p2p.c
 */
int config_handler(SERIAL_PORT port, char *cmd, stParam *param)
{
    HardwareSerial* serialX;
    /*
    if (port == SERIAL_UART1)
    {
        serialX = &Serial1;
    }
    else if (port == SERIAL_UART2)
    {
        serialX = &Serial;
    }
    AT_PRINTF(serialX, "argc %d", param->argc);
    AT_PRINTF(serialX, "arcv %s", param->argv[0]);
    */
    if (param->argc == 1 && !strcmp(param->argv[0], "?"))
    {
        bool useRuntime = get_useRuntimeConfigP2P();
        atcmd_printf("%s=", cmd);
        atcmd_printf("%d:", useRuntime ? 1 : 0);
        if (useRuntime)
        {
            runtimeConfigP2P_t runtimeConfigP2P;
            get_runtimeConfigP2P(&runtimeConfigP2P);
            atcmd_printf("%u:", runtimeConfigP2P.frequency);
            atcmd_printf("%u:", runtimeConfigP2P.spreading_factor);
            atcmd_printf("%u:", runtimeConfigP2P.bandwidth);  
            atcmd_printf("%u:", runtimeConfigP2P.coding_rate);
            atcmd_printf("%u:", runtimeConfigP2P.preamble_length);
            atcmd_printf("%u:", runtimeConfigP2P.txpower);
			atcmd_printf("%d:", runtimeConfigP2P.low_data_rate_optimize);
			atcmd_printf("%d:", runtimeConfigP2P.crc_on);
            atcmd_printf("%d:", runtimeConfigP2P.rxgain);
            atcmd_printf("%d:", runtimeConfigP2P.drf1268dscompatmode);
            atcmd_printf("%d:", runtimeConfigP2P.sendack);
			atcmd_printf("%u:", runtimeConfigP2P.payload_len);
			atcmd_printf("%d:", mesh_is_enabled() ? 1 : 0);
			atcmd_printf("%d:", mesh_is_root() ? 1 : 0);
			atcmd_printf("%d", mesh_is_standby() ? 1 : 0);
        }
        else
	   	{
            atcmd_printf("%u:", service_lora_p2p_get_freq());
            atcmd_printf("%u:", service_lora_p2p_get_sf());
            atcmd_printf("%u:", service_lora_p2p_get_bandwidth());
            atcmd_printf("%u:", service_lora_p2p_get_codingrate());
            atcmd_printf("%u:", service_lora_p2p_get_preamlen());
            atcmd_printf("%u:", service_lora_p2p_get_powerdbm());
			atcmd_printf("%d:", service_lora_p2p_get_low_datarate_optimize());
			atcmd_printf("%d:", service_lora_p2p_get_crcon());
            atcmd_printf("%d:", service_lora_p2p_get_rxgain());
            atcmd_printf("%d:", service_lora_p2p_get_drf1268dscompatmode());
            atcmd_printf("%d:", service_lora_p2p_get_sendack());
			atcmd_printf("%u:", service_lora_p2p_get_payloadlen());
			atcmd_printf("%d:", mesh_is_enabled() ? 1 : 0);
			atcmd_printf("%d:", mesh_is_root() ? 1 : 0);
			atcmd_printf("%d", mesh_is_standby() ? 1 : 0);
        }
        {
            uint8_t device_id[MESH_NODE_DEVICE_ID_LEN];
            mesh_get_node_device_id(device_id);
            atcmd_printf(":");
            for (uint8_t i = 0; i < MESH_NODE_DEVICE_ID_LEN; i++)
            {
                atcmd_printf("%02X", device_id[i]);
            }
        }
        return AT_NO_STATUS;
    }
    else if ((param->argc == 13 || param->argc == 17)
             && !strcmp(param->argv[0], "0"))
    {
        uint32_t frequency,spreading_factor,bandwidth,coding_rate,preamble_length,
			txpower, low_data_rate_optimize, crc_on, rxgain, drf1268dscompatmode,
            sendack, payload_len;
		bool b_crc_on, b_rxgain, b_low_data_rate_optimize, b_drf1268dscompatmode, b_sendack;
        uint32_t o_frequency,o_spreading_factor,o_bandwidth,o_coding_rate,
			o_preamble_length,o_txpower;
		bool o_low_data_rate_optimize, o_crc_on, o_rxgain, o_drf1268dscompatmode,
            o_sendack, o_fix_length_payload;
		uint8_t o_payload_len;
        uint8_t udrv_code;
        // argv[0] is the mandatory runtime-config selector (0 = stored config).
        // Optional trailing <mesh>:<root>:<standby>:<deviceid> parameters
        // (argc == 17).  The device id is the last parameter.
        bool haveMeshParams = (param->argc >= 17);
        uint32_t mesh_enabled = 0, is_root = 0, is_standby = 0;
        uint8_t mesh_device_id[MESH_NODE_DEVICE_ID_LEN] = {0};

        // Preserve current p2p parameters
        o_frequency = service_lora_p2p_get_freq();
        o_spreading_factor = service_lora_p2p_get_sf();
        o_bandwidth = service_lora_p2p_get_bandwidth();
        o_coding_rate = service_lora_p2p_get_codingrate();
        o_preamble_length = service_lora_p2p_get_preamlen();
        o_txpower = service_lora_p2p_get_powerdbm();
		o_low_data_rate_optimize = service_lora_p2p_get_low_datarate_optimize();
		o_crc_on = service_lora_p2p_get_crcon();
        o_rxgain = service_lora_p2p_get_rxgain();
		o_payload_len = service_lora_p2p_get_payloadlen();
        o_drf1268dscompatmode = service_lora_p2p_get_drf1268dscompatmode();
        o_sendack = service_lora_p2p_get_sendack();
		o_fix_length_payload = service_lora_p2p_get_fix_length_payload();

        // Exchange parameters (argv[0] is the runtime-config selector)
        if (0 != at_check_digital_uint32_t(param->argv[1], &frequency))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[2], &spreading_factor))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[3], &bandwidth))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[4], &coding_rate))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[5], &preamble_length))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[6], &txpower))
            return AT_PARAM_ERROR;
		if (0 != at_check_digital_uint32_t(param->argv[7], &low_data_rate_optimize))
            return AT_PARAM_ERROR;
		if (0 != at_check_digital_uint32_t(param->argv[8], &crc_on))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[9], &rxgain))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[10], &drf1268dscompatmode))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[11], &sendack))
            return AT_PARAM_ERROR;
		if (0 != at_check_digital_uint32_t(param->argv[12], &payload_len))
            return AT_PARAM_ERROR;


        if (haveMeshParams)
        {
            if (0 != at_check_digital_uint32_t(param->argv[13], &mesh_enabled))
                return AT_PARAM_ERROR;
            if (0 != at_check_digital_uint32_t(param->argv[14], &is_root))
                return AT_PARAM_ERROR;
            if (0 != at_check_digital_uint32_t(param->argv[15], &is_standby))
                return AT_PARAM_ERROR;
            if (mesh_enabled > 1 || is_root > 1 || is_standby > 1)
                return AT_PARAM_ERROR;
            // The two roles are mutually exclusive.
            if (is_root && is_standby)
                return AT_PARAM_ERROR;
            // The node device id is mandatory whenever the mesh tail is present;
            // it is the last parameter.
            {
                const char *devid = param->argv[16];
                uint32_t tlen = (uint32_t)strlen(devid);
                if (tlen != MESH_NODE_DEVICE_ID_LEN * 2)
                    return AT_PARAM_ERROR;
                if (0 != at_check_hex_param(devid, tlen, mesh_device_id))
                    return AT_PARAM_ERROR;
            }
        }

        if ((frequency < 150e6) || (frequency > 960e6))
            return AT_PARAM_ERROR;

        if ( spreading_factor < 5 || spreading_factor > 12)
            return AT_PARAM_ERROR;

        if (coding_rate > 4)
            return AT_PARAM_ERROR;

        if(preamble_length< 5 || preamble_length > 65535)
            return AT_PARAM_ERROR;

        if (txpower < 5 || txpower > 22)
            return AT_PARAM_ERROR;

		b_low_data_rate_optimize = low_data_rate_optimize != 0;
		b_crc_on = crc_on != 0;
		b_rxgain = rxgain != 0;
        b_drf1268dscompatmode = drf1268dscompatmode != 0;
        b_sendack = sendack != 0;
		
		if (payload_len > 255)
            return AT_PARAM_ERROR;

        // Can only configure when recieve mode not enabled
        api.lora.precv(0);

        // Check and save parameters
        udrv_code = service_lora_p2p_set_freq(frequency);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_set_sf((uint8_t)spreading_factor);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_set_bandwidth(bandwidth);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_set_codingrate((uint8_t)coding_rate);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_set_preamlen((uint16_t)preamble_length);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_set_powerdbm((uint8_t)txpower);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
		udrv_code = service_lora_p2p_set_low_datarate_optimize(b_low_data_rate_optimize);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
		udrv_code = service_lora_p2p_set_crcon(b_crc_on);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_set_rxgain(b_rxgain);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_set_drf1268dscompatmode(b_drf1268dscompatmode);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_set_sendack(b_sendack);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
		udrv_code = service_lora_p2p_set_payloadlen(payload_len);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
		udrv_code = service_lora_p2p_set_fix_length_payload(payload_len > 0);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;

        // CAD stays off: the WiRoc host does its own timing and a blocking CAD
        // blows its reply window.
        api.lora.cad.set(false);
        // A pinned LBT threshold is a calibration for one site; a fresh
        // P2P/P2PM means the node may be somewhere else, so go adaptive.
        lbt_set_rssi_limit(0);

        if (haveMeshParams)
        {
            mesh_set_enabled(mesh_enabled != 0);
            mesh_set_root(is_root != 0);
            mesh_set_standby(is_standby != 0);
            mesh_set_node_device_id(mesh_device_id);
            mesh_config_save();
        }

        set_useRuntimeConfigP2P(false);
        api.lora.precv(65533);
        release_tx_indicator();
        return AT_OK;

        STEP_ATP2P_CHECK_ERROR_CODE:
        //Restore the previous parameters
        service_lora_p2p_set_freq(o_frequency);
        service_lora_p2p_set_sf((uint8_t)o_spreading_factor);
        service_lora_p2p_set_bandwidth(o_bandwidth);
        service_lora_p2p_set_codingrate((uint8_t)o_coding_rate);
        service_lora_p2p_set_preamlen((uint16_t)o_preamble_length);
        service_lora_p2p_set_powerdbm((uint8_t)o_txpower);
		service_lora_p2p_set_low_datarate_optimize(o_low_data_rate_optimize);
		service_lora_p2p_set_crcon(o_crc_on);
        service_lora_p2p_set_rxgain(o_rxgain);
        service_lora_p2p_set_drf1268dscompatmode(o_drf1268dscompatmode);
        service_lora_p2p_set_sendack(o_sendack);
		service_lora_p2p_set_payloadlen((uint8_t)o_payload_len);
		service_lora_p2p_set_fix_length_payload(o_fix_length_payload);
		
        api.lora.precv(65533);
		
        release_tx_indicator();
        //Check and return error code
        return at_error_code_form_udrv(udrv_code);
    }
    else if ((param->argc == 13 || param->argc == 17)
             && !strcmp(param->argv[0], "1")) { //for runtime setting
        uint32_t frequency,spreading_factor,bandwidth,coding_rate,preamble_length,
			txpower, low_data_rate_optimize, crc_on, rxgain, drf1268dscompatmode,
            sendack, payload_len;
        uint32_t o_frequency,o_spreading_factor,o_bandwidth,o_coding_rate,o_preamble_length,o_txpower;
		bool o_low_data_rate_optimize, o_crc_on, o_rxgain, o_drf1268dscompatmode, 
            o_sendack, o_fix_length_payload;
		uint8_t o_payload_len;
        uint8_t udrv_code;
        // argv[0] is the mandatory runtime-config selector (1 = runtime config).
        // Optional trailing <mesh>:<root>:<standby>:<deviceid> parameters
        // (argc == 17).  The device id is the last parameter.
        bool haveMeshParams = (param->argc >= 17);
        uint32_t mesh_enabled = 0, is_root = 0, is_standby = 0;
        uint8_t mesh_device_id[MESH_NODE_DEVICE_ID_LEN] = {0};
        bool o_useRuntimeConfig = get_useRuntimeConfigP2P();
        runtimeConfigP2P_t runtimeConfigP2P;

        // Preserve current p2p parameters
        if (o_useRuntimeConfig) {
            get_runtimeConfigP2P(&runtimeConfigP2P);
            o_frequency = runtimeConfigP2P.frequency;
            o_spreading_factor = runtimeConfigP2P.spreading_factor;
            if (SERVICE_LORA_P2P == service_lora_p2p_get_nwm()) {
                o_bandwidth = runtimeConfigP2P.bandwidth;
            }
            else if (SERVICE_LORA_FSK == service_lora_p2p_get_nwm()) {
                o_bandwidth = runtimeConfigP2P.fsk_rxbw;
            }
            o_coding_rate = runtimeConfigP2P.coding_rate;
            o_preamble_length = runtimeConfigP2P.preamble_length;
            o_txpower = runtimeConfigP2P.txpower;
			o_low_data_rate_optimize = runtimeConfigP2P.low_data_rate_optimize;
			o_crc_on = runtimeConfigP2P.crc_on;
            o_rxgain = runtimeConfigP2P.rxgain;
            o_drf1268dscompatmode = runtimeConfigP2P.drf1268dscompatmode;
            o_sendack = runtimeConfigP2P.sendack;
			o_payload_len = runtimeConfigP2P.payload_len;
			o_fix_length_payload = runtimeConfigP2P.fix_length_payload;
        }
        else {
            o_frequency = service_lora_p2p_get_freq();
            o_spreading_factor = service_lora_p2p_get_sf();
            o_bandwidth = service_lora_p2p_get_bandwidth();
            o_coding_rate = service_lora_p2p_get_codingrate();
            o_preamble_length = service_lora_p2p_get_preamlen();
            o_txpower = service_lora_p2p_get_powerdbm();
			o_low_data_rate_optimize = service_lora_p2p_get_low_datarate_optimize();
			o_crc_on = service_lora_p2p_get_crcon();
            o_rxgain = service_lora_p2p_get_rxgain();
            o_drf1268dscompatmode = service_lora_p2p_get_drf1268dscompatmode();
            o_sendack = service_lora_p2p_get_sendack();
			o_payload_len = service_lora_p2p_get_payloadlen();
			o_fix_length_payload = service_lora_p2p_get_fix_length_payload();
        }

        // Exchange parameters (argv[0] is the runtime-config selector)
        if (0 != at_check_digital_uint32_t(param->argv[1], &frequency))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[2], &spreading_factor))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[3], &bandwidth))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[4], &coding_rate))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[5], &preamble_length))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[6], &txpower))
            return AT_PARAM_ERROR;
		if (0 != at_check_digital_uint32_t(param->argv[7], &low_data_rate_optimize))
            return AT_PARAM_ERROR;
		if (0 != at_check_digital_uint32_t(param->argv[8], &crc_on))
            return AT_PARAM_ERROR;
		if (0 != at_check_digital_uint32_t(param->argv[9], &rxgain))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[10], &drf1268dscompatmode))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[11], &sendack))
            return AT_PARAM_ERROR;
		if (0 != at_check_digital_uint32_t(param->argv[12], &payload_len))
            return AT_PARAM_ERROR;

        if (haveMeshParams)
        {
            if (0 != at_check_digital_uint32_t(param->argv[13], &mesh_enabled))
                return AT_PARAM_ERROR;
            if (0 != at_check_digital_uint32_t(param->argv[14], &is_root))
                return AT_PARAM_ERROR;
            if (0 != at_check_digital_uint32_t(param->argv[15], &is_standby))
                return AT_PARAM_ERROR;
            if (mesh_enabled > 1 || is_root > 1 || is_standby > 1)
                return AT_PARAM_ERROR;
            // The two roles are mutually exclusive.
            if (is_root && is_standby)
                return AT_PARAM_ERROR;
            // The node device id is mandatory whenever the mesh tail is present;
            // it is the last parameter.
            {
                const char *devid = param->argv[16];
                uint32_t tlen = (uint32_t)strlen(devid);
                if (tlen != MESH_NODE_DEVICE_ID_LEN * 2)
                    return AT_PARAM_ERROR;
                if (0 != at_check_hex_param(devid, tlen, mesh_device_id))
                    return AT_PARAM_ERROR;
            }
        }

        // Compatible old SPEC for bandwidth
        if (SERVICE_LORA_P2P == service_lora_p2p_get_nwm()) {
            if( bandwidth == 125 ) {
                bandwidth = 0;
            }
            else if( bandwidth == 250 ) {
                bandwidth = 1;
            }
            else if( bandwidth == 500 ) {
                bandwidth = 2;
            }
        }

        // Check parameters
		udrv_code = service_lora_p2p_check_runtime_freq(frequency);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P2_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_check_runtime_sf((uint8_t)spreading_factor);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P2_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_check_runtime_bandwidth(bandwidth);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P2_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_check_runtime_codingrate((uint8_t)coding_rate);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P2_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_check_runtime_preamlen((uint16_t)preamble_length);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P2_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_check_runtime_powerdbm((uint8_t)txpower);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P2_CHECK_ERROR_CODE;

		if (payload_len > 255)
			return AT_PARAM_ERROR;

        runtimeConfigP2P.frequency = frequency;
        runtimeConfigP2P.spreading_factor = (uint8_t)spreading_factor;
        if (SERVICE_LORA_P2P == service_lora_p2p_get_nwm()) {
            runtimeConfigP2P.bandwidth = bandwidth;
        }
        else if (SERVICE_LORA_FSK == service_lora_p2p_get_nwm()) {
            runtimeConfigP2P.fsk_rxbw = bandwidth;
        }
        runtimeConfigP2P.coding_rate = (uint8_t)coding_rate;
        runtimeConfigP2P.preamble_length = (uint16_t)preamble_length;
        runtimeConfigP2P.txpower = (uint8_t)txpower;
		runtimeConfigP2P.low_data_rate_optimize = low_data_rate_optimize != 0;
		runtimeConfigP2P.crc_on = crc_on != 0;
        runtimeConfigP2P.rxgain = rxgain != 0;
        runtimeConfigP2P.drf1268dscompatmode = drf1268dscompatmode != 0;
        runtimeConfigP2P.sendack = sendack != 0;
		runtimeConfigP2P.payload_len = (uint8_t)payload_len;
		runtimeConfigP2P.fix_length_payload = payload_len > 0;

        // Can only configure when recieve mode not enabled
        api.lora.precv(0);

        if (haveMeshParams)
        {
            mesh_set_enabled(mesh_enabled != 0);
            mesh_set_root(is_root != 0);
            mesh_set_standby(is_standby != 0);
            mesh_set_node_device_id(mesh_device_id);
            mesh_config_save();
        }

        set_runtimeConfigP2P(&runtimeConfigP2P);
        set_useRuntimeConfigP2P(true);
        // CAD stays off: the WiRoc host does its own timing and a blocking CAD
        // blows its reply window.
        api.lora.cad.set(false);
        // A pinned LBT threshold is a calibration for one site; a fresh
        // P2P/P2PM means the node may be somewhere else, so go adaptive.
        lbt_set_rssi_limit(0);
        service_lora_p2p_config();
        api.lora.precv(65533);
        release_tx_indicator();
        return AT_OK;

        STEP_ATP2P2_CHECK_ERROR_CODE:
        //Restore the previous parameters
        if (!o_useRuntimeConfig) {
            service_lora_p2p_set_freq(o_frequency);
            service_lora_p2p_set_sf((uint8_t)o_spreading_factor);
            service_lora_p2p_set_bandwidth(o_bandwidth);
            service_lora_p2p_set_codingrate((uint8_t)o_coding_rate);
            service_lora_p2p_set_preamlen((uint16_t)o_preamble_length);
            service_lora_p2p_set_powerdbm((uint8_t)o_txpower);
			service_lora_p2p_set_low_datarate_optimize(o_low_data_rate_optimize);
			service_lora_p2p_set_crcon(o_crc_on);
            service_lora_p2p_set_rxgain(o_rxgain);
            service_lora_p2p_set_drf1268dscompatmode(o_drf1268dscompatmode);
            service_lora_p2p_set_sendack(o_sendack);
			service_lora_p2p_set_payloadlen(o_payload_len);
			service_lora_p2p_set_fix_length_payload(o_fix_length_payload);
        }
        api.lora.precv(65533);
        release_tx_indicator();
        //Check and return error code
        return at_error_code_form_udrv(udrv_code);
    }
	else {
        return AT_PARAM_ERROR;
    }
}


/**
 * @brief Configures the P2P parameters of the device (ATC+P2P)
 *
 * This is the original command handler as it existed on the main branch,
 * before the mesh work.  It is kept verbatim so that old hosts that speak
 * the ATC+P2P layout keep working.  The mesh-aware variant lives in
 * config_handler() and is exposed as ATC+P2PM.
 *
 * ATC+P2P layout: <frequency>:<spreading factor>:<bandwidth>:<coding rate>:
 * <preamble length>:<tx power>:<low data rate optimize>:<crc on>:<rx gain>:
 * <drf1268dscompatmode>:<sendack>:<payload length>[:<runtime config 0|1>]
 *
 * @param port Serial port used
 * @param cmd char array with the received AT command
 * @param param char array with the received AT command parameters
 * @return int result of command parsing
 * 			AT_OK AT command & parameters valid
 * 			AT_PARAM_ERROR command or parameters invalid
 */
int config_handler_legacy(SERIAL_PORT port, char *cmd, stParam *param)
{
    if (param->argc == 1 && !strcmp(param->argv[0], "?"))
    {
        if (get_useRuntimeConfigP2P())
        {
            runtimeConfigP2P_t runtimeConfigP2P;
            get_runtimeConfigP2P(&runtimeConfigP2P);
            atcmd_printf("%s=", cmd);
            atcmd_printf("%u:", runtimeConfigP2P.frequency);
            atcmd_printf("%u:", runtimeConfigP2P.spreading_factor);
            atcmd_printf("%u:", runtimeConfigP2P.bandwidth);
            atcmd_printf("%u:", runtimeConfigP2P.coding_rate);
            atcmd_printf("%u:", runtimeConfigP2P.preamble_length);
            atcmd_printf("%u:", runtimeConfigP2P.txpower);
			atcmd_printf("%d:", runtimeConfigP2P.low_data_rate_optimize);
			atcmd_printf("%d:", runtimeConfigP2P.crc_on);
            atcmd_printf("%d:", runtimeConfigP2P.rxgain);
            atcmd_printf("%d:", runtimeConfigP2P.drf1268dscompatmode);
            atcmd_printf("%d:", runtimeConfigP2P.sendack);
			atcmd_printf("%u", runtimeConfigP2P.payload_len);
        }
        else
	   	{
            atcmd_printf("%s=", cmd);
            atcmd_printf("%u:", service_lora_p2p_get_freq());
            atcmd_printf("%u:", service_lora_p2p_get_sf());
            atcmd_printf("%u:", service_lora_p2p_get_bandwidth());
            atcmd_printf("%u:", service_lora_p2p_get_codingrate());
            atcmd_printf("%u:", service_lora_p2p_get_preamlen());
            atcmd_printf("%u:", service_lora_p2p_get_powerdbm());
			atcmd_printf("%d:", service_lora_p2p_get_low_datarate_optimize());
			atcmd_printf("%d:", service_lora_p2p_get_crcon());
            atcmd_printf("%d:", service_lora_p2p_get_rxgain());
            atcmd_printf("%d:", service_lora_p2p_get_drf1268dscompatmode());
            atcmd_printf("%d:", service_lora_p2p_get_sendack());
			atcmd_printf("%u", service_lora_p2p_get_payloadlen());
        }
        return AT_NO_STATUS;
    }
    else if (param->argc == 12 || (param->argc == 13 && !strcmp(param->argv[12],"0")))
    {
        uint32_t frequency,spreading_factor,bandwidth,coding_rate,preamble_length,
			txpower, low_data_rate_optimize, crc_on, rxgain, drf1268dscompatmode,
            sendack, payload_len;
		bool b_crc_on, b_rxgain, b_low_data_rate_optimize, b_drf1268dscompatmode, b_sendack;
        uint32_t o_frequency,o_spreading_factor,o_bandwidth,o_coding_rate,
			o_preamble_length,o_txpower;
		bool o_low_data_rate_optimize, o_crc_on, o_rxgain, o_drf1268dscompatmode,
            o_sendack, o_fix_length_payload;
		uint8_t o_payload_len;
        uint8_t udrv_code;

        // Preserve current p2p parameters
        o_frequency = service_lora_p2p_get_freq();
        o_spreading_factor = service_lora_p2p_get_sf();
        o_bandwidth = service_lora_p2p_get_bandwidth();
        o_coding_rate = service_lora_p2p_get_codingrate();
        o_preamble_length = service_lora_p2p_get_preamlen();
        o_txpower = service_lora_p2p_get_powerdbm();
		o_low_data_rate_optimize = service_lora_p2p_get_low_datarate_optimize();
		o_crc_on = service_lora_p2p_get_crcon();
        o_rxgain = service_lora_p2p_get_rxgain();
		o_payload_len = service_lora_p2p_get_payloadlen();
        o_drf1268dscompatmode = service_lora_p2p_get_drf1268dscompatmode();
        o_sendack = service_lora_p2p_get_sendack();
		o_fix_length_payload = service_lora_p2p_get_fix_length_payload();

        // Exchange parameters
        if (0 != at_check_digital_uint32_t(param->argv[0], &frequency))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[1], &spreading_factor))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[2], &bandwidth))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[3], &coding_rate))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[4], &preamble_length))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[5], &txpower))
            return AT_PARAM_ERROR;
		if (0 != at_check_digital_uint32_t(param->argv[6], &low_data_rate_optimize))
            return AT_PARAM_ERROR;
		if (0 != at_check_digital_uint32_t(param->argv[7], &crc_on))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[8], &rxgain))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[9], &drf1268dscompatmode))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[10], &sendack))
            return AT_PARAM_ERROR;
		if (0 != at_check_digital_uint32_t(param->argv[11], &payload_len))
            return AT_PARAM_ERROR;


        if ((frequency < 150e6) || (frequency > 960e6))
            return AT_PARAM_ERROR;

        if ( spreading_factor < 5 || spreading_factor > 12)
            return AT_PARAM_ERROR;

        if (coding_rate > 4)
            return AT_PARAM_ERROR;

        if(preamble_length< 5 || preamble_length > 65535)
            return AT_PARAM_ERROR;

        if (txpower < 5 || txpower > 22)
            return AT_PARAM_ERROR;

		b_low_data_rate_optimize = low_data_rate_optimize != 0;
		b_crc_on = crc_on != 0;
		b_rxgain = rxgain != 0;
        b_drf1268dscompatmode = drf1268dscompatmode != 0;
        b_sendack = sendack != 0;

		if (payload_len > 255)
            return AT_PARAM_ERROR;

        // Can only configure when recieve mode not enabled
        api.lora.precv(0);

        // Check and save parameters
        udrv_code = service_lora_p2p_set_freq(frequency);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_set_sf((uint8_t)spreading_factor);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_set_bandwidth(bandwidth);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_set_codingrate((uint8_t)coding_rate);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_set_preamlen((uint16_t)preamble_length);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_set_powerdbm((uint8_t)txpower);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
		udrv_code = service_lora_p2p_set_low_datarate_optimize(b_low_data_rate_optimize);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
		udrv_code = service_lora_p2p_set_crcon(b_crc_on);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_set_rxgain(b_rxgain);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_set_drf1268dscompatmode(b_drf1268dscompatmode);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_set_sendack(b_sendack);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
		udrv_code = service_lora_p2p_set_payloadlen(payload_len);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;
		udrv_code = service_lora_p2p_set_fix_length_payload(payload_len > 0);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P_CHECK_ERROR_CODE;

        // CAD stays off: the WiRoc host does its own timing and a blocking CAD
        // blows its reply window.
        api.lora.cad.set(false);
        // A pinned LBT threshold is a calibration for one site; a fresh
        // P2P/P2PM means the node may be somewhere else, so go adaptive.
        lbt_set_rssi_limit(0);

        set_useRuntimeConfigP2P(false);
        // A host that speaks the ATC+P2P command is not mesh-aware, so
        // force mesh off.  Otherwise ATC+SEND/ATC+REC would keep taking the
        // mesh path (rootward/nodeward routing) instead of plain P2P.
        mesh_set_enabled(false);
        mesh_config_save();
        api.lora.precv(65533);
        release_tx_indicator();
        return AT_OK;

        STEP_ATP2P_CHECK_ERROR_CODE:
        //Restore the previous parameters
        service_lora_p2p_set_freq(o_frequency);
        service_lora_p2p_set_sf((uint8_t)o_spreading_factor);
        service_lora_p2p_set_bandwidth(o_bandwidth);
        service_lora_p2p_set_codingrate((uint8_t)o_coding_rate);
        service_lora_p2p_set_preamlen((uint16_t)o_preamble_length);
        service_lora_p2p_set_powerdbm((uint8_t)o_txpower);
		service_lora_p2p_set_low_datarate_optimize(o_low_data_rate_optimize);
		service_lora_p2p_set_crcon(o_crc_on);
        service_lora_p2p_set_rxgain(o_rxgain);
        service_lora_p2p_set_drf1268dscompatmode(o_drf1268dscompatmode);
        service_lora_p2p_set_sendack(o_sendack);
		service_lora_p2p_set_payloadlen((uint8_t)o_payload_len);
		service_lora_p2p_set_fix_length_payload(o_fix_length_payload);

        api.lora.precv(65533);

        release_tx_indicator();
        //Check and return error code
        return at_error_code_form_udrv(udrv_code);
    }
    else if (param->argc == 13 && !strcmp(param->argv[12],"1")) { //for runtime setting
        uint32_t frequency,spreading_factor,bandwidth,coding_rate,preamble_length,
			txpower, low_data_rate_optimize, crc_on, rxgain, drf1268dscompatmode,
            sendack, payload_len;
        uint32_t o_frequency,o_spreading_factor,o_bandwidth,o_coding_rate,o_preamble_length,o_txpower;
		bool o_low_data_rate_optimize, o_crc_on, o_rxgain, o_drf1268dscompatmode,
            o_sendack, o_fix_length_payload;
		uint8_t o_payload_len;
        uint8_t udrv_code;
        bool o_useRuntimeConfig = get_useRuntimeConfigP2P();
        runtimeConfigP2P_t runtimeConfigP2P;

        // Preserve current p2p parameters
        if (o_useRuntimeConfig) {
            get_runtimeConfigP2P(&runtimeConfigP2P);
            o_frequency = runtimeConfigP2P.frequency;
            o_spreading_factor = runtimeConfigP2P.spreading_factor;
            if (SERVICE_LORA_P2P == service_lora_p2p_get_nwm()) {
                o_bandwidth = runtimeConfigP2P.bandwidth;
            }
            else if (SERVICE_LORA_FSK == service_lora_p2p_get_nwm()) {
                o_bandwidth = runtimeConfigP2P.fsk_rxbw;
            }
            o_coding_rate = runtimeConfigP2P.coding_rate;
            o_preamble_length = runtimeConfigP2P.preamble_length;
            o_txpower = runtimeConfigP2P.txpower;
			o_low_data_rate_optimize = runtimeConfigP2P.low_data_rate_optimize;
			o_crc_on = runtimeConfigP2P.crc_on;
            o_rxgain = runtimeConfigP2P.rxgain;
            o_drf1268dscompatmode = runtimeConfigP2P.drf1268dscompatmode;
            o_sendack = runtimeConfigP2P.sendack;
			o_payload_len = runtimeConfigP2P.payload_len;
			o_fix_length_payload = runtimeConfigP2P.fix_length_payload;
        }
        else {
            o_frequency = service_lora_p2p_get_freq();
            o_spreading_factor = service_lora_p2p_get_sf();
            o_bandwidth = service_lora_p2p_get_bandwidth();
            o_coding_rate = service_lora_p2p_get_codingrate();
            o_preamble_length = service_lora_p2p_get_preamlen();
            o_txpower = service_lora_p2p_get_powerdbm();
			o_low_data_rate_optimize = service_lora_p2p_get_low_datarate_optimize();
			o_crc_on = service_lora_p2p_get_crcon();
            o_rxgain = service_lora_p2p_get_rxgain();
            o_drf1268dscompatmode = service_lora_p2p_get_drf1268dscompatmode();
            o_sendack = service_lora_p2p_get_sendack();
			o_payload_len = service_lora_p2p_get_payloadlen();
			o_fix_length_payload = service_lora_p2p_get_fix_length_payload();
        }

        // Exchange parameters
        if (0 != at_check_digital_uint32_t(param->argv[0], &frequency))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[1], &spreading_factor))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[2], &bandwidth))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[3], &coding_rate))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[4], &preamble_length))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[5], &txpower))
            return AT_PARAM_ERROR;
		if (0 != at_check_digital_uint32_t(param->argv[6], &low_data_rate_optimize))
            return AT_PARAM_ERROR;
		if (0 != at_check_digital_uint32_t(param->argv[7], &crc_on))
            return AT_PARAM_ERROR;
		if (0 != at_check_digital_uint32_t(param->argv[8], &rxgain))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[9], &drf1268dscompatmode))
            return AT_PARAM_ERROR;
        if (0 != at_check_digital_uint32_t(param->argv[10], &sendack))
            return AT_PARAM_ERROR;
		if (0 != at_check_digital_uint32_t(param->argv[11], &payload_len))
            return AT_PARAM_ERROR;

        // Compatible old SPEC for bandwidth
        if (SERVICE_LORA_P2P == service_lora_p2p_get_nwm()) {
            if( bandwidth == 125 ) {
                bandwidth = 0;
            }
            else if( bandwidth == 250 ) {
                bandwidth = 1;
            }
            else if( bandwidth == 500 ) {
                bandwidth = 2;
            }
        }

        // Check parameters
		udrv_code = service_lora_p2p_check_runtime_freq(frequency);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P2_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_check_runtime_sf((uint8_t)spreading_factor);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P2_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_check_runtime_bandwidth(bandwidth);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P2_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_check_runtime_codingrate((uint8_t)coding_rate);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P2_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_check_runtime_preamlen((uint16_t)preamble_length);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P2_CHECK_ERROR_CODE;
        udrv_code = service_lora_p2p_check_runtime_powerdbm((uint8_t)txpower);
        if( udrv_code != UDRV_RETURN_OK)
            goto STEP_ATP2P2_CHECK_ERROR_CODE;

		if (payload_len > 255)
			return AT_PARAM_ERROR;

        runtimeConfigP2P.frequency = frequency;
        runtimeConfigP2P.spreading_factor = (uint8_t)spreading_factor;
        if (SERVICE_LORA_P2P == service_lora_p2p_get_nwm()) {
            runtimeConfigP2P.bandwidth = bandwidth;
        }
        else if (SERVICE_LORA_FSK == service_lora_p2p_get_nwm()) {
            runtimeConfigP2P.fsk_rxbw = bandwidth;
        }
        runtimeConfigP2P.coding_rate = (uint8_t)coding_rate;
        runtimeConfigP2P.preamble_length = (uint16_t)preamble_length;
        runtimeConfigP2P.txpower = (uint8_t)txpower;
		runtimeConfigP2P.low_data_rate_optimize = low_data_rate_optimize != 0;
		runtimeConfigP2P.crc_on = crc_on != 0;
        runtimeConfigP2P.rxgain = rxgain != 0;
        runtimeConfigP2P.drf1268dscompatmode = drf1268dscompatmode != 0;
        runtimeConfigP2P.sendack = sendack != 0;
		runtimeConfigP2P.payload_len = (uint8_t)payload_len;
		runtimeConfigP2P.fix_length_payload = payload_len > 0;

        // Can only configure when recieve mode not enabled
        api.lora.precv(0);

        set_runtimeConfigP2P(&runtimeConfigP2P);
        set_useRuntimeConfigP2P(true);
        // CAD stays off: the WiRoc host does its own timing and a blocking CAD
        // blows its reply window.
        api.lora.cad.set(false);
        // A pinned LBT threshold is a calibration for one site; a fresh
        // P2P/P2PM means the node may be somewhere else, so go adaptive.
        lbt_set_rssi_limit(0);
        service_lora_p2p_config();
        // A host that speaks the ATC+P2P command is not mesh-aware, so
        // force mesh off (see config_handler_legacy stored-config branch).
        mesh_set_enabled(false);
        mesh_config_save();
        api.lora.precv(65533);
        release_tx_indicator();
        return AT_OK;

        STEP_ATP2P2_CHECK_ERROR_CODE:
        //Restore the previous parameters
        if (!o_useRuntimeConfig) {
            service_lora_p2p_set_freq(o_frequency);
            service_lora_p2p_set_sf((uint8_t)o_spreading_factor);
            service_lora_p2p_set_bandwidth(o_bandwidth);
            service_lora_p2p_set_codingrate((uint8_t)o_coding_rate);
            service_lora_p2p_set_preamlen((uint16_t)o_preamble_length);
            service_lora_p2p_set_powerdbm((uint8_t)o_txpower);
			service_lora_p2p_set_low_datarate_optimize(o_low_data_rate_optimize);
			service_lora_p2p_set_crcon(o_crc_on);
            service_lora_p2p_set_rxgain(o_rxgain);
            service_lora_p2p_set_drf1268dscompatmode(o_drf1268dscompatmode);
            service_lora_p2p_set_sendack(o_sendack);
			service_lora_p2p_set_payloadlen(o_payload_len);
			service_lora_p2p_set_fix_length_payload(o_fix_length_payload);
        }
        api.lora.precv(65533);
        release_tx_indicator();
        //Check and return error code
        return at_error_code_form_udrv(udrv_code);
    }
	else {
        return AT_PARAM_ERROR;
    }
}


// SEND //
void send_cb(void) {
    unsigned long elapsed = millis() - start_send;
    Serial.printf("Send done: %d\r\n", elapsed);
        
	// Finished sending, turn off red led
    digitalWrite(LED_RED_TRANSMIT, HIGH);
    // indicate radio is not sending
    digitalWrite(LORA_AUX, HIGH);
}

void turn_off_both_led(void *)
{
    digitalWrite(LED_BLUE_RECEIVE, HIGH);
    digitalWrite(LED_RED_TRANSMIT, HIGH);
}

/* (Re)arm a one-shot timer.  The stop is not optional: UTIL_TIMER_Create()
 * blanks the timer object's fields -- Next included -- instead of unlinking it,
 * so creating a timer that is still armed truncates the timer list and silently
 * takes every timer behind it with it, permanently.  Re-arming a LED timer
 * while it was still running is enough to kill the mesh tick that way. */
/* Re-arm a one-shot that was already created at init.  The create() is
 * deliberately NOT here: UTIL_TIMER_Create() is the one timer call with no
 * critical section of its own, and it blanks the object's Next pointer --
 * so creating a timer that is still linked truncates the global timer list
 * and silently kills every timer behind it.  arm_one_shot() is called from
 * the SUBGHZ interrupt (receive_cb, for the RX LED) as well as from the main
 * loop, and stop-then-create is not atomic as a pair: the ISR could arm
 * between the two and have its freshly linked object blanked.  stop() and
 * start() each carry their own critical section (stm32_timer.c), so with
 * create() hoisted to init the sequence below is safe from either context.
 *
 * `handler` stays in the signature as documentation of which handler the id
 * is bound to -- it is fixed at init, so passing it here changes nothing. */
static void arm_one_shot(RAK_TIMER_ID id, RAK_TIMER_HANDLER handler, uint32_t ms)
{
    (void)handler;
    api.system.timer.stop(id);
    api.system.timer.start(id, ms, NULL);
}

/* Bind the one-shot timer ids to their handlers, once, from setup().  Each id
 * carries exactly one handler for the life of the program. */
static bool init_one_shot_timers(void)
{
    bool ok = true;

    ok &= api.system.timer.create(RAK_TIMER_0, turn_off_receive_led, RAK_TIMER_ONESHOT);
    ok &= api.system.timer.create(RAK_TIMER_4, send_pending_ack, RAK_TIMER_ONESHOT);
    return ok;
}

/* Largest payload ATC+SEND accepts, in bytes.  The AT line buffer is
 * CLI_BUFFER_SIZE (2048), and at_check_hex_param() -> StrToHex() writes
 * strlen/2 bytes into the destination regardless of how big it actually is, so
 * the AT layer provides no bound of its own -- this is the bound.  It is also
 * what keeps the uint8_t length casts below exact: a payload of 256 bytes used
 * to wrap to length 0 and go out as a header-only frame.
 *
 * lora_data is sized from this, so raising the cap cannot leave the buffer
 * behind.  Set to the mesh path's own limit (MESH_MAX_FRAME - MESH_HEADER_SIZE)
 * so the AT layer refuses anything the mesh path would refuse anyway, instead
 * of accepting it and bouncing it one layer down. */
#define WIROC_SEND_MAX_BYTES (MESH_MAX_FRAME - MESH_HEADER_SIZE)

/**
 * @brief Send data in P2P mode with the provided payload
 *
 * @param port Serial port used
 * @param cmd char array with the received AT command
 * @param param char array with the received AT command parameters
 * @return int result of command parsing
 * 			AT_OK AT command & parameters valid
 * 			AT_PARAM_ERROR command or parameters invalid
 */
int send_handler(SERIAL_PORT port, char *cmd, stParam *param)
{
    uint8_t destAddr = MESH_ADDR_NONE;
    char *hexParam;
    uint32_t datalen;
    uint8_t lora_data[WIROC_SEND_MAX_BYTES];
    bool sentOK;

    start_send = millis();

    /* The AT layer splits parameters on ':', so the mesh form
     * ATC+SEND=<dest>:<hexpayload> arrives as two argv entries.  One entry is
     * the legacy form: the whole parameter is the payload, dest defaults to 0
     * (and every non-root mesh node sends toward the root anyway). */
    if (param->argc > 2 || !strcmp(param->argv[0], "?"))
    {
        return AT_PARAM_ERROR;
    }

    hexParam = param->argv[0];
    if (param->argc == 2)
    {
        uint32_t d;
        if (0 != at_check_digital_uint32_t(param->argv[0], &d) || d > MESH_ADDR_MAX)
        {
            return AT_PARAM_ERROR;
        }
        destAddr = (uint8_t)d;
        hexParam = param->argv[1];
    }

    datalen = strlen(hexParam);
    if (datalen > sizeof(lora_data) * 2)
    {
        return AT_PARAM_ERROR;          /* checked before the pins are driven */
    }

    digitalWrite(LED_RED_TRANSMIT, LOW);
    // indicate radio is sending
    digitalWrite(LORA_AUX, LOW);

    if (0 != at_check_hex_param(hexParam, datalen, lora_data))
    {
        digitalWrite(LORA_AUX, HIGH);
        digitalWrite(LED_RED_TRANSMIT, HIGH);
        return AT_PARAM_ERROR;
    }

    if (mesh_is_enabled())
    {
        if (mesh_is_root() && destAddr >= MESH_FIRST_NONROOT_ADDR)
        {
            // Root sending to a specific node: a nodeward frame.
            sentOK = mesh_send_nodeward(destAddr, lora_data, (uint8_t)(datalen / 2), false);
        }
        else
        {
            // Toward the root (non-root), or to the root's own host.
            sentOK = mesh_send_rootward(lora_data, (uint8_t)(datalen / 2));
        }
        if (!sentOK)
        {
            digitalWrite(LORA_AUX, HIGH);
            digitalWrite(LED_RED_TRANSMIT, HIGH);
            /* Distinguish three reasons a punch did not go out: the radio
             * refused the frame (channel busy, worth a host resend), the
             * node has no address at all (not joined), or it has an address
             * but no parent right now (joined, mid-reattach). */
            if (mesh_is_attached()) {
                return AT_BUSY_ERROR;
            }
            return (mesh_get_state() == MESH_STATE_JOINED) ?
                   AT_MESH_NOT_ATTACHED : AT_NO_NETWORK_JOINED;
        }
        return AT_OK;
    }

    /* Legacy P2P: sent without CAD (ATC+P2P persists AT+CAD=0); a channel that
     * LBT hears busy, or a radio that refuses the frame, comes back as
     * AT_BUSY_ERROR. */
    if (lbt_channel_busy()) {
        release_tx_indicator();
        return AT_BUSY_ERROR;
    }
    sentOK = api.lora.psend(datalen / 2, lora_data);
    if (sentOK) {
        return AT_OK;
    } else {
        digitalWrite(LORA_AUX, HIGH);
        digitalWrite(LED_RED_TRANSMIT, HIGH);
        return AT_BUSY_ERROR;
    }
}

// RECEIVE
void turn_off_receive_led(void *)
{
    digitalWrite(LED_BLUE_RECEIVE, HIGH);
}

unsigned long time_received; 
bool send_ack(bool drf1268dsCompatMode, uint8_t channelNumber, uint8_t calculatedHash[2])
{
    uint8_t ackMsg[8];
    uint8_t *startAck;

    /* No LBT gate here: the ACK answers the frame just received, so the
     * channel's residual RSSI is that frame, not competing traffic -- and a
     * busy read would suppress the ACK for the very punch that asked for it. */
    if (drf1268dsCompatMode) {
        ackMsg[0] = channelNumber;
        startAck = ackMsg+1;
    } else
    {
        startAck = ackMsg;
    }

    wiroc_build_ack(startAck, calculatedHash);

    unsigned long elapsed_since_received = millis() - time_received;
    Serial.printf("Received - ack sent by rak: %d\r\n", elapsed_since_received);
    digitalWrite(LED_RED_TRANSMIT, LOW);
    // indicate radio is sending
    digitalWrite(LORA_AUX, LOW);
    /* No CAD on the auto-ACK: it must follow the frame immediately. */
    bool ackSentOK = api.lora.psend(drf1268dsCompatMode ? 8:7, ackMsg, false);
    if (!ackSentOK)
    {
        digitalWrite(LED_RED_TRANSMIT, HIGH);
        digitalWrite(LORA_AUX, HIGH);
    }
    return ackSentOK;
}

/* The auto-ACK must not run inside the radio interrupt.  receive_cb runs in the
 * SUBGHZ ISR (RxDone -> receive_cb), and psend() would block there.  Park the
 * ACK here and let the RUI timer context send it. */
static struct {
    bool pending;
    bool drf1268dsCompatMode;
    uint8_t channelNumber;
    uint8_t hash[2];
} pendingAck;

void send_pending_ack(void *)
{
    if (!pendingAck.pending)
        return;
    pendingAck.pending = false;
    send_ack(pendingAck.drf1268dsCompatMode, pendingAck.channelNumber, pendingAck.hash);
}

static bool queue_ack(bool drf1268dsCompatMode, uint8_t channelNumber, uint8_t calculatedHash[2])
{
    if (pendingAck.pending)
        return false;   /* one ACK in flight; the sender retries the punch */
    pendingAck.pending = true;
    pendingAck.drf1268dsCompatMode = drf1268dsCompatMode;
    pendingAck.channelNumber = channelNumber;
    pendingAck.hash[0] = calculatedHash[0];
    pendingAck.hash[1] = calculatedHash[1];
    arm_one_shot(RAK_TIMER_4, send_pending_ack, 1);
    return true;
}


void receive_cb(rui_lora_p2p_recv_t recv_data_pkg) {

    digitalWrite(LED_BLUE_RECEIVE, LOW);

    // In mesh mode every on-air frame is a mesh frame: hand it to the mesh
    // layer (validate, dedup, route, and deliver data payloads to the host).
    if (mesh_is_enabled())
    {
        /* RXDONE is a frame that passed the PHY CRC.  RXERROR is one that did
         * not, but whose bytes the driver now reads out of the FIFO anyway
         * (RxErrorWithData) so the host still gets to run its own ECC over a
         * data payload -- mesh_handle_rx trusts nothing in such a frame beyond
         * forwarding that payload.  Any other status means the callback fired
         * with no fresh data at all: Buffer/BufferSize still hold the last
         * good frame, which must never be replayed. */
        if (recv_data_pkg.Status == LORA_P2P_RXDONE ||
            recv_data_pkg.Status == LORA_P2P_RXERROR) {
            /* Queue only -- we are in the SUBGHZ interrupt here, and the mesh
             * parses the frame from its own timer context (mesh_rx_post). */
            (void)mesh_rx_post(recv_data_pkg.Buffer, recv_data_pkg.BufferSize,
                               recv_data_pkg.Rssi, recv_data_pkg.Snr,
                               recv_data_pkg.Status == LORA_P2P_RXDONE);
        }
        arm_one_shot(RAK_TIMER_0, turn_off_receive_led, 150);
        return;
    }

    /* Plain P2P has the same stale-buffer hazard the mesh branch guards above:
     * on RXTIMEOUT the callback fires with Buffer/BufferSize still holding the
     * last good frame, and enqueuing that hands the host a duplicate of a
     * message it already has.
     *
     * RXERROR carries its own bytes ONLY when BufferSize > 0.  The driver
     * reports the same LORA_P2P_RXERROR from two different events -- the
     * OnRxErrorWithData path, which hands up a fresh frame that failed the PHY
     * CRC, and the plain OnRxError path, which hands up nothing.  The status
     * alone cannot tell them apart, so a non-zero BufferSize is the only
     * positive signal that the bytes belong to this event.  RUI 65a72abc
     * zeroes Buffer/BufferSize on both no-data paths, which is what makes that
     * test meaningful; on a core built before that commit a plain Rx error
     * still presents the previous frame's bytes with a plausible length and
     * cannot be distinguished here at all.
     *
     * Both paths already reject it without a further check -- this branch on
     * BufferSize < 2 below, and the mesh branch inside mesh_rx_post() on
     * len < MESH_HEADER_SIZE, which runs before it touches the pointer, so a
     * NULL Buffer is safe.
     *
     * Status travels with the message untouched either way, so the host can
     * decide for itself whether to run its ECC over the bytes -- but a
     * non-zero BufferSize on an error still means a frame that failed the CRC,
     * with the corruption anywhere in it, header included. */
    if (recv_data_pkg.Status != LORA_P2P_RXDONE &&
        recv_data_pkg.Status != LORA_P2P_RXERROR)
    {
        arm_one_shot(RAK_TIMER_0, turn_off_receive_led, 150);
        return;
    }
    // Drop message when queue is full
    if (MessageQueue_isFull(&incomingMessageQueue))
    {
        arm_one_shot(RAK_TIMER_0, turn_off_receive_led, 150);
        return;
    }
    // Drop messages that are too large or too small
    if (recv_data_pkg.BufferSize > sizeof(LoraMeessage_t::Buffer)) {
        arm_one_shot(RAK_TIMER_0, turn_off_receive_led, 150);
        return;
    }
    if (recv_data_pkg.BufferSize < 2) {
        arm_one_shot(RAK_TIMER_0, turn_off_receive_led, 150);
        return;
    }
    time_received = millis();
    Serial.printf("Received status: %d\r\n", recv_data_pkg.Status);

    
    LoraMeessage_t theMessage;
    theMessage.BufferSize = recv_data_pkg.BufferSize;
    memcpy(theMessage.Buffer, recv_data_pkg.Buffer, recv_data_pkg.BufferSize);
    theMessage.Rssi = recv_data_pkg.Rssi;
    theMessage.Snr = recv_data_pkg.Snr;
    theMessage.Status = recv_data_pkg.Status;
    theMessage.SourceAddr = 0; // P2P: source address unknown
	
    unsigned long elapsed_since_start_send = millis() - start_send;
    Serial.printf("Message received. Time since last send: %d\r\n", elapsed_since_start_send);
    Serial.printf("RSSI: %d SNR: %d\r\n", theMessage.Rssi, theMessage.Snr);
    
    uint8_t noOfBytesToRemoveFromStart = service_lora_p2p_get_drf1268dscompatmode() ? 1:0;
    uint8_t ackHash[2];
    bool ackSentOK = false;
    if (service_lora_p2p_get_sendack() &&
        wiroc_ack_requested(theMessage.Buffer, theMessage.BufferSize,
                            noOfBytesToRemoveFromStart, ackHash))
    {
        ackSentOK = queue_ack(service_lora_p2p_get_drf1268dscompatmode(),
                              theMessage.Buffer[0], ackHash);
    }
    if (ackSentOK) {
        theMessage.Status |= 0x80; // set bit 7 to indicate ack already sent
    }
    MessageQueue_enQueue(&incomingMessageQueue, &theMessage);
        
    arm_one_shot(RAK_TIMER_0, turn_off_receive_led, 150);
}

static void p2p_printf_hex(uint8_t *pdata, uint16_t len)
{       
    while(len--)
        udrv_serial_log_printf("%02X", *pdata++);
} 

/**
 * @brief Receive data in P2P mode
 *
 * @param port Serial port used
 * @param cmd char array with the received AT command
 * @param param char array with the received AT command parameters
 * @return int result of command parsing
 * 			AT_OK AT command & parameters valid
 * 			AT_PARAM_ERROR command or parameters invalid
 *          AT_EMPTY ( "EM" ) if no data to return
 *          AT_NO_STATUS ( "" ) when there is data -> no status message returned
 */
int receive_handler(SERIAL_PORT port, char *cmd, stParam *param)
{
    /*
    HardwareSerial* serialX;
    if (port == SERIAL_UART1)
    {
        serialX = &Serial1;
    }
    else if (port == SERIAL_UART2)
    {
        serialX = &Serial;
    }
    */
    if (param->argc == 0 
        ||
        (param->argc == 1 && !strcmp(param->argv[0], "?"))
        ||
        (param->argc == 1 && !strcmp(param->argv[0], "H"))
       )
    {
        bool hexFormat = false;
        if (param->argc == 1 && !strcmp(param->argv[0], "H")) {
            hexFormat = true;
        }
        if (MessageQueue_isEmpty(&incomingMessageQueue)) {
            return AT_EMPTY;
        } else {
            LoraMeessage_t msg;
            if (MessageQueue_deQueue(&incomingMessageQueue, &msg))
            {
                /* Origin's full BT address; zeros unless this node (the root,
                 * or a standby shadowing it) can resolve the source address. */
                uint8_t srcBt[MESH_NODE_DEVICE_ID_LEN] = {0};
                mesh_lookup_device_id(msg.SourceAddr, srcBt);
                atcmd_printf("OK");
                if (hexFormat) {
                    atcmd_printf(":");
                    p2p_printf_hex(msg.Buffer, msg.BufferSize);
                    atcmd_printf(":%d:%d:%d:%d:", msg.Rssi, msg.Snr, msg.Status, msg.SourceAddr);
                    p2p_printf_hex(srcBt, sizeof(srcBt));
                    return AT_NO_STATUS;
                } else {
                    HardwareSerial* serialX;
                    if (port == SERIAL_UART1)
                    {
                        serialX = &Serial1;
                    }
                    else if (port == SERIAL_UART2)
                    {
                        serialX = &Serial;
                    }
                    for (uint8_t i=0; i<msg.BufferSize; i++)
                    {
                        serialX->write(msg.Buffer[i]);
                    }
                    uint8_t rssiHigh = (msg.Rssi >> 8) & 0xFF;
                    uint8_t rssiLow = msg.Rssi & 0xFF;
                    serialX->write(rssiHigh);
                    serialX->write(rssiLow);
                    serialX->write(msg.Snr);
                    serialX->write(msg.Status);
                    serialX->write(msg.SourceAddr);
                    for (uint8_t i=0; i<sizeof(srcBt); i++)
                    {
                        serialX->write(srcBt[i]);
                    }
                    return AT_NO_STATUS;
                }
            }
        }
    }
    else
    {
        return AT_PARAM_ERROR;
    }
}