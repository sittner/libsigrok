/*
 * This file is part of the libsigrok project.
 *
 * Copyright (C) 2026 Sascha Ittner <sascha.ittner@modusoft.de>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <config.h>
#include <string.h>
#include "protocol.h"

static const uint32_t scanopts[] = {
	SR_CONF_CONN,
};

static const uint32_t drvopts[] = {
	SR_CONF_LOGIC_ANALYZER,
};

static const uint32_t devopts[] = {
	SR_CONF_CONN | SR_CONF_GET,
	SR_CONF_SAMPLERATE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_LIMIT_SAMPLES | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_LIMIT_MSEC | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_LIMIT_FRAMES | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_CAPTURE_RATIO | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_TRIGGER_MATCH | SR_CONF_LIST,
};

static const int32_t trigger_matches[] = {
	SR_TRIGGER_ZERO,
	SR_TRIGGER_ONE,
	SR_TRIGGER_RISING,
	SR_TRIGGER_FALLING,
	SR_TRIGGER_EDGE,
};

/*
 * The hardware always records at 100 MHz (as changes only); lower rates
 * only select how the records are expanded into samples.
 */
static const uint64_t samplerates[] = {
	SR_KHZ(1), SR_KHZ(2), SR_KHZ(5),
	SR_KHZ(10), SR_KHZ(20), SR_KHZ(50),
	SR_KHZ(100), SR_KHZ(200), SR_KHZ(500),
	SR_MHZ(1), SR_MHZ(2), SR_MHZ(5),
	SR_MHZ(10), SR_MHZ(20), SR_MHZ(50),
	SR_MHZ(100),
};

static struct sr_dev_driver techtools_digiview_driver_info;

static GSList *scan(struct sr_dev_driver *di, GSList *options)
{
	struct drv_context *drvc;
	struct dev_context *devc;
	struct sr_dev_inst *sdi;
	struct sr_usb_dev_inst *usb;
	struct libusb_device_descriptor des;
	libusb_device **devlist;
	ssize_t num_devs;
	GSList *devices, *conn_devices, *l;
	const char *conn;
	char connection_id[64], name[8];
	uint8_t bus, addr;
	int i, ch;

	drvc = di->context;
	devices = NULL;

	conn = NULL;
	(void)sr_serial_extract_options(options, &conn, NULL);
	conn_devices = conn ? sr_usb_find(drvc->sr_ctx->libusb_ctx, conn) : NULL;

	devlist = NULL;
	num_devs = libusb_get_device_list(drvc->sr_ctx->libusb_ctx, &devlist);
	if (num_devs < 0) {
		sr_err("Failed to list the USB devices: %s.",
			libusb_error_name(num_devs));
		num_devs = 0;
	}
	for (i = 0; i < num_devs; i++) {
		bus = libusb_get_bus_number(devlist[i]);
		addr = libusb_get_device_address(devlist[i]);
		if (conn) {
			for (l = conn_devices; l; l = l->next) {
				usb = l->data;
				if (usb->bus == bus && usb->address == addr)
					break;
			}
			if (!l)
				continue;
		}

		if (libusb_get_device_descriptor(devlist[i], &des) < 0)
			continue;
		if (des.idVendor != DV1_USB_VID || des.idProduct != DV1_USB_PID)
			continue;
		if (usb_get_port_path(devlist[i], connection_id,
				sizeof(connection_id)) < 0)
			continue;

		sr_dbg("Found DigiView DV1-100 at %d.%d (%s).", bus, addr,
			connection_id);

		devc = g_malloc0(sizeof(struct dev_context));
		devc->cur_samplerate = DV1_TICK_RATE;
		devc->limit_samples = 0;
		devc->capture_ratio = 50;

		sdi = g_malloc0(sizeof(struct sr_dev_inst));
		sdi->status = SR_ST_INACTIVE;
		sdi->vendor = g_strdup("TechTools");
		sdi->model = g_strdup("DigiView DV1-100");
		sdi->connection_id = g_strdup(connection_id);
		sdi->inst_type = SR_INST_USB;
		sdi->conn = sr_usb_dev_inst_new(bus, addr, NULL);
		sdi->priv = devc;
		for (ch = 0; ch < DV1_NUM_CHANNELS; ch++) {
			g_snprintf(name, sizeof(name), "CH%d", ch);
			sr_channel_new(sdi, ch, SR_CHANNEL_LOGIC, TRUE, name);
		}
		devices = g_slist_append(devices, sdi);
	}
	if (devlist)
		libusb_free_device_list(devlist, 1);
	g_slist_free_full(conn_devices, (GDestroyNotify)sr_usb_dev_inst_free);

	return std_scan_complete(di, devices);
}

static int dev_open(struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	struct sr_usb_dev_inst *usb;
	char devnode[32];
	int ret;

	devc = sdi->priv;
	usb = sdi->conn;

	if (!(devc->ftdic = ftdi_new())) {
		sr_err("Failed to initialize libftdi.");
		return SR_ERR;
	}

	g_snprintf(devnode, sizeof(devnode), "d:%u/%u", usb->bus, usb->address);
	ret = ftdi_usb_open_string(devc->ftdic, devnode);
	if (ret < 0) {
		sr_err("Failed to open device (%d): %s.", ret,
			ftdi_get_error_string(devc->ftdic));
		goto err;
	}

	/* Same setup as the vendor software. */
	devc->ftdic->usb_read_timeout = DV1_IO_TIMEOUT_MS;
	devc->ftdic->usb_write_timeout = DV1_IO_TIMEOUT_MS;
	if ((ret = ftdi_usb_reset(devc->ftdic)) < 0 ||
			(ret = PURGE_FTDI_BOTH(devc->ftdic)) < 0 ||
			(ret = ftdi_set_latency_timer(devc->ftdic, DV1_LATENCY_MS)) < 0 ||
			(ret = ftdi_setflowctrl(devc->ftdic, SIO_RTS_CTS_HS)) < 0) {
		sr_err("Failed to set up the FTDI chip (%d): %s.", ret,
			ftdi_get_error_string(devc->ftdic));
		goto err_close;
	}

	if (dv1_init(devc) != SR_OK) {
		sr_err("The device does not answer the init sequence.");
		goto err_close;
	}

	return SR_OK;

err_close:
	ftdi_usb_close(devc->ftdic);
err:
	ftdi_free(devc->ftdic);
	devc->ftdic = NULL;
	return SR_ERR;
}

/* Remove the session source and close the datafeed. */
static void acquisition_end(struct sr_dev_inst *sdi)
{
	struct dev_context *devc;

	devc = sdi->priv;
	sr_session_source_remove(sdi->session, -1);
	if (devc->in_frame) {
		std_session_send_df_frame_end(sdi);
		devc->in_frame = FALSE;
	}
	std_session_send_df_end(sdi);
	dv1_send_free(devc);
	devc->state = DV1_ACQ_IDLE;
}

static int dev_close(struct sr_dev_inst *sdi)
{
	struct dev_context *devc;

	devc = sdi->priv;
	if (!devc->ftdic)
		return SR_ERR_BUG;

	/* Closed while an acquisition (or its deferred stop) is still running. */
	if (devc->state != DV1_ACQ_IDLE)
		acquisition_end(sdi);

	(void)dv1_abort(devc);
	ftdi_usb_close(devc->ftdic);
	ftdi_free(devc->ftdic);
	devc->ftdic = NULL;
	g_free(devc->raw);
	devc->raw = NULL;

	return SR_OK;
}

static int config_get(uint32_t key, GVariant **data,
	const struct sr_dev_inst *sdi, const struct sr_channel_group *cg)
{
	struct dev_context *devc;
	struct sr_usb_dev_inst *usb;

	(void)cg;

	if (!sdi)
		return SR_ERR_ARG;
	devc = sdi->priv;

	switch (key) {
	case SR_CONF_CONN:
		if (!(usb = sdi->conn))
			return SR_ERR_ARG;
		*data = g_variant_new_printf("%d.%d", usb->bus, usb->address);
		break;
	case SR_CONF_SAMPLERATE:
		*data = g_variant_new_uint64(devc->cur_samplerate);
		break;
	case SR_CONF_LIMIT_SAMPLES:
		*data = g_variant_new_uint64(devc->limit_samples);
		break;
	case SR_CONF_LIMIT_MSEC:
		*data = g_variant_new_uint64(devc->limit_msec);
		break;
	case SR_CONF_LIMIT_FRAMES:
		*data = g_variant_new_uint64(devc->limit_frames);
		break;
	case SR_CONF_CAPTURE_RATIO:
		*data = g_variant_new_uint64(devc->capture_ratio);
		break;
	default:
		return SR_ERR_NA;
	}

	return SR_OK;
}

static int config_set(uint32_t key, GVariant *data,
	const struct sr_dev_inst *sdi, const struct sr_channel_group *cg)
{
	struct dev_context *devc;
	uint64_t v;
	int idx;

	(void)cg;

	devc = sdi->priv;

	switch (key) {
	case SR_CONF_SAMPLERATE:
		if ((idx = std_u64_idx(data, ARRAY_AND_SIZE(samplerates))) < 0)
			return SR_ERR_ARG;
		devc->cur_samplerate = samplerates[idx];
		break;
	case SR_CONF_LIMIT_SAMPLES:
		devc->limit_samples = g_variant_get_uint64(data);
		break;
	case SR_CONF_LIMIT_MSEC:
		/*
		 * Max. duration of the acquisition: when it is over, the
		 * capture is halted (triggered or not) and what was recorded
		 * so far is sent. This also ends a series of frames.
		 */
		devc->limit_msec = g_variant_get_uint64(data);
		break;
	case SR_CONF_LIMIT_FRAMES:
		/* Number of captures in a row (0 or 1: one capture). */
		devc->limit_frames = g_variant_get_uint64(data);
		break;
	case SR_CONF_CAPTURE_RATIO:
		v = g_variant_get_uint64(data);
		if (v > 100)
			return SR_ERR_ARG;
		devc->capture_ratio = v;
		break;
	default:
		return SR_ERR_NA;
	}

	return SR_OK;
}

static int config_list(uint32_t key, GVariant **data,
	const struct sr_dev_inst *sdi, const struct sr_channel_group *cg)
{
	switch (key) {
	case SR_CONF_SCAN_OPTIONS:
	case SR_CONF_DEVICE_OPTIONS:
		return STD_CONFIG_LIST(key, data, sdi, cg, scanopts, drvopts, devopts);
	case SR_CONF_SAMPLERATE:
		*data = std_gvar_samplerates(ARRAY_AND_SIZE(samplerates));
		break;
	case SR_CONF_TRIGGER_MATCH:
		*data = std_gvar_array_i32(ARRAY_AND_SIZE(trigger_matches));
		break;
	default:
		return SR_ERR_NA;
	}

	return SR_OK;
}

static int dev_acquisition_start(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	int ret;

	devc = sdi->priv;
	if (!devc->ftdic)
		return SR_ERR_BUG;

	if ((ret = dv1_convert_trigger(sdi)) != SR_OK)
		return ret;

	devc->stop_requested = FALSE;
	devc->num_frames = 0;
	devc->in_frame = FALSE;
	if ((ret = dv1_arm(sdi)) != SR_OK)
		return ret;

	std_session_send_df_header(sdi);
	sr_session_source_add(sdi->session, -1, 0, DV1_TICK_MS,
		dv1_receive_data, (void *)sdi);

	return SR_OK;
}

static int dev_acquisition_stop(struct sr_dev_inst *sdi)
{
	struct dev_context *devc;

	devc = sdi->priv;

	/*
	 * Still capturing: halt and upload what's there, then finish.
	 * While sending, the rest of the samples is dropped.
	 */
	if (devc->state == DV1_ACQ_WAIT || devc->state == DV1_ACQ_UPLOAD ||
			devc->state == DV1_ACQ_SEND) {
		if (devc->state == DV1_ACQ_SEND)
			devc->send.abort = TRUE;
		devc->stop_requested = TRUE;
		return SR_OK;
	}

	if (devc->state != DV1_ACQ_IDLE)
		acquisition_end(sdi);

	return SR_OK;
}

static struct sr_dev_driver techtools_digiview_driver_info = {
	.name = "techtools-digiview",
	.longname = "TechTools DigiView",
	.api_version = 1,
	.init = std_init,
	.cleanup = std_cleanup,
	.scan = scan,
	.dev_list = std_dev_list,
	.dev_clear = std_dev_clear,
	.config_get = config_get,
	.config_set = config_set,
	.config_list = config_list,
	.dev_open = dev_open,
	.dev_close = dev_close,
	.dev_acquisition_start = dev_acquisition_start,
	.dev_acquisition_stop = dev_acquisition_stop,
	.context = NULL,
};
SR_REGISTER_DEV_DRIVER(techtools_digiview_driver_info);
