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
#include <math.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include "protocol.h"

static struct sr_dev_driver keysight_infiniivision_driver_info;

static const uint32_t scanopts[] = {
	SR_CONF_CONN,
};

static const uint32_t drvopts[] = {
	SR_CONF_OSCILLOSCOPE,
};

static const uint32_t devopts[] = {
	SR_CONF_LIMIT_FRAMES | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_LIMIT_SAMPLES | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_DATA_SOURCE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_SAMPLERATE | SR_CONF_GET,
	SR_CONF_TIMEBASE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_NUM_HDIV | SR_CONF_GET,
	SR_CONF_HORIZ_TRIGGERPOS | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_TRIGGER_SOURCE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_TRIGGER_SLOPE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_TRIGGER_LEVEL | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_AVERAGING | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_AVG_SAMPLES | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_HIGH_RESOLUTION | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_PEAK_DETECTION | SR_CONF_GET | SR_CONF_SET,
};

static const uint32_t devopts_cg_analog[] = {
	SR_CONF_NUM_VDIV | SR_CONF_GET,
	SR_CONF_VDIV | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_OFFSET | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_COUPLING | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_PROBE_FACTOR | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
};

static const uint32_t devopts_cg_digital[] = {
	SR_CONF_LOGIC_THRESHOLD | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_LOGIC_THRESHOLD_CUSTOM | SR_CONF_GET | SR_CONF_SET,
};

/* :POD<n>:THReshold presets; "USER" is any other value (CUSTOM). */
static const struct {
	const char *name;
	double volts;
} logic_thresholds[] = {
	{ "TTL", 1.4 },
	{ "CMOS", 2.5 },
	{ "ECL", -1.3 },
	{ "USER", NAN },
};

/* :ACQuire:TYPE, the sigrok bools that select them. */
enum acq_type { ACQ_TYPE_NORMAL, ACQ_TYPE_AVERAGE, ACQ_TYPE_HRES, ACQ_TYPE_PEAK };
static const char *acq_types[] = { "NORM", "AVER", "HRES", "PEAK" };

static const uint64_t avg_samples[] = {
	2, 4, 8, 16, 32, 64, 128, 256, 512, 1024, 2048, 4096, 8192,
	16384, 32768, 65536,
};

static const uint64_t probe_factors[] = {
	1, 2, 5, 10, 20, 50, 100, 200, 500, 1000,
};

/*
 * The scope accepts any value in its range (fine adjust); these are the
 * 1-2-5 steps offered in the UI. Reads return the nearest step.
 */
static const uint64_t timebases[][2] = {
	/* nanoseconds */
	{ 1, 1000000000 }, { 2, 1000000000 }, { 5, 1000000000 },
	{ 10, 1000000000 }, { 20, 1000000000 }, { 50, 1000000000 },
	{ 100, 1000000000 }, { 200, 1000000000 }, { 500, 1000000000 },
	/* microseconds */
	{ 1, 1000000 }, { 2, 1000000 }, { 5, 1000000 },
	{ 10, 1000000 }, { 20, 1000000 }, { 50, 1000000 },
	{ 100, 1000000 }, { 200, 1000000 }, { 500, 1000000 },
	/* milliseconds */
	{ 1, 1000 }, { 2, 1000 }, { 5, 1000 },
	{ 10, 1000 }, { 20, 1000 }, { 50, 1000 },
	{ 100, 1000 }, { 200, 1000 }, { 500, 1000 },
	/* seconds */
	{ 1, 1 }, { 2, 1 }, { 5, 1 },
	{ 10, 1 }, { 20, 1 }, { 50, 1 },
};

static const uint64_t vdivs[][2] = {
	/* millivolts */
	{ 1, 1000 }, { 2, 1000 }, { 5, 1000 },
	{ 10, 1000 }, { 20, 1000 }, { 50, 1000 },
	{ 100, 1000 }, { 200, 1000 }, { 500, 1000 },
	/* volts (above 5 V/div only with a probe factor) */
	{ 1, 1 }, { 2, 1 }, { 5, 1 }, { 10, 1 }, { 20, 1 }, { 50, 1 },
	{ 100, 1 },
};

/* Indexed by enum data_source. */
static const char *data_sources[] = {
	"Live",
	"Memory",
	"Segmented",
};

static const char *coupling_options[] = {
	"AC",
	"DC",
};

/* sigrok name, SCPI name; index i < 4 is analog channel i + 1. */
static const char *trigger_sources[][2] = {
	{ "CH1", "CHAN1" },
	{ "CH2", "CHAN2" },
	{ "CH3", "CHAN3" },
	{ "CH4", "CHAN4" },
	{ "EXT", "EXT" },
	{ "LINE", "LINE" },
};

/* Listed name, SCPI name. Setting also takes the first letter (r, f, e). */
static const char *trigger_slopes[][2] = {
	{ "rising", "POS" },
	{ "falling", "NEG" },
	{ "either", "EITH" },
};

static const struct {
	const char *idn;
	const char *vendor;
} vendors[] = {
	{ "AGILENT TECHNOLOGIES", "Agilent" },
	{ "KEYSIGHT TECHNOLOGIES", "Keysight" },
};

/*
 * InfiniiVision 3000 X-Series, e.g. "MSO-X 3014A": the last digit before
 * the suffix is the number of analog channels, MSO models add 16 digital
 * channels.
 */
static gboolean parse_model(const char *name, struct keysight_model *model)
{
	if (!g_regex_match_simple("^[DM]SO-X 3[0-9]{2}[24]A$", name, 0, 0))
		return FALSE;

	model->name = name;
	model->analog_channels = name[strlen(name) - 2] - '0';
	model->has_digital = name[0] == 'M';

	return TRUE;
}

static int nearest_idx(double value, const uint64_t a[][2], unsigned int n)
{
	unsigned int i;
	double d, best_d;
	int best;

	best = -1;
	best_d = INFINITY;
	for (i = 0; i < n; i++) {
		d = fabs(log((double)a[i][0] / a[i][1]) - log(value));
		if (d < best_d) {
			best_d = d;
			best = i;
		}
	}

	return best;
}

static int name_idx(const char *s, const char *a[][2], unsigned int n,
		unsigned int col)
{
	unsigned int i;

	for (i = 0; i < n; i++) {
		if (!g_ascii_strcasecmp(s, a[i][col]))
			return i;
	}

	return -1;
}

/* sigrok name, SCPI name of the digital trigger sources (MSO only). */
static const char *digital_trigger_sources[MAX_DIGITAL_CHANNELS][2] = {
	{ "D0", "DIG0" }, { "D1", "DIG1" }, { "D2", "DIG2" }, { "D3", "DIG3" },
	{ "D4", "DIG4" }, { "D5", "DIG5" }, { "D6", "DIG6" }, { "D7", "DIG7" },
	{ "D8", "DIG8" }, { "D9", "DIG9" }, { "D10", "DIG10" }, { "D11", "DIG11" },
	{ "D12", "DIG12" }, { "D13", "DIG13" }, { "D14", "DIG14" }, { "D15", "DIG15" },
};

static unsigned int num_trigger_sources(const struct dev_context *devc)
{
	return ARRAY_SIZE(trigger_sources) -
		(MAX_ANALOG_CHANNELS - devc->model.analog_channels) +
		(devc->model.has_digital ? MAX_DIGITAL_CHANNELS : 0);
}

/* Skip the analog channels the model does not have; digital ones last. */
static const char *trigger_source_at(const struct dev_context *devc,
		unsigned int i, unsigned int col)
{
	unsigned int n;

	n = ARRAY_SIZE(trigger_sources) -
		(MAX_ANALOG_CHANNELS - devc->model.analog_channels);
	if (i >= n)
		return digital_trigger_sources[i - n][col];
	if (i >= devc->model.analog_channels)
		i += MAX_ANALOG_CHANNELS - devc->model.analog_channels;

	return trigger_sources[i][col];
}

static int trigger_source_idx(const struct dev_context *devc, const char *s,
		unsigned int col)
{
	unsigned int i, n;

	n = num_trigger_sources(devc);
	for (i = 0; i < n; i++) {
		if (!g_ascii_strcasecmp(s, trigger_source_at(devc, i, col)))
			return i;
	}

	return -1;
}

static int acq_type_get(const struct sr_dev_inst *sdi, int *type)
{
	char *s;

	s = NULL;
	if (sr_scpi_get_string(sdi->conn, ":ACQuire:TYPE?", &s) != SR_OK)
		return SR_ERR;
	*type = std_str_idx_s(s, ARRAY_AND_SIZE(acq_types));
	g_free(s);

	return *type < 0 ? SR_ERR_DATA : SR_OK;
}

/*
 * :TIMebase:REFerence puts the display reference 1 div from the left, at
 * the centre or 1 div from the right; :TIMebase:POSition is the time from
 * the trigger to that reference. sigrok's trigger position is the
 * trigger's place in the frame, 0 (left) to 1 (right).
 */
static int timebase_ref(const struct sr_dev_inst *sdi, double *ref, double *range)
{
	char *s;
	int ret;

	if (sr_scpi_get_double(sdi->conn, ":TIMebase:RANGe?", range) != SR_OK)
		return SR_ERR;
	s = NULL;
	if (sr_scpi_get_string(sdi->conn, ":TIMebase:REFerence?", &s) != SR_OK)
		return SR_ERR;
	ret = SR_OK;
	if (!g_ascii_strncasecmp(s, "LEFT", 4))
		*ref = 1.0 / NUM_HDIV;
	else if (!g_ascii_strncasecmp(s, "CENT", 4))
		*ref = 0.5;
	else if (!g_ascii_strncasecmp(s, "RIGH", 4))
		*ref = 1.0 - 1.0 / NUM_HDIV;
	else
		ret = SR_ERR_DATA;
	g_free(s);

	return ret;
}

static void clear_helper(struct dev_context *devc)
{
	g_free(devc->analog_groups);
	keysight_infiniivision_free_frame(devc);
	g_mutex_clear(&devc->err_mutex);
}

static int dev_clear(const struct sr_dev_driver *di)
{
	return std_dev_clear_with_callback(di, (std_dev_clear_callback)clear_helper);
}

static struct sr_dev_inst *probe_device(struct sr_scpi_dev_inst *scpi)
{
	struct sr_dev_inst *sdi;
	struct dev_context *devc;
	struct sr_scpi_hw_info *hw_info;
	struct sr_channel *ch;
	struct sr_channel_group *cg;
	struct keysight_model model;
	const char *vendor;
	char *name;
	gboolean shown;
	unsigned int i;

	if (sr_scpi_get_hw_id(scpi, &hw_info) != SR_OK) {
		sr_info("Couldn't get IDN response.");
		return NULL;
	}

	vendor = NULL;
	for (i = 0; i < ARRAY_SIZE(vendors); i++) {
		if (!g_ascii_strcasecmp(hw_info->manufacturer, vendors[i].idn))
			vendor = vendors[i].vendor;
	}
	if (!vendor || !parse_model(hw_info->model, &model)) {
		sr_scpi_hw_info_free(hw_info);
		return NULL;
	}

	sdi = g_malloc0(sizeof(*sdi));
	sdi->status = SR_ST_INACTIVE;
	sdi->vendor = g_strdup(vendor);
	sdi->model = g_strdup(hw_info->model);
	sdi->version = g_strdup(hw_info->firmware_version);
	sdi->serial_num = g_strdup(hw_info->serial_number);
	sdi->conn = scpi;
	sdi->driver = &keysight_infiniivision_driver_info;
	sdi->inst_type = SR_INST_SCPI;
	sr_scpi_hw_info_free(hw_info);

	devc = g_malloc0(sizeof(*devc));
	g_mutex_init(&devc->err_mutex);
	devc->model = model;
	devc->model.name = sdi->model;
	devc->analog_groups = g_malloc0_n(model.analog_channels,
		sizeof(*devc->analog_groups));
	sdi->priv = devc;

	for (i = 0; i < model.analog_channels; i++) {
		/* Start with the channels the scope shows. */
		shown = FALSE;
		name = g_strdup_printf(":CHANnel%u:DISPlay?", i + 1);
		sr_scpi_get_bool(scpi, name, &shown);
		g_free(name);

		name = g_strdup_printf("CH%u", i + 1);
		ch = sr_channel_new(sdi, i, SR_CHANNEL_ANALOG, shown, name);
		devc->analog_groups[i] = sr_channel_group_new(sdi, name, NULL);
		devc->analog_groups[i]->channels = g_slist_append(NULL, ch);
		g_free(name);
	}

	for (i = 0; model.has_digital && i < MAX_DIGITAL_CHANNELS; i++) {
		shown = FALSE;
		name = g_strdup_printf(":DIGital%u:DISPlay?", i);
		sr_scpi_get_bool(scpi, name, &shown);
		g_free(name);

		if (i % CHANNELS_PER_POD == 0) {
			name = g_strdup_printf("POD%u", i / CHANNELS_PER_POD + 1);
			devc->digital_groups[i / CHANNELS_PER_POD] =
				sr_channel_group_new(sdi, name, NULL);
			g_free(name);
		}

		name = g_strdup_printf("D%u", i);
		ch = sr_channel_new(sdi, i, SR_CHANNEL_LOGIC, shown, name);
		g_free(name);
		cg = devc->digital_groups[i / CHANNELS_PER_POD];
		cg->channels = g_slist_append(cg->channels, ch);
	}

	return sdi;
}

static GSList *scan(struct sr_dev_driver *di, GSList *options)
{
	return sr_scpi_scan(di->context, options, probe_device);
}

static int dev_open(struct sr_dev_inst *sdi)
{
	int ret;

	if ((ret = sr_scpi_open(sdi->conn)) < 0) {
		sr_err("Failed to open SCPI device: %s.", sr_strerror(ret));
		return SR_ERR;
	}

	/* Errors left by earlier clients would fail the next checked set. */
	return sr_scpi_send(sdi->conn, "*CLS");
}

static int dev_close(struct sr_dev_inst *sdi)
{
	return sr_scpi_close(sdi->conn);
}

/* Empty the error queue; entries left by others are not ours to report. */
static int drain_errors(const struct sr_dev_inst *sdi)
{
	char *buf;
	int i, n;

	for (i = 0; i < 32; i++) {
		buf = NULL;
		if (sr_scpi_get_string(sdi->conn, ":SYSTem:ERRor?", &buf) != SR_OK)
			return SR_ERR;
		n = atoi(buf);
		if (n)
			sr_dbg("Dropped earlier device error: %s.", buf);
		g_free(buf);
		if (!n)
			return SR_OK;
	}

	return SR_ERR;
}

/*
 * Send a setting and check the scope took it. The error queue is emptied
 * first, so only errors of this command count. Not with *CLS: that also
 * clears the event registers a running acquisition polls.
 *
 * The change is flagged under the mutex, after the send: the acquisition
 * clears the flags and polls the scope's state under the same mutex, so a
 * flag it sees later belongs to a command sent after that poll.
 */
static int set_checked_v(const struct sr_dev_inst *sdi, int changed,
		const char *format, va_list args)
{
	struct dev_context *devc;
	int ret;

	devc = sdi->priv;
	g_mutex_lock(&devc->err_mutex);

	ret = drain_errors(sdi);
	if (ret == SR_OK)
		ret = sr_scpi_send_variadic(sdi->conn, format, args);
	if (ret == SR_OK)
		ret = keysight_infiniivision_check_errors(sdi);
	g_atomic_int_or(&devc->settings_changed, changed);

	g_mutex_unlock(&devc->err_mutex);

	return ret;
}

static int set_checked(const struct sr_dev_inst *sdi, const char *format, ...)
{
	va_list args;
	int ret;

	va_start(args, format);
	ret = set_checked_v(sdi, SETTING_CHANGED, format, args);
	va_end(args);

	return ret;
}

/* A horizontal setting: the scope re-windows a stopped record. */
static int set_checked_horiz(const struct sr_dev_inst *sdi, const char *format, ...)
{
	va_list args;
	int ret;

	va_start(args, format);
	ret = set_checked_v(sdi, SETTING_CHANGED | HORIZ_CHANGED, format, args);
	va_end(args);

	return ret;
}

static int config_get_locked(uint32_t key, GVariant **data,
	const struct sr_dev_inst *sdi, const struct sr_channel_group *cg)
{
	struct dev_context *devc;
	struct sr_scpi_dev_inst *scpi;
	char *cmd, *s;
	double d, ref, range;
	int idx, ch;

	devc = sdi->priv;
	scpi = sdi->conn;

	if (!cg) {
		switch (key) {
		case SR_CONF_LIMIT_FRAMES:
			*data = g_variant_new_uint64(devc->limit_frames);
			return SR_OK;
		case SR_CONF_LIMIT_SAMPLES:
			*data = g_variant_new_uint64(devc->limit_samples);
			return SR_OK;
		case SR_CONF_DATA_SOURCE:
			*data = g_variant_new_string(data_sources[devc->cfg_data_source]);
			return SR_OK;
		case SR_CONF_NUM_HDIV:
			*data = g_variant_new_int32(NUM_HDIV);
			return SR_OK;
		case SR_CONF_SAMPLERATE:
			if (sr_scpi_get_double(scpi, ":ACQuire:SRATe?", &d) != SR_OK)
				return SR_ERR;
			*data = g_variant_new_uint64(llround(d));
			return SR_OK;
		case SR_CONF_TIMEBASE:
			if (sr_scpi_get_double(scpi, ":TIMebase:SCALe?", &d) != SR_OK)
				return SR_ERR;
			if ((idx = nearest_idx(d, ARRAY_AND_SIZE(timebases))) < 0)
				return SR_ERR;
			*data = g_variant_new("(tt)", timebases[idx][0], timebases[idx][1]);
			return SR_OK;
		case SR_CONF_TRIGGER_SOURCE:
			s = NULL;
			if (sr_scpi_get_string(scpi, ":TRIGger:EDGE:SOURce?", &s) != SR_OK)
				return SR_ERR;
			idx = trigger_source_idx(devc, s, 1);
			if (idx < 0) {
				sr_dbg("Unsupported trigger source '%s'.", s);
				g_free(s);
				return SR_ERR_NA;
			}
			g_free(s);
			*data = g_variant_new_string(trigger_source_at(devc, idx, 0));
			return SR_OK;
		case SR_CONF_TRIGGER_SLOPE:
			s = NULL;
			if (sr_scpi_get_string(scpi, ":TRIGger:EDGE:SLOPe?", &s) != SR_OK)
				return SR_ERR;
			idx = name_idx(s, ARRAY_AND_SIZE(trigger_slopes), 1);
			if (idx < 0) {
				sr_dbg("Unsupported trigger slope '%s'.", s);
				g_free(s);
				return SR_ERR_NA;
			}
			g_free(s);
			*data = g_variant_new_string(trigger_slopes[idx][0]);
			return SR_OK;
		case SR_CONF_TRIGGER_LEVEL:
			if (sr_scpi_get_double(scpi, ":TRIGger:EDGE:LEVel?", &d) != SR_OK)
				return SR_ERR;
			*data = g_variant_new_double(d);
			return SR_OK;
		case SR_CONF_HORIZ_TRIGGERPOS:
			if (timebase_ref(sdi, &ref, &range) != SR_OK)
				return SR_ERR;
			if (sr_scpi_get_double(scpi, ":TIMebase:POSition?", &d) != SR_OK)
				return SR_ERR;
			*data = g_variant_new_double(ref - d / range);
			return SR_OK;
		case SR_CONF_AVERAGING:
		case SR_CONF_HIGH_RESOLUTION:
		case SR_CONF_PEAK_DETECTION:
			if (acq_type_get(sdi, &idx) != SR_OK)
				return SR_ERR;
			*data = g_variant_new_boolean(idx == (key == SR_CONF_AVERAGING ?
				ACQ_TYPE_AVERAGE : key == SR_CONF_HIGH_RESOLUTION ?
				ACQ_TYPE_HRES : ACQ_TYPE_PEAK));
			return SR_OK;
		case SR_CONF_AVG_SAMPLES:
			if (sr_scpi_get_int(scpi, ":ACQuire:COUNt?", &idx) != SR_OK)
				return SR_ERR;
			*data = g_variant_new_uint64(idx);
			return SR_OK;
		default:
			return SR_ERR_NA;
		}
	}

	if ((ch = std_cg_idx(cg, devc->digital_groups, NUM_PODS)) >= 0) {
		if (key != SR_CONF_LOGIC_THRESHOLD &&
				key != SR_CONF_LOGIC_THRESHOLD_CUSTOM)
			return SR_ERR_NA;
		if (sr_scpi_get_double(scpi, ch ? ":POD2:THReshold?" :
				":POD1:THReshold?", &d) != SR_OK)
			return SR_ERR;
		switch (key) {
		case SR_CONF_LOGIC_THRESHOLD:
			for (idx = 0; idx < (int)ARRAY_SIZE(logic_thresholds) - 1; idx++) {
				if (fabs(d - logic_thresholds[idx].volts) < 0.005)
					break;
			}
			*data = g_variant_new_string(logic_thresholds[idx].name);
			return SR_OK;
		case SR_CONF_LOGIC_THRESHOLD_CUSTOM:
			*data = g_variant_new_double(d);
			return SR_OK;
		default:
			return SR_ERR_NA;
		}
	}

	if ((ch = std_cg_idx(cg, devc->analog_groups, devc->model.analog_channels)) < 0)
		return SR_ERR_ARG;

	switch (key) {
	case SR_CONF_OFFSET:
		cmd = g_strdup_printf(":CHANnel%d:OFFSet?", ch + 1);
		idx = sr_scpi_get_double(scpi, cmd, &d);
		g_free(cmd);
		if (idx != SR_OK)
			return SR_ERR;
		*data = g_variant_new_double(d);
		return SR_OK;
	case SR_CONF_PROBE_FACTOR:
		cmd = g_strdup_printf(":CHANnel%d:PROBe?", ch + 1);
		idx = sr_scpi_get_double(scpi, cmd, &d);
		g_free(cmd);
		if (idx != SR_OK)
			return SR_ERR;
		*data = g_variant_new_uint64(llround(d));
		return SR_OK;
	case SR_CONF_NUM_VDIV:
		*data = g_variant_new_int32(NUM_VDIV);
		return SR_OK;
	case SR_CONF_VDIV:
		cmd = g_strdup_printf(":CHANnel%d:SCALe?", ch + 1);
		idx = sr_scpi_get_double(scpi, cmd, &d);
		g_free(cmd);
		if (idx != SR_OK)
			return SR_ERR;
		if ((idx = nearest_idx(d, ARRAY_AND_SIZE(vdivs))) < 0)
			return SR_ERR;
		*data = g_variant_new("(tt)", vdivs[idx][0], vdivs[idx][1]);
		return SR_OK;
	case SR_CONF_COUPLING:
		cmd = g_strdup_printf(":CHANnel%d:COUPling?", ch + 1);
		s = NULL;
		idx = sr_scpi_get_string(scpi, cmd, &s);
		g_free(cmd);
		if (idx != SR_OK)
			return SR_ERR;
		*data = g_variant_new_string(s);
		g_free(s);
		return SR_OK;
	default:
		return SR_ERR_NA;
	}
}

/*
 * Queries stay out while the acquisition reads a source: one sent before
 * the last byte of a data block is read makes the scope drop the rest of
 * its reply (-410), and its own answer is then misread.
 */
static int config_get(uint32_t key, GVariant **data,
	const struct sr_dev_inst *sdi, const struct sr_channel_group *cg)
{
	struct dev_context *devc;
	int ret;

	if (!sdi)
		return SR_ERR_ARG;
	devc = sdi->priv;

	g_mutex_lock(&devc->err_mutex);
	ret = config_get_locked(key, data, sdi, cg);
	g_mutex_unlock(&devc->err_mutex);

	return ret;
}

static int config_set(uint32_t key, GVariant *data,
	const struct sr_dev_inst *sdi, const struct sr_channel_group *cg)
{
	struct dev_context *devc;
	char buf[G_ASCII_DTOSTR_BUF_SIZE];
	const char *tmp_str;
	double d, ref, range;
	unsigned int i;
	int idx, ch, type;

	devc = sdi->priv;

	if (!cg) {
		switch (key) {
		case SR_CONF_LIMIT_FRAMES:
			devc->limit_frames = g_variant_get_uint64(data);
			return SR_OK;
		case SR_CONF_LIMIT_SAMPLES:
			devc->limit_samples = g_variant_get_uint64(data);
			return SR_OK;
		case SR_CONF_DATA_SOURCE:
			if ((idx = std_str_idx(data, ARRAY_AND_SIZE(data_sources))) < 0)
				return SR_ERR_ARG;
			devc->cfg_data_source = idx;
			return SR_OK;
		case SR_CONF_TIMEBASE:
			if ((idx = std_u64_tuple_idx(data, ARRAY_AND_SIZE(timebases))) < 0)
				return SR_ERR_ARG;
			g_ascii_formatd(buf, sizeof(buf), "%.6g",
				(double)timebases[idx][0] / timebases[idx][1]);
			return set_checked_horiz(sdi, ":TIMebase:SCALe %s", buf);
		case SR_CONF_TRIGGER_SOURCE:
			idx = trigger_source_idx(devc, g_variant_get_string(data, NULL), 0);
			if (idx < 0)
				return SR_ERR_ARG;
			return set_checked(sdi, ":TRIGger:EDGE:SOURce %s",
				trigger_source_at(devc, idx, 1));
		case SR_CONF_TRIGGER_SLOPE:
			tmp_str = g_variant_get_string(data, NULL);
			idx = name_idx(tmp_str, ARRAY_AND_SIZE(trigger_slopes), 0);
			for (i = 0; idx < 0 && strlen(tmp_str) == 1 &&
					i < ARRAY_SIZE(trigger_slopes); i++) {
				if (g_ascii_tolower(tmp_str[0]) == trigger_slopes[i][0][0])
					idx = i;
			}
			if (idx < 0)
				return SR_ERR_ARG;
			return set_checked(sdi, ":TRIGger:EDGE:SLOPe %s",
				trigger_slopes[idx][1]);
		case SR_CONF_TRIGGER_LEVEL:
			g_ascii_formatd(buf, sizeof(buf), "%.6g", g_variant_get_double(data));
			return set_checked(sdi, ":TRIGger:EDGE:LEVel %s", buf);
		case SR_CONF_HORIZ_TRIGGERPOS:
			d = g_variant_get_double(data);
			if (d < 0.0 || d > 1.0) {
				sr_err("Invalid horizontal trigger position: %g.", d);
				return SR_ERR_ARG;
			}
			g_mutex_lock(&devc->err_mutex);
			idx = timebase_ref(sdi, &ref, &range);
			g_mutex_unlock(&devc->err_mutex);
			if (idx != SR_OK)
				return SR_ERR;
			g_ascii_formatd(buf, sizeof(buf), "%.6g", (ref - d) * range);
			return set_checked_horiz(sdi, ":TIMebase:POSition %s", buf);
		case SR_CONF_AVERAGING:
		case SR_CONF_HIGH_RESOLUTION:
		case SR_CONF_PEAK_DETECTION:
			/* One :ACQuire:TYPE; turning one off returns to NORMal. */
			type = key == SR_CONF_AVERAGING ? ACQ_TYPE_AVERAGE :
				key == SR_CONF_HIGH_RESOLUTION ? ACQ_TYPE_HRES : ACQ_TYPE_PEAK;
			if (g_variant_get_boolean(data))
				return set_checked(sdi, ":ACQuire:TYPE %s", acq_types[type]);
			g_mutex_lock(&devc->err_mutex);
			ch = acq_type_get(sdi, &idx);
			g_mutex_unlock(&devc->err_mutex);
			if (ch != SR_OK)
				return SR_ERR;
			if (idx != type)
				return SR_OK;
			return set_checked(sdi, ":ACQuire:TYPE %s", acq_types[ACQ_TYPE_NORMAL]);
		case SR_CONF_AVG_SAMPLES:
			return set_checked(sdi, ":ACQuire:COUNt %" PRIu64,
				g_variant_get_uint64(data));
		default:
			return SR_ERR_NA;
		}
	}

	if ((ch = std_cg_idx(cg, devc->digital_groups, NUM_PODS)) >= 0) {
		switch (key) {
		case SR_CONF_LOGIC_THRESHOLD:
			for (idx = 0; idx < (int)ARRAY_SIZE(logic_thresholds); idx++) {
				if (!strcmp(g_variant_get_string(data, NULL),
						logic_thresholds[idx].name))
					break;
			}
			if (idx == ARRAY_SIZE(logic_thresholds))
				return SR_ERR_ARG;
			/* USER keeps the current value; set it as CUSTOM. */
			if (isnan(logic_thresholds[idx].volts))
				return SR_OK;
			return set_checked(sdi, ":POD%d:THReshold %s", ch + 1,
				logic_thresholds[idx].name);
		case SR_CONF_LOGIC_THRESHOLD_CUSTOM:
			g_ascii_formatd(buf, sizeof(buf), "%.6g", g_variant_get_double(data));
			return set_checked(sdi, ":POD%d:THReshold %s", ch + 1, buf);
		default:
			return SR_ERR_NA;
		}
	}

	if ((ch = std_cg_idx(cg, devc->analog_groups, devc->model.analog_channels)) < 0)
		return SR_ERR_ARG;

	switch (key) {
	case SR_CONF_OFFSET:
		g_ascii_formatd(buf, sizeof(buf), "%.6g", g_variant_get_double(data));
		return set_checked(sdi, ":CHANnel%d:OFFSet %s", ch + 1, buf);
	case SR_CONF_PROBE_FACTOR:
		return set_checked(sdi, ":CHANnel%d:PROBe %" PRIu64, ch + 1,
			g_variant_get_uint64(data));
	case SR_CONF_VDIV:
		if ((idx = std_u64_tuple_idx(data, ARRAY_AND_SIZE(vdivs))) < 0)
			return SR_ERR_ARG;
		g_ascii_formatd(buf, sizeof(buf), "%.6g", (double)vdivs[idx][0] / vdivs[idx][1]);
		return set_checked(sdi, ":CHANnel%d:SCALe %s", ch + 1, buf);
	case SR_CONF_COUPLING:
		if ((idx = std_str_idx(data, ARRAY_AND_SIZE(coupling_options))) < 0)
			return SR_ERR_ARG;
		return set_checked(sdi, ":CHANnel%d:COUPling %s", ch + 1,
			coupling_options[idx]);
	default:
		return SR_ERR_NA;
	}
}

static int config_list(uint32_t key, GVariant **data,
	const struct sr_dev_inst *sdi, const struct sr_channel_group *cg)
{
	struct dev_context *devc;
	GVariantBuilder gvb;
	unsigned int i, n;

	devc = sdi ? sdi->priv : NULL;

	switch (key) {
	case SR_CONF_SCAN_OPTIONS:
	case SR_CONF_DEVICE_OPTIONS:
		if (!cg)
			return STD_CONFIG_LIST(key, data, sdi, cg, scanopts, drvopts, devopts);
		if (!devc)
			return SR_ERR_ARG;
		if (std_cg_idx(cg, devc->digital_groups, NUM_PODS) >= 0) {
			*data = std_gvar_array_u32(ARRAY_AND_SIZE(devopts_cg_digital));
			return SR_OK;
		}
		if (std_cg_idx(cg, devc->analog_groups, devc->model.analog_channels) < 0)
			return SR_ERR_ARG;
		*data = std_gvar_array_u32(ARRAY_AND_SIZE(devopts_cg_analog));
		return SR_OK;
	case SR_CONF_PROBE_FACTOR:
		if (!cg)
			return SR_ERR_CHANNEL_GROUP;
		*data = std_gvar_array_u64(ARRAY_AND_SIZE(probe_factors));
		return SR_OK;
	case SR_CONF_AVG_SAMPLES:
		*data = std_gvar_array_u64(ARRAY_AND_SIZE(avg_samples));
		return SR_OK;
	case SR_CONF_DATA_SOURCE:
		*data = g_variant_new_strv(ARRAY_AND_SIZE(data_sources));
		return SR_OK;
	case SR_CONF_LOGIC_THRESHOLD:
		if (!cg)
			return SR_ERR_CHANNEL_GROUP;
		g_variant_builder_init(&gvb, G_VARIANT_TYPE("as"));
		for (i = 0; i < ARRAY_SIZE(logic_thresholds); i++)
			g_variant_builder_add(&gvb, "s", logic_thresholds[i].name);
		*data = g_variant_builder_end(&gvb);
		return SR_OK;
	case SR_CONF_TIMEBASE:
		*data = std_gvar_tuple_array(ARRAY_AND_SIZE(timebases));
		return SR_OK;
	case SR_CONF_VDIV:
		if (!cg)
			return SR_ERR_CHANNEL_GROUP;
		*data = std_gvar_tuple_array(ARRAY_AND_SIZE(vdivs));
		return SR_OK;
	case SR_CONF_COUPLING:
		if (!cg)
			return SR_ERR_CHANNEL_GROUP;
		*data = g_variant_new_strv(ARRAY_AND_SIZE(coupling_options));
		return SR_OK;
	case SR_CONF_TRIGGER_SOURCE:
		if (!devc)
			return SR_ERR_ARG;
		g_variant_builder_init(&gvb, G_VARIANT_TYPE("as"));
		n = num_trigger_sources(devc);
		for (i = 0; i < n; i++)
			g_variant_builder_add(&gvb, "s", trigger_source_at(devc, i, 0));
		*data = g_variant_builder_end(&gvb);
		return SR_OK;
	case SR_CONF_TRIGGER_SLOPE:
		g_variant_builder_init(&gvb, G_VARIANT_TYPE("as"));
		for (i = 0; i < ARRAY_SIZE(trigger_slopes); i++)
			g_variant_builder_add(&gvb, "s", trigger_slopes[i][0]);
		*data = g_variant_builder_end(&gvb);
		return SR_OK;
	default:
		return SR_ERR_NA;
	}
}

/*
 * Sources in read order: enabled analog channels first (they set the time
 * base of a mixed frame), then each pod with an enabled channel.
 */
static int build_sources(const struct sr_dev_inst *sdi,
		gboolean pod_used[NUM_PODS])
{
	struct dev_context *devc;
	struct sr_channel *ch;
	struct wav_source *src;
	GSList *l;
	unsigned int p;

	devc = sdi->priv;
	devc->num_sources = 0;
	for (p = 0; p < NUM_PODS; p++)
		pod_used[p] = FALSE;

	for (l = sdi->channels; l; l = l->next) {
		ch = l->data;
		if (!ch->enabled)
			continue;
		if (ch->type == SR_CHANNEL_LOGIC) {
			pod_used[ch->index / CHANNELS_PER_POD] = TRUE;
			continue;
		}
		src = &devc->sources[devc->num_sources++];
		src->is_pod = FALSE;
		src->index = ch->index;
		src->ch = ch;
	}
	for (p = 0; p < NUM_PODS; p++) {
		if (!pod_used[p])
			continue;
		src = &devc->sources[devc->num_sources++];
		src->is_pod = TRUE;
		src->index = p;
		src->ch = NULL;
	}

	return devc->num_sources ? SR_OK : SR_ERR;
}

/* Only displayed channels and pods can be read. */
static int sync_display(const struct sr_dev_inst *sdi,
		const gboolean pod_used[NUM_PODS])
{
	struct dev_context *devc;
	struct sr_channel *ch;
	GSList *l;
	unsigned int p;

	devc = sdi->priv;

	for (p = 0; devc->model.has_digital && p < NUM_PODS; p++) {
		if (keysight_infiniivision_config_set(sdi, ":POD%u:DISPlay %d",
				p + 1, pod_used[p] ? 1 : 0) != SR_OK)
			return SR_ERR;
	}
	for (l = sdi->channels; l; l = l->next) {
		ch = l->data;
		if (ch->type == SR_CHANNEL_ANALOG) {
			if (keysight_infiniivision_config_set(sdi,
					":CHANnel%d:DISPlay %d", ch->index + 1,
					ch->enabled ? 1 : 0) != SR_OK)
				return SR_ERR;
		} else if (pod_used[ch->index / CHANNELS_PER_POD] && !ch->enabled) {
			/* Cosmetic: the pod is read whole either way. */
			if (keysight_infiniivision_config_set(sdi,
					":DIGital%d:DISPlay 0", ch->index) != SR_OK)
				return SR_ERR;
		}
	}

	return SR_OK;
}

/*
 * Data source "Memory": keep the sources the scope displays, without
 * selecting the others (:WAVeform:SOURce turns a channel on).
 */
static int keep_displayed_sources(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	struct wav_source *src;
	gboolean shown;
	char *cmd;
	unsigned int i, n;
	int ret;

	devc = sdi->priv;

	for (i = 0, n = 0; i < devc->num_sources; i++) {
		src = &devc->sources[i];
		cmd = g_strdup_printf(src->is_pod ? ":POD%u:DISPlay?" :
			":CHANnel%u:DISPlay?", src->index + 1);
		shown = FALSE;
		ret = sr_scpi_get_bool(sdi->conn, cmd, &shown);
		g_free(cmd);
		if (ret != SR_OK)
			return SR_ERR;
		if (shown)
			devc->sources[n++] = *src;
		else
			sr_warn("%s%u is not displayed on the scope, not read.",
				src->is_pod ? "POD" : "CH", src->index + 1);
	}
	devc->num_sources = n;

	return n ? SR_OK : SR_ERR;
}

static int dev_acquisition_start(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	struct sr_scpi_dev_inst *scpi;
	gboolean pod_used[NUM_PODS];
	char *sweep, *mode;
	int type;

	devc = sdi->priv;
	scpi = sdi->conn;
	/* Fixed for the run: the key may be set while it lasts. */
	devc->data_source = devc->cfg_data_source;

	if (build_sources(sdi, pod_used) != SR_OK) {
		sr_err("No channels enabled.");
		return SR_ERR;
	}

	keysight_infiniivision_config_set(sdi, "*CLS");

	if (devc->data_source == DATA_SOURCE_MEMORY) {
		if (keep_displayed_sources(sdi) != SR_OK) {
			sr_err("None of the enabled channels is displayed on the scope.");
			return SR_ERR;
		}
	} else if (sync_display(sdi, pod_used) != SR_OK) {
		return SR_ERR;
	}

	/*
	 * Segmented memory. "Live" takes the scope out of this mode: its
	 * :SINGle would acquire all segments for one frame. This comes before
	 * the acquisition type is read: the scope cannot average in segmented
	 * mode, so entering it turns AVERage into NORMal and leaving it brings
	 * AVERage back (measured on an MSO-X 3014A).
	 */
	mode = NULL;
	if (sr_scpi_get_string(scpi, ":ACQuire:MODE?", &mode) != SR_OK)
		return SR_ERR;
	devc->segmented = !g_ascii_strncasecmp(mode, "SEGM", 4);
	g_free(mode);
	devc->stop_requested = FALSE;
	if (devc->data_source == DATA_SOURCE_SEGMENTED) {
		if (devc->limit_frames < 2) {
			sr_err("Set the frame limit to the number of segments (2 or more).");
			return SR_ERR_ARG;
		}
		if (set_checked(sdi, ":ACQuire:MODE SEGMented") != SR_OK ||
				set_checked(sdi, ":ACQuire:SEGMented:COUNt %" PRIu64,
				devc->limit_frames) != SR_OK) {
			sr_err("The scope did not accept %" PRIu64 " segments.",
				devc->limit_frames);
			if (!devc->segmented)
				keysight_infiniivision_config_set(sdi,
					":ACQuire:MODE RTIMe");
			return SR_ERR;
		}
		devc->segmented = TRUE;
	} else if (devc->data_source == DATA_SOURCE_LIVE && devc->segmented) {
		if (keysight_infiniivision_config_set(sdi, ":ACQuire:MODE RTIMe") != SR_OK)
			return SR_ERR;
		devc->segmented = FALSE;
	}

	if (acq_type_get(sdi, &type) != SR_OK)
		return SR_ERR;
	devc->word_format = type == ACQ_TYPE_AVERAGE || type == ACQ_TYPE_HRES;
	devc->averaging = type == ACQ_TYPE_AVERAGE;
	devc->peak = type == ACQ_TYPE_PEAK;

	/*
	 * PEAK has no raw record per the programmer's guide, so it uses
	 * MAXimum (on an MSO-X 3014A that still returned the whole record,
	 * e.g. 500k min/max pairs at 1 ms/div). An averaged acquisition has
	 * none either (+109 "No Data For Operation" in RAW), only the screen
	 * record.
	 */
	devc->points_mode = type == ACQ_TYPE_PEAK || devc->averaging ?
		"MAXimum" : "RAW";
	if (keysight_infiniivision_config_set(sdi, ":WAVeform:UNSigned ON") != SR_OK)
		return SR_ERR;
	if (keysight_infiniivision_config_set(sdi,
			":WAVeform:BYTeorder LSBFirst") != SR_OK)
		return SR_ERR;
	if (keysight_infiniivision_config_set(sdi, ":WAVeform:POINts:MODE %s",
			devc->points_mode) != SR_OK)
		return SR_ERR;

	sweep = NULL;
	if (sr_scpi_get_string(scpi, ":TRIGger:SWEep?", &sweep) != SR_OK)
		return SR_ERR;
	devc->auto_sweep = !g_ascii_strcasecmp(sweep, "AUTO");
	g_free(sweep);

	if (keysight_infiniivision_check_errors(sdi) != SR_OK)
		return SR_ERR;

	devc->num_frames = 0;
	devc->bad_frames = 0;
	devc->samplerate = 0;
	/* Re-read the record sizes, the pods' too. */
	devc->acq_points = 0;

	if (devc->data_source == DATA_SOURCE_MEMORY) {
		/* A running scope keeps its last acquisition. */
		if (keysight_infiniivision_config_set(sdi, ":STOP") != SR_OK)
			return SR_ERR;
		devc->state = ACQ_WAIT_STOP;
		/*
		 * Always mark time 0 of the record. In AUTO sweep it may be an
		 * auto trigger, which :TER? cannot tell from a real one. Unlike
		 * averaging, the marker is kept: this source is for triggers
		 * set up on the scope, and segments are never auto triggered.
		 */
		devc->forced = FALSE;
		devc->wait_start = g_get_monotonic_time();
	} else if (keysight_infiniivision_arm(sdi) != SR_OK) {
		return SR_ERR;
	}

	std_session_send_df_header(sdi);

	return sr_scpi_source_add(sdi->session, scpi, G_IO_IN, POLL_INTERVAL_MS,
		keysight_infiniivision_receive_data, (void *)sdi);
}

static int dev_acquisition_stop(struct sr_dev_inst *sdi)
{
	struct dev_context *devc;

	devc = sdi->priv;

	/*
	 * Stopped while the segments are acquired: keep the session going to
	 * read the ones there are. A second stop ends it at once.
	 */
	if (devc->data_source == DATA_SOURCE_SEGMENTED &&
			devc->state == ACQ_WAIT_STOP && !devc->stop_requested) {
		devc->stop_requested = TRUE;
		sr_info("Stopped early, reading the segments acquired so far.");
		return keysight_infiniivision_config_set(sdi, ":STOP");
	}

	/* Cancel a :SINGle waiting for its trigger, or an averaging :RUN. */
	if (devc->state == ACQ_WAIT_STOP || devc->state == ACQ_AVERAGING)
		keysight_infiniivision_config_set(sdi, ":STOP");
	devc->state = ACQ_IDLE;

	std_session_send_df_end(sdi);
	sr_scpi_source_remove(sdi->session, sdi->conn);
	keysight_infiniivision_free_frame(devc);

	return SR_OK;
}

static struct sr_dev_driver keysight_infiniivision_driver_info = {
	.name = "keysight-infiniivision",
	.longname = "Keysight InfiniiVision",
	.api_version = 1,
	.init = std_init,
	.cleanup = std_cleanup,
	.scan = scan,
	.dev_list = std_dev_list,
	.dev_clear = dev_clear,
	.config_get = config_get,
	.config_set = config_set,
	.config_list = config_list,
	.dev_open = dev_open,
	.dev_close = dev_close,
	.dev_acquisition_start = dev_acquisition_start,
	.dev_acquisition_stop = dev_acquisition_stop,
	.context = NULL,
};
SR_REGISTER_DEV_DRIVER(keysight_infiniivision_driver_info);
