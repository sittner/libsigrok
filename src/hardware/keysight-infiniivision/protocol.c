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

/*
 * Acquisition flow, one frame:
 *
 *   :SINGle  ->  poll :OPERegister:CONDition? until the Run bit clears
 *                (in AUTO sweep, :TRIGger:FORCe once the scope has been
 *                armed for 100 ms without a trigger, repeated)
 *            ->  record sizes: :ACQuire:POINts?, :TIMebase:RANGe?,
 *                :ACQuire:SRATe?
 *            ->  per source (enabled analog channels, then pods with an
 *                enabled channel): :WAVeform:SOURce, :WAVeform:FORMat,
 *                :WAVeform:POINts, :WAVeform:PREamble?, :WAVeform:DATA?
 *                (one IEEE 488.2 block)
 *            ->  send the frame: all channels up to the trigger,
 *                SR_DF_TRIGGER, the rest (no marker for forced frames)
 *
 * :WAVeform:UNSigned ON, :WAVeform:BYTeorder LSBFirst and
 * :WAVeform:POINts:MODE (RAW, or MAXimum for peak detection) are set once
 * per acquisition. Analog data is BYTE, or WORD when averaging or in high
 * resolution mode. Only displayed channels and pods can be read (+109 "No
 * Data For Operation" otherwise), so dev_acquisition_start() syncs the
 * display with the enabled channels. The driver always asks for exactly the
 * record size: asking for more works, but shows "Data out of range" on the
 * scope.
 *
 * Averaging (:ACQuire:TYPE AVERage) differs: ":SINGle does not average"
 * (programmer's guide; it returns one acquisition, count 1), :DIGitize
 * blocks all queries until it is done, and the count cannot be read while
 * the scope runs. So the frame is :RUN, count the acquisitions by polling
 * :TER? (set by each trigger, cleared by the read) up to :ACQuire:COUNt,
 * :STOP. The count is a lower bound: acquisitions faster than the poll are
 * missed. An averaged acquisition has no raw record, only the screen record
 * (points mode MAXimum, 16000 points on an MSO-X 3014A).
 *
 * Data source "Memory" reads what the scope holds instead: :STOP (the
 * record of a running scope is its last acquisition), then one frame as
 * above. The display is left alone, so only displayed channels and pods
 * are read. This is the way to use trigger types the driver has no keys
 * for: set them up and acquire on the front panel, then read the result.
 *
 * Data source "Segmented" uses the segmented memory (option SGM):
 * :ACQuire:MODE SEGMented, :ACQuire:SEGMented:COUNt <limit_frames>, one
 * :SINGle for all segments, then per segment :ACQuire:SEGMented:INDex and a
 * frame as above. "Memory" reads all segments too when the scope is in this
 * mode. A stop while the segments are acquired sends :STOP and reads the
 * ones there are. In AUTO sweep no trigger is forced: a forced segment
 * would mean nothing. Measured on an MSO-X 3014A: at most 500 segments; the
 * memory is shared among them (4201 analog points each at 500 segments,
 * pods an eighth of that); the first query after an index change takes
 * about 65 ms; asking for slightly fewer points than a segment has returns
 * half of them without an error, so the size is asked for, not computed.
 * The time between the segments (:WAVeform:SEGMented:TTAG?) has no place in
 * the data feed and is only logged.
 *
 * A horizontal setting changed while a frame is read (by this driver or on
 * the front panel) makes the scope re-window the stopped record: sizes no longer
 * match the preamble, or there is no data at all. Such a frame is dropped
 * and the scope armed again; only MAX_BAD_FRAMES failures in a row end the
 * acquisition. Any change during averaging restarts the scope's average, so
 * the count restarts too.
 *
 * Measured on an MSO-X 3014A (fw 02.65 and 02.67): with pods alone they get
 * up to 500k points at up to 1 GSa/s. Together with analog channels the pod
 * record is capped at 125k points, so on slow timebases it is 4x-8x coarser
 * than analog. Pods are then mapped onto the analog time base.
 */

#include <config.h>
#include <math.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include "protocol.h"

SR_PRIV int keysight_infiniivision_config_set(const struct sr_dev_inst *sdi,
		const char *format, ...)
{
	va_list args;
	int ret;

	va_start(args, format);
	ret = sr_scpi_send_variadic(sdi->conn, format, args);
	va_end(args);

	return ret;
}

/* Drain the error queue; log every entry. SR_ERR if there was one. */
SR_PRIV int keysight_infiniivision_check_errors(const struct sr_dev_inst *sdi)
{
	char *buf;
	int i, ret;

	ret = SR_OK;
	for (i = 0; i < 16; i++) {
		buf = NULL;
		if (sr_scpi_get_string(sdi->conn, ":SYSTem:ERRor?", &buf) != SR_OK)
			return SR_ERR;
		if (atoi(buf) == 0) {
			g_free(buf);
			break;
		}
		sr_err("Device error: %s.", buf);
		g_free(buf);
		ret = SR_ERR;
	}

	return ret;
}

SR_PRIV int keysight_infiniivision_arm(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	int n;

	devc = sdi->priv;

	/* Both event registers keep the previous acquisition's state. */
	if (sr_scpi_get_int(sdi->conn, ":TER?", &n) != SR_OK)
		return SR_ERR;

	if (devc->averaging) {
		if (sr_scpi_get_int(sdi->conn, ":ACQuire:COUNt?", &n) != SR_OK)
			return SR_ERR;
		devc->avg_count = MAX(n, 1);
		devc->avg_done = 0;
		if (keysight_infiniivision_config_set(sdi, ":RUN") != SR_OK)
			return SR_ERR;
		devc->state = ACQ_AVERAGING;
		/* The scope's own auto triggers set :TER? like real ones. */
		devc->forced = devc->auto_sweep;
	} else {
		if (sr_scpi_get_int(sdi->conn, ":AER?", &n) != SR_OK)
			return SR_ERR;
		if (keysight_infiniivision_config_set(sdi, ":SINGle") != SR_OK)
			return SR_ERR;
		devc->state = ACQ_WAIT_STOP;
		devc->forced = FALSE;
	}

	devc->armed = FALSE;
	devc->triggered = FALSE;
	devc->wait_start = g_get_monotonic_time();
	devc->last_force = devc->wait_start;

	return SR_OK;
}

static int parse_preamble(const char *s, struct wav_preamble *pre)
{
	gchar **f;

	f = g_strsplit(s, ",", 0);
	if (g_strv_length(f) != 10) {
		g_strfreev(f);
		return SR_ERR_DATA;
	}

	pre->format = atoi(f[0]);
	pre->type = atoi(f[1]);
	pre->points = g_ascii_strtoull(f[2], NULL, 10);
	pre->count = atoi(f[3]);
	pre->xinc = g_ascii_strtod(f[4], NULL);
	pre->xorigin = g_ascii_strtod(f[5], NULL);
	pre->xref = g_ascii_strtod(f[6], NULL);
	pre->yinc = g_ascii_strtod(f[7], NULL);
	pre->yorigin = g_ascii_strtod(f[8], NULL);
	pre->yref = g_ascii_strtod(f[9], NULL);
	g_strfreev(f);

	/* Format 0 = BYTE, 1 = WORD. */
	if (pre->format > 1 || pre->xinc <= 0) {
		sr_err("Unusable waveform preamble '%s'.", s);
		return SR_ERR;
	}

	return SR_OK;
}

/*
 * sr_scpi_get_block() stops after the announced data bytes. When the
 * block's closing newline comes in a later USBTMC transfer (large blocks),
 * it stays queued and the next command makes the scope log -410 "Query
 * INTERRUPTED". Read the rest of the message.
 */
static void finish_block_read(struct sr_scpi_dev_inst *scpi)
{
	char buf[16];
	int64_t deadline;
	int len;

	deadline = g_get_monotonic_time() + 1000 * 1000;
	while (!sr_scpi_read_complete(scpi) && g_get_monotonic_time() < deadline) {
		len = sr_scpi_read_data(scpi, buf, sizeof(buf));
		if (len < 0)
			break;
		if (len > 0)
			sr_spew("Dropped %d trailing byte(s) of a block.", len);
	}
}

/*
 * No query reports the size of a pod's record or of an averaged analog
 * record. In points mode MAXimum,
 * ":WAVeform:POINts MAX" selects all points there are, and requesting that
 * many in RAW mode returns the whole record (on an MSO-X 3014A for NORMal,
 * PEAK and AVERage, 50 ns to 50 ms/div, with and without analog channels;
 * at fast timebases the value is slightly larger, which RAW mode silently
 * clamps). Unlike asking for too many points in RAW mode, this queues no
 * -222. The pod or channel must be the waveform source.
 */
static int source_record_size(const struct sr_dev_inst *sdi, const char *name,
		uint64_t *points)
{
	struct dev_context *devc;
	int n, ret;

	devc = sdi->priv;

	ret = keysight_infiniivision_config_set(sdi, ":WAVeform:POINts:MODE MAXimum");
	if (ret == SR_OK)
		ret = keysight_infiniivision_config_set(sdi, ":WAVeform:POINts MAX");
	if (ret == SR_OK)
		ret = sr_scpi_get_int(sdi->conn, ":WAVeform:POINts?", &n);
	if (keysight_infiniivision_config_set(sdi, ":WAVeform:POINts:MODE %s",
			devc->points_mode) != SR_OK || ret != SR_OK || n <= 0) {
		sr_err("%s: failed to read the record size.", name);
		return SR_ERR;
	}
	sr_dbg("%s: record size %d.", name, n);
	*points = n;

	return SR_OK;
}

/*
 * Select a source and fetch its preamble and data block. Right after an
 * acquisition, :WAVeform:PREamble? may answer a bare "+0" before the record
 * is ready (seen with pods), so it is retried briefly.
 */
static int fetch_source_locked(const struct sr_dev_inst *sdi,
		const struct wav_source *src, struct wav_preamble *pre,
		GByteArray **block)
{
	struct dev_context *devc;
	struct sr_scpi_dev_inst *scpi;
	char name[8], *buf;
	uint64_t want, limit;
	int64_t t;
	int i, ret;

	devc = sdi->priv;
	scpi = sdi->conn;

	if (src->is_pod)
		g_snprintf(name, sizeof(name), "POD%u", src->index + 1);
	else
		g_snprintf(name, sizeof(name), "CHAN%u", src->index + 1);

	if (keysight_infiniivision_config_set(sdi, ":WAVeform:SOURce %s", name) != SR_OK)
		return SR_ERR;
	/* Pods are 8 bits; averaged and high-res analog data has more. */
	if (keysight_infiniivision_config_set(sdi, ":WAVeform:FORMat %s",
			!src->is_pod && devc->word_format ? "WORD" : "BYTE") != SR_OK)
		return SR_ERR;
	/*
	 * Without data for the source (channel turned on after the
	 * acquisition, average restarted) :WAVeform:PREamble? is not answered
	 * at all, but this is: 0 for an analog channel.
	 */
	if (sr_scpi_get_int(scpi, ":WAVeform:POINts?", &i) != SR_OK)
		return SR_ERR;
	if (i <= 0) {
		sr_err("%s: the scope has no data.", name);
		return SR_ERR;
	}
	/*
	 * Ask for exactly the record (or limit_samples): more is clamped but
	 * shows "Data out of range" on the scope. The scope returns at most
	 * the points asked for, often a few less (1000 -> 993), and in PEAK
	 * two values per analog point (measured on an MSO-X 3014A).
	 */
	if (src->is_pod && !devc->pod_points[src->index] &&
			source_record_size(sdi, name, &devc->pod_points[src->index]) != SR_OK)
		return SR_ERR;
	if (!src->is_pod && !devc->analog_points &&
			source_record_size(sdi, name, &devc->analog_points) != SR_OK)
		return SR_ERR;
	want = src->is_pod ? devc->pod_points[src->index] : devc->analog_points;
	limit = devc->limit_samples;
	if (limit && !src->is_pod && devc->peak)
		limit = MAX(limit / 2, 1);
	if (limit && limit < want)
		want = limit;
	ret = keysight_infiniivision_config_set(sdi, ":WAVeform:POINts %" PRIu64, want);
	if (ret != SR_OK)
		return SR_ERR;

	for (i = 0; ; i++) {
		buf = NULL;
		if (sr_scpi_get_string(scpi, ":WAVeform:PREamble?", &buf) != SR_OK)
			return SR_ERR;
		ret = parse_preamble(buf, pre);
		/* Only an incomplete reply (SR_ERR_DATA) is worth a retry. */
		if (ret != SR_ERR_DATA || i >= PREAMBLE_RETRIES) {
			if (ret != SR_OK)
				sr_err("%s: unexpected waveform preamble '%s'.", name, buf);
			g_free(buf);
			break;
		}
		sr_dbg("%s: preamble '%s' not ready, retrying.", name, buf);
		g_free(buf);
		g_usleep(PREAMBLE_RETRY_US);
	}
	if (ret != SR_OK)
		return ret;

	t = g_get_monotonic_time();
	*block = NULL;
	ret = sr_scpi_get_block(scpi, ":WAVeform:DATA?", block);
	if (ret == SR_OK)
		finish_block_read(scpi);
	if (ret != SR_OK) {
		if (*block)
			g_byte_array_free(*block, TRUE);
		*block = NULL;
		return SR_ERR;
	}
	sr_dbg("%s: %" PRIu64 " points (type %d, %s), xinc %g, xorigin %g, "
		"read in %" PRId64 " ms.", name, pre->points, pre->type,
		pre->format ? "WORD" : "BYTE", pre->xinc, pre->xorigin,
		(g_get_monotonic_time() - t) / 1000);

	return SR_OK;
}

/*
 * Checked sets from other threads stay out while a source is read: one
 * landing between the size, the preamble and the data would change the
 * record in between (after a change during averaging the preamble query
 * is not even answered), and the block's last byte must be read before the
 * next command.
 */
static int fetch_source(const struct sr_dev_inst *sdi, const struct wav_source *src,
		struct wav_preamble *pre, GByteArray **block)
{
	struct dev_context *devc;
	int ret;

	devc = sdi->priv;

	g_mutex_lock(&devc->err_mutex);
	ret = fetch_source_locked(sdi, src, pre, block);
	g_mutex_unlock(&devc->err_mutex);

	return ret;
}

/*
 * The first source of a frame sets its time base and sample rate. The
 * frame's packets are sent by send_frame() once all sources are read.
 */
static void begin_frame(const struct sr_dev_inst *sdi,
		const struct wav_preamble *pre, uint64_t points)
{
	struct dev_context *devc;
	uint64_t samplerate;
	double trig;

	devc = sdi->priv;
	devc->ref = *pre;
	devc->ref_points = points;

	/*
	 * Records are timed relative to the trigger: sample i is at
	 * (i - xref) * xinc + xorigin, so the trigger (t = 0) is at
	 * xref - xorigin / xinc. A forced or auto trigger is no trigger event;
	 * a trigger outside the record (large :TIMebase:POSition) has no sample.
	 */
	trig = pre->xref - pre->xorigin / pre->xinc;
	devc->trigger_pending = FALSE;
	if (devc->forced)
		sr_dbg("Forced or auto trigger: no trigger marker.");
	else if (trig < 0 || trig > (double)points)
		sr_dbg("Trigger at sample %.1f, outside the record.", trig);
	else {
		devc->trigger_at = MIN((uint64_t)llround(trig), points);
		devc->trigger_pending = TRUE;
		sr_dbg("Trigger at sample %" PRIu64 " of %" PRIu64 ".",
			devc->trigger_at, points);
	}

	/* :WAVeform:POINts decimates, so the rate can differ per frame. */
	samplerate = llround(1.0 / pre->xinc);
	if (samplerate != devc->samplerate) {
		devc->samplerate = samplerate;
		sr_session_send_meta(sdi, SR_CONF_SAMPLERATE,
			g_variant_new_uint64(samplerate));
	}
}

/* Send samples [start, start + n) of an analog record. */
static int send_analog(const struct sr_dev_inst *sdi, struct sr_channel *ch,
		const struct wav_preamble *pre, const GByteArray *block,
		gboolean word, uint64_t start, uint64_t n)
{
	struct sr_datafeed_packet packet;
	struct sr_datafeed_analog analog;
	struct sr_analog_encoding encoding;
	struct sr_analog_meaning meaning;
	struct sr_analog_spec spec;
	float *samples;
	uint64_t i;
	unsigned int raw;
	int digits, ret;

	/* WORD data is unsigned, LSB first (:WAVeform:BYTeorder LSBFirst). */
	samples = g_malloc(n * sizeof(float));
	for (i = 0; i < n; i++) {
		raw = word ? RL16(block->data + 2 * (start + i)) :
			block->data[start + i];
		samples[i] = (raw - pre->yref) * pre->yinc + pre->yorigin;
	}

	digits = pre->yinc > 0 ? (int)ceil(-log10(pre->yinc)) : 0;
	if (digits < 0)
		digits = 0;
	sr_analog_init(&analog, &encoding, &meaning, &spec, digits);
	analog.data = samples;
	analog.num_samples = n;
	meaning.mq = SR_MQ_VOLTAGE;
	meaning.unit = SR_UNIT_VOLT;
	meaning.mqflags = 0;
	meaning.channels = g_slist_append(NULL, ch);
	packet.type = SR_DF_ANALOG;
	packet.payload = &analog;
	ret = sr_session_send(sdi, &packet);

	g_slist_free(meaning.channels);
	g_free(samples);

	return ret;
}

/*
 * Merge the pod records into 16-bit logic samples on the frame's time base.
 * With analog channels in the frame the pods usually have a lower rate
 * (the scope shares its memory), so each logic sample takes the pod sample
 * at the same time: pod samples repeat. Mapping by time also absorbs the
 * small difference in :WAVeform:XORigin between analog and pod records.
 */
static uint16_t *build_logic(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	const struct wav_preamble *ref, *pp;
	const GByteArray *pd;
	uint16_t *samples;
	uint64_t i, n;
	int64_t j;
	unsigned int p;
	double t;

	devc = sdi->priv;
	ref = &devc->ref;
	n = devc->ref_points;

	samples = g_malloc0(n * sizeof(uint16_t));
	for (p = 0; p < NUM_PODS; p++) {
		if (!(pd = devc->pod_data[p]) || !pd->len)
			continue;
		pp = &devc->pod_pre[p];
		if (fabs(pp->xinc - ref->xinc) > ref->xinc * 1e-6)
			sr_dbg("POD%u: %g s/sample, repeated to %g s/sample.",
				p + 1, pp->xinc, ref->xinc);
		for (i = 0; i < n; i++) {
			t = ((double)i - ref->xref) * ref->xinc + ref->xorigin;
			/* Small epsilon against rounding at exact sample edges. */
			j = (int64_t)floor((t - pp->xorigin) / pp->xinc + pp->xref + 1e-6);
			if (j < 0)
				j = 0;
			else if ((uint64_t)j >= pd->len)
				j = pd->len - 1;
			samples[i] |= (uint16_t)pd->data[j] << (p * CHANNELS_PER_POD);
		}
	}

	return samples;
}

static int send_logic(const struct sr_dev_inst *sdi, uint16_t *samples,
		uint64_t start, uint64_t n)
{
	struct sr_datafeed_packet packet;
	struct sr_datafeed_logic logic;

	logic.length = n * sizeof(uint16_t);
	logic.unitsize = sizeof(uint16_t);
	logic.data = samples + start;
	packet.type = SR_DF_LOGIC;
	packet.payload = &logic;

	return sr_session_send(sdi, &packet);
}

/*
 * Send the frame: with a trigger marker, first every channel's samples
 * before the trigger, then the trigger, then the rest. Output modules such
 * as CSV expect one equally long packet per channel in turn. Frame begin
 * and end are both sent here, so a frame that is stopped or fails while it
 * is read leaves no open frame behind.
 */
static int send_frame(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	const struct wav_source *src;
	const GByteArray *block;
	uint16_t *logic;
	uint64_t n, at, start, len, cn;
	unsigned int i, p, part;
	int ret;

	devc = sdi->priv;
	n = devc->ref_points;
	at = devc->trigger_pending ? MIN(devc->trigger_at, n) : n;

	logic = NULL;
	for (p = 0; p < NUM_PODS; p++) {
		if (devc->pod_data[p]) {
			logic = build_logic(sdi);
			break;
		}
	}

	ret = std_session_send_df_frame_begin(sdi);
	for (part = 0; part < 2 && ret == SR_OK; part++) {
		start = part ? at : 0;
		len = part ? n - at : at;
		if (part && devc->trigger_pending)
			ret = std_session_send_df_trigger(sdi);
		if (!len)
			continue;
		for (i = 0; i < devc->num_sources && ret == SR_OK; i++) {
			src = &devc->sources[i];
			if (src->is_pod || !(block = devc->analog_data[src->index]))
				continue;
			/* All analog records have the frame's length; be safe. */
			cn = devc->word_format ? block->len / 2 : block->len;
			if (start >= cn)
				continue;
			ret = send_analog(sdi, src->ch, &devc->analog_pre[src->index],
				block, devc->word_format, start, MIN(len, cn - start));
		}
		if (logic && ret == SR_OK)
			ret = send_logic(sdi, logic, start, len);
	}
	devc->trigger_pending = FALSE;
	g_free(logic);
	std_session_send_df_frame_end(sdi);

	return ret;
}

/*
 * Record sizes of the acquisition just done. Analog records span the screen
 * (:TIMebase:RANGe) at :ACQuire:SRATe, up to the memory depth
 * :ACQuire:POINts (verified on an MSO-X 3014A for NORMal, HRESolution and
 * PEAK). Pod sizes, and the analog size when averaging, are asked for
 * again when one of these values changes: 0 means not asked yet.
 */
static int frame_setup(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	struct sr_scpi_dev_inst *scpi;
	double range, srate;
	int acq_points;
	unsigned int p;

	devc = sdi->priv;
	scpi = sdi->conn;

	if (sr_scpi_get_int(scpi, ":ACQuire:POINts?", &acq_points) != SR_OK ||
			sr_scpi_get_double(scpi, ":TIMebase:RANGe?", &range) != SR_OK ||
			sr_scpi_get_double(scpi, ":ACQuire:SRATe?", &srate) != SR_OK)
		return SR_ERR;

	/*
	 * When averaging, ask for the sizes every frame: a setting changed
	 * during the run restarts the average, and a :STOP before its first
	 * acquisition leaves no data. :WAVeform:POINts? then answers 0, while
	 * :WAVeform:PREamble? would not answer at all (+109).
	 */
	if (devc->averaging || (uint64_t)acq_points != devc->acq_points ||
			range != devc->range || srate != devc->srate) {
		for (p = 0; p < NUM_PODS; p++)
			devc->pod_points[p] = 0;
		devc->acq_points = acq_points;
		devc->range = range;
		devc->srate = srate;
		if (devc->averaging || devc->segmented) {
			devc->analog_points = 0;
		} else {
			devc->analog_points = MIN((uint64_t)acq_points,
				(uint64_t)llround(range * srate));
			if (!devc->analog_points)
				devc->analog_points = 1;
		}
		sr_dbg("Record: depth %d, %g s at %g Sa/s -> %" PRIu64
			" analog points.", acq_points, range, srate,
			devc->analog_points);
	}

	return SR_OK;
}

SR_PRIV void keysight_infiniivision_free_frame(struct dev_context *devc)
{
	unsigned int p;

	for (p = 0; p < NUM_PODS; p++) {
		if (devc->pod_data[p])
			g_byte_array_free(devc->pod_data[p], TRUE);
		devc->pod_data[p] = NULL;
	}
	for (p = 0; p < MAX_ANALOG_CHANNELS; p++) {
		if (devc->analog_data[p])
			g_byte_array_free(devc->analog_data[p], TRUE);
		devc->analog_data[p] = NULL;
	}
}

static int read_source(const struct sr_dev_inst *sdi, const struct wav_source *src,
		gboolean first)
{
	struct dev_context *devc;
	struct wav_preamble pre;
	GByteArray *block;
	uint64_t n;
	int ret;

	devc = sdi->priv;

	if ((ret = fetch_source(sdi, src, &pre, &block)) != SR_OK)
		return ret;

	n = !src->is_pod && devc->word_format ? block->len / 2 : block->len;
	/*
	 * PEAK data has a min/max pair per point ("first the minimum, followed
	 * by the maximum"), and pre.points * xinc spans the record: space the
	 * values evenly over it. Any other size is a short read
	 * (sr_scpi_get_block() returns what it has on a timeout) or a record
	 * that changed between preamble and data.
	 */
	if (pre.points && n == 2 * pre.points) {
		sr_dbg("%" PRIu64 " values for %" PRIu64 " points, halving xinc.",
			n, pre.points);
		pre.xinc /= 2;
	} else if (n != pre.points) {
		sr_err("Got %" PRIu64 " values of %" PRIu64 " points.", n, pre.points);
		g_byte_array_free(block, TRUE);
		return SR_ERR_DATA;
	}

	if (first)
		begin_frame(sdi, &pre, n);

	if (src->is_pod) {
		if (!devc->limit_samples || pre.points < devc->limit_samples)
			devc->pod_points[src->index] = pre.points;
		/* Kept until all pods are read. */
		devc->pod_pre[src->index] = pre;
		devc->pod_data[src->index] = block;
		return SR_OK;
	}

	devc->analog_pre[src->index] = pre;
	devc->analog_data[src->index] = block;

	return SR_OK;
}

/* Give up a frame whose sources may not fit together and acquire anew. */
static int drop_frame(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	unsigned int p;

	devc = sdi->priv;

	keysight_infiniivision_free_frame(devc);
	if (devc->data_source != DATA_SOURCE_LIVE) {
		/* There is no second copy of what the scope holds. */
		devc->stop_requested = TRUE;
		sr_err("Failed to read the scope's memory.");
		sr_dev_acquisition_stop((struct sr_dev_inst *)sdi);
		return TRUE;
	}
	sr_info("Dropping a frame: the scope's settings changed while it was read.");
	/* Ask for all record sizes again. */
	devc->acq_points = 0;
	devc->analog_points = 0;
	for (p = 0; p < NUM_PODS; p++)
		devc->pod_points[p] = 0;
	/* A failed query can leave an error behind. */
	keysight_infiniivision_config_set(sdi, "*CLS");
	if (keysight_infiniivision_arm(sdi) != SR_OK)
		sr_dev_acquisition_stop((struct sr_dev_inst *)sdi);

	return TRUE;
}

/* Make a segment the one the waveform queries read. */
static int select_segment(const struct sr_dev_inst *sdi, uint64_t segment)
{
	struct dev_context *devc;

	devc = sdi->priv;
	devc->cur_segment = segment;
	devc->cur_source = 0;

	return keysight_infiniivision_config_set(sdi,
		":ACQuire:SEGMented:INDex %" PRIu64, segment);
}

SR_PRIV int keysight_infiniivision_receive_data(int fd, int revents, void *cb_data)
{
	struct sr_dev_inst *sdi;
	struct dev_context *devc;
	const struct wav_source *src;
	int64_t now;
	int cond, n;
	char *tag;

	(void)fd;
	(void)revents;

	if (!(sdi = cb_data) || !(devc = sdi->priv))
		return TRUE;

	switch (devc->state) {
	case ACQ_AVERAGING:
		if (g_atomic_int_and(&devc->settings_changed, 0)) {
			sr_dbg("Setting changed, restarting the average count.");
			devc->avg_done = 0;
		}
		/* Several polls per callback: acquisitions can take 3 ms. */
		now = g_get_monotonic_time();
		do {
			if (sr_scpi_get_int(sdi->conn, ":TER?", &n) != SR_OK) {
				sr_err("Failed to read the trigger event register.");
				sr_dev_acquisition_stop(sdi);
				return TRUE;
			}
			if (n)
				devc->avg_done++;
		} while (devc->avg_done < devc->avg_count &&
			g_get_monotonic_time() - now < AVG_COUNT_SLICE_US);
		if (devc->avg_done < devc->avg_count)
			return TRUE;
		sr_dbg("Counted %" PRIu64 " averaged acquisitions.", devc->avg_done);
		if (keysight_infiniivision_config_set(sdi, ":STOP") != SR_OK) {
			sr_dev_acquisition_stop(sdi);
			return TRUE;
		}
		devc->state = ACQ_WAIT_STOP;
		return TRUE;

	case ACQ_WAIT_STOP:
		/*
		 * Flags and state under the mutex of the checked sets: a set
		 * is then wholly before this poll (the sizes read below are
		 * the new ones) or wholly after it (its flag stays, and a
		 * horizontal change drops the frame).
		 */
		g_mutex_lock(&devc->err_mutex);
		g_atomic_int_set(&devc->settings_changed, 0);
		n = sr_scpi_get_int(sdi->conn, ":OPERegister:CONDition?", &cond);
		g_mutex_unlock(&devc->err_mutex);
		if (n != SR_OK) {
			sr_err("Failed to read the acquisition state.");
			devc->stop_requested = TRUE;
			sr_dev_acquisition_stop(sdi);
			return TRUE;
		}
		if (cond & OPER_COND_RUN) {
			now = g_get_monotonic_time();
			if ((cond & OPER_COND_WAIT_TRIG) && !devc->armed) {
				devc->armed = TRUE;
				devc->last_force = now;
			}
			/*
			 * Force only once the scope is armed and has seen no
			 * trigger: a force sent earlier is not lost, it replaces
			 * the real trigger, and one sent while the post-trigger
			 * part is acquired would wrongly flag the frame (both
			 * measured on an MSO-X 3014A). Repeat it: one sent while
			 * the scope is busy (e.g. applying a new timebase) can get
			 * lost.
			 */
			if (!devc->auto_sweep || devc->averaging ||
					devc->data_source != DATA_SOURCE_LIVE ||
					!devc->armed ||
					devc->triggered || now - devc->last_force <
					AUTO_TRIGGER_TIMEOUT_US)
				return TRUE;
			if (sr_scpi_get_int(sdi->conn, ":TER?", &n) != SR_OK) {
				sr_err("Failed to read the trigger event register.");
				sr_dev_acquisition_stop(sdi);
				return TRUE;
			}
			if (n) {
				devc->triggered = TRUE;
				return TRUE;
			}
			sr_dbg("No trigger in AUTO sweep, forcing one.");
			keysight_infiniivision_config_set(sdi, ":TRIGger:FORCe");
			devc->forced = TRUE;
			devc->last_force = now;
			return TRUE;
		}
		sr_dbg("Acquisition done after %" PRId64 " ms%s.",
			(g_get_monotonic_time() - devc->wait_start) / 1000,
			devc->averaging ? " (averaged)" :
			devc->forced ? " (forced trigger)" : "");
		if (devc->segmented) {
			/* Answers 0 when a stop came before the first trigger. */
			if (sr_scpi_get_int(sdi->conn, ":WAVeform:SEGMented:COUNt?",
					&n) != SR_OK || n <= 0) {
				sr_warn("The scope holds no segments.");
				devc->stop_requested = TRUE;
				sr_dev_acquisition_stop(sdi);
				return TRUE;
			}
			devc->num_segments = n;
			sr_info("Reading %d segment(s).", n);
			if (select_segment(sdi, 1) != SR_OK) {
				devc->stop_requested = TRUE;
				sr_dev_acquisition_stop(sdi);
				return TRUE;
			}
		}
		if (frame_setup(sdi) != SR_OK) {
			sr_err("Failed to read the record size.");
			devc->stop_requested = TRUE;
			sr_dev_acquisition_stop(sdi);
			return TRUE;
		}
		devc->state = ACQ_READ;
		devc->cur_source = 0;
		return TRUE;

	case ACQ_READ:
		/* One source per callback keeps the session responsive. */
		src = &devc->sources[devc->cur_source];
		if (read_source(sdi, src, devc->cur_source == 0) != SR_OK) {
			if (src->is_pod)
				sr_err("Failed to read POD%u.", src->index + 1);
			else
				sr_err("Failed to read CH%u.", src->index + 1);
			if (++devc->bad_frames >= MAX_BAD_FRAMES) {
				devc->stop_requested = TRUE;
				sr_dev_acquisition_stop(sdi);
				return TRUE;
			}
			return drop_frame(sdi);
		}
		if (++devc->cur_source < devc->num_sources)
			return TRUE;

		devc->bad_frames = 0;
		if (g_atomic_int_get(&devc->settings_changed) & HORIZ_CHANGED)
			return drop_frame(sdi);

		if (devc->segmented) {
			tag = NULL;
			if (sr_scpi_get_string(sdi->conn, ":WAVeform:SEGMented:TTAG?",
					&tag) == SR_OK)
				sr_info("Segment %" PRIu64 " of %" PRIu64 ": %s s after "
					"the first.", devc->cur_segment,
					devc->num_segments, tag);
			g_free(tag);
		}

		if (send_frame(sdi) != SR_OK) {
			sr_err("Failed to send the frame's data.");
			devc->stop_requested = TRUE;
			sr_dev_acquisition_stop(sdi);
			return TRUE;
		}
		keysight_infiniivision_free_frame(devc);

		devc->num_frames++;
		if (devc->segmented && devc->cur_segment < devc->num_segments) {
			if (select_segment(sdi, devc->cur_segment + 1) != SR_OK) {
				devc->stop_requested = TRUE;
				sr_dev_acquisition_stop(sdi);
			}
			return TRUE;
		}
		if (devc->data_source != DATA_SOURCE_LIVE ||
				(devc->limit_frames &&
				devc->num_frames >= devc->limit_frames)) {
			devc->stop_requested = TRUE;
			sr_dev_acquisition_stop(sdi);
			return TRUE;
		}
		if (keysight_infiniivision_arm(sdi) != SR_OK)
			sr_dev_acquisition_stop(sdi);
		return TRUE;

	case ACQ_IDLE:
	default:
		return TRUE;
	}
}
