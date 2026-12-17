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

static int dv1_write(struct dev_context *devc, const uint8_t *buf, int len)
{
	int ret;

	ret = ftdi_write_data(devc->ftdic, buf, len);
	if (ret < 0) {
		sr_err("USB write failed (%d): %s.", ret,
			ftdi_get_error_string(devc->ftdic));
		return SR_ERR_IO;
	}
	if (ret != len) {
		sr_err("USB write timeout (%d of %d bytes).", ret, len);
		return SR_ERR_TIMEOUT;
	}

	return SR_OK;
}

/* Read exactly len bytes or fail after timeout_ms. Returns the byte count. */
static int dv1_read(struct dev_context *devc, uint8_t *buf, int len,
	int timeout_ms)
{
	int ret, got;
	gint64 deadline;

	got = 0;
	deadline = g_get_monotonic_time() + timeout_ms * (gint64)1000;
	while (got < len) {
		ret = ftdi_read_data(devc->ftdic, buf + got, len - got);
		if (ret < 0) {
			sr_err("USB read failed (%d): %s.", ret,
				ftdi_get_error_string(devc->ftdic));
			return SR_ERR_IO;
		}
		got += ret;
		if (got < len && g_get_monotonic_time() > deadline)
			break;
	}

	return got;
}

SR_PRIV int dv1_cmd(struct dev_context *devc, uint8_t cmd, uint32_t value,
	int nbytes, uint8_t *reply, int nreply)
{
	uint8_t buf[2 + 2 * 4];
	int i, len, ret;

	/* 00 <cmd> <value LE>, with every 0x00 data byte doubled. */
	len = 0;
	buf[len++] = 0x00;
	buf[len++] = cmd;
	for (i = 0; i < nbytes; i++) {
		buf[len] = value & 0xff;
		if (buf[len++] == 0x00)
			buf[len++] = 0x00;
		value >>= 8;
	}
	if (cmd == DV1_CMD_CTRL)
		devc->ctrl = buf[2];

	if ((ret = dv1_write(devc, buf, len)) != SR_OK)
		return ret;
	if (nreply <= 0)
		return SR_OK;

	ret = dv1_read(devc, reply, nreply, DV1_IO_TIMEOUT_MS);
	if (ret < 0)
		return ret;
	if (ret != nreply) {
		sr_err("USB read timeout (cmd %02x: %d of %d bytes).",
			cmd, ret, nreply);
		return SR_ERR_TIMEOUT;
	}

	return SR_OK;
}

static int dv1_ctrl(struct dev_context *devc, uint8_t value)
{
	return dv1_cmd(devc, DV1_CMD_CTRL, value, 1, NULL, 0);
}

/* Init sequence of the vendor software, also checks that the device answers. */
SR_PRIV int dv1_init(struct dev_context *devc)
{
	uint8_t st[6];
	int ret;

	if ((ret = dv1_ctrl(devc, DV1_CTRL_RESET)) != SR_OK)
		return ret;
	if ((ret = dv1_cmd(devc, DV1_CMD_CHMASK, DV1_CHANNEL_MASK, 3, NULL, 0)) != SR_OK)
		return ret;
	if ((ret = dv1_ctrl(devc, DV1_CTRL_RUN)) != SR_OK)
		return ret;
	if ((ret = dv1_ctrl(devc, devc->ctrl | DV1_CTRL_LATCH)) != SR_OK)
		return ret;
	if ((ret = dv1_cmd(devc, DV1_CMD_STATUS, 0, 0, st, sizeof(st))) != SR_OK)
		return ret;
	sr_dbg("Init status: %02x %02x %02x %02x %02x %02x.",
		st[0], st[1], st[2], st[3], st[4], st[5]);
	if ((ret = dv1_ctrl(devc, DV1_CTRL_RESET)) != SR_OK)
		return ret;

	return dv1_ctrl(devc, 0x00);
}

SR_PRIV int dv1_abort(struct dev_context *devc)
{
	int ret;

	if ((ret = dv1_ctrl(devc, DV1_CTRL_RESET)) != SR_OK)
		return ret;

	return dv1_ctrl(devc, 0x00);
}

static int dv1_poll(struct dev_context *devc, struct dv1_status *st)
{
	uint8_t s[6], a[6];
	int ret;

	if ((ret = dv1_ctrl(devc, devc->ctrl | DV1_CTRL_LATCH)) != SR_OK)
		return ret;
	if ((ret = dv1_cmd(devc, DV1_CMD_STATUS, 0, 0, s, sizeof(s))) != SR_OK)
		return ret;
	if ((ret = dv1_cmd(devc, DV1_CMD_ADDR, 0, 0, a, sizeof(a))) != SR_OK)
		return ret;

	st->wr = ((s[2] & 1) << 16) | (s[1] << 8) | s[0];
	st->trig = ((s[5] & 1) << 16) | (s[4] << 8) | s[3];
	st->triggered = (s[5] & 0x80) != 0;
	st->done = (s[5] & 0x40) != 0;
	st->addr = ((a[2] & 1) << 16) | (a[1] << 8) | a[0];

	return SR_OK;
}

/*
 * Compile the session trigger into the three trigger words.
 * Per channel the hardware has: a pattern bit with a don't-care bit, a
 * falling edge bit (reg 0x83) and a rising edge bit (reg 0x84); both edge
 * bits on one channel trigger on either edge.
 * No trigger means "pattern-only, every channel don't-care", which fires
 * immediately.
 *
 * Reg 0x85 selects the recorded channels: masked channels read 0 and never
 * cause a record (verified on hardware), so disabled (e.g. floating) inputs
 * do not use up the memory. The vendor software also writes its enabled
 * channels there.
 */
SR_PRIV int dv1_convert_trigger(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	struct sr_trigger *trigger;
	struct sr_trigger_stage *stage;
	struct sr_trigger_match *match;
	const GSList *l;
	struct sr_channel *ch;
	uint32_t ones, zeros, rise, fall, bit, dontcare, chmask;

	devc = sdi->priv;
	ones = zeros = rise = fall = 0;

	chmask = 0;
	for (l = sdi->channels; l; l = l->next) {
		ch = l->data;
		if (ch->enabled)
			chmask |= 1UL << ch->index;
	}
	chmask &= DV1_CHANNEL_MASK;
	if (!chmask) {
		sr_err("No channels enabled.");
		return SR_ERR_ARG;
	}

	if ((trigger = sr_session_trigger_get(sdi->session))) {
		if (g_slist_length(trigger->stages) > 1) {
			sr_err("This device only supports 1 trigger stage.");
			return SR_ERR;
		}
		stage = trigger->stages ? trigger->stages->data : NULL;
		for (l = stage ? stage->matches : NULL; l; l = l->next) {
			match = l->data;
			if (!match->channel->enabled)
				continue;
			bit = 1UL << match->channel->index;
			switch (match->match) {
			case SR_TRIGGER_ONE:
				ones |= bit;
				break;
			case SR_TRIGGER_ZERO:
				zeros |= bit;
				break;
			case SR_TRIGGER_RISING:
				rise |= bit;
				break;
			case SR_TRIGGER_FALLING:
				fall |= bit;
				break;
			case SR_TRIGGER_EDGE:
				rise |= bit;
				fall |= bit;
				break;
			default:
				sr_err("Unsupported trigger type %d.", match->match);
				return SR_ERR_ARG;
			}
		}
	}

	dontcare = ~(ones | zeros) & DV1_CHANNEL_MASK;
	devc->chmask = chmask;
	devc->trig_a = ones | (dontcare & 0x3f) << 18;
	devc->trig_b = fall | (dontcare & 0xfc0) << 12;
	devc->trig_c = rise | (dontcare & 0x3f000) << 6;
	devc->pattern_only = !(rise | fall);

	sr_dbg("Channels %05x, trigger: ones %05x zeros %05x rise %05x "
		"fall %05x -> %06x %06x %06x%s.", chmask, ones, zeros, rise,
		fall, devc->trig_a, devc->trig_b, devc->trig_c,
		devc->pattern_only ? " pattern-only" : "");

	return SR_OK;
}

/* Download the trigger and arm. */
SR_PRIV int dv1_start(struct dev_context *devc)
{
	int ret;

	if ((ret = dv1_ctrl(devc, DV1_CTRL_RESET)) != SR_OK)
		return ret;
	if ((ret = dv1_cmd(devc, DV1_CMD_CHMASK, devc->chmask, 3, NULL, 0)) != SR_OK)
		return ret;
	if ((ret = dv1_cmd(devc, DV1_CMD_TRIG_A, devc->trig_a, 3, NULL, 0)) != SR_OK)
		return ret;
	if ((ret = dv1_cmd(devc, DV1_CMD_TRIG_B, devc->trig_b, 3, NULL, 0)) != SR_OK)
		return ret;
	if ((ret = dv1_cmd(devc, DV1_CMD_TRIG_C, devc->trig_c, 3, NULL, 0)) != SR_OK)
		return ret;
	if ((ret = dv1_ctrl(devc, DV1_CTRL_RUN)) != SR_OK)
		return ret;

	return dv1_ctrl(devc, DV1_CTRL_RUN | DV1_CTRL_ARM |
		(devc->pattern_only ? DV1_CTRL_PATTERN_ONLY : 0));
}

/* Download the trigger, arm and start waiting (one frame). */
SR_PRIV int dv1_arm(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	int ret;

	devc = sdi->priv;
	PURGE_FTDI_BOTH(devc->ftdic);
	if ((ret = dv1_start(devc)) != SR_OK)
		return ret;
	devc->acq_start = g_get_monotonic_time();
	devc->state = DV1_ACQ_WAIT;

	return SR_OK;
}

static int dv1_upload_start(struct dev_context *devc)
{
	int ret;

	if ((ret = dv1_abort(devc)) != SR_OK)
		return ret;
	if ((ret = dv1_cmd(devc, DV1_CMD_UPLOAD, 0, 0, NULL, 0)) != SR_OK)
		return ret;

	if (!devc->raw)
		devc->raw = g_malloc(DV1_UPLOAD_SIZE);
	devc->raw_len = 0;
	devc->upload_deadline = g_get_monotonic_time() +
		DV1_UPLOAD_TIMEOUT_MS * (gint64)1000;
	devc->state = DV1_ACQ_UPLOAD;

	return SR_OK;
}

struct sample_writer {
	const struct sr_dev_inst *sdi;
	uint8_t *buf;
	size_t fill;		/* samples in buf */
};

static void writer_flush(struct sample_writer *w)
{
	struct sr_datafeed_packet packet;
	struct sr_datafeed_logic logic;

	if (!w->fill)
		return;
	logic.length = w->fill * DV1_UNITSIZE;
	logic.unitsize = DV1_UNITSIZE;
	logic.data = w->buf;
	packet.type = SR_DF_LOGIC;
	packet.payload = &logic;
	sr_session_send(w->sdi, &packet);
	w->fill = 0;
}

static void writer_put(struct sample_writer *w, uint32_t value, uint64_t n)
{
	uint8_t *p;

	while (n--) {
		p = w->buf + w->fill * DV1_UNITSIZE;
		write_u32le(p, value);
		if (++w->fill == DV1_SEND_CHUNK_SAMPLES)
			writer_flush(w);
	}
}

/* Index of the first sample at or after tick dt (ceil(dt * rate / tickrate)). */
static uint64_t tick_to_sample(uint64_t dt, uint64_t rate)
{
	return (dt * rate + DV1_TICK_RATE - 1) / DV1_TICK_RATE;
}

/*
 * Decode the uploaded memory and send it as samples.
 *
 * The valid data is the status.wr records that end just before the ring
 * write pointer (cmd 0x03). The record at the trigger address (+1 for edge
 * triggers) is the trigger record. Records are expanded into samples at the
 * configured samplerate; at 100 MHz this is lossless, below that, pulses
 * shorter than one sample period disappear.
 */
static void dv1_send_capture(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	struct dv1_status *st;
	struct sample_writer w;
	const uint8_t *r;
	uint32_t count, delta, i, k, trig_idx, t, data;
	uint64_t wraps, t0, rate, s, s_next, total, trig_s, start, end;
	uint64_t limit, pre, n, lo, hi, lost;
	uint64_t *ticks;
	uint32_t *values;
	gboolean have_trigger, trigger_sent;

	devc = sdi->priv;
	st = &devc->status;
	rate = devc->cur_samplerate;

	count = st->wr;
	if (count < 1 || count > DV1_NUM_RECORDS) {
		sr_warn("No data captured (status: %u records).", count);
		return;
	}
	delta = (st->addr - st->wr) & DV1_ADDR_MASK;

	/* Ring rotation and timestamp unwrap. */
	ticks = g_malloc(count * sizeof(uint64_t));
	values = g_malloc(count * sizeof(uint32_t));
	wraps = 0;
	for (i = 0; i < count; i++) {
		k = (i + delta) & DV1_ADDR_MASK;
		r = devc->raw + k * DV1_RECORD_SIZE;
		t = ((((r[2] & 3) << 16) | (r[1] << 8) | r[0]) - DV1_TIME_OFFSET)
			& DV1_CHANNEL_MASK;
		values[i] = (((r[5] & 3) << 16) | (r[4] << 8) | r[3]);
		if (t == 0)
			wraps++;
		ticks[i] = (wraps << DV1_ROLLOVER_BITS) | t;
	}
	t0 = ticks[0];

	have_trigger = st->triggered;
	trig_idx = 0;
	if (have_trigger) {
		trig_idx = (st->trig + (devc->pattern_only ? 0 : 1) - delta)
			& DV1_ADDR_MASK;
		if (trig_idx >= count)
			trig_idx = count - 1;
	}

	/* Sample window: limit_samples, placed around the trigger. */
	total = tick_to_sample(ticks[count - 1] - t0, rate) + 1;
	trig_s = have_trigger ? tick_to_sample(ticks[trig_idx] - t0, rate) : 0;
	limit = devc->limit_samples ? devc->limit_samples : DV1_DEFAULT_MAX_SAMPLES;
	start = 0;
	end = total;
	if (total > limit) {
		if (have_trigger) {
			pre = limit * devc->capture_ratio / 100;
			start = trig_s > pre ? trig_s - pre : 0;
			if (start + limit > total)
				start = total - limit;
		}
		end = start + limit;
		if (!devc->limit_samples)
			sr_warn("Capture spans %" PRIu64 " samples at this "
				"samplerate, sending %" PRIu64 " (set a sample "
				"limit or a lower samplerate).", total, limit);
	}
	sr_dbg("%u records, delta %u, trigger record %d, %" PRIu64
		" samples, window %" PRIu64 "..%" PRIu64 ".", count, delta,
		have_trigger ? (int)trig_idx : -1, total, start, end);

	w.sdi = sdi;
	w.buf = g_malloc(DV1_SEND_CHUNK_SAMPLES * DV1_UNITSIZE);
	w.fill = 0;
	trigger_sent = FALSE;
	lost = 0;
	for (i = 0; i < count; i++) {
		s = tick_to_sample(ticks[i] - t0, rate);
		s_next = (i + 1 < count) ?
			tick_to_sample(ticks[i + 1] - t0, rate) : total;
		if (s_next <= s) {
			lost++;
			continue;
		}
		lo = MAX(s, start);
		hi = MIN(s_next, end);
		if (lo >= hi)
			continue;
		data = values[i] & DV1_CHANNEL_MASK;
		if (have_trigger && !trigger_sent && trig_s >= lo && trig_s < hi) {
			writer_put(&w, data, trig_s - lo);
			writer_flush(&w);
			std_session_send_df_trigger(sdi);
			trigger_sent = TRUE;
			lo = trig_s;
		}
		n = hi - lo;
		writer_put(&w, data, n);
	}
	writer_flush(&w);
	if (lost)
		sr_info("%" PRIu64 " pulses shorter than one sample period were "
			"dropped (use a higher samplerate).", lost);

	g_free(w.buf);
	g_free(ticks);
	g_free(values);
}

static void dv1_finish(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;

	devc = sdi->priv;
	devc->state = DV1_ACQ_FINISHED;
	sr_dev_acquisition_stop((struct sr_dev_inst *)sdi);
}

SR_PRIV int dv1_receive_data(int fd, int revents, void *cb_data)
{
	const struct sr_dev_inst *sdi;
	struct dev_context *devc;
	gint64 slice_end;
	int ret, n;

	(void)fd;
	(void)revents;

	if (!(sdi = cb_data) || !(devc = sdi->priv))
		return TRUE;

	switch (devc->state) {
	case DV1_ACQ_WAIT:
		if (dv1_poll(devc, &devc->status) != SR_OK)
			goto fail;
		sr_spew("Status: wr %05x trig %05x addr %05x%s%s.",
			devc->status.wr, devc->status.trig, devc->status.addr,
			devc->status.triggered ? " triggered" : "",
			devc->status.done ? " done" : "");
		if (!devc->status.done) {
			if (devc->limit_msec && g_get_monotonic_time() -
					devc->acq_start > (gint64)devc->limit_msec * 1000)
				devc->stop_requested = TRUE;
			if (!devc->stop_requested)
				break;
			/* Halt and fetch what was recorded so far. */
			sr_dbg("Stopped before the capture completed, halting.");
			if (dv1_ctrl(devc, 0x00) != SR_OK ||
					dv1_poll(devc, &devc->status) != SR_OK)
				goto fail;
		}
		if (dv1_upload_start(devc) != SR_OK)
			goto fail;
		break;
	case DV1_ACQ_UPLOAD:
		/* Read for up to one poll interval, then return to the main loop. */
		slice_end = g_get_monotonic_time() + DV1_POLL_INTERVAL_MS * 1000;
		while (devc->raw_len < DV1_UPLOAD_SIZE &&
				g_get_monotonic_time() < slice_end) {
			n = MIN(DV1_UPLOAD_CHUNK, DV1_UPLOAD_SIZE - devc->raw_len);
			ret = ftdi_read_data(devc->ftdic, devc->raw + devc->raw_len, n);
			if (ret < 0) {
				sr_err("USB read failed during upload (%d): %s.",
					ret, ftdi_get_error_string(devc->ftdic));
				goto fail;
			}
			if (ret > 0) {
				devc->raw_len += ret;
				devc->upload_deadline = g_get_monotonic_time() +
					DV1_UPLOAD_TIMEOUT_MS * (gint64)1000;
			}
		}
		if (devc->raw_len < DV1_UPLOAD_SIZE) {
			if (g_get_monotonic_time() > devc->upload_deadline) {
				sr_err("Upload timeout (%zu of %d bytes).",
					devc->raw_len, DV1_UPLOAD_SIZE);
				goto fail;
			}
			break;
		}
		sr_dbg("Upload complete.");
		if (devc->limit_frames)
			std_session_send_df_frame_begin(sdi);
		dv1_send_capture(sdi);
		if (devc->limit_frames)
			std_session_send_df_frame_end(sdi);
		devc->num_frames++;
		/* Repeated captures: re-arm until limit_frames or a stop. */
		if (devc->num_frames < devc->limit_frames && !devc->stop_requested) {
			sr_dbg("Frame %" PRIu64 " of %" PRIu64 " done, re-arming.",
				devc->num_frames, devc->limit_frames);
			if (dv1_arm(sdi) != SR_OK)
				goto fail;
			break;
		}
		dv1_finish(sdi);
		break;
	default:
		break;
	}

	return TRUE;

fail:
	dv1_abort(devc);
	dv1_finish(sdi);
	return TRUE;
}
