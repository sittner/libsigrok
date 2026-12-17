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

#ifndef LIBSIGROK_HARDWARE_TECHTOOLS_DIGIVIEW_PROTOCOL_H
#define LIBSIGROK_HARDWARE_TECHTOOLS_DIGIVIEW_PROTOCOL_H

#include <stdint.h>
#include <glib.h>
#include <ftdi.h>
#include <libsigrok/libsigrok.h>
#include "libsigrok-internal.h"

#define LOG_PREFIX "techtools-digiview"

/*
 * TechTools DigiView DV1-100: 18 channels, 100 MHz, transitional storage.
 *
 * USB: FT245BM FIFO with custom IDs 088a:1000. Every command is framed as
 * 00 <cmd> <value, little endian>, and every 0x00 byte inside the value is
 * doubled. The memory holds 128K records of 6 bytes:
 *   bytes 0..2: 18-bit free-running timestamp (raw - 7), 10 ns per tick
 *   bytes 3..5: 18 channel levels
 * The hardware writes a record on every input change and on every 2^18 tick
 * counter rollover (timestamp 0), so the host can unwrap the timestamps.
 */

#define DV1_USB_VID		0x088a
#define DV1_USB_PID		0x1000

#define DV1_NUM_CHANNELS	18
#define DV1_CHANNEL_MASK	0x3ffff
#define DV1_NUM_RECORDS		0x20000
#define DV1_ADDR_MASK		(DV1_NUM_RECORDS - 1)
#define DV1_RECORD_SIZE		6
#define DV1_UPLOAD_SIZE		(DV1_NUM_RECORDS * DV1_RECORD_SIZE)
#define DV1_UPLOAD_CHUNK	0x6000
#define DV1_TICK_RATE		SR_MHZ(100)
#define DV1_TIME_OFFSET		7
#define DV1_ROLLOVER_BITS	18
#define DV1_UNITSIZE		3

#define DV1_IO_TIMEOUT_MS	500
#define DV1_LATENCY_MS		5
/* The session callback runs every DV1_TICK_MS and works for up to DV1_SLICE_MS. */
#define DV1_TICK_MS		10
#define DV1_SLICE_MS		40
#define DV1_POLL_INTERVAL_MS	50
#define DV1_UPLOAD_TIMEOUT_MS	3000
/* Default cap on the expansion into samples when no sample limit is set. */
#define DV1_DEFAULT_MAX_SAMPLES	(100 * 1000 * 1000ULL)
#define DV1_SEND_CHUNK_SAMPLES	(64 * 1024)

/* Commands. */
#define DV1_CMD_UPLOAD		0x01
#define DV1_CMD_STATUS		0x02
#define DV1_CMD_ADDR		0x03
#define DV1_CMD_CTRL		0x81
#define DV1_CMD_TRIG_A		0x82	/* pattern | dontcare[5:0] << 18 */
#define DV1_CMD_TRIG_B		0x83	/* falling | dontcare[11:6] << 18 */
#define DV1_CMD_TRIG_C		0x84	/* rising | dontcare[17:12] << 18 */
#define DV1_CMD_CHMASK		0x85	/* recorded channels (others read 0) */

/* Bits of the control register (cmd 0x81). */
#define DV1_CTRL_RUN		0x01
#define DV1_CTRL_PATTERN_ONLY	0x02
#define DV1_CTRL_ARM		0x04
#define DV1_CTRL_LATCH		0x08
#define DV1_CTRL_RESET		0x80

enum dv1_acq_state {
	DV1_ACQ_IDLE,
	DV1_ACQ_WAIT,		/* armed, polling the status */
	DV1_ACQ_UPLOAD,		/* reading the sample memory */
	DV1_ACQ_SEND,		/* expanding the records into samples */
	DV1_ACQ_FINISHED,	/* data sent (or error), waiting for cleanup */
};

struct dv1_status {
	uint32_t wr;		/* number of valid records */
	uint32_t trig;		/* trigger record address */
	uint32_t addr;		/* ring write pointer (cmd 0x03) */
	gboolean triggered;
	gboolean done;
};

/* State of the expansion of one capture into samples (DV1_ACQ_SEND). */
struct dv1_send {
	uint64_t *ticks;	/* unwrapped timestamp of each record */
	uint32_t *values;
	uint32_t count;		/* number of records */
	uint32_t idx;		/* current record */
	uint64_t pos;		/* next sample to send */
	uint64_t start, end;	/* sample window to send */
	uint64_t total;
	uint64_t trig_s;	/* trigger sample */
	uint64_t merged;
	gboolean have_trigger;
	gboolean trigger_sent;
	gboolean abort;		/* stop requested while sending */
	uint8_t *buf;
	size_t fill;		/* samples in buf */
};

struct dev_context {
	struct ftdi_context *ftdic;

	uint64_t cur_samplerate;
	uint64_t limit_samples;
	uint64_t limit_msec;
	uint64_t limit_frames;
	uint64_t num_frames;
	uint64_t capture_ratio;

	uint8_t ctrl;		/* cached value of the control register */

	/* Compiled trigger. */
	uint32_t trig_a, trig_b, trig_c, chmask;
	gboolean pattern_only;
	gboolean trigger_set;	/* the session has trigger terms */

	enum dv1_acq_state state;
	gboolean stop_requested;
	struct dv1_status status;
	uint8_t *raw;
	size_t raw_len;
	gint64 upload_deadline;
	gint64 acq_start;
	gint64 next_poll;
	struct dv1_send send;
	gboolean in_frame;
};

SR_PRIV int dv1_cmd(struct dev_context *devc, uint8_t cmd, uint32_t value,
	int nbytes, uint8_t *reply, int nreply);
SR_PRIV int dv1_init(struct dev_context *devc);
SR_PRIV int dv1_abort(struct dev_context *devc);
SR_PRIV int dv1_convert_trigger(const struct sr_dev_inst *sdi);
SR_PRIV int dv1_start(struct dev_context *devc);
SR_PRIV int dv1_arm(const struct sr_dev_inst *sdi);
SR_PRIV void dv1_send_free(struct dev_context *devc);
SR_PRIV int dv1_receive_data(int fd, int revents, void *cb_data);

#endif
