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

#ifndef LIBSIGROK_HARDWARE_KEYSIGHT_INFINIIVISION_PROTOCOL_H
#define LIBSIGROK_HARDWARE_KEYSIGHT_INFINIIVISION_PROTOCOL_H

#include <stdint.h>
#include <glib.h>
#include <libsigrok/libsigrok.h>
#include "libsigrok-internal.h"
#include "scpi.h"

#define LOG_PREFIX "keysight-infiniivision"

#define MAX_ANALOG_CHANNELS	4
#define NUM_PODS		2
#define CHANNELS_PER_POD	8
#define MAX_DIGITAL_CHANNELS	(NUM_PODS * CHANNELS_PER_POD)
#define NUM_HDIV		10
#define NUM_VDIV		8

/* :OPERegister:CONDition? bit 3: the scope is acquiring (not stopped). */
#define OPER_COND_RUN		(1 << 3)
/*
 * Bit 5: the trigger is armed (pre-trigger data complete). It is latched
 * by the Arm Event Register: :AER? or *CLS clear it.
 */
#define OPER_COND_WAIT_TRIG	(1 << 5)

/* Retries while :WAVeform:PREamble? is not ready yet. */
#define PREAMBLE_RETRIES	20
#define PREAMBLE_RETRY_US	(10 * 1000)

/* Frames that may fail to read in a row before the acquisition ends. */
#define MAX_BAD_FRAMES		3

#define SETTING_CHANGED		1
#define HORIZ_CHANGED		2

/* Poll interval of the receive callback, in ms. */
#define POLL_INTERVAL_MS	20

/*
 * In AUTO sweep a :SINGle acquisition still waits for a real trigger
 * (verified on an MSO-X 3014A). The driver forces a trigger when none
 * arrived this long after the scope armed, the way the scope's own auto
 * trigger does.
 */
#define AUTO_TRIGGER_TIMEOUT_US	(100 * 1000)

/* Averaging: time spent counting acquisitions per callback. */
#define AVG_COUNT_SLICE_US	(10 * 1000)

struct keysight_model {
	const char *name;
	unsigned int analog_channels;
	gboolean has_digital;
};

enum data_source {
	DATA_SOURCE_LIVE,	/* acquire a new frame, then read it */
	DATA_SOURCE_MEMORY,	/* read the acquisition the scope holds */
	DATA_SOURCE_SEGMENTED,	/* acquire limit_frames segments, then read them */
};

enum acq_state {
	ACQ_IDLE,
	ACQ_WAIT_STOP,	/* :SINGle or :STOP sent, waiting for the scope to stop */
	ACQ_AVERAGING,	/* :RUN sent, counting the averaged acquisitions */
	ACQ_READ,	/* reading one enabled channel per callback */
};

/* The ten fields of :WAVeform:PREamble?. */
struct wav_preamble {
	int format;
	int type;
	uint64_t points;
	int count;
	double xinc;
	double xorigin;
	double xref;
	double yinc;
	double yorigin;
	double yref;
};

/* One :WAVeform:SOURce read per frame: an analog channel or a pod. */
struct wav_source {
	gboolean is_pod;
	unsigned int index;		/* channel or pod, 0-based */
	struct sr_channel *ch;		/* analog channel, NULL for a pod */
};

struct dev_context {
	struct keysight_model model;
	/*
	 * The scope has one error queue for all traffic, and a source read
	 * (size, preamble, data block) must not be interleaved with other
	 * commands. Held by checked settings and queries (GUI thread) and by
	 * the acquisition's source reads and stop polls (session thread).
	 */
	GMutex err_mutex;
	struct sr_channel_group **analog_groups;
	struct sr_channel_group *digital_groups[NUM_PODS];

	/* Acquisition settings */
	uint64_t limit_frames;
	uint64_t limit_samples;	/* 0: all points of the record */
	enum data_source cfg_data_source;	/* SR_CONF_DATA_SOURCE */
	enum data_source data_source;	/* the running acquisition's */

	/* Acquisition state */
	enum acq_state state;
	struct wav_source sources[MAX_ANALOG_CHANNELS + NUM_PODS];
	unsigned int num_sources;
	unsigned int cur_source;
	/* Time base of the frame: the first source read (analog if any). */
	struct wav_preamble ref;
	uint64_t ref_points;
	/* Record sizes of this frame's acquisition, see frame_setup(). */
	uint64_t acq_points;	/* :ACQuire:POINts? (memory depth) */
	double range;		/* :TIMebase:RANGe? */
	double srate;		/* :ACQuire:SRATe? (analog) */
	uint64_t analog_points;	/* the analog record: min(depth, range * rate) */
	uint64_t pod_points[NUM_PODS];	/* pod record sizes, 0: not asked yet */
	/* Pod records, merged into one logic packet at the end of a frame. */
	GByteArray *pod_data[NUM_PODS];
	struct wav_preamble pod_pre[NUM_PODS];
	/* Analog records, kept too: the frame is sent once all are read. */
	GByteArray *analog_data[MAX_ANALOG_CHANNELS];
	struct wav_preamble analog_pre[MAX_ANALOG_CHANNELS];
	uint64_t num_frames;
	/* Segmented memory: each segment is sent as a frame. */
	gboolean segmented;
	uint64_t num_segments;	/* :WAVeform:SEGMented:COUNt? */
	uint64_t cur_segment;	/* 1-based :ACQuire:SEGMented:INDex */
	gboolean stop_requested;	/* stopped early: read what there is */
	/*
	 * Set (atomically) by the settings sent to the scope: SETTING_CHANGED
	 * restarts the scope's average, HORIZ_CHANGED also makes the scope
	 * re-window a stopped record, so its sources no longer fit together.
	 */
	gint settings_changed;
	unsigned int bad_frames;	/* consecutive frames that failed to read */
	uint64_t samplerate;	/* last one sent as SR_DF_META */
	gboolean auto_sweep;
	gboolean peak;		/* PEAK: two values (min, max) per point */
	gboolean word_format;	/* AVERage/HRESolution: 16-bit analog data */
	gboolean averaging;	/* AVERage: :RUN, count, :STOP, see protocol.c */
	uint64_t avg_count;	/* :ACQuire:COUNt */
	uint64_t avg_done;	/* acquisitions counted so far */
	const char *points_mode;	/* :WAVeform:POINts:MODE for this run */
	gboolean armed;		/* Wait Trig seen since :SINGle */
	gboolean triggered;	/* :TER? reported a trigger */
	gboolean forced;	/* no trigger marker: not (surely) a real trigger */
	/* Trigger marker at sample trigger_at (time 0 of the records). */
	gboolean trigger_pending;
	uint64_t trigger_at;
	int64_t wait_start;
	int64_t last_force;
};

SR_PRIV int keysight_infiniivision_config_set(const struct sr_dev_inst *sdi,
		const char *format, ...);
SR_PRIV int keysight_infiniivision_check_errors(const struct sr_dev_inst *sdi);
SR_PRIV int keysight_infiniivision_arm(const struct sr_dev_inst *sdi);
SR_PRIV void keysight_infiniivision_free_frame(struct dev_context *devc);
SR_PRIV int keysight_infiniivision_receive_data(int fd, int revents, void *cb_data);

#endif
