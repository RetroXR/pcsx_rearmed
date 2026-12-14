/*
 * (C) 2026 PCSX-ReARMed contributors
 *
 * This work is licensed under the terms of the GNU GPL version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#include <stdlib.h>
#include <stddef.h>
#include <string.h>

#include "sio1_netlink.h"
#include "../libpcsxcore/psxcommon.h"
#include "../libpcsxcore/r3000a.h"
#include "../libpcsxcore/sio1.h"

/* Peers whose protocol id differs are never joined, which is what keeps this
 * cable out of a socket meant for something else. */
#define NETLINK_PROTOCOL RETRO_LINK_PROTOCOL_PSX_SIO

/* A link cable has two ends. */
#define NETLINK_MAX_PEERS 2

/* Bus message, packed by hand (RetroArch's libretro-common/link/PROTOCOLS.md,
 * psx-sio): 8 bytes, byte 0 the kind, byte 1 the sender's index on the bus,
 * byte 4 the value and byte 5 the "not heard you yet" flag of a NL_LINES. */
enum {
	NL_BYTE = 1,   /* one byte off the wire, stamped when it finishes arriving */
	NL_LINES       /* the sender's DTR and RTS */
};
#define NL_MSG_SIZE 8

/* Local line bits, as CTRL orders them. The cable crosses both pairs, so a
 * peer's DTR is read as DSR here and its RTS as CTS. */
#define NL_DTR 1
#define NL_RTS 2

/* Messages taken off the bus and not yet landed.
 *
 * The bus hands a message over once its landing tick is below this port's
 * grant, which may be some way ahead of where the CPU stands, so it is held
 * here and applied when the console's clock reaches the landing tick.
 *
 * A console runs a grain at a time, so everything the peer puts on the wire
 * inside one grain arrives here in one drain. WipEout runs the port at 176
 * cycles a byte and starts its first burst out of a lull, whose grain is
 * PSXCLK/2000: ninety-six bytes. A full queue stops taking messages off the
 * bus rather than dropping them -- see nl_drain. */
#define NL_PENDING_MAX 256

/* Every retro_run covers this many ticks of PSXCLK while the port is attached:
 * one frame of the region's round frame rate, PSXCLK/60 or PSXCLK/50, both
 * whole numbers. It is the length of a video frame unless fractional frame
 * rates are on, and the run ends by emulated time, not at a VBlank. */
#define NL_SPAN_NTSC (PSXCLK / 60)
#define NL_SPAN_PAL  (PSXCLK / 50)

struct nl_event {
	uint64_t tick;
	/* Arrival order, which settles a tie between two messages of one tick. */
	uint64_t seq;
	u8 type;
	u8 value;
	/* Set on a line announcement by a console that has not heard the other
	 * one's lines yet. An announcement is answered with one back, so without
	 * this a console that missed the answer has no way to ask again. */
	u8 want;
};

static const struct retro_link_interface *nl_link;
static retro_link_port_t *nl_handle;

static int nl_attached;

static int nl_self_id;
static unsigned nl_peers;

/* A monotonic 64-bit clock accumulated from psxRegs.cycle.
 *
 * psxRegs.cycle is 32 bits and wraps, restarts at a reset and moves
 * arbitrarily at a state load. Only forward steps are accumulated, so the
 * clock never goes back however the counter behind it moves. */
static u32 nl_last_raw;
static int nl_have_raw;
static uint64_t nl_now;

/* The promise published: nothing is stamped before it. */
static uint64_t nl_safe;

/* The last tick a BYTE was stamped for, and how long that byte occupied the
 * wire. A stamp never goes backwards, and the next byte is never closer to
 * the last than a byte's time: a wire carries one byte at a time. */
static uint64_t nl_last_stamp;
static u32 nl_last_span;

static u8 nl_lines;
static int nl_lines_published;
static u8 nl_peer_lines;
static int nl_peer_lines_seen;

/* The frame being run, in link ticks.
 *
 * nl_edge is the tick the port stood at at the last frame edge: the frame-end
 * tick of the last retro_run. A run covers [nl_edge, nl_frame_end). The CPU
 * finishes the block it is in when it reaches the end, so nl_now can be a
 * little past it; that overshoot carries into the next run, which still ends
 * at nl_edge + span. */
static uint64_t nl_edge;
static uint64_t nl_frame_end;
static int nl_in_frame;

/* The local tick last published. It is where the CPU is, except that a block
 * finished past a grant counts as stopped at the grant. */
static uint64_t nl_pos;

/* The latest grant, or ~0 when nothing bounds this console. */
static uint64_t nl_granted = ~(uint64_t)0;

static struct nl_event nl_pending[NL_PENDING_MAX];
static unsigned nl_pending_count;
static uint64_t nl_next_seq;

static const struct retro_link_port_info nl_port_info = {
	0, NETLINK_PROTOCOL, "Serial port", PSXCLK, NETLINK_MAX_PEERS, 0, 0
};
static const struct retro_link_port_info *const nl_port_list[] = {
	&nl_port_info, NULL
};

const struct retro_link_port_info *const *sio1NetlinkPorts(void)
{
	return nl_port_list;
}

static uint64_t nl_span(void)
{
	return Config.PsxType ? NL_SPAN_PAL : NL_SPAN_NTSC;
}

static uint64_t nl_clock(void)
{
	u32 raw = psxRegs.cycle;
	s32 delta;

	if (!nl_have_raw) {
		nl_have_raw = 1;
		nl_last_raw = raw;
		return nl_now;
	}

	delta = (s32)(raw - nl_last_raw);
	nl_last_raw = raw;
	if (delta > 0)
		nl_now += (u32)delta;
	return nl_now;
}

static void nl_send(uint64_t tick, u8 type, u8 value, u8 want)
{
	u8 msg[NL_MSG_SIZE];

	/* Only inside a frame, after its frame-start advance. */
	if (!nl_attached || !nl_in_frame)
		return;
	if (tick < nl_safe)
		tick = nl_safe;
	if (tick < nl_last_stamp)
		tick = nl_last_stamp;
	nl_last_stamp = tick;

	memset(msg, 0, sizeof(msg));
	msg[0] = type;
	msg[1] = (u8)nl_self_id;
	msg[4] = value;
	msg[5] = want;
	nl_link->send_msg(nl_handle, tick, RETRO_LINK_BROADCAST, msg, sizeof(msg));
}

static void nl_publish_lines(void)
{
	if (!nl_in_frame) {
		/* Said at the next rendezvous inside a frame instead. */
		nl_lines_published = 0;
		return;
	}
	nl_lines_published = 1;
	nl_send(nl_clock(), NL_LINES, nl_lines, (u8)!nl_peer_lines_seen);
}

static void nl_forget_peer(void)
{
	nl_pending_count = 0;
	nl_peer_lines = 0;
	nl_peer_lines_seen = 0;
	nl_lines_published = 0;
	sio1SetPeerLines(0, 0);
}

static void nl_refresh_peers(void)
{
	unsigned was = nl_peers;
	unsigned count = 0;
	int id;

	if (!nl_attached) {
		nl_peers = 0;
		nl_self_id = 0;
		if (was >= 2)
			nl_forget_peer();
		return;
	}

	id = nl_link->peers(nl_handle, &count);
	if (id < 0 || count > NETLINK_MAX_PEERS) {
		nl_self_id = 0;
		nl_peers = 0;
	}
	else {
		nl_self_id = id;
		nl_peers = count;
	}

	if (nl_peers == was)
		return;

	if (nl_peers < 2) {
		nl_forget_peer();
		return;
	}

	/* A cable has just been seated. Whatever either console heard before is
	 * from a bus that no longer exists, so both ends start listening again. */
	nl_peer_lines_seen = 0;
	nl_peer_lines = 0;
	sio1SetPeerLines(0, 0);
}

static void nl_queue(uint64_t tick, u8 type, u8 value, u8 want)
{
	nl_pending[nl_pending_count].tick = tick;
	nl_pending[nl_pending_count].seq = nl_next_seq++;
	nl_pending[nl_pending_count].type = type;
	nl_pending[nl_pending_count].value = value;
	nl_pending[nl_pending_count].want = want;
	nl_pending_count++;
}

static void nl_apply(const struct nl_event *ev)
{
	switch (ev->type) {
	case NL_BYTE:
		sio1Receive(ev->value);
		break;
	case NL_LINES: {
		/* Answer if this console has not heard the peer before, or if the peer
		 * says it has not heard this one. Each console asks only while it is
		 * deaf, and an answer carries the flag clear, so a pair settles after
		 * one exchange. */
		int answer = !nl_peer_lines_seen || ev->want;

		nl_peer_lines = ev->value;
		nl_peer_lines_seen = 1;
		/* Crossed: the peer's DTR arrives here as DSR, its RTS as CTS. */
		sio1SetPeerLines(!!(nl_peer_lines & NL_DTR), !!(nl_peer_lines & NL_RTS));

		if (answer)
			nl_publish_lines();
		break;
	}
	}
}

/* Apply everything that has landed, oldest first: every message whose landing
 * tick the CPU has reached. The bus handed each over only once its landing
 * tick was below the grant. */
static void nl_release(void)
{
	uint64_t now = nl_clock();

	for (;;) {
		unsigned i, best = NL_PENDING_MAX;

		for (i = 0; i < nl_pending_count; i++) {
			if (nl_pending[i].tick > now)
				continue;
			if (best == NL_PENDING_MAX ||
			    nl_pending[i].tick < nl_pending[best].tick ||
			    (nl_pending[i].tick == nl_pending[best].tick &&
			     nl_pending[i].seq < nl_pending[best].seq))
				best = i;
		}
		if (best == NL_PENDING_MAX)
			return;

		{
			struct nl_event ev = nl_pending[best];
			nl_pending[best] = nl_pending[--nl_pending_count];
			nl_apply(&ev);
		}
	}
}

/* The earliest landing tick still pending, or ~0. */
static uint64_t nl_next_landing(void)
{
	uint64_t t = ~(uint64_t)0;
	unsigned i;

	for (i = 0; i < nl_pending_count; i++)
		if (nl_pending[i].tick < t)
			t = nl_pending[i].tick;
	return t;
}

static void nl_drain(void)
{
	u8 msg[NL_MSG_SIZE];
	uint64_t tick;
	unsigned from;
	size_t len;

	/* Only while there is somewhere to put it. A message left on the bus is
	 * still there at the next drain, so a full queue is back-pressure, not
	 * loss. */
	while (nl_pending_count < NL_PENDING_MAX) {
		len = sizeof(msg);
		if (!nl_link->recv_msg(nl_handle, &tick, &from, msg, &len)) {
			if (len == 0)
				break;
			/* Too long for any message of ours: take it off and drop it. */
			nl_link->recv_msg(nl_handle, NULL, NULL, NULL, NULL);
			continue;
		}
		if (len == NL_MSG_SIZE && (msg[0] == NL_BYTE || msg[0] == NL_LINES))
			nl_queue(tick, msg[0], msg[4], msg[5]);
	}
}

/* Publish local, safe and request, take the grant, and drain the queue. */
static void nl_advance(uint64_t local, uint64_t request)
{
	uint32_t wake = RETRO_LINK_WAKE_NONE;
	uint64_t grant;

	if (nl_safe < local)
		nl_safe = local;
	if (request > nl_safe)
		request = nl_safe;
	if (request < local)
		request = local;
	nl_pos = local;

	grant = nl_link->advance(nl_handle, local, nl_safe, request, &wake);
	nl_granted = (grant == RETRO_LINK_UNBOUNDED || (wake & RETRO_LINK_WAKE_DETACHED))
		? ~(uint64_t)0 : grant;

	nl_drain();
	if (wake & (RETRO_LINK_WAKE_TOPOLOGY | RETRO_LINK_WAKE_DETACHED))
		nl_refresh_peers();
}

/* The local tick to publish now: where the CPU is, or the grant or frame end
 * if it finished a block past them. Never back. */
static uint64_t nl_local(uint64_t now)
{
	uint64_t local = now;

	if (local > nl_granted)
		local = nl_granted;
	if (local > nl_frame_end)
		local = nl_frame_end;
	if (local < nl_pos)
		local = nl_pos;
	return local;
}

/* ── the driver libpcsxcore sees ──────────────────────────────────────────── */

static void nl_drv_lines(int dtr, int rts)
{
	u8 was = nl_lines;

	nl_lines = (dtr ? NL_DTR : 0) | (rts ? NL_RTS : 0);
	if (nl_lines != was || !nl_lines_published)
		nl_publish_lines();
}

static void nl_drv_tx(unsigned char data, u32 cycles)
{
	/* Stamped when the byte finishes arriving, not when it left. The receiving
	 * console clocks it in over the same number of bit-times the sender clocks
	 * it out, so that is the moment its own RX FIFO fills. */
	uint64_t land = nl_clock() + cycles;

	if (nl_last_span && land < nl_last_stamp + nl_last_span)
		land = nl_last_stamp + nl_last_span;
	nl_last_span = cycles;

	nl_send(land, NL_BYTE, data, 0);
}

static u32 nl_drv_poll(u32 grain, u32 horizon)
{
	uint64_t now, next;

	if (!nl_attached || !nl_in_frame)
		return grain;

	now = nl_clock();

	/* Advance until the grant is ahead of the CPU or the frame is done. A
	 * request is never past the promise or the frame end, and the promise is
	 * a horizon ahead of the local tick, so each advance grants ground unless
	 * the CPU overshot the last grant by more than a grain. */
	while (now < nl_frame_end && (nl_granted == ~(uint64_t)0 || now >= nl_granted ||
	       nl_granted - now < (uint64_t)grain)) {
		uint64_t local = nl_local(now);
		uint64_t request = local + grain;

		if (nl_safe < local + horizon)
			nl_safe = local + horizon;
		if (request > nl_frame_end)
			request = nl_frame_end;
		nl_advance(local, request);
		if (nl_granted == ~(uint64_t)0 || nl_granted > now || nl_granted >= nl_frame_end)
			break;
	}

	/* Keep saying where the lines are until the other console answers: an
	 * announcement made before the peer was on the bus is heard by nobody. */
	if (nl_peers >= 2 && !nl_peer_lines_seen)
		nl_publish_lines();

	nl_release();

	if (now >= nl_frame_end) {
		/* The span is done: make psxCpu->Execute return. */
		psxRegs.stop++;
		return grain;
	}

	/* Next at the grant, the frame end or the next landing, whichever comes
	 * first, and never more than a grain on. */
	next = nl_frame_end;
	if (nl_granted < next)
		next = nl_granted;
	{
		uint64_t land = nl_next_landing();
		if (land > now && land < next)
			next = land;
	}
	if (next <= now)
		return 1;
	if (next - now < (uint64_t)grain)
		return (u32)(next - now);
	return grain;
}

static void nl_drv_sync(void)
{
	/* No bus call: a register read must not become a rendezvous. This lets a
	 * byte already taken off the wire land at the cycle it was due. */
	nl_release();
}

static void nl_drv_forget_peer(void)
{
	nl_peer_lines = 0;
	nl_peer_lines_seen = 0;
	nl_lines_published = 0;
}

static void nl_drv_reanchor(void)
{
	nl_have_raw = 0;
	nl_pending_count = 0;
	nl_lines_published = 0;
	nl_peer_lines = 0;
	/* And deaf again: the port reset that follows wipes the peer's DSR and CTS,
	 * so this console has to ask for them once more. */
	nl_peer_lines_seen = 0;
}

static int nl_drv_connected(void)
{
	return nl_peers >= 2;
}

/* This end of the cable, in a savestate: the clock the stamps are measured
 * on, the promise, the frame edge, the latest grant, and what this console has
 * taken off the wire but not yet let land.
 *
 * Fixed-width fields in a zeroed struct, so that two saves of the same moment
 * are the same bytes. The handle and the attachment are the frontend's live
 * objects, not state. */
#define NL_STATE_MAGIC   0x4b4e4c4e /* "NLNK" */
#define NL_STATE_VERSION 4

struct nl_saved_event {
	uint64_t tick;
	uint64_t seq;
	u8 type, value, want, pad[5];
};

struct nl_state {
	u32 magic;
	u32 version;
	uint64_t now;
	uint64_t safe;
	uint64_t last_stamp;
	uint64_t next_seq;
	u32 last_raw;
	u32 last_span;
	u32 peers;
	s32 self_id;
	u32 pending_count;
	u8 have_raw;
	u8 lines;
	u8 lines_published;
	u8 peer_lines;
	u8 peer_lines_seen;
	u8 in_frame;
	u8 pad[6];
	struct nl_saved_event pending[NL_PENDING_MAX];
	uint64_t frame_end;
	uint64_t granted;
	uint64_t edge;
	uint64_t pos;
};

static u32 nl_drv_state_size(void)
{
	return sizeof(struct nl_state);
}

static void nl_drv_save(void *buf)
{
	struct nl_state *st = buf;
	unsigned i;

	memset(st, 0, sizeof(*st));
	st->magic = NL_STATE_MAGIC;
	st->version = NL_STATE_VERSION;
	st->now = nl_now;
	st->safe = nl_safe;
	st->last_stamp = nl_last_stamp;
	st->next_seq = nl_next_seq;
	st->last_raw = nl_last_raw;
	st->last_span = nl_last_span;
	st->peers = nl_peers;
	st->self_id = nl_self_id;
	st->pending_count = nl_pending_count;
	st->have_raw = (u8)nl_have_raw;
	st->lines = nl_lines;
	st->lines_published = (u8)nl_lines_published;
	st->peer_lines = nl_peer_lines;
	st->peer_lines_seen = (u8)nl_peer_lines_seen;
	st->in_frame = (u8)nl_in_frame;
	st->frame_end = nl_frame_end;
	st->granted = nl_granted;
	st->edge = nl_edge;
	st->pos = nl_pos;
	for (i = 0; i < nl_pending_count; i++) {
		st->pending[i].tick = nl_pending[i].tick;
		st->pending[i].seq = nl_pending[i].seq;
		st->pending[i].type = nl_pending[i].type;
		st->pending[i].value = nl_pending[i].value;
		st->pending[i].want = nl_pending[i].want;
	}
}

static int nl_drv_load(const void *buf, u32 size)
{
	const struct nl_state *st = buf;
	unsigned i;

	/* States of earlier versions were made on the earlier link interface and
	 * are not taken: the caller reanchors instead. */
	if (size != sizeof(*st) || st->magic != NL_STATE_MAGIC ||
	    st->version != NL_STATE_VERSION || st->pending_count > NL_PENDING_MAX)
		return 0;

	nl_now = st->now;
	nl_safe = st->safe;
	nl_last_stamp = st->last_stamp;
	nl_next_seq = st->next_seq;
	nl_last_raw = st->last_raw;
	nl_last_span = st->last_span;
	nl_peers = st->peers;
	nl_self_id = st->self_id;
	nl_have_raw = st->have_raw;
	nl_lines = st->lines;
	nl_lines_published = st->lines_published;
	nl_peer_lines = st->peer_lines;
	nl_peer_lines_seen = st->peer_lines_seen;
	nl_in_frame = st->in_frame;
	nl_frame_end = st->frame_end;
	nl_granted = st->granted;
	nl_edge = st->edge;
	nl_pos = st->pos;
	nl_pending_count = st->pending_count;
	for (i = 0; i < nl_pending_count; i++) {
		nl_pending[i].tick = st->pending[i].tick;
		nl_pending[i].seq = st->pending[i].seq;
		nl_pending[i].type = st->pending[i].type;
		nl_pending[i].value = st->pending[i].value;
		nl_pending[i].want = st->pending[i].want;
	}
	return 1;
}

static const struct sio1_driver nl_driver = {
	nl_drv_lines,
	nl_drv_tx,
	nl_drv_poll,
	nl_drv_sync,
	nl_drv_reanchor,
	nl_drv_forget_peer,
	nl_drv_connected,
	nl_drv_state_size,
	nl_drv_save,
	nl_drv_load,
};

/* ── frame edges ──────────────────────────────────────────────────────────── */

int sio1NetlinkFrameBegin(void)
{
	if (!nl_attached)
		return 0;

	nl_clock();
	nl_frame_end = nl_edge + nl_span();
	nl_granted = ~(uint64_t)0;

	/* The frame-start advance: the tick the port stands at, asking for
	 * nothing. */
	nl_advance(nl_edge, nl_edge);
	nl_refresh_peers();
	nl_in_frame = 1;

	if (nl_peers >= 2 && !nl_peer_lines_seen)
		nl_publish_lines();
	else if (!nl_lines_published)
		nl_publish_lines();
	nl_release();

	/* The first rendezvous of the frame, before the CPU runs: the frame-start
	 * advance granted nothing past the edge. */
	sio1Update();
	return 1;
}

int sio1NetlinkFrameDone(void)
{
	return !nl_attached || !nl_in_frame || nl_clock() >= nl_frame_end;
}

void sio1NetlinkFrameEnd(void)
{
	if (!nl_attached || !nl_in_frame)
		return;

	/* The frame-end publish: local and request both the frame-end tick, even
	 * when the CPU finished a block past it. */
	nl_advance(nl_frame_end, nl_frame_end);
	nl_in_frame = 0;
	nl_edge = nl_frame_end;
}

/* ── attach and detach ────────────────────────────────────────────────────── */

void sio1NetlinkAttach(const struct retro_link_interface *link, unsigned port)
{
	if (nl_attached || !link)
		return;

	nl_link = link;

	nl_handle = link->attach(port, NETLINK_PROTOCOL, PSXCLK);
	if (!nl_handle) {
		SysPrintf("sio1: the frontend refused a link on port %u\n", port);
		nl_link = NULL;
		return;
	}

	nl_attached = 1;
	nl_have_raw = 0;
	nl_clock();
	/* The clock carries on from wherever it was, so ticks never go back over
	 * a detach and a re-attach. */
	nl_edge = nl_now;
	nl_pos = nl_now;
	nl_frame_end = nl_now;
	if (nl_safe < nl_now)
		nl_safe = nl_now;
	nl_in_frame = 0;
	nl_pending_count = 0;
	nl_last_span = 0;
	nl_granted = ~(uint64_t)0;
	nl_lines = 0;
	nl_lines_published = 0;
	nl_peer_lines = 0;
	nl_peer_lines_seen = 0;
	nl_peers = 0;
	nl_self_id = 0;

	sio1SetDriver(&nl_driver);
	SysPrintf("sio1: link cable attached to port %u\n", port);
}

void sio1NetlinkDetach(void)
{
	sio1SetDriver(NULL);

	if (nl_attached) {
		nl_link->detach(nl_handle);
		nl_attached = 0;
		nl_handle = NULL;
	}
	nl_link = NULL;
	nl_in_frame = 0;
	nl_pending_count = 0;
	nl_peers = 0;
}
