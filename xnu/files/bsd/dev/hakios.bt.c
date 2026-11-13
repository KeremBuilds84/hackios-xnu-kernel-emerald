/*
 * emerald's Bluetooth: the MT6631's controller in CONNSYS, given to iOS 16.5's own bluetoothd (boot-arg connsys_bt=1).
 *
 * Ported from the Infinix Hot 20's (MT6768, the same MT6631; oosexgang/hakios-mt6768 ad65e1f, 10 November 2026):
 * its skeleton for other MediaTek phones, kernel/bsd/dev/redwood_mtkbt_skel.c, with the operations it leaves to a
 * port filled in from this kernel's CONNSYS driver -- and docs/bluetooth-mtk-porting.md's order of work followed:
 *   1. the chip up: hakios.connsys.c's steps 1 to 7, WMT's power-on (Wi-Fi's too); done before this runs
 *   2. Bluetooth's function: WMT_FUNC_CTRL, 01 06 02 00 <0 = BT> <1 = on>, answered 02 06 01 00 00 (the firmware's own
 *      events, opcode 0x16 on the MT6631, may come first and are not the answer)
 *   3. a packet each way: an H4 packet (type byte first) is the payload of one STP frame on channel 0 (BT_TASK_INDX),
 *      on the same BTIF as WMT's; stp_send_task and stp_receive_task
 *   4. the six commands a host asks first, all answered with status 0, before iOS is shown anything
 *   5. then what bluetoothd looks for: the kernel control com.apple.uart.sk.bluetooth, the Skywalk kernel pipe behind
 *      it (hakios.btsk.c), /dev/btwake, /dev/btreset, /dev/btpoweroff, and the service "bluetooth" in the registry
 *      with its local-mac-address (iokit/Kernel/hakios.bluetooth.cpp): Wi-Fi's address, one up. Wi-Fi's address here
 *      is made at every boot (wf_make_address, locally administered): neither is the phone's own, and neither is said.
 * Then this thread is the bridge: what bluetoothd writes is cut into whole H4 packets and sent; what comes is
 * checked against its own header, passed through the answers Apple's stack needs changed (bt_quirks), and given to
 * bluetoothd. The user-space half (bluetoothd's and BlueTool's jobs, and BlueTool's boot script answered) is
 * userland's; without it this side waits for a connection that does not come, and costs a poll of BTIF every 2 ms.
 *
 * Built as part of hakios.connsys.c, which includes this file at its end (bsd/conf/files is hakios.patch's, and a
 * working tree made before does not take a new line of it): it uses that file's STP and say() directly.
 *
 * What is said: the six commands and their answers, the first packets each way -- not advertising reports or inquiry
 * results (other people's devices), and never a link key or a PIN (bt_secret).
 */
#include <miscfs/devfs/devfs.h>
#include <sys/conf.h>
#include <sys/ioctl.h>
#include <sys/kern_control.h>
#include <sys/kpi_mbuf.h>
#include <sys/proc.h>
#include <sys/sys_domain.h>
#include <sys/termios.h>
#include <sys/ttycom.h>
#include <sys/uio.h>
#include <uuid/uuid.h>

extern bool HakiosBluetoothNode(void);                         /* iokit/Kernel/hakios.bluetooth.cpp */
extern void HakiosBluetoothAddress(const uint8_t *wifi);
static void hakios_btsk_init(void);                            /* hakios.btsk.c */
static bool hakios_btsk_uuid(uuid_t out);
static void hakios_btsk_deliver(const uint8_t *bytes, unsigned length);
static void hakios_bt_queue(const uint8_t *bytes, unsigned length);

static int bt_say(const char *format, ...) __printflike(1, 2);

static int
bt_say(const char *format, ...)
{
	char line[400];
	va_list list;
	size_t used = strlcpy(line, "bt: ", sizeof(line));

	va_start(list, format);
	vsnprintf(line + used, sizeof(line) - used, format, list);
	va_end(list);
	return say("%s\n", line);
}

#define BT_TXQ                  8192u           /* what bluetoothd has written and the controller has not been given yet */
#define BT_FRAME                4096u           /* one packet from the controller (STP's length field holds 12 bits) */
#define BT_SAID_PACKETS         64u             /* of each direction; the loader's log is shared */
#define BT_ANSWER_MS            2000u           /* a command of the probe is given this long */

static uint32_t
bt_ms(void)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return (uint32_t)(ns / NSEC_PER_MSEC);
}

/* ---- the platform: this kernel's CONNSYS ---- */

/* Bluetooth's function on or off (WMT_FUNC_CTRL); the firmware's own events before the answer are skipped */
static bool
bt_function(bool on)
{
	const uint8_t command[] = { 0x01, 0x06, 0x02, 0x00, 0x00, on ? 0x01 : 0x00 };
	static const uint8_t done[] = { 0x02, 0x06, 0x01, 0x00, 0x00 };
	char heard[200] = "";
	uint8_t answer[64];
	int got = -1;

	stp_send_task(STP_TASK_WMT, command, sizeof(command));
	for (unsigned tries = 0; tries < 8; tries++) {
		if ((got = stp_receive_task(STP_TASK_WMT, answer, sizeof(answer), heard, sizeof(heard), 3000)) < 0) {
			break;
		}
		if (got >= 2 && answer[0] == 0x02 && answer[1] == 0x06) {
			break;
		}
		stp_heard(heard, sizeof(heard), " [WMT event %02x %02x, %d bytes: not the answer]", got > 0 ? answer[0] : 0,
		    got > 1 ? answer[1] : 0, got);
		got = -1;
	}
	if (got < 0) {
		bt_say("Bluetooth's function %s (WMT_FUNC_CTRL): no answer%s", on ? "on" : "off", heard);
		return false;
	}
	bt_say("Bluetooth's function %s (WMT_FUNC_CTRL): %02x %02x %02x %02x %02x%s (%s)", on ? "on" : "off", answer[0],
	    answer[1], got > 2 ? answer[2] : 0, got > 3 ? answer[3] : 0, got > 4 ? answer[4] : 0, heard,
	    (unsigned)got >= sizeof(done) && memcmp(answer, done, sizeof(done)) == 0 ? "as WMT expects" : "NOT as WMT expects");
	return (unsigned)got >= sizeof(done) && memcmp(answer, done, sizeof(done)) == 0;
}

static int
bt_send(const uint8_t *h4, unsigned length)
{
	if (length > STP_PAYLOAD_MAX) {
		return EMSGSIZE;
	}
	stp_send_task(STP_TASK_BT, h4, length);
	return 0;
}

/* one packet from the controller: its length, 0 if none began within wait_ms */
static int
bt_receive(uint8_t *h4, unsigned room, unsigned wait_ms)
{
	char heard[160] = "";
	int got = stp_receive_task(STP_TASK_BT, h4, room, heard, sizeof(heard), wait_ms);
	static unsigned said;

	if (heard[0] != 0 && said < 16) {
		said++;
		bt_say("STP while waiting for a packet:%s", heard);
	}
	return got < 0 ? 0 : got;
}

/* ---- H4 ---- */

/* the length of the H4 packet that begins the bytes; 0 while its header is not whole or the first byte is not a packet type */
static unsigned
bt_h4_length(const uint8_t *b, unsigned have)
{
	if (have < 1) {
		return 0;
	}
	switch (b[0]) {
	case 1:                                 /* command: opcode (2), length (1) */
		return have >= 4 ? 4u + b[3] : 0;
	case 2:                                 /* ACL: handle (2), length (2) */
		return have >= 5 ? 5u + (b[3] | ((unsigned)b[4] << 8)) : 0;
	case 3:                                 /* SCO: handle (2), length (1) */
		return have >= 4 ? 4u + b[3] : 0;
	case 4:                                 /* event: code (1), length (1) */
		return have >= 3 ? 3u + b[2] : 0;
	case 5:                                 /* ISO: handle (2), length (2, 14 bits) */
		return have >= 5 ? 5u + ((b[3] | ((unsigned)b[4] << 8)) & 0x3fff) : 0;
	default:
		return 0;
	}
}

/*
 * Not said: other people's devices (advertising reports, LE meta 0x3e; inquiry results 0x02, 0x22, 0x2f; remote names
 * 0x07), ACL data, and keys: Link_Key_Request_Reply (0x040b), PIN_Code_Request_Reply (0x040d), Link_Key_Notification
 * (event 0x18), LE_Long_Term_Key_Request_Reply (0x201a), LE_Enable_Encryption (0x2019)
 */
static bool
bt_secret(const uint8_t *b, unsigned length)
{
	if (length >= 3 && b[0] == 0x01) {
		uint16_t opcode = (uint16_t)(b[1] | b[2] << 8);

		return opcode == 0x040b || opcode == 0x040d || opcode == 0x201a || opcode == 0x2019;
	}
	if (length >= 2 && b[0] == 0x04) {
		return b[1] == 0x18 || b[1] == 0x3e || b[1] == 0x02 || b[1] == 0x22 || b[1] == 0x2f || b[1] == 0x07;
	}
	return length >= 1 && b[0] != 0x01 && b[0] != 0x04;
}

static void
bt_dump(const char *direction, const uint8_t *bytes, unsigned length, uint32_t *counter)
{
	char text[3 * 24 + 1];
	unsigned n = length < 24 ? length : 24;

	if (bt_secret(bytes, length) || (*counter)++ >= BT_SAID_PACKETS) {
		return;
	}
	for (unsigned i = 0; i < n; i++) {
		snprintf(text + 3 * i, 4, " %02x", bytes[i]);
	}
	text[3 * n] = 0;
	bt_say("%s %u bytes:%s%s", direction, length, text, length > n ? " ..." : "");
}

/* ---- what bluetoothd writes: one queue, drained a whole packet at a time by the bridge ---- */
static LCK_GRP_DECLARE(bt_lck_grp, "hakios-bt");
static LCK_MTX_DECLARE(bt_lock, &bt_lck_grp);
static uint8_t bt_txq[BT_TXQ];
static unsigned bt_txq_count;
static uint32_t bt_txq_dropped;                 /* bytes that found the queue full */

static bool
bt_queue_locked(const uint8_t *bytes, size_t length)
{
	if (length > BT_TXQ - bt_txq_count) {
		bt_txq_dropped += (uint32_t)length;
		return false;
	}
	memcpy(bt_txq + bt_txq_count, bytes, length);
	bt_txq_count += (unsigned)length;
	return true;
}

/* H4 bytes the Skywalk channel's user wrote (hakios.btsk.c's sync_tx) */
static void
hakios_bt_queue(const uint8_t *bytes, unsigned length)
{
	lck_mtx_lock(&bt_lock);
	(void)bt_queue_locked(bytes, length);
	lck_mtx_unlock(&bt_lock);
}

/*
 * ---- what this controller says of itself that Apple's stack will not take as it is ----
 * Found on the Infinix's MT6631 (docs/bluetooth-x6826b.md there); each rule rewrites only an answer of exactly the form
 * that controller gave, and anything else passes unchanged.
 *  - Apple's vendor commands (OGF 0x3f) are Broadcom's; the MediaTek controller says "Unknown HCI Command" (Command
 *    Status, status 1) to each and bluetoothd restarts ("VSC stall detected", reason 3602). Each is answered as done:
 *    Command Complete, status 0, and the data its parser reads after the status -- a byte for 0xfd48, 16 for 0xfce2
 *    with sub-command 0x15 or 0x36, 64 (the first 0x51) for 0xfd1b, none for the rest (data on 0xfce9 left the next
 *    command unsent).
 *  - Write_Default_Erroneous_Data_Reporting (0x0c5b), also "Unknown HCI Command", is answered as done.
 *  - Read_Local_Supported_Commands: the controller leaves the LE commands of octets 25-28 and LE Host Support of octet
 *    24 clear although it answers them; bluetoothd gives up ("HCI initialization failed"). The bits are OR-ed in.
 */
static uint8_t bt_vsc_sub;              /* the first parameter of the last 0xfce2 command sent: its kind */

static unsigned
bt_quirks(uint8_t *packet, unsigned length)
{
	static const uint8_t le_commands[4] = { 0xf7, 0xff, 0xff, 0x7f };

	if (length == 7 && packet[0] == 0x04 && packet[1] == 0x0f && packet[2] == 0x04 && packet[3] == 0x01 && packet[4] == 0x01 &&
	    (packet[6] >> 2) == 0x3f) {
		const bool antenna = packet[5] == 0xe2 && packet[6] == 0xfc && (bt_vsc_sub == 0x15 || bt_vsc_sub == 0x36);
		const bool cal = packet[5] == 0x1b && packet[6] == 0xfd;
		const bool data = antenna || cal || (packet[5] == 0x48 && packet[6] == 0xfd);
		const unsigned extra = cal ? 64 : (antenna ? 16 : (data ? 1 : 0));

		packet[1] = 0x0e;
		packet[2] = (uint8_t)(4 + extra);
		packet[4] = packet[5];
		packet[5] = packet[6];
		packet[6] = 0x00;
		for (unsigned i = 0; i < extra; i++) {
			packet[7 + i] = 0x00;
		}
		if (cal) {
			packet[7] = 0x51;               /* the table's number (what bluetoothd took on the Infinix) */
		}
		return 7 + extra;
	}
	if (length == 7 && memcmp(packet, "\x04\x0f\x04\x01\x01\x5b\x0c", 7) == 0) {
		packet[1] = 0x0e;
		packet[4] = 0x5b;
		packet[5] = 0x0c;
		packet[6] = 0x00;
		return 7;
	}
	if (length >= 7 + 64 && packet[0] == 0x04 && packet[1] == 0x0e && packet[2] == 0x44 && packet[4] == 0x02 && packet[5] == 0x10 &&
	    packet[6] == 0x00) {
		for (unsigned i = 0; i < 4; i++) {
			packet[7 + 25 + i] |= le_commands[i];
		}
		packet[7 + 24] |= 0x60;
	}
	return length;
}

/*
 * ---- the kernel control ----
 * bluetoothd's transport (H4BC, the only one of its table that matches) looks up com.apple.uart.sk.bluetooth on a
 * PF_SYSTEM socket, connects a SOCK_STREAM, and asks it (getsockopt 0x40105412, 16 bytes) for the UUID of the Skywalk
 * channel its packets go through.
 */
static kern_ctl_ref bt_ctl_ref;

static errno_t
bt_ctl_connect(__unused kern_ctl_ref ref, struct sockaddr_ctl *sac, __unused void **unitinfo)
{
	char name[32] = "";

	proc_selfname(name, sizeof(name));
	bt_say("control connected by %s (pid %d): unit %u", name, proc_selfpid(), sac->sc_unit);
	return 0;
}

static errno_t
bt_ctl_disconnect(__unused kern_ctl_ref ref, u_int32_t unit, __unused void *unitinfo)
{
	bt_say("control: unit %u disconnected", unit);
	return 0;
}

static errno_t
bt_ctl_send(__unused kern_ctl_ref ref, __unused u_int32_t unit, __unused void *unitinfo, mbuf_t m, __unused int flags)
{
	errno_t error = 0;

	lck_mtx_lock(&bt_lock);
	for (mbuf_t part = m; part != NULL; part = mbuf_next(part)) {
		if (!bt_queue_locked(mbuf_data(part), mbuf_len(part))) {
			error = ENOBUFS;
			break;
		}
	}
	lck_mtx_unlock(&bt_lock);
	mbuf_freem(m);
	return error;
}

static errno_t
bt_ctl_setopt(__unused kern_ctl_ref ref, __unused u_int32_t unit, __unused void *unitinfo, int opt, __unused void *data, size_t len)
{
	bt_say("control: setsockopt %#x, %zu bytes: taken, nothing done", (unsigned)opt, len);
	return 0;
}

static errno_t
bt_ctl_getopt(__unused kern_ctl_ref ref, __unused u_int32_t unit, __unused void *unitinfo, int opt, void *data, size_t *len)
{
	uuid_t uuid;
	bool have = (unsigned)opt == 0x40105412u && data != NULL && *len >= sizeof(uuid_t) && hakios_btsk_uuid(uuid);

	bt_say("control: getsockopt %#x, room for %zu bytes: %s", (unsigned)opt, *len, have ? "the channel's UUID" : "nothing");
	if (have) {
		memcpy(data, uuid, sizeof(uuid_t));
		*len = sizeof(uuid_t);
	} else {
		*len = 0;
	}
	return 0;
}

static bool
bt_ctl_register(void)
{
	struct kern_ctl_reg reg;
	errno_t error;

	bzero(&reg, sizeof(reg));
	strlcpy(reg.ctl_name, "com.apple.uart.sk.bluetooth", sizeof(reg.ctl_name));
	reg.ctl_flags = CTL_FLAG_REG_SOCK_STREAM;       /* (a datagram socket: "Protocol wrong type for socket") */
	reg.ctl_sendsize = 65536;
	reg.ctl_recvsize = 65536;
	reg.ctl_connect = bt_ctl_connect;
	reg.ctl_disconnect = bt_ctl_disconnect;
	reg.ctl_send = bt_ctl_send;
	reg.ctl_setopt = bt_ctl_setopt;
	reg.ctl_getopt = bt_ctl_getopt;
	error = ctl_register(&reg, &bt_ctl_ref);
	bt_say("kernel control com.apple.uart.sk.bluetooth %s (%d)", error == 0 ? "registered" : "NOT REGISTERED", error);
	return error == 0;
}

/*
 * ---- the nodes ----
 * /dev/btwake, /dev/btreset, /dev/btpoweroff: bluetoothd opens btwake again and again, BlueTool the others; on Apple's
 * hardware they are pins. Nothing is behind them here: opened, read as empty, written and forgotten, the terminal
 * ioctls taken.
 */
static int
bt_node_open(dev_t dev, int flags, __unused int type, __unused struct proc *p)
{
	static uint32_t said;
	char name[32] = "";

	if (said < 8) {
		said++;
		proc_selfname(name, sizeof(name));
		bt_say("node %u opened by %s (pid %d) with flags %#x", minor(dev), name, proc_selfpid(), flags);
	}
	return 0;
}

static int
bt_node_close(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	return 0;
}

static int
bt_node_read(__unused dev_t dev, __unused struct uio *uio, __unused int ioflag)
{
	return 0;
}

static int
bt_node_write(dev_t dev, struct uio *uio, __unused int ioflag)
{
	static uint32_t said;
	uint8_t first = 0;
	user_ssize_t n = uio_resid(uio);

	if (n > 0 && uiomove((caddr_t)&first, 1, uio) == 0 && said < 8) {
		said++;
		bt_say("node %u written %lld byte(s), the first %02x: nothing is behind it", minor(dev), (long long)n, first);
	}
	uio_setresid(uio, 0);
	return 0;
}

static int
bt_node_ioctl(dev_t dev, u_long cmd, caddr_t data, __unused int flag, __unused struct proc *p)
{
	static u_long said[16];
	static unsigned said_count;
	bool seen = false;
	int result = 0;

	switch (cmd) {
	case TIOCGETA: {
		struct termios *t = (struct termios *)(void *)data;

		bzero(t, sizeof(*t));
		t->c_cflag = CS8 | CREAD | CLOCAL | HUPCL;
		t->c_ispeed = t->c_ospeed = 3000000;
		break;
	}
	case TIOCSETA: case TIOCSETAW: case TIOCSETAF: case TIOCEXCL: case TIOCNXCL: case TIOCSDTR: case TIOCCDTR:
	case TIOCMBIS: case TIOCMBIC: case TIOCMSET: case TIOCFLUSH: case TIOCSBRK: case TIOCCBRK: case TIOCDRAIN:
	case FIONBIO: case FIOASYNC:
		break;
	case TIOCMGET:
		*(int *)(void *)data = TIOCM_CTS | TIOCM_DSR | TIOCM_CAR | TIOCM_RTS | TIOCM_DTR;
		break;
	case FIONREAD:
		*(int *)(void *)data = 0;
		break;
	default:
		result = ENOTTY;
		break;
	}
	for (unsigned i = 0; i < said_count; i++) {
		seen |= said[i] == cmd;
	}
	if (!seen && said_count < sizeof(said) / sizeof(said[0])) {
		said[said_count++] = cmd;
		bt_say("node %u: ioctl %#lx: %s", minor(dev), cmd, result == 0 ? "taken" : "not a command of this node (ENOTTY)");
	}
	return result;
}

static int
bt_node_select(__unused dev_t dev, __unused int which, __unused void *wql, __unused struct proc *p)
{
	return 1;
}

static const struct cdevsw bt_cdevsw = {
	.d_open = bt_node_open, .d_close = bt_node_close, .d_read = bt_node_read, .d_write = bt_node_write,
	.d_ioctl = bt_node_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = bt_node_select,
	.d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

static bool
bt_nodes(void)
{
	static const char *const names[] = { "btwake", "btreset", "btpoweroff" };
	int major = cdevsw_add(-1, &bt_cdevsw);
	bool made = major >= 0;

	for (unsigned i = 0; made && i < sizeof(names) / sizeof(names[0]); i++) {
		made = devfs_make_node(makedev(major, i), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "%s", names[i]) != NULL;
	}
	bt_say("/dev/btwake, /dev/btreset, /dev/btpoweroff %s (major %d)", made ? "made" : "NOT MADE", major);
	return made;
}

/* ---- the controller ---- */
static uint8_t bt_frame[BT_FRAME];
static uint8_t bt_packet[BT_TXQ];
static uint32_t bt_said_in, bt_said_out;

/* one packet from the controller, checked: its length is the one its own header says; 0 if none */
static int
bt_receive_checked(unsigned wait_ms)
{
	static uint32_t said_bad;
	int length = bt_receive(bt_frame, BT_FRAME - 64, wait_ms);     /* (64: room for what bt_quirks adds) */

	if (length <= 0) {
		return length;
	}
	if (bt_h4_length(bt_frame, (unsigned)length) != (unsigned)length) {
		if (said_bad < 8) {
			said_bad++;
			bt_say("%d bytes from the controller are not one H4 packet (type %02x, its header says %u): dropped", length,
			    bt_frame[0], bt_h4_length(bt_frame, (unsigned)length));
		}
		return 0;
	}
	return length;
}

/* a command of the probe: sent, and answered by a Command Complete of its opcode with status 0 */
static bool
bt_hci(const char *what, uint16_t opcode)
{
	const uint8_t command[4] = { 0x01, (uint8_t)opcode, (uint8_t)(opcode >> 8), 0x00 };
	uint32_t since = bt_ms();
	int length;

	bt_dump("out", command, sizeof(command), &bt_said_out);
	(void)bt_send(command, sizeof(command));
	while (bt_ms() - since < BT_ANSWER_MS) {
		if ((length = bt_receive_checked(10)) <= 0) {
			continue;
		}
		bt_dump("in ", bt_frame, (unsigned)length, &bt_said_in);
		if (length >= 7 && bt_frame[0] == 0x04 && bt_frame[1] == 0x0e && bt_frame[4] == command[1] && bt_frame[5] == command[2]) {
			if (bt_frame[6] != 0) {
				bt_say("%s: the controller's status is %#x", what, bt_frame[6]);
			}
			return bt_frame[6] == 0;
		}
	}
	bt_say("%s: no Command Complete in %u ms", what, BT_ANSWER_MS);
	return false;
}

/* what is written is sent a packet at a time; what comes is given to the Skywalk channel. Never returns. */
static void
bt_bridge(void)
{
	uint32_t pending_since = 0, errors = 0;
	bool said_pending = false;

	for (;;) {
		int length;

		for (;;) {
			unsigned n, have;

			lck_mtx_lock(&bt_lock);
			have = bt_txq_count;
			if (have > 0 && (bt_txq[0] < 1 || bt_txq[0] > 5 || bt_txq[0] == 4)) {
				/* not a packet the host sends: the stream has lost its framing and nothing after it can be trusted */
				bt_say("%u bytes written begin with %02x, not an H4 packet type: all dropped", have, bt_txq[0]);
				bt_txq_count = 0;
				lck_mtx_unlock(&bt_lock);
				break;
			}
			n = bt_h4_length(bt_txq, have);
			if (n == 0 || n > have) {
				if (n > BT_TXQ || n > STP_PAYLOAD_MAX) {
					bt_say("a packet of %u bytes is longer than can be sent: %u bytes dropped", n, have);
					bt_txq_count = 0;
				}
				lck_mtx_unlock(&bt_lock);
				break;
			}
			memcpy(bt_packet, bt_txq, n);
			memmove(bt_txq, bt_txq + n, have - n);
			bt_txq_count = have - n;
			lck_mtx_unlock(&bt_lock);
			if (n >= 5 && bt_packet[0] == 1 && bt_packet[1] == 0xe2 && bt_packet[2] == 0xfc) {
				bt_vsc_sub = bt_packet[4];
			}
			bt_dump("out", bt_packet, n, &bt_said_out);
			if (bt_send(bt_packet, n) != 0 && errors++ < 8) {
				bt_say("a packet of %u bytes could not be sent", n);
			}
		}
		{
			/* bytes written and not a whole packet for 2 s: said once */
			unsigned pending;
			uint32_t dropped;

			lck_mtx_lock(&bt_lock);
			pending = bt_txq_count;
			dropped = bt_txq_dropped;
			bt_txq_dropped = 0;
			lck_mtx_unlock(&bt_lock);
			if (dropped != 0) {
				bt_say("the queue was full: %u bytes from bluetoothd were dropped", dropped);
			}
			if (pending == 0) {
				pending_since = 0;
			} else if (pending_since == 0) {
				pending_since = bt_ms() | 1;
			} else if (!said_pending && bt_ms() - pending_since > 2000) {
				said_pending = true;
				bt_say("%u bytes written and not a whole H4 packet in 2 s", pending);
			}
		}
		length = bt_receive_checked(2);
		if (length > 0) {
			length = (int)bt_quirks(bt_frame, (unsigned)length);
			bt_dump("in ", bt_frame, (unsigned)length, &bt_said_in);
			hakios_btsk_deliver(bt_frame, (unsigned)length);
		}
	}
}

/* Called by connsys_thread once WMT's power-on is done (connsys_bt=1); never returns if Bluetooth comes up. */
static void
hakios_bt_run(void)
{
	static const struct {
		const char *what;
		uint16_t opcode;
	} probe[] = {
		{ "HCI_Reset", 0x0c03 },
		{ "HCI Read_Local_Version_Information", 0x1001 },
		{ "HCI Read_BD_ADDR", 0x1009 },
		{ "HCI Read_Local_Supported_Features", 0x1003 },
		{ "HCI Read_Buffer_Size", 0x1005 },
		{ "HCI LE_Read_Buffer_Size", 0x2002 },
	};
	unsigned good = 0;

	bt_say("the MT6631's Bluetooth, behind CONNSYS's STP channel 0");
	if (!bt_function(true)) {
		bt_say("Bluetooth's function did not come on: no Bluetooth");
		return;
	}
	delay_for_interval(50, NSEC_PER_MSEC);
	for (unsigned i = 0; i < sizeof(probe) / sizeof(probe[0]); i++) {
		good += bt_hci(probe[i].what, probe[i].opcode);
	}
	bt_say("%u of %u HCI commands answered as a controller answers", good, (unsigned)(sizeof(probe) / sizeof(probe[0])));
	if (good != sizeof(probe) / sizeof(probe[0])) {
		bt_say("not a controller iOS can be given: Bluetooth's function off");
		(void)bt_function(false);
		return;
	}
	/* the registry's local-mac-address: Wi-Fi's (made at this boot), one up; not said */
	wf_make_address();
	HakiosBluetoothAddress(wf_address);
	{
		bool node = false;

		for (unsigned tries = 0; tries < 40 && !(node = HakiosBluetoothNode()); tries++) {
			delay_for_interval(250, NSEC_PER_MSEC);
		}
		bt_say("the registry's service \"bluetooth\": %s", node ? "made" : "NOT MADE in 10 s (Settings will not attach)");
	}
	if (!bt_nodes() || !bt_ctl_register()) {
		(void)bt_function(false);
		return;
	}
	hakios_btsk_init();
	bt_say("the bridge runs: bluetoothd's packets go to the controller from now on");
	bt_bridge();
}

#include "hakios.btsk.c"
