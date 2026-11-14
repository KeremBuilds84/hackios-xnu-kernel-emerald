/*
 * libhakios.bt.dylib: code of ours inside iOS's BlueTool (build.sh BT=1 puts it in INJECT; see inject.c for how a
 * library gets into a program).
 *
 * bluetoothd starts the controller through BlueTool: over XPC (the Mach service com.apple.BlueTool, BlueTool -R) it
 * sends { kMsgId: "RunBuiltinScript", kMsgArgs: { script: <a name>, btaddress: <the address> } } and waits for
 * { result, firmware, manufacturer } (bluetoothd 16.5 +0x2723a0: result 0 is success; firmware is kept, manufacturer
 * only goes into a "%lld/%s" metrics line), and it may send RunCommand, { command }, reading { result, output }.
 * BlueTool runs a script for a Broadcom chip it picks by kMGQWifiVendor: it loads .hcd firmware over a UART, finds
 * none (there is no such chip here) and times out ("BlueTool timed out running boot script"), and bluetoothd starts
 * over. Emerald's controller is the MT6631 in CONNSYS, and the kernel has it on already, answering HCI (connsys_bt=1,
 * bsd/dev/hakios.bt.c): there is nothing for a script to do. So the service is answered here, in the real BlueTool
 * process -- a program of our own cannot be the job, launchd will not exec a binary that is not the platform's --
 * the way the Infinix Hot 20's port does it (oosexgang/hakios-mt6768, docs/bluetooth-x6826b.md, run 611): every
 * script and command done, result 0.
 *
 * How: BlueTool -R makes its listener with xpc_connection_create_mach_service("com.apple.BlueTool", main queue,
 * LISTENER), gives it its event handler, resumes it and runs the run loop (BlueTool 16.5 +0x41e54). Both calls are
 * interposed: the listener it makes is remembered, and the handler it gives that listener is replaced by ours. The
 * protocol's names are BlueTool's own (+0x420d0: kMsgId compared with RunExternalScript, RunBuiltinScript,
 * RunCommand; kMsgArgs' script, btaddress, command; the reply's result, output).
 *
 * Said on the console: each message and its answer. Not said: the address bluetoothd gives.
 */
#include <dispatch/dispatch.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

/*
 * XPC, declared here: the SDK here has no xpc/xpc.h (inject_fairplay.c says the same). These are libxpc's own
 * declarations (xpc/base.h, object.h, connection.h of the macOS SDK), the object types as opaque pointers.
 */
typedef void *xpc_object_t;
typedef void *xpc_connection_t;
typedef const struct _xpc_type_s *xpc_type_t;
typedef void (^xpc_handler_t)(xpc_object_t object);
extern const struct _xpc_type_s _xpc_type_connection, _xpc_type_dictionary, _xpc_type_error;
extern const struct _xpc_dictionary_s _xpc_error_connection_invalid;
extern const char *const _xpc_error_key_description;
#define XPC_TYPE_CONNECTION                     (&_xpc_type_connection)
#define XPC_TYPE_DICTIONARY                     (&_xpc_type_dictionary)
#define XPC_TYPE_ERROR                          (&_xpc_type_error)
#define XPC_ERROR_CONNECTION_INVALID            ((xpc_object_t)&_xpc_error_connection_invalid)
#define XPC_ERROR_KEY_DESCRIPTION               _xpc_error_key_description
#define XPC_CONNECTION_MACH_SERVICE_LISTENER    (1 << 0)
extern xpc_connection_t xpc_connection_create_mach_service(const char *name, dispatch_queue_t queue, uint64_t flags);
extern void xpc_connection_set_event_handler(xpc_connection_t connection, xpc_handler_t handler);
extern void xpc_connection_set_target_queue(xpc_connection_t connection, dispatch_queue_t queue);
extern void xpc_connection_resume(xpc_connection_t connection);
extern void xpc_connection_send_message(xpc_connection_t connection, xpc_object_t message);
extern pid_t xpc_connection_get_pid(xpc_connection_t connection);
extern xpc_type_t xpc_get_type(xpc_object_t object);
extern void xpc_release(xpc_object_t object);
extern xpc_object_t xpc_dictionary_create_reply(xpc_object_t original);
extern xpc_object_t xpc_dictionary_get_value(xpc_object_t dictionary, const char *key);
extern const char *xpc_dictionary_get_string(xpc_object_t dictionary, const char *key);
extern void xpc_dictionary_set_string(xpc_object_t dictionary, const char *key, const char *string);
extern void xpc_dictionary_set_int64(xpc_object_t dictionary, const char *key, int64_t value);

#define SERVICE         "com.apple.BlueTool"
#define FIRMWARE        "MT6631 (CONNSYS, MediaTek)"
#define MANUFACTURER    70                      /* the Bluetooth SIG's company identifier of MediaTek (0x0046) */

static xpc_connection_t listener;

static void
say(const char *format, ...)
{
	static int console = -1;
	char line[300];
	va_list list;
	int n;

	if (console < 0) {
		console = open("/dev/console", O_WRONLY);
	}
	n = snprintf(line, sizeof(line), "hakios-bt: BlueTool: ");
	va_start(list, format);
	n += vsnprintf(line + n, sizeof(line) - (size_t)n, format, list);
	va_end(list);
	if (n >= (int)sizeof(line) - 1) {
		n = (int)sizeof(line) - 2;
	}
	line[n++] = '\n';
	(void)write(console >= 0 ? console : 2, line, (size_t)n);
}

static void
answer(xpc_connection_t peer, xpc_object_t message)
{
	const char *id = xpc_dictionary_get_string(message, "kMsgId");
	xpc_object_t args = xpc_dictionary_get_value(message, "kMsgArgs"), reply;
	const char *script = NULL, *command = NULL;

	if (args != NULL && xpc_get_type(args) == XPC_TYPE_DICTIONARY) {
		script = xpc_dictionary_get_string(args, "script");
		command = xpc_dictionary_get_string(args, "command");
	}
	if ((reply = xpc_dictionary_create_reply(message)) == NULL) {
		say("a message (%s) that wants no answer: nothing done", id != NULL ? id : "no kMsgId");
		return;
	}
	xpc_dictionary_set_int64(reply, "result", 0);
	if (id != NULL && strcmp(id, "RunCommand") == 0) {
		xpc_dictionary_set_string(reply, "output", "");
		say("RunCommand \"%s\": done (result 0, no output): the kernel has the controller", command != NULL ? command : "?");
	} else {
		/* RunBuiltinScript, RunExternalScript, and anything else: the controller is already up */
		xpc_dictionary_set_string(reply, "firmware", FIRMWARE);
		xpc_dictionary_set_int64(reply, "manufacturer", MANUFACTURER);
		say("%s \"%s\": done (result 0, firmware \"%s\", manufacturer %d): the kernel has the controller up already",
		    id != NULL ? id : "a message without kMsgId", script != NULL ? script : "?", FIRMWARE, MANUFACTURER);
	}
	xpc_connection_send_message(peer, reply);
	xpc_release(reply);
}

static void
listened(xpc_object_t event)
{
	xpc_type_t type = xpc_get_type(event);

	if (type == XPC_TYPE_CONNECTION) {
		xpc_connection_t peer = event;

		say("a connection from pid %d", xpc_connection_get_pid(peer));
		xpc_connection_set_target_queue(peer, dispatch_get_main_queue());
		xpc_connection_set_event_handler(peer, ^(xpc_object_t message) {
			if (xpc_get_type(message) == XPC_TYPE_DICTIONARY) {
				answer(peer, message);
			} else if (message == XPC_ERROR_CONNECTION_INVALID) {
				say("the connection from pid %d is closed", xpc_connection_get_pid(peer));
			} else if (xpc_get_type(message) == XPC_TYPE_ERROR) {
				say("the connection: %s", xpc_dictionary_get_string(message, XPC_ERROR_KEY_DESCRIPTION));
			}
		});
		xpc_connection_resume(peer);
	} else if (type == XPC_TYPE_ERROR) {
		say("the listener: %s", xpc_dictionary_get_string(event, XPC_ERROR_KEY_DESCRIPTION));
	}
}

static xpc_connection_t
our_create_mach_service(const char *name, dispatch_queue_t queue, uint64_t flags)
{
	xpc_connection_t c = xpc_connection_create_mach_service(name, queue, flags);

	if (name != NULL && strcmp(name, SERVICE) == 0 && (flags & XPC_CONNECTION_MACH_SERVICE_LISTENER)) {
		listener = c;
		say("the listener of %s is ours: every script and command is answered here", SERVICE);
	}
	return c;
}

static void
our_set_event_handler(xpc_connection_t connection, xpc_handler_t handler)
{
	if (connection != NULL && connection == listener) {
		xpc_connection_set_event_handler(connection, ^(xpc_object_t event) {
			listened(event);
		});
		return;
	}
	xpc_connection_set_event_handler(connection, handler);
}

static const struct {
	const void *replacement, *replaced;
} interposed[] __attribute__((used, section("__DATA,__interpose"))) = {
	{ (const void *)our_create_mach_service, (const void *)xpc_connection_create_mach_service },
	{ (const void *)our_set_event_handler, (const void *)xpc_connection_set_event_handler },
};

__attribute__((constructor))
static void
loaded(void)
{
	say("loaded (pid %d)", getpid());
}
