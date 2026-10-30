/*
 * libhakios.screen.dylib: the status bar of a screen drawn at two pixels a point (boot-arg fbscale=2).
 *
 * The system carries the iPhone X's identity, 375 x 812 points. Drawn at 2x instead of 3x -- 2.25
 * times fewer pixels for the processor to draw, which on emerald (no GPU driver yet) is the
 * difference between a usable screen and a slow one -- that is a screen no iPhone has, and UIKit has
 * no status bar layout ("visual provider") for it: it logs "No status bar visual provider for screen
 * ... Please see rdar://45025538" and draws that text on a red bar across the top instead.
 *
 * Every application draws its own status bar, so this goes into every program in an application
 * bundle (the kernel's "*.app" in etc/inject.conf, see bsd/kern/kern_exec.c's exec_inject_env). It does
 * something only with fbscale=2 among the boot-args, and only where UIKit is: there the class methods of
 * UIKit's provider classes that answer "which provider for this screen" (a selector with "ForScreen" in
 * it that returns a class) are wrapped, and where they answer none, the iPhone X's provider
 * (_UIStatusBarVisualProvider_Split1125 in iOS 16, Split58 before) is the answer. Which methods it wrapped, it says on the console.
 *
 * The wallpaper, too (in PosterBoard, its poster extensions -- CollectionsPoster draws iOS 16's own -- and
 * PaperBoard, named in inject.conf beside "*.app"): iOS 16's wallpapers come for @3x screens only, and on one
 * at 2x WallpaperKit finds none of them ("No compatible wallpaper found on disk (wallpaperIdentifier:
 * '7400' ...)") and the space behind the icons stays black. -[NSUserDefaults
 * wk_ignoreLogicalScreenClassForWallpaperBundle], WallpaperKit's own switch for that, answers YES here --
 * as on the Infinix Hot 20's port (hakios-mt6768, docs/x6826b-wallpaper.md, run 256). WallpaperKit may come
 * in after this library: the method is looked for as every image is added.
 */
#include <mach-o/dyld.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/sysctl.h>
#include <stdbool.h>
#include <stdlib.h>
#include <unistd.h>

#define MAX_WRAPPED 8

static struct {
	SEL selector;
	IMP original;
} wrapped[MAX_WRAPPED];
static unsigned wrapped_count;
static Class fallback;

static void
say(const char *text)
{
	int console = open("/dev/console", O_WRONLY);
	char line[300];
	int n = snprintf(line, sizeof(line), "hakios-screen: %s[%d] %s\n", getprogname(), getpid(), text);

	if (console >= 0) {
		(void)write(console, line, n > 0 && (size_t)n < sizeof(line) ? (size_t)n : sizeof(line) - 1);
		close(console);
	}
}

/* (the arguments of these methods are objects and integers: in x2 to x5 whatever their number) */
static Class
provider_for_screen(id self, SEL selector, void *a, void *b, void *c, void *d)
{
	for (unsigned i = 0; i < wrapped_count; i++) {
		if (wrapped[i].selector == selector) {
			Class answer = ((Class (*)(id, SEL, void *, void *, void *, void *))wrapped[i].original)(self,
			    selector, a, b, c, d);

			return answer != Nil ? answer : fallback;
		}
	}
	return fallback;
}

static void
wrap_class_methods(const char *class_name)
{
	Class class = objc_getClass(class_name);
	unsigned count = 0;
	Method *methods;
	char line[200];

	if (class == Nil) {
		return;
	}
	methods = class_copyMethodList(object_getClass((id)class), &count);
	for (unsigned i = 0; i < count && wrapped_count < MAX_WRAPPED; i++) {
		SEL selector = method_getName(methods[i]);
		const char *name = sel_getName(selector), *types = method_getTypeEncoding(methods[i]);

		if (strstr(name, "ForScreen") == NULL || types == NULL || types[0] != '#') {
			continue;
		}
		wrapped[wrapped_count].selector = selector;
		wrapped[wrapped_count].original = method_setImplementation(methods[i], (IMP)provider_for_screen);
		wrapped_count++;
		snprintf(line, sizeof(line), "+[%s %s] wrapped: no provider becomes %s", class_name, name,
		    class_getName(fallback));
		say(line);
	}
	free(methods);
}

static bool wallpaper_done;

static BOOL
answer_yes(__unused id self, __unused SEL selector)
{
	return YES;
}

static void
wallpaper_look(__unused const struct mach_header *header, __unused intptr_t slide)
{
	Class defaults;
	Method method;

	if (wallpaper_done || (defaults = objc_getClass("NSUserDefaults")) == Nil ||
	    (method = class_getInstanceMethod(defaults, sel_registerName("wk_ignoreLogicalScreenClassForWallpaperBundle"))) == NULL) {
		return;
	}
	wallpaper_done = true;
	method_setImplementation(method, (IMP)answer_yes);
	say("-[NSUserDefaults wk_ignoreLogicalScreenClassForWallpaperBundle] answers YES: the @3x wallpapers do for this screen");
}

__attribute__((constructor))
static void
screen_init(void)
{
	char args[1024] = "";
	size_t size = sizeof(args) - 1;
	const char *at;

	if (sysctlbyname("kern.bootargs", args, &size, NULL, 0) != 0 || (at = strstr(args, "fbscale=2")) == NULL ||
	    (at != args && at[-1] != ' ')) {
		return;
	}
	_dyld_register_func_for_add_image(wallpaper_look);
	if (objc_getClass("UIScreen") == Nil) {
		return;         /* no UIKit in this program */
	}
	say("loaded, fbscale=2: looking for UIKit's status bar providers");
	/*
	 * The iPhone X's provider: _UIStatusBarVisualProvider_Split58 in older UIKits, Split1125 (its width in
	 * pixels) in iOS 16's. Not the first "Split" there is: _UIStatusBarVisualProvider_Split is the abstract
	 * base of them all and lays nothing out -- an empty status bar.
	 */
	static const char *const preferred[] = {
		"_UIStatusBarVisualProvider_Split1125", "_UIStatusBarVisualProvider_Split58",
		"_UIStatusBarVisualProvider_Split1170", "_UIStatusBarVisualProvider_Split828",
		"_UIStatusBarVisualProvider_Phone",
	};
	char line[200];

	for (unsigned i = 0; i < sizeof(preferred) / sizeof(preferred[0]) && fallback == Nil; i++) {
		fallback = objc_getClass(preferred[i]);
	}
	if (fallback == Nil) {
		unsigned count = 0;
		Class *classes = objc_copyClassList(&count);

		for (unsigned i = 0; i < count; i++) {
			const char *name = class_getName(classes[i]);

			if (strncmp(name, "_UIStatusBarVisualProvider", 26) == 0) {
				snprintf(line, sizeof(line), "there is %s", name);
				say(line);
			}
		}
		free(classes);
		say("none of the iPhone providers (Split1125, Split58, Split1170, Split828, Phone): the red bar stays");
		return;
	}
	snprintf(line, sizeof(line), "the provider for this screen: %s", class_getName(fallback));
	say(line);
	wrap_class_methods("_UIStatusBarVisualProvider_iOS");
	wrap_class_methods("UIStatusBar_Modern");
	wrap_class_methods("_UIStatusBarVisualProvider");
	if (wrapped_count == 0) {
		say("UIKit is here but no provider-for-screen method was found: the red bar stays");
	}
}
