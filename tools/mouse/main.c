/* wiipointer-mouse: a Wii Remote as the mouse, with the Wii's own pointer.
 *
 * Points with the remote's IR camera exactly as Wii games do (wiipointer), moves an absolute
 * virtual pointer (uinput) or warps the pointer inside the focused X11 window, and turns the
 * remote's and the Nunchuk's buttons and stick into keys and mouse buttons.
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#define _GNU_SOURCE
#include "wiipointer/linux.h"

#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/uinput.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>

#ifdef WITH_X11
#include <X11/Xlib.h>
#include <X11/Xutil.h>
#endif

#include "keynames.h"

#define VERSION "0.1.0"

/* ---- Bindings ---------------------------------------------------------------------------- */

enum { STICK_UP = WP_BUTTON_COUNT, STICK_DOWN, STICK_LEFT, STICK_RIGHT, SOURCES };
static const char *const stick_names[4] = {"STICK_UP", "STICK_DOWN", "STICK_LEFT", "STICK_RIGHT"};

enum { ACTION_RECENTRE = KEY_CNT, ACTION_CENTRE_RESET, TARGETS };
static const char *const action_names[2] = {"recentre", "centre-reset"};

#define MAX_TARGETS 4

struct config {
    char path[4096];
    int cursor;                 /* style = cursor (else crosshair) */
    int wii_margins;            /* margins = wii-play: the crosshair stops short of the edges */
    wp_bar_position bar;
    int filter;                 /* Wii Play's pointer filter */
    int has_centre;
    wp_vec2 centre;
    float aspect;
    enum { OUT_UINPUT, OUT_X11, OUT_AUTO } output;
    char window_class[128];
    char address[32];
    int grab;
    int press, release;
    int stick_x0, stick_y0;     /* the stick's resting position */
    char pause_file[1024];      /* while it exists, do nothing and let go of the remote */
    int targets[SOURCES][MAX_TARGETS];
    int ntargets[SOURCES];
    char *commands[SOURCES];    /* run on press */
};

static const char *source_name(int s)
{
    return s < WP_BUTTON_COUNT ? wp_button_name((wp_button)s) : stick_names[s - STICK_UP];
}

static int source_from_name(const char *name)
{
    int i = wp_button_from_name(name);
    if (i >= 0)
        return i;
    for (i = 0; i < 4; i++)
        if (!strcasecmp(name, stick_names[i]))
            return STICK_UP + i;
    return -1;
}

static int target_from_name(const char *name)
{
    size_t i;
    for (i = 0; i < sizeof keynames / sizeof keynames[0]; i++)
        if (!strcasecmp(name, keynames[i].name))
            return keynames[i].code;
    for (i = 0; i < 2; i++)
        if (!strcasecmp(name, action_names[i]))
            return ACTION_RECENTRE + (int)i;
    return -1;
}

static const char *target_name(int code)
{
    size_t i;
    if (code >= ACTION_RECENTRE)
        return action_names[code - ACTION_RECENTRE];
    for (i = 0; i < sizeof keynames / sizeof keynames[0]; i++)
        if (keynames[i].code == code)
            return keynames[i].name;
    return "?";
}

static void bind(struct config *c, int source, const char *list)
{
    c->ntargets[source] = 0;
    while (*list && c->ntargets[source] < MAX_TARGETS) {
        char word[64];
        size_t n = strcspn(list, " \t,");
        if (n && n < sizeof word) {
            memcpy(word, list, n);
            word[n] = 0;
            if (strcasecmp(word, "none")) {
                const int t = target_from_name(word);
                if (t < 0)
                    fprintf(stderr, "%s: unknown key \"%s\" for %s (see --list-keys)\n", c->path, word,
                            source_name(source));
                else
                    c->targets[source][c->ntargets[source]++] = t;
            }
        }
        list += n;
        list += strspn(list, " \t,");
    }
}

static void defaults(struct config *c)
{
    static const char *const keys[SOURCES] = {
        [WP_BUTTON_A] = "BTN_LEFT", [WP_BUTTON_B] = "BTN_RIGHT", [WP_BUTTON_ONE] = "BTN_MIDDLE", [WP_BUTTON_TWO] = "KEY_SPACE",
        [WP_BUTTON_PLUS] = "KEY_ENTER", [WP_BUTTON_MINUS] = "KEY_ESC", [WP_BUTTON_HOME] = "none",
        [WP_BUTTON_UP] = "KEY_UP", [WP_BUTTON_DOWN] = "KEY_DOWN", [WP_BUTTON_LEFT] = "KEY_LEFT", [WP_BUTTON_RIGHT] = "KEY_RIGHT",
        [WP_BUTTON_C] = "KEY_LEFTSHIFT", [WP_BUTTON_Z] = "KEY_SPACE",
        [STICK_UP] = "KEY_UP", [STICK_DOWN] = "KEY_DOWN", [STICK_LEFT] = "KEY_LEFT", [STICK_RIGHT] = "KEY_RIGHT"};
    int s;
    c->cursor = 0;
    c->bar = WP_BAR_ABOVE;
    c->filter = 1;
    c->has_centre = 0;
    c->aspect = 16.0f / 9.0f;
    c->output = OUT_UINPUT;
    c->window_class[0] = 0;
    c->address[0] = 0;
    c->grab = 1;
    c->press = 40;
    c->release = 25;
    c->stick_x0 = c->stick_y0 = 0;
    for (s = 0; s < SOURCES; s++)
        bind(c, s, keys[s]);
}

static char *trim(char *s)
{
    char *e;
    while (isspace((unsigned char)*s))
        s++;
    e = s + strlen(s);
    while (e > s && isspace((unsigned char)e[-1]))
        *--e = 0;
    return s;
}

/* $NAME, ${NAME} and a leading ~/ from the environment. */
static void expand(char *out, size_t n, const char *in)
{
    size_t o = 0;
    if (in[0] == '~' && in[1] == '/' && getenv("HOME")) {
        o = (size_t)snprintf(out, n, "%s", getenv("HOME"));
        in++;
    }
    while (*in && o + 1 < n) {
        if (*in == '$') {
            char name[64];
            size_t k = 0;
            const int brace = in[1] == '{';
            const char *v;
            in += 1 + brace;
            while ((isalnum((unsigned char)*in) || *in == '_') && k + 1 < sizeof name)
                name[k++] = *in++;
            name[k] = 0;
            if (brace && *in == '}')
                in++;
            v = getenv(name);
            if (v)
                o += (size_t)snprintf(out + o, n - o, "%s", v);
            if (o >= n)
                o = n - 1;
        } else {
            out[o++] = *in++;
        }
    }
    out[o] = 0;
}

static int yes(const char *v)
{
    return !strcasecmp(v, "yes") || !strcasecmp(v, "true") || !strcasecmp(v, "on") || !strcmp(v, "1");
}

/* Returns 0 if the file exists but has errors worth stopping for. */
static int load(struct config *c)
{
    char line[512], section[32] = "";
    int lineno = 0, ok = 1;
    FILE *f = fopen(c->path, "re");

    if (!f)
        return errno == ENOENT ? 1 : (perror(c->path), 0);
    while (fgets(line, sizeof line, f)) {
        char *s = line, *eq, *key, *value;
        lineno++;
        s[strcspn(s, "#;\n")] = 0;
        s = trim(s);
        if (!*s)
            continue;
        if (*s == '[') {
            char *end = strchr(s, ']');
            if (end)
                *end = 0;
            snprintf(section, sizeof section, "%s", trim(s + 1));
            continue;
        }
        eq = strchr(s, '=');
        if (!eq) {
            fprintf(stderr, "%s:%d: expected key = value\n", c->path, lineno);
            ok = 0;
            continue;
        }
        *eq = 0;
        key = trim(s);
        value = trim(eq + 1);
        if (!strcasecmp(section, "commands")) {
            const int src = source_from_name(key);
            if (src < 0) {
                fprintf(stderr, "%s:%d: unknown button \"%s\"\n", c->path, lineno, key);
                ok = 0;
            } else {
                free(c->commands[src]);
                c->commands[src] = *value ? strdup(value) : NULL;
            }
        } else if (!strcasecmp(section, "buttons")) {
            const int src = source_from_name(key);
            if (src < 0) {
                fprintf(stderr, "%s:%d: unknown button \"%s\"\n", c->path, lineno, key);
                ok = 0;
            } else {
                bind(c, src, value);
            }
        } else if (!strcasecmp(section, "pointer") && !strcasecmp(key, "style")) {
            c->cursor = !strcasecmp(value, "cursor");
        } else if (!strcasecmp(section, "pointer") && !strcasecmp(key, "margins")) {
            c->wii_margins = !strcasecmp(value, "wii-play");
        } else if (!strcasecmp(section, "pointer") && !strcasecmp(key, "sensor_bar")) {
            c->bar = !strcasecmp(value, "below") ? WP_BAR_BELOW : WP_BAR_ABOVE;
        } else if (!strcasecmp(section, "pointer") && !strcasecmp(key, "filter")) {
            c->filter = strcasecmp(value, "none") != 0;
        } else if (!strcasecmp(section, "pointer") && !strcasecmp(key, "centre")) {
            c->has_centre = sscanf(value, "%f , %f", &c->centre.x, &c->centre.y) == 2;
        } else if (!strcasecmp(section, "pointer") && !strcasecmp(key, "aspect")) {
            float w, h;
            if (sscanf(value, "%f : %f", &w, &h) == 2 && w > 0 && h > 0)
                c->aspect = w / h;
            else if (sscanf(value, "%f", &w) == 1 && w > 0)
                c->aspect = w;
        } else if (!strcasecmp(section, "pointer") && !strcasecmp(key, "output")) {
            c->output = !strcasecmp(value, "x11") ? OUT_X11 : !strcasecmp(value, "auto") ? OUT_AUTO : OUT_UINPUT;
        } else if (!strcasecmp(section, "pointer") && !strcasecmp(key, "x11_window_class")) {
            snprintf(c->window_class, sizeof c->window_class, "%s", value);
        } else if (!strcasecmp(section, "remote") && !strcasecmp(key, "address")) {
            snprintf(c->address, sizeof c->address, "%s", value);
        } else if (!strcasecmp(section, "remote") && !strcasecmp(key, "pause_file")) {
            expand(c->pause_file, sizeof c->pause_file, value);
        } else if (!strcasecmp(section, "remote") && !strcasecmp(key, "grab")) {
            c->grab = yes(value);
        } else if (!strcasecmp(section, "stick") && !strcasecmp(key, "press")) {
            c->press = atoi(value);
        } else if (!strcasecmp(section, "stick") && !strcasecmp(key, "release")) {
            c->release = atoi(value);
        } else if (!strcasecmp(section, "stick") && !strcasecmp(key, "centre")) {
            if (sscanf(value, "%d , %d", &c->stick_x0, &c->stick_y0) != 2)
                fprintf(stderr, "%s:%d: centre = x, y\n", c->path, lineno);
        } else {
            fprintf(stderr, "%s:%d: unknown setting [%s] %s\n", c->path, lineno, section, key);
        }
    }
    fclose(f);
    return ok;
}

/* ---- uinput ------------------------------------------------------------------------------ */

static int uinput_create(const char *name, const unsigned char *keys, int absolute)
{
    struct uinput_setup setup;
    int fd = open("/dev/uinput", O_WRONLY | O_NONBLOCK | O_CLOEXEC), k;

    if (fd < 0)
        return -1;
    ioctl(fd, UI_SET_EVBIT, EV_KEY);
    for (k = 0; k < KEY_CNT; k++)
        if (keys[k])
            ioctl(fd, UI_SET_KEYBIT, k);
    if (absolute) {
        struct uinput_abs_setup a;
        ioctl(fd, UI_SET_EVBIT, EV_ABS);
        ioctl(fd, UI_SET_PROPBIT, INPUT_PROP_POINTER);
        for (k = ABS_X; k <= ABS_Y; k++) {
            memset(&a, 0, sizeof a);
            a.code = (unsigned short)k;
            a.absinfo.maximum = 65535;
            a.absinfo.resolution = 100;
            ioctl(fd, UI_SET_ABSBIT, k);
            ioctl(fd, UI_ABS_SETUP, &a);
        }
    }
    memset(&setup, 0, sizeof setup);
    setup.id.bustype = BUS_VIRTUAL;
    snprintf(setup.name, sizeof setup.name, "%s", name);
    if (ioctl(fd, UI_DEV_SETUP, &setup) < 0 || ioctl(fd, UI_DEV_CREATE) < 0) {
        close(fd);
        return -1;
    }
    return fd;
}

static void emit(int fd, int type, int code, int value)
{
    struct input_event ev;
    memset(&ev, 0, sizeof ev);
    ev.type = (unsigned short)type;
    ev.code = (unsigned short)code;
    ev.value = value;
    if (fd >= 0 && write(fd, &ev, sizeof ev) < 0) {
        /* a full buffer drops the event; nothing better to do */
    }
}

/* ---- X11 --------------------------------------------------------------------------------- */

#ifdef WITH_X11
struct x11 {
    Display *dpy;
    Window focus, win;
    int w, h;
    double refresh_at, retry_at;
};

static int x11_ignore(Display *d, XErrorEvent *e)
{
    (void)d;
    (void)e;
    return 0;
}

static int class_matches(Display *dpy, Window w, const char *want)
{
    XClassHint hint;
    int match = 0;
    if (!XGetClassHint(dpy, w, &hint))
        return 0;
    match = (hint.res_name && strstr(hint.res_name, want)) || (hint.res_class && strstr(hint.res_class, want));
    XFree(hint.res_name);
    XFree(hint.res_class);
    return match;
}

/* Hyprland's Xwayland also listens on /tmp/.X11-unix/X<n>_, which stays when X<n> is gone. */
static Display *open_fallback(void)
{
    const char *d = getenv("DISPLAY");
    char path[64];
    struct stat st;
    int n;
    if (!d || sscanf(d, ":%d", &n) != 1)
        return NULL;
    snprintf(path, sizeof path, "/tmp/.X11-unix/X%d_", n);
    if (stat(path, &st) || !S_ISSOCK(st.st_mode) || st.st_uid != getuid())
        return NULL;
    return XOpenDisplay(path);
}

/* The window to point in: the focused top-level window, or the focused window's ancestor whose
 * WM_CLASS contains `want`. */
static int x11_window(struct x11 *x, const char *want)
{
    const double now = wpl_now();
    Window focus, root, parent, *children, w;
    int revert, i;
    unsigned n;

    if (!x->dpy) {
        if (now < x->retry_at)
            return 0;
        x->retry_at = now + 2;
        if (!(x->dpy = XOpenDisplay(NULL)))
            x->dpy = open_fallback();
        if (!x->dpy)
            return 0;
        XSetErrorHandler(x11_ignore);
        x->focus = x->win = None;
    }
    XGetInputFocus(x->dpy, &focus, &revert);
    if (focus == x->focus && now < x->refresh_at)
        return x->win != None;
    x->focus = focus;
    x->refresh_at = now + 0.25;
    x->win = None;
    if (focus == None || focus == PointerRoot)
        return 0;
    for (w = focus, i = 0; i < 16; i++) {
        if (!XQueryTree(x->dpy, w, &root, &parent, &children, &n))
            return 0;
        if (children)
            XFree(children);
        if (want[0] ? class_matches(x->dpy, w, want) : parent == root) {
            XWindowAttributes a;
            if (!XGetWindowAttributes(x->dpy, w, &a) || a.width < 2 || a.height < 2)
                return 0;
            x->win = w;
            x->w = a.width;
            x->h = a.height;
            return 1;
        }
        if (parent == root || parent == None)
            return 0;
        w = parent;
    }
    return 0;
}
#endif

/* ---- Main loop --------------------------------------------------------------------------- */

static void run_command(const char *cmd)
{
    const pid_t pid = fork();
    if (pid == 0) {
        const int null = open("/dev/null", O_RDWR);
        setsid();
        if (null >= 0) {
            dup2(null, 0);
            dup2(null, 1);
            dup2(null, 2);
        }
        execl("/bin/sh", "sh", "-c", cmd, (char *)NULL);
        _exit(127);
    }
    if (pid < 0)
        perror("wiipointer-mouse: fork");
}

static volatile sig_atomic_t quit;

static void on_signal(int sig)
{
    (void)sig;
    quit = 1;
}

struct out {
    int print;
    int keyboard, pointer;      /* uinput fds */
    unsigned char down[KEY_CNT];
#ifdef WITH_X11
    struct x11 x11;
#endif
    int last_x, last_y;
};

static void set_keys(struct out *o, const unsigned char *want)
{
    int k, kb = 0, ptr = 0;
    for (k = 0; k < KEY_CNT; k++) {
        if (o->down[k] == want[k])
            continue;
        o->down[k] = want[k];
        if (o->print) {
            printf("%s %s\n", target_name(k), want[k] ? "down" : "up");
        } else if (k >= BTN_MISC && k < KEY_OK) {
            emit(o->pointer, EV_KEY, k, want[k]);
            ptr = 1;
        } else {
            emit(o->keyboard, EV_KEY, k, want[k]);
            kb = 1;
        }
    }
    if (kb)
        emit(o->keyboard, EV_SYN, SYN_REPORT, 0);
    if (ptr)
        emit(o->pointer, EV_SYN, SYN_REPORT, 0);
}

static int place(const struct config *c, const wp_output *p, float w, float h, float *x, float *y)
{
    if (c->cursor)
        return wp_map_cursor(p, w, h, x, y);
    return c->wii_margins ? wp_map_crosshair(p, w, h, x, y) : wp_map_crosshair_full(p, w, h, x, y);
}

static void point(struct out *o, const struct config *c, const wp_output *p)
{
    float x, y;
    int ok;
#ifdef WITH_X11
    if (!o->print && c->output != OUT_UINPUT && x11_window(&o->x11, c->window_class)) {
        ok = place(c, p, (float)o->x11.w, (float)o->x11.h, &x, &y);
        if (ok) {
            const int px = (int)(x < 0 ? 0 : x > o->x11.w - 1 ? o->x11.w - 1 : x);
            const int py = (int)(y < 0 ? 0 : y > o->x11.h - 1 ? o->x11.h - 1 : y);
            if (px != o->last_x || py != o->last_y) {
                XWarpPointer(o->x11.dpy, None, o->x11.win, 0, 0, 0, 0, px, py);
                XFlush(o->x11.dpy);
                o->last_x = px;
                o->last_y = py;
            }
        }
        return;
    }
    if (c->output == OUT_X11)
        return;
#endif
    ok = c->cursor ? wp_map_cursor(p, 1.0f, 1.0f, &x, &y) : place(c, p, c->aspect, 1.0f, &x, &y);
    if (!ok)
        return;
    if (!c->cursor)
        x /= c->aspect;
    {
        const int ax = (int)(x * 65535.0f + 0.5f), ay = (int)(y * 65535.0f + 0.5f);
        if (ax == o->last_x && ay == o->last_y)
            return;
        o->last_x = ax;
        o->last_y = ay;
        if (o->print)
            return;
        emit(o->pointer, EV_ABS, ABS_X, ax < 0 ? 0 : ax > 65535 ? 65535 : ax);
        emit(o->pointer, EV_ABS, ABS_Y, ay < 0 ? 0 : ay > 65535 ? 65535 : ay);
        emit(o->pointer, EV_SYN, SYN_REPORT, 0);
    }
}

static void usage(FILE *f)
{
    fprintf(f, "usage: wiipointer-mouse [--config FILE] [--print] [--list-keys] [--version]\n"
               "\n"
               "Use a Wii Remote as the mouse, pointing exactly like a Wii.\n"
               "  --config FILE  settings (default: $XDG_CONFIG_HOME/wiipointer/mouse.ini)\n"
               "  --print        print what the remote does instead of moving the pointer\n"
               "  --list-keys    the key and button names bindings accept\n");
}

int main(int argc, char **argv)
{
    static struct config cfg;
    struct out o;
    wpl_options opt;
    wp_settings settings;
    wpl_remote *remote;
    int stick[4] = {0}, src_down[SOURCES] = {0}, i, paused = 0;
    unsigned char want[KEY_CNT];
    double next_print = 0, next_pause_check = 0;

    memset(&o, 0, sizeof o);
    o.keyboard = o.pointer = -1;
    o.last_x = o.last_y = -1;
    {
        const char *xdg = getenv("XDG_CONFIG_HOME"), *home = getenv("HOME");
        if (xdg && *xdg)
            snprintf(cfg.path, sizeof cfg.path, "%s/wiipointer/mouse.ini", xdg);
        else
            snprintf(cfg.path, sizeof cfg.path, "%s/.config/wiipointer/mouse.ini", home ? home : ".");
    }
    for (i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--config") && i + 1 < argc) {
            snprintf(cfg.path, sizeof cfg.path, "%s", argv[++i]);
        } else if (!strcmp(argv[i], "--print")) {
            o.print = 1;
        } else if (!strcmp(argv[i], "--list-keys")) {
            size_t k;
            for (k = 0; k < sizeof keynames / sizeof keynames[0]; k++)
                printf("%s\n", keynames[k].name);
            printf("recentre\ncentre-reset\nnone\n");
            return 0;
        } else if (!strcmp(argv[i], "--version")) {
            printf("wiipointer-mouse " VERSION "\n");
            return 0;
        } else if (!strcmp(argv[i], "--help") || !strcmp(argv[i], "-h")) {
            usage(stdout);
            return 0;
        } else {
            usage(stderr);
            return 2;
        }
    }
    defaults(&cfg);
    if (!load(&cfg))
        return 2;

    if (cfg.filter)
        wp_settings_wii_play(&settings, cfg.bar);
    else
        wp_settings_plain(&settings, cfg.bar);
    if (cfg.has_centre)
        settings.centre = cfg.centre;

    if (!o.print) {
        unsigned char kb[KEY_CNT], ptr[KEY_CNT];
        int s, t;
        memset(kb, 0, sizeof kb);
        memset(ptr, 0, sizeof ptr);
        for (i = KEY_ESC; i <= KEY_SPACE; i++)
            kb[i] = 1; /* look like a keyboard, so desktops treat it as one */
        ptr[BTN_LEFT] = ptr[BTN_RIGHT] = ptr[BTN_MIDDLE] = 1;
        for (s = 0; s < SOURCES; s++)
            for (t = 0; t < cfg.ntargets[s]; t++) {
                const int k = cfg.targets[s][t];
                if (k >= KEY_CNT)
                    continue;
                if (k >= BTN_MISC && k < KEY_OK)
                    ptr[k] = 1;
                else
                    kb[k] = 1;
            }
        o.keyboard = uinput_create("wiipointer keyboard", kb, 0);
        o.pointer = uinput_create("wiipointer pointer", ptr, 1);
        if (o.keyboard < 0 || o.pointer < 0) {
            fprintf(stderr, "cannot create virtual devices through /dev/uinput (%s); "
                            "it needs write access to /dev/uinput\n", strerror(errno));
            return 1;
        }
#ifndef WITH_X11
        if (cfg.output != OUT_UINPUT)
            fprintf(stderr, "built without X11: output = uinput\n");
#endif
    }

    memset(&opt, 0, sizeof opt);
    opt.address = cfg.address[0] ? cfg.address : NULL;
    opt.grab = cfg.grab && !o.print;
    remote = wpl_open(&settings, &opt);
    if (!remote) {
        perror("wiipointer-mouse");
        return 1;
    }
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGHUP, on_signal);
    signal(SIGCHLD, SIG_IGN); /* commands are not waited for */
    fprintf(stderr, "waiting for a Wii Remote (press 1 and 2, or the red sync button)\n");

    while (!quit) {
        wp_event ev[16];
        int n, s, t, changed = 0, x = 0, y = 0;

        wpl_wait(remote, cfg.pause_file[0] ? 50 : 100);
        /* another program (an in-game menu, say) wants the remote for a while */
        if (cfg.pause_file[0] && wpl_now() >= next_pause_check) {
            const int now_paused = access(cfg.pause_file, F_OK) == 0;
            next_pause_check = wpl_now() + 0.05;
            if (now_paused != paused) {
                paused = now_paused;
                fprintf(stderr, paused ? "paused\n" : "resumed\n");
                if (paused)
                    memset(want, 0, sizeof want), set_keys(&o, want);
                wpl_set_grab(remote, !paused && cfg.grab && !o.print);
                changed = 1;
            }
        }
        while ((n = wpl_poll(remote, ev, 16)) > 0) {
            for (i = 0; i < n; i++) {
                switch (ev[i].type) {
                case WP_EVENT_CONNECTED:
                    fprintf(stderr, "connected: %s\n", wpl_address(remote));
                    if (*wpl_problem(remote))
                        fprintf(stderr, "note: %s\n", wpl_problem(remote));
                    break;
                case WP_EVENT_DISCONNECTED:
                    fprintf(stderr, "disconnected\n");
                    break;
                case WP_EVENT_NUNCHUK_ATTACHED:
                    fprintf(stderr, "Nunchuk attached\n");
                    break;
                case WP_EVENT_NUNCHUK_DETACHED:
                    fprintf(stderr, "Nunchuk detached\n");
                    break;
                case WP_EVENT_MOTIONPLUS_ATTACHED:
                case WP_EVENT_MOTIONPLUS_DETACHED:
                    break;
                case WP_EVENT_PRESSED:
                case WP_EVENT_RELEASED:
                    src_down[ev[i].button] = ev[i].type == WP_EVENT_PRESSED;
                    if (o.print)
                        printf("%s %s\n", wp_button_name(ev[i].button),
                               ev[i].type == WP_EVENT_PRESSED ? "pressed" : "released");
                    changed = 1;
                    if (ev[i].type == WP_EVENT_PRESSED && !paused && cfg.commands[ev[i].button]) {
                        if (o.print)
                            printf("run: %s\n", cfg.commands[ev[i].button]);
                        else
                            run_command(cfg.commands[ev[i].button]);
                    }
                    if (ev[i].type == WP_EVENT_PRESSED && !paused)
                        for (t = 0; t < cfg.ntargets[ev[i].button]; t++) {
                            const int a = cfg.targets[ev[i].button][t];
                            wp_vec2 c;
                            if (a == ACTION_RECENTRE && wp_current_centre(wpl_tracker(remote), &c)) {
                                wp_set_centre(wpl_tracker(remote), c);
                                fprintf(stderr, "centre = %.4f, %.4f\n", c.x, c.y);
                            } else if (a == ACTION_CENTRE_RESET) {
                                wp_set_centre(wpl_tracker(remote), settings.centre);
                            }
                        }
                    break;
                }
            }
        }
        /* the Nunchuk's stick as four buttons, with hysteresis */
        if (wpl_nunchuk(remote, &x, &y)) {
            x -= cfg.stick_x0;
            y -= cfg.stick_y0;
        } else {
            x = y = 0;
        }
        {
            const int v[4] = {y, -y, -x, x};
            for (s = 0; s < 4; s++) {
                const int down = v[s] > (stick[s] ? cfg.release : cfg.press);
                if (down != stick[s]) {
                    stick[s] = down;
                    src_down[STICK_UP + s] = down;
                    changed = 1;
                }
            }
        }
        if (changed && !paused) {
            memset(want, 0, sizeof want);
            for (s = 0; s < SOURCES; s++)
                if (src_down[s])
                    for (t = 0; t < cfg.ntargets[s]; t++)
                        if (cfg.targets[s][t] < KEY_CNT)
                            want[cfg.targets[s][t]] = 1;
            set_keys(&o, want);
        }
        if (wpl_connected(remote)) {
            const wp_output *p = wpl_pointer(remote);
            if (!paused)
                point(&o, &cfg, p);
            if (o.print && wpl_now() >= next_print) {
                next_print = wpl_now() + 0.1;
                printf("status %2d  pos %+.3f %+.3f  dist %.2f m  roll %+4.0f deg  screen %.3f %.3f\n",
                       p->status, p->pos.x, p->pos.y, p->dist,
                       atan2f(p->roll.y, p->roll.x) * 57.29578f, o.last_x / 65535.0, o.last_y / 65535.0);
            }
        }
        fflush(stdout);
    }

    memset(want, 0, sizeof want);
    set_keys(&o, want);
    wpl_close(remote);
    if (o.keyboard >= 0) {
        ioctl(o.keyboard, UI_DEV_DESTROY);
        close(o.keyboard);
    }
    if (o.pointer >= 0) {
        ioctl(o.pointer, UI_DEV_DESTROY);
        close(o.pointer);
    }
#ifdef WITH_X11
    if (o.x11.dpy)
        XCloseDisplay(o.x11.dpy);
#endif
    return 0;
}
