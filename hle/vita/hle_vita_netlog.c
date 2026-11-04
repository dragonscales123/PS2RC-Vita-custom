/* hle_vita_netlog.c - the opt-in live log stream of the Vita build to a PC: args.txt --netlog IP:PORT.
 *
 * Without --netlog nothing here runs: no network module, no thread, no memory; hle_plat_log_write tests one int.
 * With it: the SceNet module (a NETLOG_POOL byte pool from the heap), a RING_BYTES ring and one thread,
 * "ps2rc_netlog" (priority NETLOG_PRIO, below the emulator's threads; cores 1-2, never core 0: the EE thread's), that
 *   - connects to the PC over TCP (non-blocking, again every 2 s while it fails, and after a disconnect),
 *   - sends a hello line, then the run.log stream: every write to run.log is also copied into the ring by its writer
 *     (under the log lock; a full ring drops that write and counts it, never waits) and the thread drains it,
 *   - once a second a heartbeat line, made on this thread from the emulator's counters, so that it keeps coming when
 *     the game's thread hangs (then frame and loop address stand still, and fstall / wstall count the seconds),
 *   - the files the run writes with hle_plat_write_file (VU1 images, prof.bin...) as they are written, and at the
 *     end the --record-input file.
 * run.log on the memory card is written exactly as without --netlog (this is a copy).
 *
 * Protocol (TCP, the Vita connects to the PC; text lines end with \n, ASCII):
 *   HELLO ps2rc-netlog 1 build=<build id> pack=<pack name>      the first line of every connection
 *   <any line of run.log, as written>
 *   HB t=<real s> clk=<hh:mm:ss Vita local> frame=<vblanks> vbl=<vblanks in the last second> speed=<% last second>
 *      whole=<% whole run> vt=<game s> where=<hle_where: last loop back-edge, hex> fstall=<s frame unchanged>
 *      wstall=<s where unchanged> heap=<KB> mainfree=<KB: system main memory free, outside the heap> pads=<pad reads last second> ring=<bytes waiting> drop=<writes dropped>
 *      [pack fields]                                            once a second while connected
 *   NETLOG <text>                                               the sender's own notes (e.g. a gap: writes dropped)
 *   FILE <name> <size>\n then exactly <size> raw bytes           a file (name: no blanks, no slashes)
 *   BYE drops=<n>                                               the run ended cleanly; the Vita closes
 * A text line from the sender, an HB line or a FILE block is only put between two whole log lines. Log lines that
 * arrive while not connected wait in the ring (the oldest kept; when it is full, newer ones are dropped and counted).
 */
#include <psp2/io/fcntl.h>
#include <psp2/kernel/processmgr.h>
#include <psp2/kernel/threadmgr.h>
#include <psp2/net/net.h>
#include <psp2/net/netctl.h>
#include <psp2/rtc.h>
#include <psp2/sysmodule.h>
#include <malloc.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hle.h"
#include "hle_vita_netlog.h"

#ifndef VITA_DATA_DIR
#define VITA_DATA_DIR "ux0:data/ps2rc/" HLE_PACK_NAME
#endif

#define NETLOG_POOL   (256u << 10)            /* sceNetInit's memory: one TCP socket */
#define RING_BYTES    (64u << 10)             /* a power of two */
#define OUT_BYTES     8192u                   /* what one send step holds */
#define NETLOG_PRIO   0xB0                    /* user priorities 64 (high) .. 191 (low); the emulator's are the default */
#define NETLOG_STACK  (32u << 10)
#define MAX_QFILES    64
#define RETRY_US      2000000u

int hle_vita_netlog_on;
volatile unsigned hle_vita_heap_kb;
extern unsigned hle_vita_pad_reads;
extern int hle_pack_netlog_hb(char *buf, unsigned n, unsigned dt_us) __attribute__((weak));   /* pack fields */

static char host[64], build[160];
static unsigned port;
static SceNetInAddr addr;

/* the ring: writers under the log lock (hle_plat_log_write), one reader (the thread) */
static char *ring;
static volatile uint32_t r_head, r_tail;
static volatile uint32_t drops, drop_bytes;

/* files to send: any thread queues, the thread takes (a kernel mutex: it sleeps, no priority inversion) */
static char fq[MAX_QFILES][96];
static int fq_n;
static unsigned fq_lost;
static SceUID fq_mtx = -1;

/* the thread */
static char *out;
static uint32_t out_n, out_off;
static int sock = -1;
static SceUID file_fd = -1;
static char file_name[96];                    /* the file being sent (queued again after a disconnect) */
static uint32_t file_left;
static volatile int exiting, done, ever_connected;
static unsigned connects;
/* its news for run.log: written by the thread, logged by the emulator's thread (hle_vita_netlog_poll) - the thread
   itself never takes the log lock, which a higher-priority thread on its core could then spin on forever */
static char news[192];
static volatile unsigned news_seq;
static unsigned news_logged;

static uint64_t now_us(void) { return (uint64_t)(hle_host_seconds() * 1e6); }
static void note(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void note(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(news, sizeof news, fmt, ap);
    va_end(ap);
    __sync_synchronize();
    news_seq++;
}
void hle_vita_netlog_poll(void)
{
    if (!hle_vita_netlog_on || news_seq == news_logged) return;
    news_logged = news_seq;
    __sync_synchronize();
    LOG("netlog: %s\n", news);
}

/* ------------------------------------------------------------------ the writers' side */
void hle_vita_netlog_put(const char *s, size_t n)
{
    uint32_t h = r_head, t = __atomic_load_n(&r_tail, __ATOMIC_ACQUIRE);
    if (!ring || exiting > 1) return;
    if (n > RING_BYTES - (h - t)) { drops++; drop_bytes += (uint32_t)n; return; }
    uint32_t o = h & (RING_BYTES - 1), k = RING_BYTES - o;
    if (k > n) k = (uint32_t)n;
    memcpy(ring + o, s, k);
    memcpy(ring, s + k, n - k);
    __atomic_store_n(&r_head, h + (uint32_t)n, __ATOMIC_RELEASE);
}

void hle_vita_netlog_file(const char *name)
{
    if (!hle_vita_netlog_on || !name || !*name || strlen(name) >= sizeof fq[0] || strchr(name, '/')) return;
    sceKernelLockMutex(fq_mtx, 1, NULL);
    if (fq_n < MAX_QFILES) snprintf(fq[fq_n++], sizeof fq[0], "%s", name);
    else fq_lost++;
    sceKernelUnlockMutex(fq_mtx, 1);
}

int hle_vita_netlog_arg(int argc, char **argv, int *i)
{
    if (strcmp(argv[*i], "--netlog") || *i + 1 >= argc) return 0;
    const char *v = argv[++*i], *c = strrchr(v, ':');
    unsigned p = c ? (unsigned)strtoul(c + 1, NULL, 10) : 0;
    if (!c || c == v || (size_t)(c - v) >= sizeof host || !p || p > 65535) {
        LOG("args.txt: --netlog %s: not IP:PORT (ignored)\n", v);
        return 1;
    }
    memcpy(host, v, (size_t)(c - v));
    host[c - v] = 0;
    port = p;
    return 1;
}

/* ------------------------------------------------------------------ the thread */
static void disconnect(const char *why, int err)
{
    if (sock >= 0) sceNetSocketClose(sock);
    sock = -1;
    out_n = out_off = 0;                       /* a line or a block cut short: the PC drops the partial session */
    if (file_fd >= 0) { sceIoClose(file_fd); file_fd = -1; hle_vita_netlog_file(file_name); }
    note("disconnected (%s, %08x)", why, (unsigned)err);
}

static int try_connect(void)
{
    int st = 0;
    if (sceNetCtlInetGetState(&st) >= 0 && st != SCE_NETCTL_STATE_CONNECTED) {   /* no Wi-Fi (yet) */
        static int told;
        if (!told++) note("Wi-Fi not connected (state %d); waiting for it", st);
        return 0;
    }
    int s = sceNetSocket("ps2rc_netlog", SCE_NET_AF_INET, SCE_NET_SOCK_STREAM, 0);
    if (s < 0) { note("socket failed (%08x)", (unsigned)s); return 0; }
    int one = 1;
    sceNetSetsockopt(s, SCE_NET_SOL_SOCKET, SCE_NET_SO_NBIO, &one, sizeof one);
    sceNetSetsockopt(s, SCE_NET_IPPROTO_TCP, SCE_NET_TCP_NODELAY, &one, sizeof one);
    SceNetSockaddrIn a;
    memset(&a, 0, sizeof a);
    a.sin_len = sizeof a;
    a.sin_family = SCE_NET_AF_INET;
    a.sin_port = sceNetHtons((unsigned short)port);
    a.sin_addr = addr;
    int r = sceNetConnect(s, (const SceNetSockaddr *)&a, sizeof a);
    for (int k = 0; r < 0 && k < 15; k++) {    /* in progress: ask again (EISCONN once up), at most 1.5 s */
        if (r == (int)SCE_NET_ERROR_EISCONN) { r = 0; break; }
        if (r != (int)SCE_NET_ERROR_EINPROGRESS && r != (int)SCE_NET_ERROR_EALREADY) break;
        sceKernelDelayThread(100000);
        r = sceNetConnect(s, (const SceNetSockaddr *)&a, sizeof a);
        if (r == (int)SCE_NET_ERROR_EISCONN) r = 0;
    }
    if (r < 0) {
        sceNetSocketClose(s);
        static int last_err;
        if (r != last_err) note("cannot connect to %s:%u (%08x); again every 2 s", host, port, (unsigned)r);
        last_err = r;
        return 0;
    }
    sock = s;
    connects++;
    ever_connected = 1;
    out_off = 0;
    out_n = (uint32_t)snprintf(out, OUT_BYTES, "HELLO ps2rc-netlog 1 build=%s pack=%s\n", build, HLE_PACK_NAME);
    note("connected to %s:%u (connection %u)", host, port, connects);
    return 1;
}

/* out to the socket: 1 all sent, 0 the socket is full (later), -1 broken */
static int send_out(void)
{
    while (out_off < out_n) {
        int r = sceNetSend(sock, out + out_off, out_n - out_off, 0);
        if (r > 0) { out_off += (uint32_t)r; continue; }
        if (r == (int)SCE_NET_ERROR_EAGAIN || r == 0) return 0;
        disconnect("send", r);
        return -1;
    }
    out_n = out_off = 0;
    return 1;
}

/* the ring into out, up to the last whole line (all of it when no line ends in OUT_BYTES, or at the end) */
static int take_ring(void)
{
    uint32_t t = r_tail, h = __atomic_load_n(&r_head, __ATOMIC_ACQUIRE), n = h - t;
    if (!n) return 0;
    if (n > OUT_BYTES) n = OUT_BYTES;
    for (uint32_t k = 0; k < n; k++) out[k] = ring[(t + k) & (RING_BYTES - 1)];
    uint32_t m = n;
    while (m && out[m - 1] != '\n') m--;
    if (!m) {
        if (n < OUT_BYTES && !exiting) return 0;   /* a line still being written */
        m = n;
    }
    out_n = m;
    out_off = 0;
    __atomic_store_n(&r_tail, t + m, __ATOMIC_RELEASE);
    return 1;
}

static uint64_t read64(const uint64_t *p)   /* another thread's counter: no torn value */
{
    uint64_t a = *(volatile const uint64_t *)p, b;
    for (int k = 0; k < 4 && a != (b = *(volatile const uint64_t *)p); k++) a = b;
    return a;
}

/* the heartbeat: integers only (no float formatting: newlib may take the heap's lock for it, and the game's thread
   may be stuck holding it) */
static void make_hb(uint64_t us)
{
    static uint64_t l_us, l_vt, l_fr, s_fr = ~0ull;
    static uint32_t l_where, f_since, w_since;
    static unsigned l_pads, l_where_set;
    uint64_t vt = read64(&hle_vtime), fr = read64(&hle_frame);
    uint32_t where = hle_where;
    unsigned pads = hle_vita_pad_reads;
    uint32_t dt = l_us ? (uint32_t)(us - l_us) : 0;
    if (fr != s_fr) { s_fr = fr; f_since = (uint32_t)(us / 1000000u); }
    if (!l_where_set || where != l_where) { l_where = where; l_where_set = 1; w_since = (uint32_t)(us / 1000000u); }
    unsigned speed = dt ? (unsigned)((vt - l_vt) / (EE_HZ / 1000u) * 1000000ull / dt) : 0;   /* per mille */
    unsigned whole = us ? (unsigned)(vt / (EE_HZ / 1000u) * 1000000ull / us) : 0;
    unsigned vbl10 = dt ? (unsigned)((fr - l_fr) * 10000000ull / dt) : 0;
    uint64_t vt_ms = vt / (EE_HZ / 1000u);
    SceDateTime clk;
    memset(&clk, 0, sizeof clk);
    sceRtcGetCurrentClockLocalTime(&clk);
    uint32_t waiting = __atomic_load_n(&r_head, __ATOMIC_ACQUIRE) - r_tail;
    int o = snprintf(out, OUT_BYTES,
                     "HB t=%u.%u clk=%02u:%02u:%02u frame=%llu vbl=%u.%u speed=%u.%u%% whole=%u.%u%% vt=%llu.%03u "
                     "where=%08x fstall=%u wstall=%u heap=%uK mainfree=%uK pads=%u ring=%u drop=%u",
                     (unsigned)(us / 1000000u), (unsigned)(us / 100000u % 10u), clk.hour, clk.minute, clk.second,
                     (unsigned long long)fr, vbl10 / 10, vbl10 % 10, speed / 10, speed % 10, whole / 10, whole % 10,
                     (unsigned long long)(vt_ms / 1000u), (unsigned)(vt_ms % 1000u), (unsigned)where,
                     (unsigned)(us / 1000000u) - f_since, (unsigned)(us / 1000000u) - w_since, hle_vita_heap_kb,
                     hle_vita_free_main_kb(), pads - l_pads, (unsigned)waiting, (unsigned)drops);
    if (o < 0) o = 0;
    if (hle_pack_netlog_hb && o < (int)OUT_BYTES - 512) {
        out[o++] = ' ';
        int p = hle_pack_netlog_hb(out + o, OUT_BYTES - 2 - (unsigned)o, dt);
        if (p > 0 && p < (int)OUT_BYTES - 2 - o) o += p;
        else o--;
    }
    out[o++] = '\n';
    out_n = (uint32_t)o;
    out_off = 0;
    l_us = us, l_vt = vt, l_fr = fr, l_pads = pads;
}

/* the next queued file: its header into out; the bytes follow (fill_file) */
static int start_file(void)
{
    char name[96];
    sceKernelLockMutex(fq_mtx, 1, NULL);
    int have = fq_n > 0;
    if (have) {
        memcpy(name, fq[0], sizeof name);
        memmove(fq[0], fq[1], (size_t)(fq_n - 1) * sizeof fq[0]);
        fq_n--;
    }
    sceKernelUnlockMutex(fq_mtx, 1);
    if (!have) return 0;
    char path[200];
    snprintf(path, sizeof path, VITA_DATA_DIR "/%s", name);
    SceUID fd = sceIoOpen(path, SCE_O_RDONLY, 0);
    SceOff size = fd >= 0 ? sceIoLseek(fd, 0, SCE_SEEK_END) : -1;
    if (fd < 0 || size < 0 || size > 0x7FFFFFFF) {
        if (fd >= 0) sceIoClose(fd);
        out_n = (uint32_t)snprintf(out, OUT_BYTES, "NETLOG cannot read %s (%08x)\n", name, (unsigned)fd);
        out_off = 0;
        return 1;
    }
    sceIoLseek(fd, 0, SCE_SEEK_SET);
    for (char *c = name; *c; c++) if (*c == ' ' || *c == '\t' || *c == '\n') *c = '_';
    out_n = (uint32_t)snprintf(out, OUT_BYTES, "FILE %s %u\n", name, (unsigned)size);
    out_off = 0;
    file_fd = fd;
    memcpy(file_name, name, sizeof file_name);
    file_left = (uint32_t)size;
    if (!file_left) { sceIoClose(fd); file_fd = -1; }
    return 1;
}
static void fill_file(void)
{
    uint32_t n = file_left < OUT_BYTES ? file_left : OUT_BYTES;
    int r = sceIoRead(file_fd, out, n);
    if (r < 0) r = 0;
    if ((uint32_t)r < n) memset(out + r, 0, n - (uint32_t)r);   /* shorter than its size said: the block stays whole */
    out_n = n;
    out_off = 0;
    file_left -= n;
    if (!file_left) { sceIoClose(file_fd); file_fd = -1; }
}

static int netlog_thread(SceSize args, void *argp)
{
    (void)args; (void)argp;
    uint64_t last_try = 0, last_hb = 0;
    unsigned drops_told = 0, lost_told = 0;
    int try_now = 1;
    while (!done) {
        uint64_t us = now_us();
        if (sock < 0) {
            if (exiting && (!ever_connected || exiting > 1)) { done = 1; break; }
            if (try_now || us - last_try >= RETRY_US) {
                try_now = 0;
                last_try = us;
                if (try_connect()) last_hb = 0;
            }
            if (sock < 0) { sceKernelDelayThread(50000); continue; }
        }
        for (int step = 0; step < 32 && sock >= 0; step++) {
            int r = send_out();
            if (r <= 0) break;                    /* the socket is full, or broken */
            us = now_us();
            if (file_fd >= 0) fill_file();
            else if (!last_hb || us - last_hb >= 1000000u) { make_hb(us); last_hb = us; }
            else if (drops != drops_told || fq_lost != lost_told) {
                unsigned d = drops, l = fq_lost;
                out_n = (uint32_t)snprintf(out, OUT_BYTES, "NETLOG gap: %u log writes (%u bytes) dropped so far, %u "
                                           "files not queued\n", d, (unsigned)drop_bytes, l);
                out_off = 0;
                drops_told = d, lost_told = l;
            }
            else if (start_file()) ;
            else if (take_ring()) ;
            else if (exiting) {                   /* all sent: the end */
                out_n = (uint32_t)snprintf(out, OUT_BYTES, "BYE drops=%u\n", (unsigned)drops);
                out_off = 0;
                for (int k = 0; k < 100 && sock >= 0 && send_out() == 0; k++) sceKernelDelayThread(10000);
                if (sock >= 0) sceNetSocketClose(sock);
                sock = -1;
                done = 1;
                break;
            }
            else break;
        }
        if (sock < 0 && !done) { last_try = now_us(); continue; }   /* broken: wait RETRY_US, then again */
        sceKernelDelayThread(10000);
    }
    return 0;
}

/* ------------------------------------------------------------------ setup and end */
void hle_vita_netlog_start(const char *build_id)
{
    if (!host[0]) return;
    snprintf(build, sizeof build, "%s", build_id);
    for (char *c = build; *c; c++) if (*c == ' ') *c = '_';
    int r = sceSysmoduleLoadModule(SCE_SYSMODULE_NET);
    if (r < 0) { LOG("netlog: the net module did not load (%08x); off\n", (unsigned)r); return; }
    /* (SceNet's functions, sceNetInetPton too, only after its module is loaded: before, the call crashed the run) */
    if (sceNetInetPton(SCE_NET_AF_INET, host, &addr) != 1) { LOG("netlog: %s is not an IPv4 address; off\n", host); return; }
    void *pool = memalign(64, NETLOG_POOL);
    ring = malloc(RING_BYTES);
    out = malloc(OUT_BYTES);
    if (!pool || !ring || !out) { LOG("netlog: no memory; off\n"); free(pool); free(ring); free(out); ring = out = NULL; return; }
    SceNetInitParam p;
    p.memory = pool;
    p.size = (int)NETLOG_POOL;
    p.flags = 0;
    r = sceNetInit(&p);
    if (r < 0 && r != (int)SCE_NET_ERROR_EBUSY) { LOG("netlog: sceNetInit failed (%08x); off\n", (unsigned)r); return; }
    int rc = sceNetCtlInit();
    fq_mtx = sceKernelCreateMutex("ps2rc_netlog_q", 0, 0, NULL);
    SceUID th = sceKernelCreateThread("ps2rc_netlog", netlog_thread, NETLOG_PRIO, NETLOG_STACK, 0,
                                      SCE_KERNEL_CPU_MASK_USER_1 | SCE_KERNEL_CPU_MASK_USER_2, NULL);
    { void hle_vita_thr_note(const char *, SceUID); hle_vita_thr_note("netlog", th); }
    if (fq_mtx < 0 || th < 0) {
        LOG("netlog: thread / mutex not created (%08x %08x); off\n", (unsigned)th, (unsigned)fq_mtx);
        return;
    }
    hle_vita_netlog_on = 1;                    /* from here run.log's writes are copied */
    LOG("netlog: to %s:%u; SceNet pool %u KB, ring %u KB, thread priority %d on cores 1-2%s\n", host, port,
        NETLOG_POOL >> 10, RING_BYTES >> 10, NETLOG_PRIO, rc < 0 && rc != (int)SCE_NET_ERROR_EBUSY ? " (netctl init "
        "failed: no Wi-Fi state check)" : "");
    sceKernelStartThread(th, 0, NULL);
}

void hle_vita_netlog_finish(const char *last_file, unsigned wait_ms)
{
    if (!hle_vita_netlog_on || exiting) return;
    if (last_file) hle_vita_netlog_file(last_file);
    exiting = 1;
    /* never connected: nothing waits (the thread stops); disconnected: it tries again until wait_ms */
    for (unsigned w = 0; !done && w < wait_ms; w += 20) sceKernelDelayThread(20000);
    exiting = 2;                               /* still not done: whatever is left is dropped */
    for (unsigned w = 0; !done && w < 200; w += 20) sceKernelDelayThread(20000);
}
