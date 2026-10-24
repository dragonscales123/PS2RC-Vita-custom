/* hle_vita_netlog.h - the opt-in live log stream of the Vita build to a PC (args.txt --netlog IP:PORT):
   hle_vita_netlog.c (the protocol is described there) */
#ifndef HLE_VITA_NETLOG_H
#define HLE_VITA_NETLOG_H

#include <stddef.h>

extern int hle_vita_netlog_on;                 /* 1 once the stream is set up (never without --netlog) */
extern volatile unsigned hle_vita_heap_kb;     /* the heap in use, KB (status_update, once a second) */
unsigned hle_vita_free_main_kb(void);          /* main memory free outside the heap, KB (hle_vita.c; a system call) */

/* an args.txt option: 1 when argv[*i] was --netlog (*i then points at its value) */
int hle_vita_netlog_arg(int argc, char **argv, int *i);
/* after the options and the build line: with --netlog, the network module, the ring and the sender thread */
void hle_vita_netlog_start(const char *build_id);
/* a copy of the run.log stream (hle_plat_log_write, under the log lock): into the ring, or dropped and counted */
void hle_vita_netlog_put(const char *s, size_t n);
/* a file of the data folder (a name in it, no folders) to send as a FILE block when the sender gets to it */
void hle_vita_netlog_file(const char *name);
/* once a second on the emulator's thread (status_update): the sender's news into run.log */
void hle_vita_netlog_poll(void);
/* at the end of the run: queue `last_file` (may be NULL), send what is left, BYE; waits at most wait_ms */
void hle_vita_netlog_finish(const char *last_file, unsigned wait_ms);

#endif
