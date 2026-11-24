/* hle_vita_pad.h - the Vita's controls as the game's DualShock 2 (port 0): hle_vita_pad.c */
#ifndef HLE_VITA_PAD_H
#define HLE_VITA_PAD_H

/* an args.txt option of the input (--pad, --input, --no-live-pad, --pad-map, --deadzone, --stick-mode): 1 when
   argv[*i] was one (*i then points at its last word) */
int hle_vita_pad_arg(int argc, char **argv, int *i);
/* after the options: the input mode decided, sampling started, the mapping in the log; returns 1 when the Vita's own
   controls are read (live or mix) */
int hle_vita_pad_setup(void);

/* the options line for a recording's header (--record-session) */
void hle_vita_pad_set_args(const char *line);

#endif
