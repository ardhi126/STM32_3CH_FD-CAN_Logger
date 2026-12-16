/*
 * canlog2csv - fast CLI converter for CAN Logger .BIN files
 *
 * Output formats:
 *   - CSV  : SavvyCAN native CSV format (version 2)
 *   - ASC  : Vector CANalyzer/CANoe ASCII log (also read by SavvyCAN,
 *            python-can, canmatrix, ...)
 *
 * Compact v2/v3 use a 16-byte header followed by records containing
 * 16 bytes of metadata and only the payload bytes actually used.
 *
 * Legacy record layout (packed, little-endian, 80 bytes):
 *   offset  size  field
 *   0       8     timestamp_us   FDCAN hardware RX timestamp (1 us at
 *                                  1 Mbit/s) anchored to the SysTick ms
 *                                  boundary, relative to the start of the
 *                                  logging session (0 at button press)
 *   8       4     id             arbitration ID (standard / extended)
 *   12      1     dlc            payload byte count (0..64)
 *   13      1     bus_id         1, 2 or 3 (source FDCAN)
 *   14      1     brs            FD bit-rate-switch flag (0/1)
 *   15      64    data           CAN FD payload
 *   79      1     is_rtr         remote frame flag
 *
 * Build (Linux/macOS):  make
 * Build (Windows):      build.bat        (needs MinGW gcc on PATH)
 */

#define _FILE_OFFSET_BITS 64
#define _GNU_SOURCE
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#ifdef _WIN32
#include <windows.h>
#include <io.h>
#include <fcntl.h>
#else
#include <time.h>
#include <sys/time.h>
#endif

#define REC_SIZE   80u
#define TS_OFF     0u
#define ID_OFF     8u
#define DLC_OFF    12u
#define BUS_OFF    13u
#define BRS_OFF    14u
#define DATA_OFF   15u
#define RTR_OFF    79u
#define COMPACT_HEADER_SIZE 16u
#define COMPACT_RECORD_HEADER_SIZE 16u

static const unsigned char COMPACT_MAGIC_PREFIX[7] = {
    'C', 'A', 'N', 'L', 'O', 'G', 'V'
};

#define IN_BUF     (4u * 1024u * 1024u)
#define OUT_BUF    (4u * 1024u * 1024u)
#define MAX_DLC    64u
#define TWO_POW_53 9007199254740992ULL   /* every integer <= this is exact in double */

static const char HEX_U[] = "0123456789ABCDEF";

/* ------------------------------------------------------------------ */
/* fast formatting helpers (no printf, no 64-bit division in the loop) */
/* ------------------------------------------------------------------ */

static inline char *put_u32(char *o, uint32_t v)
{
    char tmp[10];
    int n = 0;
    do {
        tmp[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    } while (v);
    while (n > 0)
        *o++ = tmp[--n];
    return o;
}

/* zero-padded 32-bit decimal */
static inline char *put_u32_pad(char *o, uint32_t v, int width)
{
    char tmp[10];
    int n = 0;
    do {
        tmp[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    } while (v);
    while (n < width)
        tmp[n++] = '0';
    while (n > 0)
        *o++ = tmp[--n];
    return o;
}

/*
 * 64-bit decimal. Values <= 2^53 (all realistic timestamps) go through a
 * double split into two 32-bit chunks - that keeps the hot loop free of
 * __udivdi3/__umoddi3 software-division calls, which dominate the runtime
 * of a naive implementation on 32-bit builds. The result is fixed up with
 * integer arithmetic, so the output is always exact.
 */
static inline char *put_u64(char *o, uint64_t v)
{
    if (v <= 0xFFFFFFFFu)
        return put_u32(o, (uint32_t)v);      /* cheap path: bus, dlc, small times */

    if (v <= TWO_POW_53) {
        uint64_t q = (uint64_t)((double)v / 1e9);
        uint64_t p = q * 1000000000ULL;
        if (p > v) {
            q -= 1;
            p -= 1000000000ULL;
        } else if (p + 1000000000ULL <= v) {
            q += 1;
            p += 1000000000ULL;
        }
        if (q != 0) {
            o = put_u32(o, (uint32_t)q);
            o = put_u32_pad(o, (uint32_t)(v - p), 9);
        } else {
            o = put_u32(o, (uint32_t)v);
        }
        return o;
    }
    /* extremely rare fallback: plain 64-bit digit loop */
    {
        char tmp[24];
        int n = 0;
        do {
            tmp[n++] = (char)('0' + (v % 10u));
            v /= 10u;
        } while (v);
        while (n > 0)
            *o++ = tmp[--n];
    }
    return o;
}

/* fixed-width lowercase/upper hex (zero padded) */
static inline char *put_hex(char *o, uint32_t v, int digits, const char *set)
{
    for (int i = (digits - 1) * 4; i >= 0; i -= 4)
        *o++ = set[(v >> i) & 0xFu];
    return o;
}

/* split a microsecond value into whole seconds + 6-digit fraction */
static inline void split_time(uint64_t us, uint64_t *sec, uint32_t *frac)
{
    if (us <= TWO_POW_53) {
        uint64_t s = (uint64_t)((double)us / 1e6);
        uint64_t p = s * 1000000ULL;
        if (p > us) {
            s -= 1;
            p -= 1000000ULL;
        } else if (p + 1000000ULL <= us) {
            s += 1;
            p += 1000000ULL;
        }
        *sec = s;
        *frac = (uint32_t)(us - p);
    } else {
        *sec = us / 1000000ULL;
        *frac = (uint32_t)(us % 1000000ULL);
    }
}

/* CAN FD length -> DLC code (smallest code whose length covers it) */
static inline int len2dlc(unsigned l)
{
    if (l <= 8)  return (int)l;
    if (l <= 12) return 9;
    if (l <= 16) return 10;
    if (l <= 20) return 11;
    if (l <= 24) return 12;
    if (l <= 32) return 13;
    if (l <= 48) return 14;
    return 15;
}

/* ------------------------------------------------------------------ */
/* output buffer                                                       */
/* ------------------------------------------------------------------ */

static char    *g_out;
static size_t  g_out_len;
static FILE    *g_out_fp;
static int     g_failed;

static inline void out_flush(void)
{
    if (g_out_len == 0)
        return;
    if (fwrite(g_out, 1, g_out_len, g_out_fp) != g_out_len)
        g_failed = 1;
    g_out_len = 0;
}

static inline char *out_room(size_t n)
{
    if (g_out_len + n > OUT_BUF)
        out_flush();
    return g_out + g_out_len;
}

static inline void out_commit(size_t n)
{
    g_out_len += n;
    if (g_out_len >= OUT_BUF)
        out_flush();
}

/* ------------------------------------------------------------------ */
/* options                                                             */
/* ------------------------------------------------------------------ */

enum { FMT_CSV = 0, FMT_ASC = 1 };

static int      g_fmt = FMT_ASC;
static int      g_quiet;
static int      g_header = 1;
static int      g_bus_filter = -1;   /* -1 = all buses */
static int      g_force_fd;          /* ASC: all frames as CAN FD lines */
static int      g_brs;               /* ASC: force BRS=1 on FD frames (else use the record's flag) */
static int      g_raw_time;          /* ASC: device timestamps, not 0-based */

/* monotonic seconds */
static double now_sec(void)
{
#ifdef _WIN32
    static LARGE_INTEGER freq;
    LARGE_INTEGER cnt;
    if (freq.QuadPart == 0)
        QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&cnt);
    return (double)cnt.QuadPart / (double)freq.QuadPart;
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec / 1e9;
#endif
}

static void usage(FILE *fp, const char *prog)
{
    fprintf(fp,
        "Usage: %s [options] <file.bin>\n"
        "\n"
        "Convert a CAN Logger .BIN capture (legacy or compact v2/v3) to CSV or\n"
        "Vector ASC (readable by CANoe / CANalyzer, SavvyCAN, python-can).\n"
        "\n"
        "Options:\n"
        "  -o FILE     write to FILE (default: replace input .BIN with .ASC;\n"
        "              stdin/stdout use stdout)\n"
        "  -f FMT      output format: csv | asc  (default: asc; .csv output\n"
        "              extension selects csv)\n"
        "  -b BUS      only records with this bus_id (1..3)\n"
        "  -H          CSV: omit header (SavvyCAN cannot read headerless output)\n"
        "  -q          quiet: no summary on stderr\n"
        "  --fd        ASC: write every frame as a CAN FD line\n"
        "              (default: FD frames are those with >8 bytes or BRS set)\n"
        "  --brs       ASC: force BRS = 1 on FD frames (default: use the\n"
        "              BRS flag recorded in each frame)\n"
        "  --raw-time  ASC: keep device timestamps instead of starting at 0.0\n"
        "  -h          show this help\n"
        "\n"
        "CSV columns: SavvyCAN native version 2 (Time Stamp,ID,Extended,Dir,Bus,LEN,D1...)\n"
        "  timestamps are microseconds; CAN FD rows include an FD / FD+BRS flag\n"
        "\n"
        "ASC notes: all frames are logged as received (Rx), bus_id -> channel,\n"
        "  ESI is unknown from the logger and defaults to 0, RTR frames are\n"
        "  written with DLC 0 so that every reader accepts the file.\n",
        prog);
}

static int streq_ci_ext(const char *path, const char *ext)
{
    size_t pl = strlen(path), el = strlen(ext);
    if (pl < el)
        return 0;
    const char *p = path + (pl - el);
    for (size_t i = 0; i < el; i++) {
        char a = p[i], b = ext[i];
        if (a >= 'A' && a <= 'Z') a += 32;
        if (b >= 'A' && b <= 'Z') b += 32;
        if (a != b)
            return 0;
    }
    return 1;
}

/* ------------------------------------------------------------------ */
/* ASC header                                                          */
/* ------------------------------------------------------------------ */

static void write_asc_header(FILE *fp)
{
    static const char *WD[] = { "Sun","Mon","Tue","Wed","Thu","Fri","Sat" };
    static const char *MO[] = { "Jan","Feb","Mar","Apr","May","Jun",
                                "Jul","Aug","Sep","Oct","Nov","Dec" };
    char line[128];
    unsigned ms;

#ifdef _WIN32
    SYSTEMTIME st;
    GetLocalTime(&st);
    ms = st.wMilliseconds;
    snprintf(line, sizeof(line), "date %s %s %02u %02u:%02u:%02u.%03u %04u\n",
             WD[st.wDayOfWeek % 7], MO[(st.wMonth - 1) % 12], (unsigned)st.wDay,
             (unsigned)st.wHour, (unsigned)st.wMinute, (unsigned)st.wSecond,
             ms, (unsigned)st.wYear);
#else
    struct timeval tv;
    struct tm tmv;
    gettimeofday(&tv, NULL);
    localtime_r(&tv.tv_sec, &tmv);
    ms = (unsigned)(tv.tv_usec / 1000);
    snprintf(line, sizeof(line), "date %s %s %02d %02d:%02d:%02d.%03u %04d\n",
             WD[tmv.tm_wday % 7], MO[(tmv.tm_mon + 12) % 12], tmv.tm_mday,
             tmv.tm_hour, tmv.tm_min, tmv.tm_sec, ms, tmv.tm_year + 1900);
#endif

    fputs(line, fp);
    /* absolute: times are seconds since the start of the capture (0.000000),
     * the layout CANoe/SavvyCAN/python-can all accept */
    fputs("base hex  timestamps absolute\n", fp);
    fputs("no internal events logged\n", fp);
    fputs("// version 11.0.0\n", fp);
}

/* ------------------------------------------------------------------ */
/* main                                                                */
/* ------------------------------------------------------------------ */

int main(int argc, char **argv)
{
    const char *in_path = NULL;
    const char *out_path = NULL;
    char *derived_out_path = NULL;
    const char *prog = argv[0];
    int fmt_set = 0;

    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        if (strcmp(a, "-h") == 0 || strcmp(a, "--help") == 0) {
            usage(stdout, prog);
            return 0;
        } else if (strcmp(a, "-q") == 0) {
            g_quiet = 1;
        } else if (strcmp(a, "-H") == 0) {
            g_header = 0;
        } else if (strcmp(a, "--fd") == 0) {
            g_force_fd = 1;
        } else if (strcmp(a, "--brs") == 0) {
            g_brs = 1;
        } else if (strcmp(a, "--raw-time") == 0) {
            g_raw_time = 1;
        } else if (strcmp(a, "-o") == 0) {
            if (++i >= argc) { fprintf(stderr, "%s: -o needs a file\n", prog); return 2; }
            out_path = argv[i];
        } else if (strcmp(a, "-f") == 0) {
            if (++i >= argc) { fprintf(stderr, "%s: -f needs csv or asc\n", prog); return 2; }
            if (strcmp(argv[i], "asc") == 0)      g_fmt = FMT_ASC;
            else if (strcmp(argv[i], "csv") == 0) g_fmt = FMT_CSV;
            else {
                fprintf(stderr, "%s: unknown format '%s' (use csv or asc)\n", prog, argv[i]);
                return 2;
            }
            fmt_set = 1;
        } else if (strcmp(a, "-b") == 0) {
            if (++i >= argc) { fprintf(stderr, "%s: -b needs a bus id\n", prog); return 2; }
            g_bus_filter = atoi(argv[i]);
            if (g_bus_filter < 0 || g_bus_filter > 255) {
                fprintf(stderr, "%s: bad bus id '%s'\n", prog, argv[i]);
                return 2;
            }
        } else if (a[0] == '-' && a[1] != '\0') {
            fprintf(stderr, "%s: unknown option '%s'\n", prog, a);
            usage(stderr, prog);
            return 2;
        } else if (in_path == NULL) {
            in_path = a;
        } else {
            fprintf(stderr, "%s: more than one input file given\n", prog);
            return 2;
        }
    }

    if (in_path == NULL) {
        usage(stderr, prog);
        return 2;
    }

    if (out_path == NULL && strcmp(in_path, "-") != 0) {
        size_t len = strlen(in_path);
        size_t dot = len;
        for (size_t i = len; i > 0; i--) {
            char c = in_path[i - 1];
            if (c == '/' || c == '\\') {
                break;
            }
            if (c == '.') {
                dot = i - 1;
                break;
            }
        }

        size_t base_len = dot < len ? dot : len;
        derived_out_path = (char *)malloc(base_len + 5);
        if (derived_out_path == NULL) {
            fprintf(stderr, "%s: out of memory\n", prog);
            return 1;
        }
        memcpy(derived_out_path, in_path, base_len);
        memcpy(derived_out_path + base_len, ".asc", 5);
        out_path = derived_out_path;
    }

    if (!fmt_set) {
        if (out_path != NULL && streq_ci_ext(out_path, ".csv"))
            g_fmt = FMT_CSV;
        else
            g_fmt = FMT_ASC;
    }

    FILE *in_fp = strcmp(in_path, "-") == 0 ? stdin : fopen(in_path, "rb");
    if (in_fp == NULL) {
        fprintf(stderr, "%s: cannot open '%s': %s\n", prog, in_path, strerror(errno));
        return 1;
    }

    g_out_fp = stdout;
    if (out_path != NULL && strcmp(out_path, "-") != 0) {
        g_out_fp = fopen(out_path, "wb");
        if (g_out_fp == NULL) {
            fprintf(stderr, "%s: cannot open '%s': %s\n", prog, out_path, strerror(errno));
            fclose(in_fp);
            return 1;
        }
    }

#ifdef _WIN32
    /* stdin/stdout are text mode on Windows: that mangles binary records
     * (Ctrl-Z = EOF, CRLF translation), so force binary for the pipes. */
    if (in_fp == stdin)
        _setmode(_fileno(stdin), _O_BINARY);
    if (g_out_fp == stdout)
        _setmode(_fileno(stdout), _O_BINARY);
#endif

    char *in_buf = (char *)malloc(IN_BUF);
    g_out = (char *)malloc(OUT_BUF);
    if (in_buf == NULL || g_out == NULL) {
        fprintf(stderr, "%s: out of memory\n", prog);
        return 1;
    }

    size_t have = fread(in_buf, 1, COMPACT_HEADER_SIZE, in_fp);
    int compact_format = 0;
    unsigned compact_version = 0;
    if (ferror(in_fp)) {
        fprintf(stderr, "%s: read error: %s\n", prog, strerror(errno));
        if (in_fp != stdin)
            fclose(in_fp);
        if (g_out_fp != stdout)
            fclose(g_out_fp);
        free(derived_out_path);
        free(in_buf);
        free(g_out);
        return 1;
    }
    if ((have == COMPACT_HEADER_SIZE) &&
        (memcmp(in_buf, COMPACT_MAGIC_PREFIX,
                sizeof(COMPACT_MAGIC_PREFIX)) == 0)) {
        if ((in_buf[7] != '2') && (in_buf[7] != '3')) {
            fprintf(stderr, "%s: unsupported CANLOG format version '%c'\n",
                    prog, in_buf[7]);
            if (in_fp != stdin)
                fclose(in_fp);
            if (g_out_fp != stdout)
                fclose(g_out_fp);
            free(derived_out_path);
            free(in_buf);
            free(g_out);
            return 1;
        }
        compact_version = (unsigned)(in_buf[7] - '0');
        if ((in_buf[8] != (char)compact_version) || (in_buf[9] != 0u) ||
            (in_buf[10] != COMPACT_HEADER_SIZE) || (in_buf[11] != 0u) ||
            (in_buf[12] != 0u) || (in_buf[13] != 0u) ||
            (in_buf[14] != 0u) || (in_buf[15] != 0u)) {
            fprintf(stderr, "%s: unsupported or invalid CANLOG v%u header\n",
                    prog, compact_version);
            if (in_fp != stdin)
                fclose(in_fp);
            if (g_out_fp != stdout)
                fclose(g_out_fp);
            free(derived_out_path);
            free(in_buf);
            free(g_out);
            return 1;
        }
        compact_format = 1;
        have = 0;
    }

    if (g_fmt == FMT_CSV) {
        if (g_header)
            fputs("Time Stamp,ID,Extended,Dir,Bus,LEN,D1,D2,D3,D4,D5,D6,D7,D8\n",
                  g_out_fp);
    } else {
        write_asc_header(g_out_fp);
    }

    double t_start = now_sec();

    uint64_t n_records = 0;
    uint64_t n_skipped = 0;
    uint64_t ts0 = 0;
    int      have_ts0 = 0;
    uint64_t bus_count[256];
    memset(bus_count, 0, sizeof(bus_count));

    uint64_t input_offset = compact_format ? COMPACT_HEADER_SIZE : 0U;
    int input_invalid = 0;

    for (;;) {
        size_t got = fread(in_buf + have, 1, IN_BUF - have, in_fp);
        size_t avail = have + got;
        size_t consumed = 0;

        while (consumed < avail) {
            unsigned char normalized[REC_SIZE];
            const unsigned char *p;
            size_t record_size;
            int has_explicit_fd = 0;
            int record_is_fd = 0;

            if (compact_format) {
                const unsigned char *src = (const unsigned char *)in_buf + consumed;
                uint8_t dlc;
                uint8_t flags;
                uint8_t rtr;
                size_t payload_size;

                if ((avail - consumed) < COMPACT_RECORD_HEADER_SIZE)
                    break;

                dlc = src[12];
                flags = src[15];
                rtr = compact_version == 3u ? (uint8_t)(flags & 1u) : flags;
                if ((compact_version == 3u) && ((flags & 0xFCu) != 0u)) {
                    fprintf(stderr,
                            "%s: invalid frame flags 0x%02X at input byte %llu\n",
                            prog, (unsigned)flags,
                            (unsigned long long)(input_offset + consumed + 15U));
                    input_invalid = 1;
                    break;
                }
                has_explicit_fd = (compact_version == 3u);
                record_is_fd = (compact_version == 3u) &&
                               ((flags & 2u) != 0u);
                if (dlc > MAX_DLC) {
                    fprintf(stderr,
                            "%s: invalid DLC %u at input byte %llu\n",
                            prog, (unsigned)dlc,
                            (unsigned long long)(input_offset + consumed));
                    input_invalid = 1;
                    break;
                }
                payload_size = (rtr != 0U) ? 0U : dlc;
                record_size = COMPACT_RECORD_HEADER_SIZE + payload_size;
                if ((avail - consumed) < record_size)
                    break;

                memset(normalized, 0, sizeof(normalized));
                memcpy(normalized, src, 15U);
                if (payload_size != 0U)
                    memcpy(normalized + DATA_OFF,
                           src + COMPACT_RECORD_HEADER_SIZE, payload_size);
                normalized[RTR_OFF] = rtr;
                p = normalized;
            } else {
                if ((avail - consumed) < REC_SIZE)
                    break;
                record_size = REC_SIZE;
                p = (const unsigned char *)in_buf + consumed;
            }

            uint64_t ts = 0;
            for (int i = 7; i >= 0; i--)
                ts = (ts << 8) | p[TS_OFF + i];

            uint32_t id = (uint32_t)p[ID_OFF]
                        | ((uint32_t)p[ID_OFF + 1] << 8)
                        | ((uint32_t)p[ID_OFF + 2] << 16)
                        | ((uint32_t)p[ID_OFF + 3] << 24);

            uint8_t dlc  = p[DLC_OFF];
            uint8_t bus  = p[BUS_OFF];
            uint8_t brs  = p[BRS_OFF];
            uint8_t rtr  = p[RTR_OFF];
            const unsigned char *data = p + DATA_OFF;

            /* A classic CAN frame cannot carry more than 8 data bytes.
             * Recover malformed v3 records using the explicit frame-format
             * flag while retaining the original record size for parsing. */
            if (has_explicit_fd && !record_is_fd && !rtr && dlc > 8u)
                dlc = 8u;

            if (g_bus_filter >= 0 && bus != (uint8_t)g_bus_filter) {
                n_skipped++;
                consumed += record_size;
                continue;
            }
            if (dlc > MAX_DLC)
                dlc = MAX_DLC;

            if (!have_ts0) {
                ts0 = ts;
                have_ts0 = 1;
            }
            /* Independent FDCAN counters can differ slightly at session
             * start, so an early frame on another bus may precede ts0. */
            uint64_t dts = (ts >= ts0) ? (ts - ts0) : 0U;

            /* extended ID: flag bit 31 (stack dependent) or a value > 0x7FF */
            int ext = ((id >> 31) & 1u) || (id > 0x7FFu);
            id &= ext ? 0x1FFFFFFFu : 0x7FFu;

            n_records++;
            bus_count[bus]++;

            if (g_fmt == FMT_CSV) {
                /* SavvyCAN's native CSV v2 format uses microseconds, hex IDs,
                 * a separate extended-ID flag, and an optional FD flags field. */
                const uint8_t csv_dlc = rtr ? 0 : dlc;
                const unsigned data_columns = csv_dlc > 8 ? csv_dlc : 8;
                const int is_fd = !rtr && csv_dlc > 0 &&
                                  (has_explicit_fd ? record_is_fd
                                                   : (csv_dlc > 8 || brs != 0));

                /* worst case line length is < 300 bytes */
                char *o = out_room(320);
                char *s = o;

                s = put_u64(s, ts);                       *s++ = ',';
                s = put_hex(s, id, 8, HEX_U);             *s++ = ',';
                memcpy(s, ext ? "true," : "false,", ext ? 5 : 6);
                s += ext ? 5 : 6;
                memcpy(s, "Rx,", 3);                      s += 3;
                s = put_u64(s, bus);                      *s++ = ',';
                s = put_u64(s, csv_dlc);                  *s++ = ',';
                for (unsigned i = 0; i < data_columns; i++) {
                    uint8_t byte = i < csv_dlc ? data[i] : 0;
                    *s++ = HEX_U[byte >> 4];
                    *s++ = HEX_U[byte & 0xF];
                    *s++ = ',';
                }
                if (is_fd) {
                    memcpy(s, brs ? "FD+BRS,\n" : "FD,\n", brs ? 8 : 4);
                    s += brs ? 8 : 4;
                } else {
                    *s++ = '\n';
                }

                out_commit((size_t)(s - o));
            } else {
                /* -------- Vector ASC (CANoe / SavvyCAN) -------- */
                uint64_t sec; uint32_t frac;
                split_time(g_raw_time ? ts : dts, &sec, &frac);

                /* V3 uses the explicit frame-format flag; older captures
                 * infer FD from length/BRS, and --fd overrides either. */
                const int is_fd = !rtr && dlc > 0 &&
                                  (g_force_fd ||
                                   (has_explicit_fd ? record_is_fd
                                                    : (dlc > 8 || brs != 0)));
                const int brs_out = g_brs ? 1 : (brs ? 1 : 0);

                /* worst case line length is < 270 bytes */
                char *o = out_room(320);
                char *s = o;

                /* timestamp, right aligned to 10 columns like Vector does */
                char tb[32];
                char *tp = put_u64(tb, sec);
                *tp++ = '.';
                tp = put_u32_pad(tp, frac, 6);
                int tlen = (int)(tp - tb);
                int pad = 10 - tlen;
                if (pad > 0) {
                    memset(s, ' ', (size_t)pad);
                    s += pad;
                }
                memcpy(s, tb, (size_t)tlen);
                s += tlen;
                *s++ = ' ';

                if (rtr) {
                    /* classic remote frame: no data tokens (keeps SavvyCAN happy) */
                    s = put_u64(s, bus);                  *s++ = ' ';
                    s = put_hex(s, id, ext ? 8 : 3, HEX_U);
                    if (ext) *s++ = 'x';
                    memcpy(s, " Rx r 0\n", 8);
                    s += 8;
                } else if (!is_fd) {
                    /* classic CAN line (0-byte frames stay classic: readers
                     * such as python-can would mistake an empty FD frame for
                     * a remote frame) */
                    s = put_u64(s, bus);                  *s++ = ' ';
                    s = put_hex(s, id, ext ? 8 : 3, HEX_U);
                    if (ext) *s++ = 'x';
                    memcpy(s, " Rx d ", 6);
                    s += 6;
                    s = put_u32(s, dlc);
                    for (uint8_t i = 0; i < dlc; i++) {
                        *s++ = ' ';
                        *s++ = HEX_U[data[i] >> 4];
                        *s++ = HEX_U[data[i] & 0xF];
                    }
                    *s++ = '\n';
                } else {
                    /* CAN FD line:
                     *  <time> CANFD <ch> Rx <id> <brs> <esi> <dlc> <len>
                     *  <bytes...> <duration> <length> <flags> <crc> <4 timings>
                     */
                    unsigned len = dlc;
                    memcpy(s, "CANFD ", 6);
                    s += 6;
                    s = put_u64(s, bus);                  *s++ = ' ';
                    memcpy(s, "Rx ", 3);
                    s += 3;
                    s = put_hex(s, id, ext ? 8 : 3, HEX_U);
                    if (ext) *s++ = 'x';
                    *s++ = ' ';
                    *s++ = (char)('0' + brs_out);          /* BRS */
                    *s++ = ' ';
                    *s++ = '0';                            /* ESI */
                    *s++ = ' ';
                    *s++ = HEX_U[len2dlc(len)];            /* DLC code, hex */
                    *s++ = ' ';
                    s = put_u32(s, len);                   /* byte count */
                    for (unsigned i = 0; i < len; i++) {
                        *s++ = ' ';
                        *s++ = HEX_U[data[i] >> 4];
                        *s++ = HEX_U[data[i] & 0xF];
                    }
                    /* duration, length, flags, crc, 4x bit timing */
                    memcpy(s, " 0 0 0000", 9);
                    s += 9;
                    s = put_hex(s, 0x1000u | (brs_out ? 0x2000u : 0u), 4, HEX_U);
                    memcpy(s, " 0 0 0 0 0\n", 11);
                    s += 11;
                }

                out_commit((size_t)(s - o));
            }

            if (g_failed)
                break;

            consumed += record_size;
        }

        input_offset += consumed;
        have = avail - consumed;
        if (have > 0)
            memmove(in_buf, in_buf + consumed, have);
        if (g_failed || input_invalid)
            break;
        if (got == 0) {
            if (have > 0) {
                if (compact_format)
                    fprintf(stderr,
                            "%s: warning: %zu trailing byte(s) ignored "
                            "(incomplete compact record)\n",
                            prog, have);
                else
                    fprintf(stderr,
                            "%s: warning: %zu trailing byte(s) ignored "
                            "(file size is not a multiple of %u)\n",
                            prog, have, REC_SIZE);
            }
            break;
        }
    }

    out_flush();
    double t_end = now_sec();

    int rc = 0;
    if (g_failed) {
        fprintf(stderr, "%s: write error: %s\n", prog, strerror(errno));
        rc = 1;
    }
    if (input_invalid)
        rc = 1;
    if (ferror(in_fp)) {
        fprintf(stderr, "%s: read error: %s\n", prog, strerror(errno));
        rc = 1;
    }

    if (!g_quiet) {
        double secs = t_end - t_start;
        fprintf(stderr, "format    : %s\n", g_fmt == FMT_ASC ? "asc" : "csv");
        fprintf(stderr, "records   : %llu", (unsigned long long)n_records);
        if (n_skipped)
            fprintf(stderr, " (filtered out: %llu)", (unsigned long long)n_skipped);
        fprintf(stderr, "\n");
        for (int b = 0; b < 256; b++)
            if (bus_count[b])
                fprintf(stderr, "  bus %d    : %llu\n", b,
                        (unsigned long long)bus_count[b]);
        fprintf(stderr, "elapsed   : %.3f s\n", secs);
        if (secs > 0.0)
            fprintf(stderr, "throughput: %.1f M records/s\n",
                    (double)n_records / secs / 1e6);
    }

    if (in_fp != stdin)
        fclose(in_fp);
    if (g_out_fp != stdout)
        fclose(g_out_fp);
    free(derived_out_path);
    free(in_buf);
    free(g_out);
    return rc;
}
