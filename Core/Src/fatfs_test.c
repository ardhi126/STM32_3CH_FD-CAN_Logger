/**
  * @file    fatfs_test.c
  * @brief   Boot time FatFs API test suite for the SD card volume.
  *
  * Every check prints exactly one line on the LPUART1 debug UART:
  *     [TEST] PASS  <api> <result>
  *     [TEST] FAIL  <api> got <result>, want <result>
  * and the run ends with "[TEST] ==== n passed, m failed ====".
  *
  * The suite drives every FatFs function that is enabled in ffconf.h and,
  * where a documented error is the correct answer (missing file, locked file,
  * non-empty directory, unmounted volume, ...), it asserts that error code too
  * so the failure paths of the disk I/O glue are exercised as well.
  *
  * Storage: FATFS, both FILs, the DIR, the mkfs work buffer, the I/O buffers
  * and the path strings are all static. The main stack is only 1 KiB and
  * UART_Printf() burns 192 bytes of it per call, so nothing sizeable may live
  * on the stack here.
  *
  * Concurrency: foreground context only, invoked once at boot, not
  * re-entrant (_FS_REENTRANT == 0).
  */

#include "fatfs_test.h"

#include "ff.h"
#include "sd_card.h"
#include "uart.h"
#include "main.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

/**
  * The LPUART1 logger pushes its 1024 byte ring buffer to the wire by DMA at
  * 115200 bit/s (~11.5 byte/ms) and silently drops bytes when the ring is
  * full, so every logged line is followed by a drain delay. 20 ms covers a
  * 180 byte line with margin. UART_Printf() emits the text as-is, so the
  * line terminator is sent explicitly here.
  */
#define TEST_LOG(...)           do { UART_Printf(__VA_ARGS__);         \
                                    UART_SendRaw("\r\n", 2U);         \
                                    HAL_Delay(20U); } while (0)

#define TEST_PATH_MAX           48U
#define TEST_LINE_MAX           64U
#define TEST_IO_MAX             64U
#define TEST_MKFS_WORK          1024U   /* f_mkfs wants at least one sector */
#define TEST_CLMT_SIZE          16U     /* _USE_FASTSEEK cluster link map */
#define TEST_DIR_MAX_ENTRIES    64U     /* readdir runaway guard */

/**
  * File content built by file_io_test():
  *   f_write("0123456789ABCDEF")        16 bytes
  *   f_printf("|%d|%X", 42, 0x5A)        6 bytes
  *   f_puts("END\n")                     5 bytes ("END" + CRLF, _USE_STRFUNC==2)
  *   f_putc('!')                         1 byte
  *   ----------------------------------------
  *   total                              28 bytes
  */
static const char TEST_TEXT[]  = "0123456789ABCDEF|42|5AEND\r\n!";
static const char TEST_LINE1[] = "0123456789ABCDEF|42|5AEND\n";  /* f_gets strips \r */
static const char TEST_LINE2[] = "!";

static FATFS    s_fs;
static FIL      s_fil;
static FIL      s_fil2;
static DIR      s_dir;
static FILINFO  s_fno;
static FATFS   *s_fsp;
static DWORD    s_free_clst;
static DWORD    s_clmt[TEST_CLMT_SIZE];
static uint8_t  s_work[TEST_MKFS_WORK];
static uint8_t  s_io[TEST_IO_MAX];
static char     s_root[8];
static char     s_path_a[TEST_PATH_MAX];
static char     s_path_b[TEST_PATH_MAX];
static char     s_line[TEST_LINE_MAX];

static unsigned int s_pass;
static unsigned int s_fail;

/* ------------------------------------------------------------------------- */
/* Check helpers                                                             */
/* ------------------------------------------------------------------------- */

static void check(const char *name, bool ok)
{
    if (ok) {
        s_pass++;
        TEST_LOG("[TEST] PASS  %s", name);
    } else {
        s_fail++;
        TEST_LOG("[TEST] FAIL  %s", name);
    }
}

static void check_int(const char *name, long got, long want)
{
    if (got == want) {
        s_pass++;
        TEST_LOG("[TEST] PASS  %-26s %ld", name, got);
    } else {
        s_fail++;
        TEST_LOG("[TEST] FAIL  %-26s got %ld, want %ld", name, got, want);
    }
}

/* FRESULT comparison: on success the result name is echoed, on failure both
   the returned and the expected code are printed with their names. */
static void check_fr(const char *name, int got, int want)
{
    if (got == want) {
        s_pass++;
        TEST_LOG("[TEST] PASS  %-26s %s", name, FatFs_FrText(got));
    } else {
        s_fail++;
        TEST_LOG("[TEST] FAIL  %-26s got %d (%s), want %d (%s)",
                 name, got, FatFs_FrText(got), want, FatFs_FrText(want));
    }
}

/* Binary comparison; on mismatch the length and the first differing byte are
   reported instead of the data itself (log lines must stay printable). */
static void check_bytes(const char *name, const void *got, size_t got_len,
                        const void *want, size_t want_len)
{
    const uint8_t *g = (const uint8_t *)got;
    const uint8_t *w = (const uint8_t *)want;
    size_t i = 0U;

    while ((i < got_len) && (i < want_len) && (g[i] == w[i])) {
        i++;
    }

    if ((got_len == want_len) && (i == want_len)) {
        s_pass++;
        TEST_LOG("[TEST] PASS  %-26s %u bytes", name, (unsigned)got_len);
    } else {
        s_fail++;
        TEST_LOG("[TEST] FAIL  %-26s %u bytes vs %u, first diff at %u",
                 name, (unsigned)got_len, (unsigned)want_len, (unsigned)i);
    }
}

/* Build "<root><name>" in dst; two scratch paths exist so f_rename() can hold
   both of its arguments at the same time. */
static char *join(char *dst, const char *name)
{
    size_t root_len = strlen(s_root);
    size_t name_len = strlen(name);

    if ((root_len + name_len + 1U) > TEST_PATH_MAX) {
        name_len = (TEST_PATH_MAX > (root_len + 1U))
                   ? (TEST_PATH_MAX - root_len - 1U) : 0U;
    }
    memcpy(dst, s_root, root_len);
    memcpy(dst + root_len, name, name_len);
    dst[root_len + name_len] = '\0';
    return dst;
}

/* ------------------------------------------------------------------------- */
/* Test sections                                                             */
/* ------------------------------------------------------------------------- */

/* Mount the volume; format it first when no FAT filesystem is present. */
static bool mount_test(void)
{
    FRESULT fr;

    fr = f_mount(&s_fs, s_root, 1);
    if (fr == FR_NO_FILESYSTEM) {
        TEST_LOG("[TEST] no FAT volume, running f_mkfs (writes a full FAT, takes a while)...");
        fr = f_mkfs(s_root, (BYTE)(FM_ANY | FM_SFD), 0, s_work, (UINT)sizeof s_work);
        check_fr("f_mkfs", fr, FR_OK);
        if (fr == FR_OK) {
            fr = f_mount(&s_fs, s_root, 1);
        }
    }
    check_fr("f_mount", fr, FR_OK);

    if (fr != FR_OK) {
        TEST_LOG("[TEST] abort: volume unusable, SD layer: %s",
                 Sd_StatusText(Sd_LastStatus()));
        return false;
    }
    return true;
}

/* Card geometry and the free cluster report. */
static void info_test(void)
{
    const Sd_CardInfo *ci = Sd_GetCardInfo();

    check("Sd_GetCardInfo", ci != NULL);
    if (ci != NULL) {
        TEST_LOG("[TEST] SD: %lu x %u B sectors, %s, %u KB total",
                 (unsigned long)ci->sector_count,
                 (unsigned)ci->sector_size,
                 ci->high_capacity ? "SDHC/SDXC" : "SDSC",
                 (unsigned)(ci->sector_count / 2U));
    }

    s_free_clst = 0U;
    s_fsp = NULL;
    check_fr("f_getfree", f_getfree(s_root, &s_free_clst, &s_fsp), FR_OK);
    if (s_fsp != NULL) {
        /* KB = free clusters * sectors per cluster * 512 / 1024. The divide is
           done first so the product cannot overflow a 32 bit long. */
        TEST_LOG("[TEST] free: %lu KB", (unsigned long)(s_free_clst / 2U) *
                 (unsigned long)s_fsp->csize);
    }
}

/* Create, write, sync, stat, seek, read, string I/O, truncate, close. */
static void file_io_test(void)
{
    FRESULT fr;
    UINT n;
    int r;
    char *line;

    join(s_path_a, "TEST.TXT");

    /* --- create and write ------------------------------------------------ */
    fr = f_open(&s_fil, s_path_a, FA_CREATE_ALWAYS | FA_READ | FA_WRITE);
    check_fr("f_open(create)", fr, FR_OK);
    if (fr != FR_OK) {
        return;
    }

    n = 0U;
    fr = f_write(&s_fil, "0123456789ABCDEF", 16, &n);
    check_fr("f_write", fr, FR_OK);
    check_int("f_write(bytes)", (long)n, 16L);

    check_fr("f_sync", f_sync(&s_fil), FR_OK);

    /* --- string functions (_USE_STRFUNC == 2) ---------------------------- */
    r = f_printf(&s_fil, "|%d|%X", 42, 0x5A);
    check_int("f_printf", (long)r, 6L);
    r = f_puts("END\n", &s_fil);
    check_int("f_puts", (long)r, 5L);
    r = f_putc('!', &s_fil);
    check_int("f_putc", (long)r, 1L);

    /* Metadata only reaches the directory entry on f_sync()/f_close(). */
    check_fr("f_sync(metadata)", f_sync(&s_fil), FR_OK);

    /* --- status ---------------------------------------------------------- */
    fr = f_stat(s_path_a, &s_fno);
    check_fr("f_stat", fr, FR_OK);
    if (fr == FR_OK) {
        check_int("f_stat(size)", (long)s_fno.fsize, 28L);
        check("f_stat(not a dir)", (s_fno.fattrib & AM_DIR) == 0U);
    }

    /* --- read back through the writing handle ---------------------------- */
    check_fr("f_lseek(0)", f_lseek(&s_fil, 0), FR_OK);
    n = 0U;
    fr = f_read(&s_fil, s_io, TEST_IO_MAX, &n);
    check_fr("f_read", fr, FR_OK);
    check_int("f_read(bytes)", (long)n, 28L);
    check_bytes("f_read(data)", s_io, n, TEST_TEXT, sizeof TEST_TEXT - 1U);

    /* Position / end-of-file indicators (ff.h macros) */
    check_int("f_tell(after read)", (long)f_tell(&s_fil), 28L);
    check("f_eof", f_eof(&s_fil) != 0);
    check_fr("f_rewind", f_rewind(&s_fil), FR_OK);
    check_int("f_tell(rewind)", (long)f_tell(&s_fil), 0L);
    check("f_eof(rewind)", f_eof(&s_fil) == 0);

    line = f_gets(s_line, TEST_LINE_MAX, &s_fil);
    check("f_gets(line 1)", line != NULL);
    check_bytes("f_gets(line 1)", s_line, strlen(s_line),
                TEST_LINE1, sizeof TEST_LINE1 - 1U);
    line = f_gets(s_line, TEST_LINE_MAX, &s_fil);
    check("f_gets(line 2)", line != NULL);
    check_bytes("f_gets(line 2)", s_line, strlen(s_line),
                TEST_LINE2, sizeof TEST_LINE2 - 1U);
    line = f_gets(s_line, TEST_LINE_MAX, &s_fil);
    check("f_gets(eof)", line == NULL);

    /* --- grow past EOF, then truncate ------------------------------------ */
    check_fr("f_lseek(grow)", f_lseek(&s_fil, 1024), FR_OK);
    check_int("f_size(after grow)", (long)f_size(&s_fil), 1024L);

    check_fr("f_lseek(64)", f_lseek(&s_fil, 64), FR_OK);
    check_fr("f_truncate", f_truncate(&s_fil), FR_OK);
    check_int("f_size(after truncate)", (long)f_size(&s_fil), 64L);

    check_fr("f_close", f_close(&s_fil), FR_OK);

    /* --- reopen read only: the data must be on the medium ---------------- */
    fr = f_open(&s_fil, s_path_a, FA_READ);
    check_fr("f_open(reopen)", fr, FR_OK);
    if (fr != FR_OK) {
        return;
    }

    n = 0U;
    fr = f_read(&s_fil, s_io, (UINT)(sizeof TEST_TEXT - 1U), &n);
    check_fr("f_read(reopen)", fr, FR_OK);
    check_int("f_read(reopen bytes)", (long)n, 28L);
    check_bytes("f_read(reopen data)", s_io, n, TEST_TEXT, sizeof TEST_TEXT - 1U);

    /* Remaining bytes of the 64 byte file: only their count is defined here,
       the gap created by f_lseek()/f_truncate() was never written. */
    n = 0U;
    fr = f_read(&s_fil, s_io, TEST_IO_MAX, &n);
    check_fr("f_read(rest)", fr, FR_OK);
    check_int("f_read(rest bytes)", (long)n, 36L);

    n = 1U;
    fr = f_read(&s_fil, s_io, TEST_IO_MAX, &n);
    check_fr("f_read(eof)", fr, FR_OK);
    check_int("f_read(eof bytes)", (long)n, 0L);

    /* --- fast seek (_USE_FASTSEEK) --------------------------------------- */
    s_clmt[0] = TEST_CLMT_SIZE;
    s_fil.cltbl = s_clmt;
    check_fr("f_lseek(CREATE_LINKMAP)", f_lseek(&s_fil, CREATE_LINKMAP), FR_OK);
    check_fr("f_lseek(fast,16)", f_lseek(&s_fil, 16), FR_OK);
    n = 0U;
    fr = f_read(&s_fil, s_io, 12, &n);
    check_fr("f_read(fast)", fr, FR_OK);
    check_int("f_read(fast bytes)", (long)n, 12L);
    check_bytes("f_read(fast data)", s_io, n,
                &TEST_TEXT[16], sizeof TEST_TEXT - 1U - 16U);
    s_fil.cltbl = NULL;

    check_fr("f_close(reopen)", f_close(&s_fil), FR_OK);
}

/* Directory iteration: f_opendir / f_readdir / f_closedir. */
static void dir_test(void)
{
    FRESULT fr;
    unsigned int count = 0U;
    bool found = false;

    /* Before f_opendir() the object holds no valid file system reference. */
    check_fr("f_readdir(unopened)", f_readdir(&s_dir, &s_fno), FR_INVALID_OBJECT);
    check_fr("f_closedir(unopened)", f_closedir(&s_dir), FR_INVALID_OBJECT);

    fr = f_opendir(&s_dir, s_root);
    check_fr("f_opendir(root)", fr, FR_OK);
    if (fr != FR_OK) {
        return;
    }

    /* Restart iteration from the first entry (ff.h macro around f_readdir) */
    check_fr("f_rewinddir", f_rewinddir(&s_dir), FR_OK);

    for (;;) {
        fr = f_readdir(&s_dir, &s_fno);
        if (fr != FR_OK) {
            check_fr("f_readdir", fr, FR_OK);
            break;
        }
        if (s_fno.fname[0] == '\0') {      /* End of directory */
            break;
        }
        if (strcmp(s_fno.fname, "TEST.TXT") == 0) {
            found = true;
        }
        count++;
        if (count >= TEST_DIR_MAX_ENTRIES) {
            check("f_readdir(terminates)", false);
            break;
        }
    }
    check("f_readdir(find TEST.TXT)", found);
    check("f_readdir(at least 1 entry)", count >= 1U);

    check_fr("f_closedir", f_closedir(&s_dir), FR_OK);
}

/* Expected error paths and the _FS_LOCK file sharing control. */
static void lock_test(void)
{
    FRESULT fr;
    UINT n = 0U;

    /* Object validation: the handle was closed by the previous section. */
    check_fr("f_close(closed)", f_close(&s_fil), FR_INVALID_OBJECT);
    check_fr("f_read(closed)", f_read(&s_fil, s_io, 1U, &n), FR_INVALID_OBJECT);

    /* Names that must not resolve */
    fr = f_open(&s_fil, join(s_path_a, "MISSING.TXT"), FA_READ);
    check_fr("f_open(no file)", fr, FR_NO_FILE);
    fr = f_open(&s_fil, "9:/TEST.TXT", FA_READ);
    check_fr("f_open(bad drive)", fr, FR_INVALID_DRIVE);

    /* _FS_LOCK == 2: one write handle owns the file, a second handle and a
       delete attempt have to be rejected while it is open. */
    fr = f_open(&s_fil, join(s_path_a, "TEST.TXT"), FA_READ | FA_WRITE);
    check_fr("f_open(rw)", fr, FR_OK);
    if (fr != FR_OK) {
        return;
    }

    fr = f_open(&s_fil2, s_path_a, FA_READ);
    check_fr("f_open(2nd handle)", fr, FR_LOCKED);
    fr = f_unlink(s_path_a);
    check_fr("f_unlink(open file)", fr, FR_LOCKED);

    check_fr("f_close(rw)", f_close(&s_fil), FR_OK);
}

/* Sub-directory lifecycle: f_mkdir, rename inside it, f_unlink rules. */
static void subdir_test(void)
{
    FRESULT fr;
    UINT n;
    char *old_path;
    char *new_path;

    fr = f_mkdir(join(s_path_a, "DIR1"));
    check_fr("f_mkdir", fr, FR_OK);
    if (fr != FR_OK) {
        return;
    }
    check_fr("f_mkdir(exists)", f_mkdir(s_path_a), FR_EXIST);

    /* A directory is not a file, f_open() must refuse it. */
    fr = f_open(&s_fil, s_path_a, FA_READ);
    check_fr("f_open(dir)", fr, FR_NO_FILE);

    /* File inside the sub-directory */
    fr = f_open(&s_fil, join(s_path_a, "DIR1/INNER.TXT"),
                FA_CREATE_ALWAYS | FA_WRITE);
    check_fr("f_open(create in dir)", fr, FR_OK);
    if (fr == FR_OK) {
        n = 0U;
        fr = f_write(&s_fil, "hello", 5, &n);
        check_fr("f_write(in dir)", fr, FR_OK);
        check_int("f_write(in dir bytes)", (long)n, 5L);
        check_fr("f_close(in dir)", f_close(&s_fil), FR_OK);
    }

    /* A directory holding entries cannot be removed */
    check_fr("f_unlink(dir not empty)", f_unlink(join(s_path_a, "DIR1")),
             FR_DENIED);

    /* Rename inside the sub-directory */
    old_path = join(s_path_a, "DIR1/INNER.TXT");
    new_path = join(s_path_b, "DIR1/MOVED.TXT");
    check_fr("f_rename", f_rename(old_path, new_path), FR_OK);
    check_fr("f_stat(old name)", f_stat(old_path, &s_fno), FR_NO_FILE);
    fr = f_stat(new_path, &s_fno);
    check_fr("f_stat(new name)", fr, FR_OK);
    if (fr == FR_OK) {
        check_int("f_stat(moved size)", (long)s_fno.fsize, 5L);
    }

    check_fr("f_unlink(missing)", f_unlink(old_path), FR_NO_FILE);
    check_fr("f_unlink(file)", f_unlink(new_path), FR_OK);

    /* Now the directory is empty and can go away */
    check_fr("f_unlink(dir)", f_unlink(join(s_path_a, "DIR1")), FR_OK);
    check_fr("f_stat(dir gone)", f_stat(s_path_a, &s_fno), FR_NO_FILE);
}

/* Unmount / remount: everything below must see FR_NOT_ENABLED in between. */
static void unmount_test(void)
{
    FRESULT fr;

    check_fr("f_mount(unmount)", f_mount(NULL, s_root, 0), FR_OK);

    fr = f_open(&s_fil, join(s_path_a, "TEST.TXT"), FA_READ);
    check_fr("f_open(unmounted)", fr, FR_NOT_ENABLED);
    check_fr("f_getfree(unmounted)", f_getfree(s_root, &s_free_clst, &s_fsp),
             FR_NOT_ENABLED);

    fr = f_mount(&s_fs, s_root, 1);
    check_fr("f_mount(remount)", fr, FR_OK);
    if (fr != FR_OK) {
        return;
    }

    fr = f_open(&s_fil, s_path_a, FA_READ);
    check_fr("f_open(after remount)", fr, FR_OK);
    if (fr == FR_OK) {
        check_fr("f_close(after remount)", f_close(&s_fil), FR_OK);
    }
}

static void log_summary(void)
{
    TEST_LOG("[TEST] ==== %u passed, %u failed ====", s_pass, s_fail);
}

/* ------------------------------------------------------------------------- */
/* Public interface                                                          */
/* ------------------------------------------------------------------------- */

void FatFs_Test_Run(const char *root_path)
{
    size_t len;

    s_pass = 0U;
    s_fail = 0U;

    TEST_LOG("[TEST] ==== FatFs API test suite ====");
    TEST_LOG("[TEST] not enabled in ffconf.h: f_findfirst/f_findnext f_expand "
             "f_chmod/f_utime f_getlabel/f_setlabel f_forward f_chdir/"
             "f_chdrive/f_getcwd f_fdisk");

    if (root_path == NULL) {
        s_fail++;
        TEST_LOG("[TEST] FAIL  root path is NULL");
        log_summary();
        return;
    }

    len = strlen(root_path);
    if (len >= sizeof s_root) {
        len = sizeof s_root - 1U;
    }
    memcpy(s_root, root_path, len);
    s_root[len] = '\0';
    TEST_LOG("[TEST] volume \"%s\"", s_root);

    if (!mount_test()) {
        log_summary();
        return;
    }

    info_test();
    file_io_test();
    dir_test();
    lock_test();
    subdir_test();
    unmount_test();

    log_summary();
}

unsigned int FatFs_Test_PassCount(void)
{
    return s_pass;
}

unsigned int FatFs_Test_FailCount(void)
{
    return s_fail;
}

const char *FatFs_FrText(int fr)
{
    switch (fr)
    {
        case FR_OK:                   return "OK";
        case FR_DISK_ERR:             return "DISK_ERR";
        case FR_INT_ERR:              return "INT_ERR";
        case FR_NOT_READY:            return "NOT_READY";
        case FR_NO_FILE:              return "NO_FILE";
        case FR_NO_PATH:              return "NO_PATH";
        case FR_INVALID_NAME:         return "INVALID_NAME";
        case FR_DENIED:               return "DENIED";
        case FR_EXIST:                return "EXIST";
        case FR_INVALID_OBJECT:       return "INVALID_OBJECT";
        case FR_WRITE_PROTECTED:      return "WRITE_PROTECTED";
        case FR_INVALID_DRIVE:        return "INVALID_DRIVE";
        case FR_NOT_ENABLED:          return "NOT_ENABLED";
        case FR_NO_FILESYSTEM:        return "NO_FILESYSTEM";
        case FR_MKFS_ABORTED:         return "MKFS_ABORTED";
        case FR_TIMEOUT:              return "TIMEOUT";
        case FR_LOCKED:               return "LOCKED";
        case FR_NOT_ENOUGH_CORE:      return "NOT_ENOUGH_CORE";
        case FR_TOO_MANY_OPEN_FILES:  return "TOO_MANY_OPEN_FILES";
        case FR_INVALID_PARAMETER:    return "INVALID_PARAMETER";
        default:                      return "UNKNOWN";
    }
}
