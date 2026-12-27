/*
 * Zero-dependency <zlib.h> fallback shim for FTLC builds of tgt-cpp.
 *
 * FTLC compiles all runtime C/C++ sources directly into a static executable
 * without linking external prebuilt libraries such as -lz. When compiling
 * vpi/fstapi.c under FTLC, value-change blocks and hierarchy use LZ4
 * (FST_WR_PT_LZ4 + FST_WRITER_PARALLEL) while compress2() returns Z_DATA_ERROR
 * so fstapi.c writes spec-valid uncompressed geometry/time-table sections.
 */
#ifndef IVL_FTLC_ZLIB_STUB_H
#define IVL_FTLC_ZLIB_STUB_H

#include <stddef.h>

typedef void* gzFile;
typedef unsigned long uLong;
typedef unsigned long uLongf;
typedef unsigned char Bytef;

#define Z_OK 0
#define Z_DATA_ERROR (-3)
#define Z_BUF_ERROR (-5)

static inline uLong compressBound(uLong n) { return n + 16UL; }

static inline int compress2(Bytef* dst, uLongf* dstLen, const Bytef* src, uLong srcLen, int level) {
    (void)dst;
    (void)dstLen;
    (void)src;
    (void)srcLen;
    (void)level;
    return Z_DATA_ERROR;
}

static inline int uncompress(Bytef* dst, uLongf* dstLen, const Bytef* src, uLong srcLen) {
    (void)dst;
    (void)dstLen;
    (void)src;
    (void)srcLen;
    return Z_DATA_ERROR;
}

static inline gzFile gzdopen(int fd, const char* mode) {
    (void)fd;
    (void)mode;
    return NULL;
}

static inline gzFile gzopen(const char* path, const char* mode) {
    (void)path;
    (void)mode;
    return NULL;
}

static inline int gzread(gzFile f, void* buf, unsigned len) {
    (void)f;
    (void)buf;
    (void)len;
    return -1;
}

static inline int gzwrite(gzFile f, const void* buf, unsigned len) {
    (void)f;
    (void)buf;
    (void)len;
    return 0;
}

static inline int gzclose(gzFile f) {
    (void)f;
    return 0;
}

static inline int gzbuffer(gzFile f, unsigned size) {
    (void)f;
    (void)size;
    return 0;
}

#endif /* IVL_FTLC_ZLIB_STUB_H */
