#pragma once
#include <stdio.h>
#include <string.h>

#ifndef MAJOR_VERSION
#define MAJOR_VERSION 0
#endif
#ifndef MINOR_VERSION
#define MINOR_VERSION 5
#endif
#ifndef PATCH_VERSION
#define PATCH_VERSION 0
#endif
#ifdef L1IF_STATIC_VERSION
#ifndef CURRENT_HASH
#define CURRENT_HASH "unknown"
#endif
#ifndef CURRENT_DATE
#define CURRENT_DATE "unknown"
#endif
#else
#ifdef __cplusplus
extern "C" {
#endif
extern const char L1IF_BUILD_GIT_HASH[];
extern const char L1IF_BUILD_DATE[];
#ifdef __cplusplus
}
#endif
#define CURRENT_HASH L1IF_BUILD_GIT_HASH
#define CURRENT_DATE L1IF_BUILD_DATE
#endif
#ifndef APP_NAME
#define APP_NAME "L1IF"
#endif

typedef struct {
    unsigned short int Major, Minor, Patch;
    unsigned int GitTag;
    char GitCI[48];
    char DrvGitCI[48];
    char GwGitCI[64];
    char BuildDate[20];
    char Name[50];
} SWV;

static inline int l1if_read_first_token(const char *path, char *out, size_t out_sz) {
    FILE *fp = fopen(path, "rb");
    if (!fp || out_sz == 0) {
        if (fp) fclose(fp);
        return 0;
    }
    size_t n = fread(out, 1, out_sz - 1, fp);
    fclose(fp);
    out[n] = '\0';
    for (size_t i = 0; i < n; ++i) {
        if (out[i] == '\0') {
            n = i;
            break;
        }
    }
    while (n > 0 && (out[n - 1] == '\n' || out[n - 1] == '\r' || out[n - 1] == ' ')) {
        out[--n] = '\0';
    }
    return n > 0;
}

static inline SWV get_version_info(void) {
    SWV v;
    memset(&v, 0, sizeof(v));
    v.Major = MAJOR_VERSION;
    v.Minor = MINOR_VERSION;
    v.Patch = PATCH_VERSION;
    if (strcmp(CURRENT_HASH, "unknown") != 0) {
        sscanf(CURRENT_HASH, "%8x", &v.GitTag);
    }
    snprintf(v.GitCI, sizeof(v.GitCI), "%s", CURRENT_HASH);
    if (!l1if_read_first_token("/sys/module/spc/version", v.DrvGitCI, sizeof(v.DrvGitCI))) {
        snprintf(v.DrvGitCI, sizeof(v.DrvGitCI), "unknown");
    }
    const char *gw_paths[] = {
        "/proc/device-tree/chosen/overlays/L1IF-CAPE-GATEWARE",
        "/proc/device-tree/chosen/overlays/DEFAULT-CAPE-GATEWARE",
        "/proc/device-tree/chosen/overlays/DEFAULT-BASE"
    };
    int gw_found = 0;
    for (size_t i = 0; i < sizeof(gw_paths) / sizeof(gw_paths[0]); ++i) {
        if (l1if_read_first_token(gw_paths[i], v.GwGitCI, sizeof(v.GwGitCI))) {
            gw_found = 1;
            break;
        }
    }
    if (!gw_found) {
        snprintf(v.GwGitCI, sizeof(v.GwGitCI), "unknown");
    }
    snprintf(v.BuildDate, sizeof(v.BuildDate), "%s", CURRENT_DATE);
    snprintf(v.Name, sizeof(v.Name), "%s", APP_NAME);
    return v;
}

static inline void print_version_info(void) {
    SWV v = get_version_info();
    fprintf(stdout, "%s GitCI:%s | spc.ko GitCI:%s | Gateware GitCI:%s %s v%u.%u.%u\n",
            v.Name, v.GitCI, v.DrvGitCI, v.GwGitCI, v.BuildDate, v.Major, v.Minor, v.Patch);
}

#ifdef __cplusplus
class Version {
public:
    static SWV get() { return get_version_info(); }
    static void print() { print_version_info(); }
};
#endif
