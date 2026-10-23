#pragma once
#include <cstdio>
#include <cstring>

#ifndef MAJOR_VERSION
#define MAJOR_VERSION 0
#endif
#ifndef MINOR_VERSION
#define MINOR_VERSION 1
#endif
#ifndef PATCH_VERSION
#define PATCH_VERSION 0
#endif
#ifndef CURRENT_HASH
#define CURRENT_HASH "unknown"
#endif
#ifndef CURRENT_DATE
#define CURRENT_DATE "unknown"
#endif
#ifndef APP_NAME
#define APP_NAME "rxsh"
#endif

typedef struct {
    unsigned short int Major, Minor, Patch;
    unsigned int GitTag;
    char GitCI[41];
    char BuildDate[17];
    char Name[50];
} SWV;

class Version {
public:
    static SWV get() {
        SWV v;
        v.Major = MAJOR_VERSION;
        v.Minor = MINOR_VERSION;
        v.Patch = PATCH_VERSION;
        v.GitTag = 0;
        if (strcmp(CURRENT_HASH, "unknown") != 0) {
            sscanf(CURRENT_HASH, "%8x", &v.GitTag);
        }
        snprintf(v.GitCI, sizeof(v.GitCI), "%s", CURRENT_HASH);
        snprintf(v.BuildDate, sizeof(v.BuildDate), "%s", CURRENT_DATE);
        snprintf(v.Name, sizeof(v.Name), "%s", APP_NAME);
        return v;
    }

    static void print() {
        SWV v = get();
        fprintf(stdout, "%s GitCI:%s %s v%d.%d.%d\n",
                v.Name, v.GitCI, v.BuildDate, v.Major, v.Minor, v.Patch);
    }
};