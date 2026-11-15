#pragma once
#include <cstdio>
#include <cstring>
#include <string>
#include <fstream>

#ifndef MAJOR_VERSION
#define MAJOR_VERSION 0
#endif
#ifndef MINOR_VERSION
#define MINOR_VERSION 3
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
    char DrvGitCI[48];
    char GwGitCI[64];
    char BuildDate[17];
    char Name[50];
} SWV;

class Version {
public:
    static std::string read_first_token(const char* path) {
        std::ifstream f(path, std::ios::in | std::ios::binary);
        if (!f.is_open()) return "";
        std::string s;
        std::getline(f, s, '\0');
        while (!s.empty() && (s.back() == '\n' || s.back() == '\r' || s.back() == ' ')) {
            s.pop_back();
        }
        return s;
    }

    static std::string get_driver_git_ci() {
        std::string v = read_first_token("/sys/module/spc/version");
        return v.empty() ? "unknown" : v;
    }

    static std::string get_gateware_git_ci() {
        const char* paths[] = {
            "/proc/device-tree/chosen/overlays/L1IF-CAPE-GATEWARE",
            "/proc/device-tree/chosen/overlays/DEFAULT-CAPE-GATEWARE",
            "/proc/device-tree/chosen/overlays/DEFAULT-BASE"
        };
        for (const char* p : paths) {
            std::string v = read_first_token(p);
            if (!v.empty()) return v;
        }
        return "unknown";
    }

    static SWV get() {
        SWV v;
        std::memset(&v, 0, sizeof(v));
        v.Major = MAJOR_VERSION;
        v.Minor = MINOR_VERSION;
        v.Patch = PATCH_VERSION;
        v.GitTag = 0;
        if (std::strcmp(CURRENT_HASH, "unknown") != 0) {
            std::sscanf(CURRENT_HASH, "%8x", &v.GitTag);
        }
        std::snprintf(v.GitCI, sizeof(v.GitCI), "%s", CURRENT_HASH);
        std::snprintf(v.DrvGitCI, sizeof(v.DrvGitCI), "%s", get_driver_git_ci().c_str());
        std::snprintf(v.GwGitCI, sizeof(v.GwGitCI), "%s", get_gateware_git_ci().c_str());
        std::snprintf(v.BuildDate, sizeof(v.BuildDate), "%s", CURRENT_DATE);
        std::snprintf(v.Name, sizeof(v.Name), "%s", APP_NAME);
        return v;
    }

    static void print() {
        SWV v = get();
        std::fprintf(stdout, "%s GitCI:%s | spc.ko GitCI:%s | Gateware GitCI:%s %s v%d.%d.%d\n",
                     v.Name, v.GitCI, v.DrvGitCI, v.GwGitCI, v.BuildDate, v.Major, v.Minor, v.Patch);
    }
};
