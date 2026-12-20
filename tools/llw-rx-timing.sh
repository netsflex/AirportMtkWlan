#!/bin/sh
# Read only the timing properties. All times use the same monotonic clock.
set -eu
export LC_ALL=C
date '+%Y-%m-%d %H:%M:%S %z'
ioreg -r -c AirportItlwm -l -w0 -d 1 | awk -F '"' '
    $2 == "MtkLLWRxBA" {
        found=1
        n=split($4, a, " ")
        print "TID7", a[1], "  us peer event x y z"
        for (i=2; i<=n; i++) {
            if (split(a[i], f, "/")!=6) continue
            print " ", f[1], f[2], f[3], f[4], f[5], f[6]
        }
    }
    $2 ~ /^MtkLLWRx(First|RecentA|RecentB)$/ {
        n=split($4, a, " ")
        print $2, a[1], a[2], "  rxUS peer tid sn retry toLLW_US enqueue_US"
        for (i=3; i<=n; i++) {
            if (split(a[i], f, "/")!=7) continue
            print " ", f[1], f[2], f[3], f[4], f[5], f[6]-f[1], (f[7]+0 ? f[7]-f[6] : "failed")
        }
    }
    END {
        if (!found) {
            print "Timing unavailable. Check the loaded build and -mtkllw amtk_llw_timing=1, then wait for a health poll."
            exit 1
        }
    }'
