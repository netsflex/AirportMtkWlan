#pragma once

#include <IOKit/IOLib.h>

extern unsigned int mtk_awdl_diagnostics_armed;

static inline bool mtk_awdl_diagnostics_enabled()
{
    return __atomic_load_n(&mtk_awdl_diagnostics_armed, __ATOMIC_ACQUIRE) != 0;
}

#if defined(AIRPORT_WCL) && defined(MTK_NATIVE_AWDL)
class IOEthernetController;
namespace MtkAwdl { struct LLWRxTiming; }
void mtkAwdlObserveAction(IOEthernetController *, mbuf_t, uint32_t channel, int32_t rssi);
void mtkAwdlObserveData(IOEthernetController *, mbuf_t, uint32_t, bool, uint64_t,
                        MtkAwdl::LLWRxTiming *, bool *llwEnqueued);
#endif
