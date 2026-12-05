/*
 * j13g 3.18 port: bcmdhd 1.141.64.8 predates the nl80211 vendor-command
 * (gscan/RTT) support that its own wl_cfg80211.c enables for kernels newer
 * than 3.13.  Android 5.1's Wi-Fi HAL on j13g does not use vendor commands,
 * so provide no-op attach/detach instead of importing a newer cfgvendor.
 */
#ifndef _WL_CFGVENDOR_H_
#define _WL_CFGVENDOR_H_

struct wiphy;

static inline int wl_cfgvendor_attach(struct wiphy *wiphy) { return 0; }
static inline int wl_cfgvendor_detach(struct wiphy *wiphy) { return 0; }

#endif /* _WL_CFGVENDOR_H_ */
