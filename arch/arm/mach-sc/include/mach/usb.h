#ifndef _MACH_USB_H
#define _MACH_USB_H

extern void udc_enable(void);
extern void udc_disable(void);
extern void udc_phy_down(void);
extern void udc_phy_up(void);

struct usb_hotplug_callback {
	int (*plugin)(int usb_cable, void *data);
	int (*plugout)(int usb_cable, void *data);
	void *data;
};

extern int usb_register_hotplug_callback(struct usb_hotplug_callback *cb);

/*
 * Board GPIOs for the dwc_otg glue.  The 3.10 BSP patched this into
 * <linux/usb/gadget.h>; keep it in the machine header on 3.18.
 */
struct sprd_usb_platform_data {
	int gpio_boost;
	int gpio_chgdet;
	int gpio_otgdet;
	int gpio_num;
	int ldo_gpio;
};

#endif
