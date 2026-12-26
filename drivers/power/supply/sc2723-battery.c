// SPDX-License-Identifier: GPL-2.0
/*
 * Battery on a Spreadtrum SC2723: fuel gauge, temperature, charge guard
 *
 * The gauge measures voltage and current twice a second and adds up the
 * charge.  Every few seconds this driver also decides whether charging may
 * go on.  It stops the charger when the battery is too hot, too cold or
 * above its voltage limit, when the temperature or the gauge cannot be read,
 * and when charging takes too long.
 *
 * Formulas from sprd_2713_fgu.c and otp-helper.c, limits from sec_battery.c
 * and the board files of the vendor 3.10 kernel.
 */
#include <linux/delay.h>
#include <linux/iio/consumer.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/timekeeping.h>
#include <linux/workqueue.h>

#define SC2723_MODULE_EN	0x800
#define   MODULE_EN_FGU		BIT(8)
#define   MODULE_EN_EFUSE	BIT(7)
#define SC2723_RTC_CLK_EN	0x808
#define   RTC_CLK_EN_FGU	(BIT(6) | BIT(7))

#define SC2723_EFUSE_DATA	0x204
#define SC2723_EFUSE_BLOCK	0x20c
#define SC2723_EFUSE_MODE	0x210
#define   EFUSE_MODE_READ	BIT(1)
#define SC2723_EFUSE_STATUS	0x214
#define   EFUSE_STATUS_READ	BIT(1)

/* fuel gauge, relative to "reg" */
#define FGU_START		0x00
#define   FGU_WRITE_COUNTER	BIT(0)
#define FGU_VOLTAGE		0x20
#define FGU_CURRENT		0x2c
#define   FGU_CURRENT_ZERO	8192
#define FGU_COUNTER_SETH	0x50
#define FGU_COUNTER_SETL	0x54
#define FGU_COUNTER_H		0x68
#define FGU_COUNTER_L		0x6c
/* survives a restart; the vendor kernel keeps the same values here */
#define FGU_USER_SET		0xa0
#define FGU_USER_CLEAR		0xa4
#define FGU_USER_STATUS		0xa8
#define   USER_CAPACITY		0x0fff
#define   USER_CAPACITY_NONE	0x0fff
#define   USER_BOOT		0xf000
#define   USER_BOOT_FIRST	0xf000
#define   USER_BOOT_NORMAL	0x5000

#define SAMPLES_PER_HOUR	7200

#define EMPTY_MV		3400
#define LOW_MV			3500
#define LOW_PERCENT		5
#define FULL_MV			4300

/* a working thermistor cannot give these: open or shorted */
#define TEMP_RAW_MIN		100
#define TEMP_RAW_MAX		2600
#define ERRORS_MAX		3

/* tenths of a degree */
#define HOT_STOP		600
#define HOT_RESUME		460
#define COLD_STOP		(-50)
#define COLD_RESUME		0

/* the full charge voltage only while the battery is not warm */
#define WARM_STOP		450
#define WARM_RESUME		430
#define SAFE_UV			4200000

/* no current for this many looks: voltage alone tells the charge */
#define REST_MA			60
#define REST_LOOKS		30
#define REST_ERROR		5	/* percent */

#define CHARGE_SECONDS_MAX	(6 * 3600)
#define POLL_NORMAL		(10 * HZ)
#define POLL_SETTLING		HZ
#define CABLE_LOOKS		6	/* the cable status may lag */

enum stop_reason { RUN, HOT, COLD, OVERVOLTAGE, NO_TEMP, NO_GAUGE, TOO_LONG };

static const char * const stop_names[] = {
	[RUN]		= "charging allowed",
	[HOT]		= "battery too hot",
	[COLD]		= "battery too cold",
	[OVERVOLTAGE]	= "battery voltage too high",
	[NO_TEMP]	= "battery temperature unknown",
	[NO_GAUGE]	= "fuel gauge does not answer",
	[TOO_LONG]	= "charging took too long",
};

struct pair { s32 x, y; };

struct sc2723_battery {
	struct device *dev;
	struct regmap *map;
	u32 base;
	struct iio_channel *temp_adc;
	struct power_supply *psy;
	struct power_supply *charger;
	struct delayed_work work;
	struct notifier_block nb;
	struct mutex lock;		/* readings and guard state */

	/* calibration */
	int volt_per_1000;		/* gauge steps for 1 V */
	int volt_offset;
	int cur_per_1000;		/* gauge steps for 1 A */
	int counts_per_percent;

	/* board */
	u32 design_mah, max_mv, full_uv, resistance;
	struct pair *ocv, *temps;	/* mV to percent, raw to 0.1 degrees */
	int n_ocv, n_temps;

	/* last readings */
	int mv, ma, temp, percent;
	int rest;
	int temp_errors, gauge_errors;
	bool have_temp, warm;
	int charger_status;
	bool online;
	atomic_t looks;			/* left after a cable event */

	enum stop_reason stop;
	time64_t charge_start;
};

/* Table with falling or rising x; clamps at both ends. */
static int interpolate(const struct pair *t, int n, int x)
{
	bool rising = t[n - 1].x > t[0].x;
	int i;

	for (i = 0; i < n; i++)
		if (rising ? x <= t[i].x : x >= t[i].x)
			break;
	if (i == 0)
		return t[0].y;
	if (i == n)
		return t[n - 1].y;
	return t[i].y + (x - t[i].x) * (t[i - 1].y - t[i].y) /
			(t[i - 1].x - t[i].x);
}

/* The gauge updates while we read: take a value seen twice. */
static int fgu_read(struct sc2723_battery *bat, u32 reg, int *val)
{
	unsigned int a, b;
	int i, ret;

	ret = regmap_read(bat->map, bat->base + reg, &a);
	for (i = 0; i < 10 && !ret; i++) {
		ret = regmap_read(bat->map, bat->base + reg, &b);
		if (!ret && a == b) {
			*val = a;
			return 0;
		}
		a = b;
	}
	return ret ?: -EIO;
}

static int fgu_read_counter(struct sc2723_battery *bat, s32 *val)
{
	int high, low, again, i, ret;

	ret = fgu_read(bat, FGU_COUNTER_H, &high);
	for (i = 0; i < 10 && !ret; i++) {
		ret = fgu_read(bat, FGU_COUNTER_L, &low);
		if (!ret)
			ret = fgu_read(bat, FGU_COUNTER_H, &again);
		if (!ret && again == high) {
			*val = (s32)((u32)high << 16 | low);
			return 0;
		}
		high = again;
	}
	return ret ?: -EIO;
}

static int sc2723_set_percent(struct sc2723_battery *bat, int percent)
{
	u32 count = percent * bat->counts_per_percent;
	int ret;

	ret = regmap_write(bat->map, bat->base + FGU_COUNTER_SETL,
			   count & 0xffff);
	if (!ret)
		ret = regmap_write(bat->map, bat->base + FGU_COUNTER_SETH,
				   count >> 16);
	if (!ret)
		ret = regmap_update_bits(bat->map, bat->base + FGU_START,
					 FGU_WRITE_COUNTER, FGU_WRITE_COUNTER);
	usleep_range(200, 300);
	return ret;
}

static void sc2723_save_percent(struct sc2723_battery *bat, int percent)
{
	u32 val = percent | USER_BOOT_NORMAL;

	regmap_write(bat->map, bat->base + FGU_USER_CLEAR, ~val & 0xffff);
	usleep_range(200, 300);
	regmap_write(bat->map, bat->base + FGU_USER_SET, val);
	usleep_range(200, 300);
}

static int sc2723_open_circuit_mv(struct sc2723_battery *bat)
{
	return bat->mv - bat->ma * (int)bat->resistance / 1000;
}

static int sc2723_measure(struct sc2723_battery *bat)
{
	int raw, ret;

	ret = fgu_read(bat, FGU_VOLTAGE, &raw);
	if (ret)
		return ret;
	bat->mv = (raw + bat->volt_offset) * 1000 / bat->volt_per_1000;

	ret = fgu_read(bat, FGU_CURRENT, &raw);
	if (ret)
		return ret;
	bat->ma = (raw - FGU_CURRENT_ZERO) * 1000 / bat->cur_per_1000;
	return 0;
}

static void sc2723_measure_temp(struct sc2723_battery *bat)
{
	int raw, i, sum = 0;

	for (i = 0; i < 4; i++) {
		if (iio_read_channel_raw(bat->temp_adc, &raw) < 0 ||
		    raw < TEMP_RAW_MIN || raw > TEMP_RAW_MAX)
			goto bad;
		sum += raw;
	}
	bat->temp = interpolate(bat->temps, bat->n_temps, sum / 4);
	bat->have_temp = true;
	bat->temp_errors = 0;
	return;

bad:
	if (bat->temp_errors < ERRORS_MAX)
		bat->temp_errors++;
	if (bat->temp_errors == ERRORS_MAX)
		bat->have_temp = false;
}

static void sc2723_update_percent(struct sc2723_battery *bat)
{
	int percent, fixed, ocv = sc2723_open_circuit_mv(bat);
	s32 count;

	if (fgu_read_counter(bat, &count))
		return;
	percent = DIV_ROUND_CLOSEST(count, bat->counts_per_percent);

	/* where voltage tells more than the counter, follow the voltage */
	fixed = clamp(percent, 0, 100);
	if (ocv < EMPTY_MV)
		fixed = 0;
	else if (bat->charger_status == POWER_SUPPLY_STATUS_FULL &&
		 ocv >= FULL_MV)
		fixed = 100;
	else if (fixed <= LOW_PERCENT && ocv > LOW_MV)
		fixed = max(fixed, min(LOW_PERCENT + 1,
				interpolate(bat->ocv, bat->n_ocv, ocv)));
	else if (fixed > LOW_PERCENT && ocv < LOW_MV)
		fixed = interpolate(bat->ocv, bat->n_ocv, ocv);
	else if (bat->rest >= REST_LOOKS) {
		/* one step at a time */
		percent = interpolate(bat->ocv, bat->n_ocv, ocv);
		if (percent > fixed + REST_ERROR)
			fixed++;
		else if (percent < fixed - REST_ERROR)
			fixed--;
		percent = -1;		/* store it below */
	}

	if (fixed != percent && (percent >= 0 || fixed != bat->percent))
		sc2723_set_percent(bat, fixed);
	if (fixed != bat->percent) {
		bat->percent = fixed;
		sc2723_save_percent(bat, fixed);
	}
}

static void sc2723_read_charger(struct sc2723_battery *bat)
{
	union power_supply_propval val;

	if (!bat->charger) {
		bat->charger = power_supply_get_by_phandle(bat->dev->of_node,
							   "power-supplies");
		if (IS_ERR(bat->charger))
			bat->charger = NULL;
	}
	if (!bat->charger)
		return;

	if (!power_supply_get_property(bat->charger, POWER_SUPPLY_PROP_ONLINE,
				       &val))
		bat->online = val.intval;
	if (!power_supply_get_property(bat->charger, POWER_SUPPLY_PROP_STATUS,
				       &val))
		bat->charger_status = val.intval;
}

/* The charger falls back to the safe voltage whenever in doubt. */
static void sc2723_set_voltage(struct sc2723_battery *bat, bool full)
{
	union power_supply_propval val, old;
	int ret;

	if (!bat->charger)
		return;
	val.intval = full ? bat->full_uv : SAFE_UV;
	ret = power_supply_get_property(bat->charger,
			POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE, &old);
	if (!ret && old.intval == val.intval)
		return;
	ret = power_supply_set_property(bat->charger,
			POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE, &val);
	if (ret)
		dev_err_ratelimited(bat->dev, "cannot set the voltage: %d\n",
				    ret);
}

static enum stop_reason sc2723_judge(struct sc2723_battery *bat)
{
	time64_t now = ktime_get_boottime_seconds();

	/* these two last until the cable is pulled */
	if (bat->stop == OVERVOLTAGE || bat->stop == TOO_LONG)
		return bat->stop;

	if (bat->gauge_errors == ERRORS_MAX)
		return NO_GAUGE;
	if (bat->mv > (int)bat->max_mv)
		return OVERVOLTAGE;
	if (bat->temp_errors == ERRORS_MAX || !bat->have_temp)
		return NO_TEMP;
	if (bat->temp >= (bat->stop == HOT ? HOT_RESUME + 1 : HOT_STOP))
		return HOT;
	if (bat->temp <= (bat->stop == COLD ? COLD_RESUME - 1 : COLD_STOP))
		return COLD;

	if (!bat->charge_start)
		bat->charge_start = now;
	if (bat->charger_status == POWER_SUPPLY_STATUS_FULL)
		bat->charge_start = now;	/* only topping up */
	else if (now - bat->charge_start > CHARGE_SECONDS_MAX)
		return TOO_LONG;
	return RUN;
}

static void sc2723_guard(struct sc2723_battery *bat)
{
	union power_supply_propval val;
	enum stop_reason stop;
	int ret;

	if (!bat->online) {
		bat->charge_start = 0;
		stop = RUN;		/* ready for the next cable */
	} else {
		stop = sc2723_judge(bat);
	}

	if (stop != bat->stop) {
		if (stop == RUN)
			dev_info(bat->dev, "%s\n", stop_names[stop]);
		else
			dev_warn(bat->dev, "charging stopped: %s (%d mV, %d mA, %d.%d C)\n",
				 stop_names[stop], bat->mv, bat->ma,
				 bat->temp / 10, abs(bat->temp % 10));
		bat->stop = stop;
	}

	if (!bat->charger)
		return;

	bat->warm = bat->temp >= (bat->warm ? WARM_RESUME : WARM_STOP);
	sc2723_set_voltage(bat, bat->online && stop == RUN && !bat->warm &&
				!bat->temp_errors && !bat->gauge_errors);

	/* every time, in case somebody else changed it */
	val.intval = stop == RUN;
	ret = power_supply_set_property(bat->charger,
					POWER_SUPPLY_PROP_CHARGING_ENABLED,
					&val);
	if (ret)
		dev_err_ratelimited(bat->dev, "cannot control the charger: %d\n",
				    ret);
}

static void sc2723_battery_work(struct work_struct *work)
{
	struct sc2723_battery *bat = container_of(work, struct sc2723_battery,
						  work.work);
	int percent = bat->percent, temp = bat->temp, ret;
	enum stop_reason stop = bat->stop;
	int status = bat->charger_status;
	unsigned long delay = POLL_NORMAL;
	bool online = bat->online;

	mutex_lock(&bat->lock);
	ret = sc2723_measure(bat);
	sc2723_measure_temp(bat);
	sc2723_read_charger(bat);
	if (!ret) {
		bat->gauge_errors = 0;
		bat->rest = abs(bat->ma) < REST_MA ? bat->rest + 1 : 0;
		sc2723_update_percent(bat);
	} else if (bat->gauge_errors < ERRORS_MAX) {
		bat->gauge_errors++;
	}
	sc2723_guard(bat);
	mutex_unlock(&bat->lock);

	if (percent != bat->percent || temp / 10 != bat->temp / 10 ||
	    stop != bat->stop || online != bat->online ||
	    status != bat->charger_status)
		power_supply_changed(bat->psy);

	/* also look again soon when the charger was only just switched on */
	if (atomic_add_unless(&bat->looks, -1, 0) ||
	    (bat->online && bat->stop == RUN &&
	     bat->charger_status == POWER_SUPPLY_STATUS_NOT_CHARGING))
		delay = POLL_SETTLING;
	/*
	 * Nothing else stops an overheating or overcharged battery, so stay
	 * awake while a charger is connected.
	 */
	if (bat->online)
		pm_stay_awake(bat->dev);
	else
		pm_relax(bat->dev);

	schedule_delayed_work(&bat->work, delay);
}

/* The charger saw a cable event. */
static int sc2723_battery_notify(struct notifier_block *nb,
				 unsigned long event, void *data)
{
	struct sc2723_battery *bat = container_of(nb, struct sc2723_battery,
						  nb);

	if (event == PSY_EVENT_PROP_CHANGED && data != bat->psy) {
		atomic_set(&bat->looks, CABLE_LOOKS);
		mod_delayed_work(system_wq, &bat->work, HZ / 5);
	}
	return NOTIFY_OK;
}

static int sc2723_battery_status(struct sc2723_battery *bat)
{
	if (!bat->charger)
		return bat->ma > 0 ? POWER_SUPPLY_STATUS_CHARGING :
				     POWER_SUPPLY_STATUS_DISCHARGING;
	if (!bat->online)
		return POWER_SUPPLY_STATUS_DISCHARGING;
	if (bat->stop != RUN)
		return POWER_SUPPLY_STATUS_NOT_CHARGING;
	return bat->charger_status;
}

static int sc2723_battery_health(struct sc2723_battery *bat)
{
	switch (bat->stop) {
	case HOT:
		return POWER_SUPPLY_HEALTH_OVERHEAT;
	case COLD:
		return POWER_SUPPLY_HEALTH_COLD;
	case OVERVOLTAGE:
		return POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	case TOO_LONG:
		return POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE;
	case NO_TEMP:
	case NO_GAUGE:
		return POWER_SUPPLY_HEALTH_UNSPEC_FAILURE;
	default:
		return bat->have_temp ? POWER_SUPPLY_HEALTH_GOOD :
					POWER_SUPPLY_HEALTH_UNKNOWN;
	}
}

static int sc2723_battery_get_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	struct sc2723_battery *bat = power_supply_get_drvdata(psy);
	int ret = 0;

	mutex_lock(&bat->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = sc2723_battery_status(bat);
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = sc2723_battery_health(bat);
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;	/* the phone does not run without */
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = bat->percent;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = sc2723_measure(bat);
		val->intval = bat->mv * 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = sc2723_measure(bat);
		val->intval = bat->ma * 1000;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
		val->intval = sc2723_open_circuit_mv(bat) * 1000;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		if (!bat->have_temp)
			ret = -ENODATA;
		val->intval = bat->temp;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = bat->design_mah * 1000;
		break;
	default:
		ret = -EINVAL;
	}
	mutex_unlock(&bat->lock);
	return ret;
}

static enum power_supply_property sc2723_battery_properties[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
};

static const struct power_supply_desc sc2723_battery_desc = {
	.name		= "battery",
	.type		= POWER_SUPPLY_TYPE_BATTERY,
	.properties	= sc2723_battery_properties,
	.num_properties	= ARRAY_SIZE(sc2723_battery_properties),
	.get_property	= sc2723_battery_get_property,
};

/* One byte of the PMIC's one-time memory; it is stored inverted. */
static int sc2723_efuse_read(struct sc2723_battery *bat, int block)
{
	unsigned int val;
	int ret;

	ret = regmap_write(bat->map, SC2723_EFUSE_BLOCK, block);
	if (!ret)
		ret = regmap_write(bat->map, SC2723_EFUSE_MODE,
				   EFUSE_MODE_READ);
	if (!ret)
		ret = regmap_read_poll_timeout(bat->map, SC2723_EFUSE_STATUS,
					       val, !(val & EFUSE_STATUS_READ),
					       100, 100000);
	if (!ret)
		ret = regmap_read(bat->map, SC2723_EFUSE_DATA, &val);
	return ret ?: ~val & 0xff;
}

static int sc2723_efuse_bits(struct sc2723_battery *bat, int block, int shift,
			     int width)
{
	int low = sc2723_efuse_read(bat, block);
	int high = sc2723_efuse_read(bat, block + 1);

	if (low < 0 || high < 0)
		return -EIO;
	return (high << 8 | low) >> shift & (BIT(width) - 1);
}

static int sc2723_calibrate(struct sc2723_battery *bat)
{
	int at_4200 = 2916, at_3600 = 2507;	/* typical, if none stored */
	int flags, a, b, zero;
	u32 real = 200, spec = 200;		/* sense resistor */

	regmap_update_bits(bat->map, SC2723_MODULE_EN, MODULE_EN_EFUSE,
			   MODULE_EN_EFUSE);
	flags = sc2723_efuse_read(bat, 0);
	a = sc2723_efuse_bits(bat, 12, 0, 9);
	b = sc2723_efuse_bits(bat, 14, 2, 6);
	zero = sc2723_efuse_bits(bat, 13, 1, 9);
	regmap_update_bits(bat->map, SC2723_MODULE_EN, MODULE_EN_EFUSE, 0);

	if (flags >= 0 && !(flags & BIT(7)) && a > 0 && b >= 0) {
		at_4200 = a + 6963 - 4096 - 256;
		at_3600 = at_4200 - 410 - b + 16;
	} else {
		dev_warn(bat->dev, "no calibration stored, using typical values\n");
	}

	of_property_read_u32_index(bat->dev->of_node, "sprd,sense-resistor", 0,
				   &real);
	of_property_read_u32_index(bat->dev->of_node, "sprd,sense-resistor", 1,
				   &spec);
	if (!spec || at_4200 <= at_3600)
		return -EINVAL;

	bat->volt_per_1000 = ((at_4200 - at_3600) * 10 + 3) / 6;
	bat->volt_offset = -(at_4200 * 10 - bat->volt_per_1000 * 42) / 10;
	bat->cur_per_1000 = (bat->volt_per_1000 * 4 * real + spec / 2) / spec;
	bat->counts_per_percent = div_u64((u64)bat->design_mah *
			bat->cur_per_1000 * SAMPLES_PER_HOUR, 100 * 1000);
	/* like the vendor kernel, show the zero-current error but ignore it */
	dev_info(bat->dev, "calibration %d %d %d: %d/V%+d, %d/A\n", at_4200,
		 at_3600, zero - 256, bat->volt_per_1000, bat->volt_offset,
		 bat->cur_per_1000);
	return bat->counts_per_percent > 0 ? 0 : -EINVAL;
}

static int sc2723_read_table(struct device *dev, const char *name,
			     struct pair **table)
{
	int i, n = of_property_count_u32_elems(dev->of_node, name);

	if (n < 4 || n % 2)
		return -EINVAL;
	*table = devm_kcalloc(dev, n / 2, sizeof(**table), GFP_KERNEL);
	if (!*table)
		return -ENOMEM;
	if (of_property_read_u32_array(dev->of_node, name, (u32 *)*table, n))
		return -EINVAL;
	/* same direction all the way, or the interpolation divides by zero */
	for (i = 1; i < n / 2; i++)
		if ((*table)[i].x == (*table)[i - 1].x ||
		    ((*table)[i].x > (*table)[i - 1].x) !=
		    ((*table)[1].x > (*table)[0].x))
			return -EINVAL;
	return n / 2;
}

static int sc2723_first_percent(struct sc2723_battery *bat)
{
	unsigned int user;
	int ret, guess;

	guess = interpolate(bat->ocv, bat->n_ocv, sc2723_open_circuit_mv(bat));
	ret = regmap_read(bat->map, bat->base + FGU_USER_STATUS, &user);
	if (ret)
		return guess;

	dev_info(bat->dev, "%d mV, %d mA: about %d%%, saved state %#x\n",
		 bat->mv, bat->ma, guess, user);
	if ((user & USER_BOOT) == USER_BOOT_FIRST ||
	    (user & USER_CAPACITY) > 100)
		return guess;
	return user & USER_CAPACITY;
}

static void sc2723_battery_stop(void *data)
{
	struct sc2723_battery *bat = data;

	power_supply_unreg_notifier(&bat->nb);
	cancel_delayed_work_sync(&bat->work);
	sc2723_set_voltage(bat, false);		/* nobody watches any more */
	if (bat->charger)
		power_supply_put(bat->charger);
}

static int sc2723_battery_probe(struct platform_device *pdev)
{
	struct power_supply_config config = { };
	struct device *dev = &pdev->dev;
	struct sc2723_battery *bat;
	int ret;

	bat = devm_kzalloc(dev, sizeof(*bat), GFP_KERNEL);
	if (!bat)
		return -ENOMEM;
	bat->dev = dev;
	platform_set_drvdata(pdev, bat);
	bat->percent = -1;
	bat->charger_status = POWER_SUPPLY_STATUS_UNKNOWN;
	mutex_init(&bat->lock);
	INIT_DELAYED_WORK(&bat->work, sc2723_battery_work);

	bat->map = dev_get_regmap(dev->parent, NULL);
	if (!bat->map)
		return -ENODEV;
	bat->temp_adc = devm_iio_channel_get(dev, "temperature");
	if (IS_ERR(bat->temp_adc))
		return PTR_ERR(bat->temp_adc);

	ret = of_property_read_u32(dev->of_node, "reg", &bat->base);
	if (!ret)
		ret = of_property_read_u32(dev->of_node,
			"charge-full-design-milliamp-hours", &bat->design_mah);
	if (!ret)
		ret = of_property_read_u32(dev->of_node,
			"voltage-max-millivolt", &bat->max_mv);
	if (!ret)
		ret = of_property_read_u32(dev->of_node,
			"constant-charge-voltage-max-microvolt", &bat->full_uv);
	if (!ret)
		ret = of_property_read_u32(dev->of_node,
			"internal-resistance-milliohm", &bat->resistance);
	if (ret)
		return ret;
	bat->n_ocv = sc2723_read_table(dev, "ocv-capacity-table", &bat->ocv);
	if (bat->n_ocv < 0)
		return bat->n_ocv;
	bat->n_temps = sc2723_read_table(dev, "sprd,temperature-table",
					 &bat->temps);
	if (bat->n_temps < 0)
		return bat->n_temps;

	ret = regmap_update_bits(bat->map, SC2723_MODULE_EN, MODULE_EN_FGU,
				 MODULE_EN_FGU);
	if (!ret)
		ret = regmap_update_bits(bat->map, SC2723_RTC_CLK_EN,
					 RTC_CLK_EN_FGU, RTC_CLK_EN_FGU);
	if (ret)
		return ret;
	usleep_range(200, 300);

	ret = sc2723_calibrate(bat);
	if (!ret)
		ret = sc2723_measure(bat);
	if (ret)
		return ret;
	bat->percent = sc2723_first_percent(bat);
	ret = sc2723_set_percent(bat, bat->percent);
	if (ret)
		return ret;
	sc2723_save_percent(bat, bat->percent);
	sc2723_measure_temp(bat);

	config.drv_data = bat;
	config.of_node = dev->of_node;
	bat->psy = devm_power_supply_register(dev, &sc2723_battery_desc,
					      &config);
	if (IS_ERR(bat->psy))
		return PTR_ERR(bat->psy);

	bat->nb.notifier_call = sc2723_battery_notify;
	ret = power_supply_reg_notifier(&bat->nb);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, sc2723_battery_stop, bat);
	if (ret)
		return ret;
	device_init_wakeup(dev, true);
	schedule_delayed_work(&bat->work, 0);
	return 0;
}

static void sc2723_battery_shutdown(struct platform_device *pdev)
{
	struct sc2723_battery *bat = platform_get_drvdata(pdev);

	power_supply_unreg_notifier(&bat->nb);
	cancel_delayed_work_sync(&bat->work);
	sc2723_set_voltage(bat, false);
}

static int __maybe_unused sc2723_battery_suspend(struct device *dev)
{
	struct sc2723_battery *bat = dev_get_drvdata(dev);
	bool online;

	cancel_delayed_work_sync(&bat->work);
	mutex_lock(&bat->lock);
	sc2723_read_charger(bat);
	online = bat->online;
	mutex_unlock(&bat->lock);

	/* asked again, in case it came just now; the cable detector wakes us */
	if (!online)
		return 0;
	schedule_delayed_work(&bat->work, 0);
	return -EBUSY;
}

static int __maybe_unused sc2723_battery_resume(struct device *dev)
{
	struct sc2723_battery *bat = dev_get_drvdata(dev);

	atomic_set(&bat->looks, CABLE_LOOKS);
	schedule_delayed_work(&bat->work, 0);
	return 0;
}

static SIMPLE_DEV_PM_OPS(sc2723_battery_pm_ops, sc2723_battery_suspend,
			 sc2723_battery_resume);

static const struct of_device_id sc2723_battery_of_match[] = {
	{ .compatible = "sprd,sc2723-battery" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc2723_battery_of_match);

static struct platform_driver sc2723_battery_driver = {
	.probe		= sc2723_battery_probe,
	.shutdown	= sc2723_battery_shutdown,
	.driver		= {
		.name		= "sc2723-battery",
		.of_match_table	= sc2723_battery_of_match,
		.pm		= &sc2723_battery_pm_ops,
	},
};
module_platform_driver(sc2723_battery_driver);

MODULE_DESCRIPTION("Spreadtrum SC2723 battery");
MODULE_LICENSE("GPL v2");
