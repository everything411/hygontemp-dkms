// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * hygontemp.c - Hygon Family 18h CPU core temperature monitor
 *
 * Standalone driver for DKMS on mainline kernels. Extracted from
 * Alibaba Dragonwell (龙蜥) k10temp.c, with CCD detection adapted
 * from zenpower (Ondrej Čerman).
 *
 * Hygon Family 18h CPUs use a different SMN access mechanism than AMD.
 * This driver implements SMN read directly through PCI config space on
 * the Hygon root device, eliminating the dependency on kernel-internal
 * hygon_nb infrastructure that only exists in the Dragonwell kernel.
 *
 * Temperature channels:
 *   Tctl            — CPU thermal control temperature
 *   Tdie            — Tctl − offset (currently 0)
 *   Tccd1–Tccd8     — Per-CCD temperature (actual count depends on SKU)
 *
 * Copyright (c) 2009 Clemens Ladisch <clemens@ladisch.de>
 * Copyright (c) 2020 Guenter Roeck <linux@roeck-us.net>
 * Copyright (C) 2024-2026 Chengdu Haiguang IC Design Co., Ltd.
 */

#include <linux/bitops.h>
#include <linux/err.h>
#include <linux/hwmon.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/pci_ids.h>
#include <linux/mutex.h>
#include <asm/processor.h>

MODULE_DESCRIPTION("Hygon Family 18h CPU core temperature monitor");
MODULE_AUTHOR("Extracted from Alibaba Dragonwell k10temp");
MODULE_LICENSE("GPL");

/* ========================================================
 * PCI Device IDs for Hygon (vendor 0x1d94)
 * Not upstream in mainline pci_ids.h — defined locally.
 * ========================================================
 */

/* Root devices (DF/SMN master) */
#define HYGON_ROOT_18H		0x1450
#define HYGON_ROOT_18H_M04H	0x1480
#define HYGON_ROOT_18H_M05H	0x14a0

/* DF Function 3 (misc) — our PCI driver binds to these */
#define HYGON_DF3_18H		0x1463
#define HYGON_DF3_18H_M04H	0x1493
#define HYGON_DF3_18H_M05H	0x14b3
#define HYGON_DF3_18H_M10H	0x14d3
#define HYGON_DF3_18H_M18H	0x2013

/* DF Function 1 / 5 (for DF ID lookup on f18h_m4h) */
#define HYGON_DF1_18H_M04H	0x1491
#define HYGON_DF1_18H_M05H	0x14b1
#define HYGON_DF5_18H_M06H	0x14b5

#ifndef PCI_VENDOR_ID_HYGON
#define PCI_VENDOR_ID_HYGON	0x1d94
#endif

#ifndef PCI_POSSIBLE_ERROR
#define PCI_POSSIBLE_ERROR(val)	((val) == (typeof(val))(~0ULL))
#endif

/* ========================================================
 * SMN (System Management Network) register access
 *
 *   pci_write_config_dword(root, 0x60, address)  — set SMN address
 *   pci_read_config_dword( root, 0x64, &value)   — read SMN data
 * ========================================================
 */

#define HYGON_SMN_INDEX_OFFSET	0x60
#define HYGON_SMN_DATA_OFFSET	0x64

static DEFINE_MUTEX(smn_mutex);

static int hygon_smn_read(struct pci_dev *root, u32 address, u32 *value)
{
	int err;

	mutex_lock(&smn_mutex);

	err = pci_write_config_dword(root, HYGON_SMN_INDEX_OFFSET, address);
	if (err)
		goto out_unlock;

	err = pci_read_config_dword(root, HYGON_SMN_DATA_OFFSET, value);
	if (err)
		goto out_unlock;

	if (PCI_POSSIBLE_ERROR(*value)) {
		err = -ENODEV;
		*value = 0;
	}

out_unlock:
	mutex_unlock(&smn_mutex);
	return err;
}

/* ========================================================
 * Root device discovery
 *
 * Find the Hygon root device on the same PCI bus as the
 * DF function 3 device being probed.
 * ========================================================
 */

static const struct pci_device_id hygon_root_ids[] = {
	{ PCI_DEVICE(PCI_VENDOR_ID_HYGON, HYGON_ROOT_18H) },
	{ PCI_DEVICE(PCI_VENDOR_ID_HYGON, HYGON_ROOT_18H_M04H) },
	{ PCI_DEVICE(PCI_VENDOR_ID_HYGON, HYGON_ROOT_18H_M05H) },
	{ 0, }
};

static struct pci_dev *find_root_for_misc(struct pci_dev *misc)
{
	struct pci_dev *root = NULL;

	while ((root = pci_get_device(PCI_VENDOR_ID_HYGON, PCI_ANY_ID,
				      root))) {
		if (!pci_match_id(hygon_root_ids, root))
			continue;
		if (pci_domain_nr(root->bus) == pci_domain_nr(misc->bus) &&
		    root->bus->number == misc->bus->number)
			return root;
	}
	return NULL;
}

static void put_pci_dev(void *p)
{
	pci_dev_put((struct pci_dev *)p);
}

/* ========================================================
 * DF ID retrieval (f18h_m4h multi-die support)
 *
 * On Hygon Family 18h model 4h–0fh, multiple DF interfaces
 * exist per socket. Only devices with DF ID < 4 should bind.
 *
 *   Model 4h–5h:  DF Function 1, offset 0x200, bits [23:20]
 *   Model 6h–0fh: DF Function 5, offset 0x180, bits [19:16]
 * ========================================================
 */

static int get_df_register(struct pci_dev *misc, u8 func,
			   int offset, u32 *value)
{
	u32 device;
	struct pci_dev *df_func = NULL;
	int ret;

	switch (func) {
	case 1:
		switch (boot_cpu_data.x86_model) {
		case 0x4:	device = HYGON_DF1_18H_M04H; break;
		case 0x5:
			device = (misc->device == HYGON_DF3_18H_M05H)
				? HYGON_DF1_18H_M05H : HYGON_DF1_18H_M04H;
			break;
		case 0x6 ... 0x8: device = HYGON_DF1_18H_M05H; break;
		default: return -ENODEV;
		}
		break;
	case 5:
		switch (boot_cpu_data.x86_model) {
		case 0x6 ... 0x8: device = HYGON_DF5_18H_M06H; break;
		default: return -ENODEV;
		}
		break;
	default:
		return -ENODEV;
	}

	while ((df_func = pci_get_device(PCI_VENDOR_ID_HYGON, device,
					 df_func))) {
		if (pci_domain_nr(df_func->bus) == pci_domain_nr(misc->bus) &&
		    df_func->bus->number == misc->bus->number &&
		    PCI_SLOT(df_func->devfn) == PCI_SLOT(misc->devfn))
			break;
	}
	if (!df_func)
		return -ENODEV;

	ret = pci_read_config_dword(df_func, offset, value);
	pci_dev_put(df_func);
	return ret;
}

static int get_df_id(struct pci_dev *misc, u8 *id)
{
	u32 value;
	int ret;

	if (boot_cpu_data.x86_model >= 0x6 &&
	    boot_cpu_data.x86_model <= 0xf) {
		ret = get_df_register(misc, 5, 0x180, &value);
		*id = (value >> 16) & 0xf;
	} else {
		ret = get_df_register(misc, 1, 0x200, &value);
		*id = (value >> 20) & 0xf;
	}
	return ret;
}

/* ========================================================
 * Thermal register definitions (Zen-compatible SMN layout)
 * ========================================================
 */

#define ZEN_REPORTED_TEMP_CTRL_BASE		0x00059800

#define ZEN_CCD_TEMP(offset, x)		(ZEN_REPORTED_TEMP_CTRL_BASE + \
					 (offset) + ((x) * 4))
#define ZEN_CCD_TEMP_VALID			BIT(11)
#define ZEN_CCD_TEMP_MASK			GENMASK(10, 0)

#define ZEN_CUR_TEMP_SHIFT			21
#define ZEN_CUR_TEMP_RANGE_SEL_MASK		BIT(19)
#define ZEN_CUR_TEMP_TJ_SEL_MASK		GENMASK(17, 16)

/* ========================================================
 * Driver data
 * ========================================================
 */

struct hygon_private {
	u32 index_2nd;		/* second CCD range start index    */
	u32 offset_2nd;		/* second CCD range base offset    */
};

struct hygontemp_data {
	struct pci_dev *pdev;
	struct pci_dev *root;		/* SMN root device          */
	int temp_offset;
	u32 show_temp;
	u32 ccd_offset;
	struct hygon_private *hpriv;
};

#define TCTL_BIT	0
#define TDIE_BIT	1
#define TCCD_BIT(x)	((x) + 2)

#define HAVE_TEMP(d, ch)	((d)->show_temp & BIT(ch))

/* ========================================================
 * Temperature readout
 * ========================================================
 */

static long get_raw_temp(struct hygontemp_data *data)
{
	u32 regval;
	long temp;

	hygon_smn_read(data->root, ZEN_REPORTED_TEMP_CTRL_BASE, &regval);
	temp = (regval >> ZEN_CUR_TEMP_SHIFT) * 125;

	if ((regval & ZEN_CUR_TEMP_RANGE_SEL_MASK) ||
	    (regval & ZEN_CUR_TEMP_TJ_SEL_MASK) == ZEN_CUR_TEMP_TJ_SEL_MASK)
		temp -= 49000;

	return temp;
}

static void hygon_read_ccd_temp(struct hygontemp_data *data, int channel,
				u32 *regval)
{
	struct hygon_private *hp = data->hpriv;

	if ((channel - 2) < hp->index_2nd)
		hygon_smn_read(data->root,
			       ZEN_CCD_TEMP(data->ccd_offset, channel - 2),
			       regval);
	else
		hygon_smn_read(data->root,
			       ZEN_CCD_TEMP(hp->offset_2nd,
					    channel - 2 - hp->index_2nd),
			       regval);
}

static const char *hygontemp_temp_label[] = {
	"Tctl",
	"Tdie",
	"Tccd1", "Tccd2", "Tccd3", "Tccd4",
	"Tccd5", "Tccd6", "Tccd7", "Tccd8",
};

/* ========================================================
 * hwmon temperature interface
 * ========================================================
 */

static int hygontemp_read_labels(struct device *dev,
				 enum hwmon_sensor_types type,
				 u32 attr, int channel, const char **str)
{
	if (type != hwmon_temp)
		return -EOPNOTSUPP;
	*str = hygontemp_temp_label[channel];
	return 0;
}

static int hygontemp_read_temp(struct device *dev, u32 attr, int channel,
			       long *val)
{
	struct hygontemp_data *data = dev_get_drvdata(dev);
	u32 regval;

	switch (attr) {
	case hwmon_temp_input:
		switch (channel) {
		case 0:		/* Tctl */
			*val = get_raw_temp(data);
			if (*val < 0) *val = 0;
			return 0;
		case 1:		/* Tdie */
			*val = get_raw_temp(data) - data->temp_offset;
			if (*val < 0) *val = 0;
			return 0;
		default:	/* Tccd{1-8} */
			if (data->hpriv)
				hygon_read_ccd_temp(data, channel, &regval);
			else
				hygon_smn_read(data->root,
					ZEN_CCD_TEMP(data->ccd_offset,
						     channel - 2),
					&regval);
			*val = (regval & ZEN_CCD_TEMP_MASK) * 125 - 49000;
			return 0;
		}
	case hwmon_temp_max:
		*val = 70 * 1000;
		return 0;
	default:
		return -EOPNOTSUPP;
	}
}

static int hygontemp_read(struct device *dev, enum hwmon_sensor_types type,
			  u32 attr, int channel, long *val)
{
	if (type != hwmon_temp)
		return -EOPNOTSUPP;
	return hygontemp_read_temp(dev, attr, channel, val);
}

static umode_t hygontemp_is_visible(const void *_data,
				    enum hwmon_sensor_types type,
				    u32 attr, int channel)
{
	const struct hygontemp_data *data = _data;

	if (type != hwmon_temp)
		return 0;

	switch (attr) {
	case hwmon_temp_input:
		return HAVE_TEMP(data, channel) ? 0444 : 0;
	case hwmon_temp_label:
		return HAVE_TEMP(data, channel) ? 0444 : 0;
	case hwmon_temp_max:
		return channel == 0 ? 0444 : 0;
	default:
		return 0;
	}
}

static const struct hwmon_channel_info * const hygontemp_info[] = {
	HWMON_CHANNEL_INFO(temp,
		HWMON_T_INPUT | HWMON_T_MAX | HWMON_T_LABEL,	/* Tctl */
		HWMON_T_INPUT | HWMON_T_LABEL,			/* Tdie */
		HWMON_T_INPUT | HWMON_T_LABEL,			/* Tccd1 */
		HWMON_T_INPUT | HWMON_T_LABEL,			/* Tccd2 */
		HWMON_T_INPUT | HWMON_T_LABEL,			/* Tccd3 */
		HWMON_T_INPUT | HWMON_T_LABEL,			/* Tccd4 */
		HWMON_T_INPUT | HWMON_T_LABEL,			/* Tccd5 */
		HWMON_T_INPUT | HWMON_T_LABEL,			/* Tccd6 */
		HWMON_T_INPUT | HWMON_T_LABEL,			/* Tccd7 */
		HWMON_T_INPUT | HWMON_T_LABEL),		/* Tccd8 */
	NULL
};

static const struct hwmon_ops hygontemp_hwmon_ops = {
	.is_visible = hygontemp_is_visible,
	.read = hygontemp_read,
	.read_string = hygontemp_read_labels,
};

static const struct hwmon_chip_info hygontemp_chip_info = {
	.ops = &hygontemp_hwmon_ops,
	.info = hygontemp_info,
};

/* ========================================================
 * CCD support detection
 *
 * Detection criteria (both must pass):
 *   1. Raw temperature data >= 200  (≈ -24°C, filters register noise)
 *   2. BIT(11) set, OR decoded temp in plausible range (0–100°C)
 * ========================================================
 */

#define CCD_TEMP_RAW_MIN	200

static bool ccd_temp_is_plausible(u32 regval)
{
	int temp_raw = regval & ZEN_CCD_TEMP_MASK;
	int temp = temp_raw * 125 - 49000;

	if (regval & ZEN_CCD_TEMP_VALID)
		return true;

	return temp >= 0 && temp <= 100000;
}

static void hygontemp_get_ccd_support(struct hygontemp_data *data, int limit)
{
	u32 regval;
	int i;

	for (i = 0; i < limit; i++) {
		if (hygon_smn_read(data->root,
				   ZEN_CCD_TEMP(data->ccd_offset, i),
				   &regval))
			continue;
		if ((regval & ZEN_CCD_TEMP_MASK) >= CCD_TEMP_RAW_MIN &&
		    ccd_temp_is_plausible(regval))
			data->show_temp |= BIT(TCCD_BIT(i));
	}
}

static void hygontemp_get_ccd_support_2nd(struct hygontemp_data *data,
					  int limit)
{
	struct hygon_private *hp = data->hpriv;
	u32 regval;
	int i;

	for (i = hp->index_2nd; i < limit; i++) {
		if (hygon_smn_read(data->root,
				   ZEN_CCD_TEMP(hp->offset_2nd,
						i - hp->index_2nd),
				   &regval))
			continue;
		if ((regval & ZEN_CCD_TEMP_MASK) >= CCD_TEMP_RAW_MIN &&
		    ccd_temp_is_plausible(regval))
			data->show_temp |= BIT(TCCD_BIT(i));
	}
}

/* ========================================================
 * Debug sysfs interface
 *
 * Shows raw SMN register values for exploration.
 *   cat /sys/class/hwmon/hwmonX/debug_data
 * ========================================================
 */

static const u32 debug_addrs[] = {
	/* Main temperature control */
	ZEN_REPORTED_TEMP_CTRL_BASE,
	/* CCD temps (first range offset 0x154) */
	ZEN_CCD_TEMP(0x154, 0), ZEN_CCD_TEMP(0x154, 1),
	ZEN_CCD_TEMP(0x154, 2), ZEN_CCD_TEMP(0x154, 3),
	ZEN_CCD_TEMP(0x154, 4), ZEN_CCD_TEMP(0x154, 5),
	ZEN_CCD_TEMP(0x154, 6), ZEN_CCD_TEMP(0x154, 7),
	/* CCD temps (second range offset 0x2f8, f18h_m4h) */
	ZEN_CCD_TEMP(0x2f8, 0), ZEN_CCD_TEMP(0x2f8, 1),
	ZEN_CCD_TEMP(0x2f8, 2), ZEN_CCD_TEMP(0x2f8, 3),
	ZEN_CCD_TEMP(0x2f8, 4), ZEN_CCD_TEMP(0x2f8, 5),
	ZEN_CCD_TEMP(0x2f8, 6), ZEN_CCD_TEMP(0x2f8, 7),
	/* Extra CCD-like area */
	0x000598BC, 0x0005994C,
};

static ssize_t debug_data_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct hygontemp_data *data = dev_get_drvdata(dev);
	int i, len = 0;
	u32 val;

	len += sprintf(buf + len,
		"VENDOR: Hygon Fam%xh M%02xh  SHOW_TEMP: 0x%04x\n"
		"ROOT: %s\n"
		"CCD_OFFSET: 0x%x  INDEX_2ND: %u  OFFSET_2ND: 0x%x\n\n",
		boot_cpu_data.x86, boot_cpu_data.x86_model,
		data->show_temp,
		data->root ? pci_name(data->root) : "none",
		data->ccd_offset,
		data->hpriv ? data->hpriv->index_2nd : 0,
		data->hpriv ? data->hpriv->offset_2nd : 0);

	len += sprintf(buf + len, "ADDR       = VALUE     (temp)\n");
	len += sprintf(buf + len, "------------------------------\n");

	for (i = 0; i < ARRAY_SIZE(debug_addrs); i++) {
		if (hygon_smn_read(data->root, debug_addrs[i], &val))
			continue;
		len += sprintf(buf + len, "%08x = %08x  %ld\n",
			debug_addrs[i], val,
			(long)(val & ZEN_CCD_TEMP_MASK) * 125 - 49000);
	}

	return len;
}

static DEVICE_ATTR_RO(debug_data);

static struct attribute *hygontemp_attrs[] = {
	&dev_attr_debug_data.attr,
	NULL
};

static const struct attribute_group hygontemp_group = {
	.attrs = hygontemp_attrs,
};

__ATTRIBUTE_GROUPS(hygontemp);

/* ========================================================
 * PCI probe
 * ========================================================
 */

static int hygontemp_probe(struct pci_dev *pdev,
			   const struct pci_device_id *id)
{
	struct device *dev = &pdev->dev;
	struct hygontemp_data *data;
	struct device *hwmon_dev;
	u8 df_id;
	int ret;

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->pdev = pdev;
	data->show_temp |= BIT(TCTL_BIT);	/* always show Tctl */

	/* Find SMN root device on same PCI bus */
	data->root = find_root_for_misc(pdev);
	if (!data->root) {
		dev_err(dev, "no Hygon root device for SMN\n");
		return -ENODEV;
	}
	ret = devm_add_action_or_reset(dev, put_pci_dev, data->root);
	if (ret)
		return ret;

	/* Verify CPU is Hygon Family 18h */
	if (boot_cpu_data.x86_vendor != X86_VENDOR_HYGON ||
	    boot_cpu_data.x86 != 0x18) {
		dev_err(dev, "not Hygon Family 18h\n");
		return -ENODEV;
	}

	/*
	 * Thermal setup.
	 *
	 * Family 18h model 4h–0fh (f18h_m4h): multi-die topology.
	 * Only bind to DF ID < 4 devices. Uses dual-range CCD
	 * addresses (first range offset 0x154, second 0x2f8).
	 *
	 * Other models: single-range CCD scan.
	 */
	if (boot_cpu_data.x86_model >= 0x4 &&
	    boot_cpu_data.x86_model <= 0xf) {
		if (get_df_id(pdev, &df_id)) {
			dev_err(dev, "Get DF ID failed\n");
			return -ENODEV;
		}

		dev_info(dev, "Hygon Fam18h M%02xh DF ID %d\n",
			 boot_cpu_data.x86_model, df_id);

		if (df_id >= 4)
			return 0;	/* silently skip */

		data->ccd_offset = 0x154;
		data->hpriv = devm_kzalloc(dev, sizeof(*data->hpriv),
					   GFP_KERNEL);
		if (!data->hpriv)
			return -ENOMEM;
		data->hpriv->index_2nd = 3;
		data->hpriv->offset_2nd = 0x2f8;

		hygontemp_get_ccd_support(data, data->hpriv->index_2nd);
		hygontemp_get_ccd_support_2nd(data, 8);
	} else {
		data->ccd_offset = 0x154;
		hygontemp_get_ccd_support(data, 8);
		dev_info(dev, "Hygon Fam18h M%02xh\n",
			 boot_cpu_data.x86_model);
	}

	hwmon_dev = devm_hwmon_device_register_with_info(dev, "hygontemp",
							 data,
							 &hygontemp_chip_info,
							 hygontemp_groups);
	return PTR_ERR_OR_ZERO(hwmon_dev);
}

/* ========================================================
 * PCI device ID table
 * ========================================================
 */

static const struct pci_device_id hygontemp_id_table[] = {
	{ PCI_VDEVICE(HYGON, HYGON_DF3_18H) },
	{ PCI_VDEVICE(HYGON, HYGON_DF3_18H_M04H) },
	{ PCI_VDEVICE(HYGON, HYGON_DF3_18H_M05H) },
	{ PCI_VDEVICE(HYGON, HYGON_DF3_18H_M10H) },
	{ PCI_VDEVICE(HYGON, HYGON_DF3_18H_M18H) },
	{ 0, }
};
MODULE_DEVICE_TABLE(pci, hygontemp_id_table);

static struct pci_driver hygontemp_driver = {
	.name = "hygontemp",
	.id_table = hygontemp_id_table,
	.probe = hygontemp_probe,
};

/* ========================================================
 * Module entry / exit
 *
 * Only loads on Hygon Family 18h CPUs. Earlier Hygon CPUs
 * (Family 17h compatible) are already handled by mainline
 * k10temp.
 * ========================================================
 */

static int __init hygontemp_init(void)
{
	if (boot_cpu_data.x86_vendor != X86_VENDOR_HYGON) {
		pr_debug("hygontemp: not Hygon CPU\n");
		return -ENODEV;
	}
	if (boot_cpu_data.x86 != 0x18) {
		pr_debug("hygontemp: Fam%d not supported\n",
			 boot_cpu_data.x86);
		return -ENODEV;
	}
	return pci_register_driver(&hygontemp_driver);
}

static void __exit hygontemp_exit(void)
{
	pci_unregister_driver(&hygontemp_driver);
}

module_init(hygontemp_init);
module_exit(hygontemp_exit);
