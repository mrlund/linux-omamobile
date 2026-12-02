// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2019-2020, The Linux Foundation. All rights reserved.
 * Copyright (c) 2022, Linaro Ltd
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */
#include <linux/auxiliary_bus.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/seq_file.h>
#include <linux/soc/qcom/pdr.h>
#include <linux/soc/qcom/pmic_glink.h>
#include <linux/math.h>
#include <linux/units.h>

#define BATTMGR_CHEMISTRY_LEN	4
#define BATTMGR_STRING_LEN	128

enum qcom_battmgr_variant {
	QCOM_BATTMGR_SC8280XP,
	QCOM_BATTMGR_SM8350,
	QCOM_BATTMGR_SM8550,
	QCOM_BATTMGR_X1E80100,
};

#define BATTMGR_BAT_STATUS		0x1

#define BATTMGR_REQUEST_NOTIFICATION	0x4

#define BATTMGR_NOTIFICATION		0x7
#define NOTIF_BAT_PROPERTY		0x30
#define NOTIF_USB_PROPERTY		0x32
#define NOTIF_WLS_PROPERTY		0x34
#define NOTIF_BAT_STATUS		0x80
#define NOTIF_BAT_INFO			0x81
#define NOTIF_BAT_CHARGING_STATE	0x83

#define BATTMGR_BAT_INFO		0x9

#define BATTMGR_BAT_DISCHARGE_TIME	0xc

#define BATTMGR_BAT_CHARGE_TIME		0xd

#define BATTMGR_BAT_PROPERTY_GET	0x30
#define BATTMGR_BAT_PROPERTY_SET	0x31
#define BATT_STATUS			0
#define BATT_HEALTH			1
#define BATT_PRESENT			2
#define BATT_CHG_TYPE			3
#define BATT_CAPACITY			4
#define BATT_SOH			5
#define BATT_VOLT_OCV			6
#define BATT_VOLT_NOW			7
#define BATT_VOLT_MAX			8
#define BATT_CURR_NOW			9
#define BATT_CHG_CTRL_LIM		10
#define BATT_CHG_CTRL_LIM_MAX		11
#define BATT_TEMP			12
#define BATT_TECHNOLOGY			13
#define BATT_CHG_COUNTER		14
#define BATT_CYCLE_COUNT		15
#define BATT_CHG_FULL_DESIGN		16
#define BATT_CHG_FULL			17
#define BATT_MODEL_NAME			18
#define BATT_TTF_AVG			19
#define BATT_TTE_AVG			20
#define BATT_RESISTANCE			21
#define BATT_POWER_NOW			22
#define BATT_POWER_AVG			23
#define BATT_CHG_CTRL_EN		24
#define BATT_CHG_CTRL_START_THR		25
#define BATT_CHG_CTRL_END_THR		26

#define BATTMGR_USB_PROPERTY_GET	0x32
#define BATTMGR_USB_PROPERTY_SET	0x33
#define USB_ONLINE			0
#define USB_VOLT_NOW			1
#define USB_VOLT_MAX			2
#define USB_CURR_NOW			3
#define USB_CURR_MAX			4
#define USB_INPUT_CURR_LIMIT		5
#define USB_TYPE			6
#define USB_ADAP_TYPE			7
#define USB_MOISTURE_DET_EN		8
#define USB_MOISTURE_DET_STS		9

#define BATTMGR_WLS_PROPERTY_GET	0x34
#define BATTMGR_WLS_PROPERTY_SET	0x35
#define WLS_ONLINE			0
#define WLS_VOLT_NOW			1
#define WLS_VOLT_MAX			2
#define WLS_CURR_NOW			3
#define WLS_CURR_MAX			4
#define WLS_TYPE			5
#define WLS_BOOST_EN			6

#define BATTMGR_CHG_CTRL_LIMIT_EN	0x48
#define CHARGE_CTRL_START_THR_MIN	50
#define CHARGE_CTRL_START_THR_MAX	95
#define CHARGE_CTRL_END_THR_MIN		55
#define CHARGE_CTRL_END_THR_MAX		100
#define CHARGE_CTRL_DELTA_SOC		5

/*
 * OnePlus 13 (dodge, SM8750) runs the Oplus ADSP charger firmware. It speaks
 * the SM8550 battmgr protocol with Oplus extensions. Values below are taken
 * from OnePlusOSS android_kernel_modules_and_devicetree_oneplus_sm8750,
 * branch oneplus/sm8750_b_16.0.0_oneplus_13,
 * vendor/oplus/kernel/charger/v2/charger_ic/oplus_hal_adsp.{c,h}, non-SoCCP
 * path (the stock device tree has no oplus,soccp_support).
 *
 * Note that battery property IDs 24..26 mean CHG_EN/SET_PDO/SET_QC on this
 * firmware, not the CHG_CTRL_* thresholds used by the SM8550 variant.
 */
#define OPLUS_OPCODE_OEM_READ_BUFFER	0x10000
#define OPLUS_OPCODE_PPS_READ_BUFFER	0x10004
#define OPLUS_OPCODE_PD_INFO_BUFFER	0x1000a
#define OPLUS_OEM_BUF_WORDS		128

#define OPLUS_BATT_SET_PDO		25
#define OPLUS_BATT_SET_COOL_DOWN	28
#define OPLUS_BATT_SET_MATCH_TEMP	29
#define OPLUS_BATT_UI_SOC		45
#define OPLUS_BATT_AP_FASTCHG_ALLOW	46

#define OPLUS_USB_TEMP			10
#define OPLUS_USB_REAL_TYPE		11
#define OPLUS_USB_ADAP_SUBTYPE		13
#define OPLUS_USB_VOOCPHY_STATUS	15
#define OPLUS_USB_VOOCPHY_ENABLE	16
#define OPLUS_USB_CID_STATUS		21
#define OPLUS_USB_VOOC_FAST_CHG_TYPE	26
#define OPLUS_USB_GET_PPS_TYPE		32
#define OPLUS_USB_IN_STATUS		50
#define OPLUS_USB_ADAPTER_SVID		76

/* OEM read buffer words (oplus_hal_adsp.c, oplus_adsp_gauge) */
#define OPLUS_OEM_TBAT			0	/* 0.1 degC */
#define OPLUS_OEM_IBAT			1	/* uA, signed */
#define OPLUS_OEM_VBAT			2	/* uV */
#define OPLUS_OEM_SOC			3	/* percent * 100 */
#define OPLUS_OEM_VALID			14	/* stock: gates full-charge only */
#define OPLUS_OEM_DUMP_WORDS		15

/* BC_NOTIFY_IND payloads used by the Oplus firmware */
#define OPLUS_NOTIF_VOOC_STATUS		0x48
#define OPLUS_NOTIF_PD_SVOOC		0x56

/* USB_VOOCPHY_STATUS low byte, oplus_adsp_voocphy.h FASTCHG_STATUS */
#define OPLUS_VPHY_PRESENT		1
#define OPLUS_VPHY_ONGOING		2
#define OPLUS_VPHY_ABSENT		3
#define OPLUS_VPHY_FULL			4
#define OPLUS_VPHY_BAD_CONNECTED	5
#define OPLUS_VPHY_BATT_TEMP_OVER	6
#define OPLUS_VPHY_BTB_TEMP_OVER	7
#define OPLUS_VPHY_DUMMY_START		8
#define OPLUS_VPHY_ADAPTER_COPYCAT	9
#define OPLUS_VPHY_ERR_COMMU		10
#define OPLUS_VPHY_SWITCH_TEMP_RANGE	11
#define OPLUS_VPHY_COMMU_TIME_OUT	12
#define OPLUS_VPHY_COMMU_CLK_ERR	13
#define OPLUS_VPHY_COMMU_SEND_ERR	14
#define OPLUS_VPHY_HW_VBATT_HIGH	15
#define OPLUS_VPHY_HW_TBATT_HIGH	16
#define OPLUS_VPHY_CRASH		17
#define OPLUS_NOTIF_FIRST		0x48
#define OPLUS_NOTIF_LAST		0x90

/* PD source capability decoding (USB PD 3.x) */
#define PD_PDO_TYPE(pdo)		(((pdo) >> 30) & 0x3)
#define PD_PDO_TYPE_FIXED		0
#define PD_PDO_TYPE_AUGMENTED		3
#define PD_PDO_FIXED_MV(pdo)		((((pdo) >> 10) & 0x3ff) * 50)
#define PD_PDO_FIXED_MA(pdo)		(((pdo) & 0x3ff) * 10)
#define PD_PDO_PPS_MAX_MV(pdo)		((((pdo) >> 17) & 0xff) * 100)
#define PD_PDO_PPS_MIN_MV(pdo)		((((pdo) >> 8) & 0xff) * 100)
#define PD_PDO_PPS_MA(pdo)		(((pdo) & 0x7f) * 50)
#define OPLUS_PPS_PDO_MAX		7

struct qcom_battmgr_enable_request {
	struct pmic_glink_hdr hdr;
	__le32 battery_id;
	__le32 power_state;
	__le32 low_capacity;
	__le32 high_capacity;
};

struct qcom_battmgr_property_request {
	struct pmic_glink_hdr hdr;
	__le32 battery;
	__le32 property;
	__le32 value;
};

struct qcom_battmgr_update_request {
	struct pmic_glink_hdr hdr;
	__le32 battery_id;
};

struct qcom_battmgr_charge_time_request {
	struct pmic_glink_hdr hdr;
	__le32 battery_id;
	__le32 percent;
	__le32 reserved;
};

struct qcom_battmgr_discharge_time_request {
	struct pmic_glink_hdr hdr;
	__le32 battery_id;
	__le32 rate; /* 0 for current rate */
	__le32 reserved;
};

struct qcom_battmgr_charge_ctrl_request {
	struct pmic_glink_hdr hdr;
	__le32 enable;
	__le32 target_soc;
	__le32 delta_soc;
};

struct qcom_battmgr_oplus_buf_request {
	struct pmic_glink_hdr hdr;
	__le32 data_size;
};

struct qcom_battmgr_oplus_buf_resp {
	struct pmic_glink_hdr hdr;
	__le32 data_buffer[OPLUS_OEM_BUF_WORDS];
	__le32 data_size;
};

struct qcom_battmgr_message {
	struct pmic_glink_hdr hdr;
	union {
		struct {
			__le32 property;
			__le32 value;
			__le32 result;
		} intval;
		struct {
			__le32 property;
			char model[BATTMGR_STRING_LEN];
		} strval;
		struct {
			/*
			 * 0: mWh
			 * 1: mAh
			 */
			__le32 power_unit;
			__le32 design_capacity;
			__le32 last_full_capacity;
			/*
			 * 0 nonrechargable
			 * 1 rechargable
			 */
			__le32 battery_tech;
			__le32 design_voltage; /* mV */
			__le32 capacity_low;
			__le32 capacity_warning;
			__le32 cycle_count;
			/* thousandth of percent */
			__le32 accuracy;
			__le32 max_sample_time_ms;
			__le32 min_sample_time_ms;
			__le32 max_average_interval_ms;
			__le32 min_average_interval_ms;
			/* granularity between low and warning */
			__le32 capacity_granularity1;
			/* granularity between warning and full */
			__le32 capacity_granularity2;
			/*
			 * 0: no
			 * 1: cold
			 * 2: hot
			 */
			__le32 swappable;
			__le32 capabilities;
			char model_number[BATTMGR_STRING_LEN];
			char serial_number[BATTMGR_STRING_LEN];
			char battery_type[BATTMGR_STRING_LEN];
			char oem_info[BATTMGR_STRING_LEN];
			char battery_chemistry[BATTMGR_CHEMISTRY_LEN];
			char uid[BATTMGR_STRING_LEN];
			__le32 critical_bias;
			u8 day;
			u8 month;
			__le16 year;
			__le32 battery_id;
		} info;
		struct {
			/*
			 * BIT(0) discharging
			 * BIT(1) charging
			 * BIT(2) critical low
			 */
			__le32 battery_state;
			/* mWh or mAh, based on info->power_unit */
			__le32 capacity;
			__le32 rate;
			/* mv */
			__le32 battery_voltage;
			/*
			 * BIT(0) power online
			 * BIT(1) discharging
			 * BIT(2) charging
			 * BIT(3) battery critical
			 */
			__le32 power_state;
			/*
			 * 1: AC
			 * 2: USB
			 * 3: Wireless
			 */
			__le32 charging_source;
			__le32 temperature;
		} status;
		__le32 time;
		__le32 notification;
	};
};

#define BATTMGR_CHARGING_SOURCE_AC	1
#define BATTMGR_CHARGING_SOURCE_USB	2
#define BATTMGR_CHARGING_SOURCE_WIRELESS 3

enum qcom_battmgr_unit {
	QCOM_BATTMGR_UNIT_mWh = 0,
	QCOM_BATTMGR_UNIT_mAh = 1
};

struct qcom_battmgr_info {
	bool valid;

	bool present;
	unsigned int charge_type;
	unsigned int design_capacity;
	unsigned int last_full_capacity;
	unsigned int voltage_max_design;
	unsigned int voltage_max;
	unsigned int capacity_low;
	unsigned int capacity_warning;
	unsigned int cycle_count;
	unsigned int charge_count;
	unsigned int charge_ctrl_start;
	unsigned int charge_ctrl_end;
	char model_number[BATTMGR_STRING_LEN];
	char serial_number[BATTMGR_STRING_LEN];
	char oem_info[BATTMGR_STRING_LEN];
	unsigned char technology;
	unsigned char day;
	unsigned char month;
	unsigned short year;
};

struct qcom_battmgr_status {
	unsigned int status;
	unsigned int health;
	unsigned int capacity;
	unsigned int percent;
	int current_now;
	int power_now;
	unsigned int voltage_now;
	unsigned int voltage_ocv;
	unsigned int temperature;
	unsigned int resistance;
	unsigned int soh_percent;

	unsigned int discharge_time;
	unsigned int charge_time;
};

struct qcom_battmgr_ac {
	bool online;
};

struct qcom_battmgr_usb {
	bool online;
	unsigned int voltage_now;
	unsigned int voltage_max;
	unsigned int current_now;
	unsigned int current_max;
	unsigned int current_limit;
	unsigned int usb_type;
};

struct qcom_battmgr_wireless {
	bool online;
	unsigned int voltage_now;
	unsigned int voltage_max;
	unsigned int current_now;
	unsigned int current_max;
};

struct qcom_battmgr {
	struct device *dev;
	struct pmic_glink_client *client;

	enum qcom_battmgr_variant variant;

	struct power_supply *ac_psy;
	struct power_supply *bat_psy;
	struct power_supply *usb_psy;
	struct power_supply *wls_psy;

	enum qcom_battmgr_unit unit;

	int error;
	struct completion ack;

	bool service_up;

	struct qcom_battmgr_info info;
	struct qcom_battmgr_status status;
	struct qcom_battmgr_ac ac;
	struct qcom_battmgr_usb usb;
	struct qcom_battmgr_wireless wireless;

	struct work_struct enable_work;

	/*
	 * @lock is used to prevent concurrent power supply requests to the
	 * firmware, as it then stops responding.
	 */
	struct mutex lock;

	/* OnePlus 13 Oplus firmware extensions */
	bool oplus;
	u32 oplus_val;
	u32 oplus_buf[OPLUS_OEM_BUF_WORDS];
	u32 oplus_buf_len;
	u32 oplus_last_notif;
	u32 oplus_notif_count;
	u32 oplus_vooc_status;
	u32 oplus_vooc_notif_count;
	struct work_struct oplus_vooc_work;
	struct dentry *oplus_debugfs;

	/* Optional writes (module parameters, default off) */
	struct delayed_work oplus_ctl_work;
	/* serialises the optional-write state below and the worker */
	struct mutex oplus_ctl_lock;
	int oplus_gen;
	bool oplus_fault;
	bool oplus_saved_valid;
	u32 oplus_saved_icl;
	u32 oplus_saved_fcc;
	u32 oplus_saved_fcc_max;
	bool oplus_pd9v_on;
	bool oplus_pd9v_unsupported;
	unsigned int oplus_pd_icl_ma;
	unsigned int oplus_pd_fcc_ma;
	unsigned int oplus_pd_low_vbus;
	unsigned int oplus_pd_over_ibus;
	bool oplus_pd_svooc;
	bool oplus_vooc_on;
	bool oplus_vooc_unsupported;
	bool oplus_vooc_seen;
	unsigned long oplus_vooc_since;
	unsigned int oplus_vooc_cap_ma;
	unsigned int oplus_vooc_over_ibus;
};

static int qcom_battmgr_request(struct qcom_battmgr *battmgr, void *data, size_t len)
{
	unsigned long left;
	int ret;

	reinit_completion(&battmgr->ack);

	battmgr->error = 0;

	ret = pmic_glink_send(battmgr->client, data, len);
	if (ret < 0)
		return ret;

	left = wait_for_completion_timeout(&battmgr->ack, HZ);
	if (!left)
		return -ETIMEDOUT;

	return battmgr->error;
}

static int qcom_battmgr_request_property(struct qcom_battmgr *battmgr, int opcode,
					 int property, u32 value)
{
	struct qcom_battmgr_property_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(opcode),
		.battery = cpu_to_le32(0),
		.property = cpu_to_le32(property),
		.value = cpu_to_le32(value),
	};

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static int qcom_battmgr_update_status(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_update_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_BAT_STATUS),
		.battery_id = cpu_to_le32(0),
	};

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static int qcom_battmgr_update_info(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_update_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_BAT_INFO),
		.battery_id = cpu_to_le32(0),
	};

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static int qcom_battmgr_update_charge_time(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_charge_time_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_BAT_CHARGE_TIME),
		.battery_id = cpu_to_le32(0),
		.percent = cpu_to_le32(100),
	};

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static int qcom_battmgr_update_discharge_time(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_discharge_time_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_BAT_DISCHARGE_TIME),
		.battery_id = cpu_to_le32(0),
		.rate = cpu_to_le32(0),
	};

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static const u8 sm8350_bat_prop_map[] = {
	[POWER_SUPPLY_PROP_STATUS] = BATT_STATUS,
	[POWER_SUPPLY_PROP_HEALTH] = BATT_HEALTH,
	[POWER_SUPPLY_PROP_PRESENT] = BATT_PRESENT,
	[POWER_SUPPLY_PROP_CHARGE_TYPE] = BATT_CHG_TYPE,
	[POWER_SUPPLY_PROP_CAPACITY] = BATT_CAPACITY,
	[POWER_SUPPLY_PROP_VOLTAGE_OCV] = BATT_VOLT_OCV,
	[POWER_SUPPLY_PROP_VOLTAGE_NOW] = BATT_VOLT_NOW,
	[POWER_SUPPLY_PROP_VOLTAGE_MAX] = BATT_VOLT_MAX,
	[POWER_SUPPLY_PROP_CURRENT_NOW] = BATT_CURR_NOW,
	[POWER_SUPPLY_PROP_TEMP] = BATT_TEMP,
	[POWER_SUPPLY_PROP_TECHNOLOGY] = BATT_TECHNOLOGY,
	[POWER_SUPPLY_PROP_CHARGE_COUNTER] =  BATT_CHG_COUNTER,
	[POWER_SUPPLY_PROP_CYCLE_COUNT] = BATT_CYCLE_COUNT,
	[POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN] =  BATT_CHG_FULL_DESIGN,
	[POWER_SUPPLY_PROP_CHARGE_FULL] = BATT_CHG_FULL,
	[POWER_SUPPLY_PROP_MODEL_NAME] = BATT_MODEL_NAME,
	[POWER_SUPPLY_PROP_TIME_TO_FULL_AVG] = BATT_TTF_AVG,
	[POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG] = BATT_TTE_AVG,
	[POWER_SUPPLY_PROP_INTERNAL_RESISTANCE] = BATT_RESISTANCE,
	[POWER_SUPPLY_PROP_STATE_OF_HEALTH] = BATT_SOH,
	[POWER_SUPPLY_PROP_POWER_NOW] = BATT_POWER_NOW,
	[POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD] = BATT_CHG_CTRL_START_THR,
	[POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD] = BATT_CHG_CTRL_END_THR,
};

static int qcom_battmgr_bat_sm8350_update(struct qcom_battmgr *battmgr,
					  enum power_supply_property psp)
{
	unsigned int prop;
	int ret;

	if (psp >= ARRAY_SIZE(sm8350_bat_prop_map))
		return -EINVAL;

	prop = sm8350_bat_prop_map[psp];

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET, prop, 0);
	mutex_unlock(&battmgr->lock);

	return ret;
}

static int qcom_battmgr_bat_sc8280xp_update(struct qcom_battmgr *battmgr,
					    enum power_supply_property psp)
{
	int ret;

	mutex_lock(&battmgr->lock);

	if (!battmgr->info.valid) {
		ret = qcom_battmgr_update_info(battmgr);
		if (ret < 0)
			goto out_unlock;
		battmgr->info.valid = true;
	}

	ret = qcom_battmgr_update_status(battmgr);
	if (ret < 0)
		goto out_unlock;

	if (psp == POWER_SUPPLY_PROP_TIME_TO_FULL_AVG) {
		ret = qcom_battmgr_update_charge_time(battmgr);
		if (ret < 0) {
			ret = -ENODATA;
			goto out_unlock;
		}
	}

	if (psp == POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG) {
		ret = qcom_battmgr_update_discharge_time(battmgr);
		if (ret < 0) {
			ret = -ENODATA;
			goto out_unlock;
		}
	}

out_unlock:
	mutex_unlock(&battmgr->lock);
	return ret;
}

static int qcom_battmgr_bat_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *val)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	enum qcom_battmgr_unit unit = battmgr->unit;
	int ret;

	if (!battmgr->service_up)
		return -EAGAIN;

	if (battmgr->variant == QCOM_BATTMGR_SC8280XP ||
	    battmgr->variant == QCOM_BATTMGR_X1E80100)
		ret = qcom_battmgr_bat_sc8280xp_update(battmgr, psp);
	else
		ret = qcom_battmgr_bat_sm8350_update(battmgr, psp);
	if (ret < 0)
		return ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = battmgr->status.status;
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		val->intval = battmgr->info.charge_type;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = battmgr->status.health;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = battmgr->info.present;
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = battmgr->info.technology;
		break;
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		val->intval = battmgr->info.cycle_count;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		val->intval = battmgr->info.voltage_max_design;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = battmgr->info.voltage_max;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = battmgr->status.voltage_now;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
		val->intval = battmgr->status.voltage_ocv;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = battmgr->status.current_now;
		break;
	case POWER_SUPPLY_PROP_POWER_NOW:
		val->intval = battmgr->status.power_now;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		if (unit != QCOM_BATTMGR_UNIT_mAh)
			return -ENODATA;
		val->intval = battmgr->info.design_capacity;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		if (unit != QCOM_BATTMGR_UNIT_mAh)
			return -ENODATA;
		val->intval = battmgr->info.last_full_capacity;
		break;
	case POWER_SUPPLY_PROP_CHARGE_EMPTY:
		if (unit != QCOM_BATTMGR_UNIT_mAh)
			return -ENODATA;
		val->intval = battmgr->info.capacity_low;
		break;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		if (unit != QCOM_BATTMGR_UNIT_mAh)
			return -ENODATA;
		val->intval = battmgr->status.capacity;
		break;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		val->intval = battmgr->info.charge_count;
		break;
	case POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN:
		if (unit != QCOM_BATTMGR_UNIT_mWh)
			return -ENODATA;
		val->intval = battmgr->info.design_capacity;
		break;
	case POWER_SUPPLY_PROP_ENERGY_FULL:
		if (unit != QCOM_BATTMGR_UNIT_mWh)
			return -ENODATA;
		val->intval = battmgr->info.last_full_capacity;
		break;
	case POWER_SUPPLY_PROP_ENERGY_EMPTY:
		if (unit != QCOM_BATTMGR_UNIT_mWh)
			return -ENODATA;
		val->intval = battmgr->info.capacity_low;
		break;
	case POWER_SUPPLY_PROP_ENERGY_NOW:
		if (unit != QCOM_BATTMGR_UNIT_mWh)
			return -ENODATA;
		val->intval = battmgr->status.capacity;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		if (battmgr->status.percent == (unsigned int)-1)
			return -ENODATA;
		val->intval = battmgr->status.percent;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		val->intval = battmgr->status.temperature;
		break;
	case POWER_SUPPLY_PROP_INTERNAL_RESISTANCE:
		val->intval = battmgr->status.resistance;
		break;
	case POWER_SUPPLY_PROP_STATE_OF_HEALTH:
		val->intval = battmgr->status.soh_percent;
		break;
	case POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG:
		val->intval = battmgr->status.discharge_time;
		break;
	case POWER_SUPPLY_PROP_TIME_TO_FULL_AVG:
		val->intval = battmgr->status.charge_time;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		val->intval = battmgr->info.charge_ctrl_start;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		val->intval = battmgr->info.charge_ctrl_end;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURE_YEAR:
		val->intval = battmgr->info.year;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURE_MONTH:
		val->intval = battmgr->info.month;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURE_DAY:
		val->intval = battmgr->info.day;
		break;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = battmgr->info.model_number;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = battmgr->info.oem_info;
		break;
	case POWER_SUPPLY_PROP_SERIAL_NUMBER:
		val->strval = battmgr->info.serial_number;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int qcom_battmgr_set_charge_control(struct qcom_battmgr *battmgr,
					   u32 target_soc, u32 delta_soc)
{
	struct qcom_battmgr_charge_ctrl_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_CHG_CTRL_LIMIT_EN),
		.enable = cpu_to_le32(1),
		.target_soc = cpu_to_le32(target_soc),
		.delta_soc = cpu_to_le32(delta_soc),
	};

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static int qcom_battmgr_set_charge_start_threshold(struct qcom_battmgr *battmgr, int start_soc)
{
	u32 target_soc, delta_soc;
	int ret;

	start_soc = clamp(start_soc, CHARGE_CTRL_START_THR_MIN, CHARGE_CTRL_START_THR_MAX);

	/*
	 * If the new start threshold is larger than the old end threshold,
	 * move the end threshold one step (DELTA_SOC) after the new start
	 * threshold.
	 */
	if (start_soc > battmgr->info.charge_ctrl_end) {
		target_soc = start_soc + CHARGE_CTRL_DELTA_SOC;
		target_soc = min_t(u32, target_soc, CHARGE_CTRL_END_THR_MAX);
		delta_soc = target_soc - start_soc;
		delta_soc = min_t(u32, delta_soc, CHARGE_CTRL_DELTA_SOC);
	} else {
		target_soc =  battmgr->info.charge_ctrl_end;
		delta_soc = battmgr->info.charge_ctrl_end - start_soc;
	}

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_set_charge_control(battmgr, target_soc, delta_soc);
	mutex_unlock(&battmgr->lock);
	if (!ret) {
		battmgr->info.charge_ctrl_start = start_soc;
		battmgr->info.charge_ctrl_end = target_soc;
	}

	return 0;
}

static int qcom_battmgr_set_charge_end_threshold(struct qcom_battmgr *battmgr, int end_soc)
{
	u32 delta_soc = CHARGE_CTRL_DELTA_SOC;
	int ret;

	end_soc = clamp(end_soc, CHARGE_CTRL_END_THR_MIN, CHARGE_CTRL_END_THR_MAX);

	if (battmgr->info.charge_ctrl_start && end_soc > battmgr->info.charge_ctrl_start)
		delta_soc = end_soc - battmgr->info.charge_ctrl_start;

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_set_charge_control(battmgr, end_soc, delta_soc);
	mutex_unlock(&battmgr->lock);
	if (!ret) {
		battmgr->info.charge_ctrl_start = end_soc - delta_soc;
		battmgr->info.charge_ctrl_end = end_soc;
	}

	return 0;
}

static int qcom_battmgr_charge_control_thresholds_init(struct qcom_battmgr *battmgr)
{
	int ret;
	u8 en, end_soc, start_soc, delta_soc;

	ret = nvmem_cell_read_u8(battmgr->dev->parent, "charge_limit_en", &en);
	if (!ret && en != 0) {
		ret = nvmem_cell_read_u8(battmgr->dev->parent, "charge_limit_end", &end_soc);
		if (ret < 0)
			return ret;

		ret = nvmem_cell_read_u8(battmgr->dev->parent, "charge_limit_delta", &delta_soc);
		if (ret < 0)
			return ret;

		if (delta_soc >= end_soc)
			return -EINVAL;

		start_soc = end_soc - delta_soc;
		end_soc = clamp(end_soc, CHARGE_CTRL_END_THR_MIN, CHARGE_CTRL_END_THR_MAX);
		start_soc = clamp(start_soc, CHARGE_CTRL_START_THR_MIN, CHARGE_CTRL_START_THR_MAX);

		battmgr->info.charge_ctrl_start = start_soc;
		battmgr->info.charge_ctrl_end = end_soc;
	}

	return 0;
}

static int qcom_battmgr_bat_is_writeable(struct power_supply *psy,
					 enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		return 1;
	default:
		return 0;
	}

	return 0;
}

static int qcom_battmgr_bat_set_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 const union power_supply_propval *pval)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);

	if (!battmgr->service_up)
		return -EAGAIN;

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		return qcom_battmgr_set_charge_start_threshold(battmgr, pval->intval);
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		return qcom_battmgr_set_charge_end_threshold(battmgr, pval->intval);
	default:
		return -EINVAL;
	}

	return 0;
}

static const enum power_supply_property sc8280xp_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_EMPTY,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN,
	POWER_SUPPLY_PROP_ENERGY_FULL,
	POWER_SUPPLY_PROP_ENERGY_EMPTY,
	POWER_SUPPLY_PROP_ENERGY_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_MANUFACTURE_YEAR,
	POWER_SUPPLY_PROP_MANUFACTURE_MONTH,
	POWER_SUPPLY_PROP_MANUFACTURE_DAY,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_SERIAL_NUMBER,
};

static const struct power_supply_desc sc8280xp_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = sc8280xp_bat_props,
	.num_properties = ARRAY_SIZE(sc8280xp_bat_props),
	.get_property = qcom_battmgr_bat_get_property,
};

static const enum power_supply_property x1e80100_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_EMPTY,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN,
	POWER_SUPPLY_PROP_ENERGY_FULL,
	POWER_SUPPLY_PROP_ENERGY_EMPTY,
	POWER_SUPPLY_PROP_ENERGY_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_MANUFACTURE_YEAR,
	POWER_SUPPLY_PROP_MANUFACTURE_MONTH,
	POWER_SUPPLY_PROP_MANUFACTURE_DAY,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_SERIAL_NUMBER,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static const struct power_supply_desc x1e80100_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = x1e80100_bat_props,
	.num_properties = ARRAY_SIZE(x1e80100_bat_props),
	.get_property = qcom_battmgr_bat_get_property,
	.set_property = qcom_battmgr_bat_set_property,
	.property_is_writeable = qcom_battmgr_bat_is_writeable,
};

static const enum power_supply_property sm8350_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_TIME_TO_FULL_AVG,
	POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG,
	POWER_SUPPLY_PROP_INTERNAL_RESISTANCE,
	POWER_SUPPLY_PROP_STATE_OF_HEALTH,
	POWER_SUPPLY_PROP_POWER_NOW,
};

static const struct power_supply_desc sm8350_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = sm8350_bat_props,
	.num_properties = ARRAY_SIZE(sm8350_bat_props),
	.get_property = qcom_battmgr_bat_get_property,
};

static const enum power_supply_property sm8550_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_TIME_TO_FULL_AVG,
	POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG,
	POWER_SUPPLY_PROP_INTERNAL_RESISTANCE,
	POWER_SUPPLY_PROP_STATE_OF_HEALTH,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static const struct power_supply_desc sm8550_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = sm8550_bat_props,
	.num_properties = ARRAY_SIZE(sm8550_bat_props),
	.get_property = qcom_battmgr_bat_get_property,
	.set_property = qcom_battmgr_bat_set_property,
	.property_is_writeable = qcom_battmgr_bat_is_writeable,
};

/*
 * The Oplus firmware uses battery property IDs 25/26 for SET_PDO/SET_QC, so
 * the SM8550 charge control thresholds (the last two entries above) are not
 * exposed on it.
 */
static const struct power_supply_desc sm8550_oplus_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = sm8550_bat_props,
	.num_properties = ARRAY_SIZE(sm8550_bat_props) - 2,
	.get_property = qcom_battmgr_bat_get_property,
};

static int qcom_battmgr_ac_get_property(struct power_supply *psy,
					enum power_supply_property psp,
					union power_supply_propval *val)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	int ret;

	if (!battmgr->service_up)
		return -EAGAIN;

	ret = qcom_battmgr_bat_sc8280xp_update(battmgr, psp);
	if (ret)
		return ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = battmgr->ac.online;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const enum power_supply_property sc8280xp_ac_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

static const struct power_supply_desc sc8280xp_ac_psy_desc = {
	.name = "qcom-battmgr-ac",
	.type = POWER_SUPPLY_TYPE_MAINS,
	.properties = sc8280xp_ac_props,
	.num_properties = ARRAY_SIZE(sc8280xp_ac_props),
	.get_property = qcom_battmgr_ac_get_property,
};

static const u8 sm8350_usb_prop_map[] = {
	[POWER_SUPPLY_PROP_ONLINE] = USB_ONLINE,
	[POWER_SUPPLY_PROP_VOLTAGE_NOW] = USB_VOLT_NOW,
	[POWER_SUPPLY_PROP_VOLTAGE_MAX] = USB_VOLT_MAX,
	[POWER_SUPPLY_PROP_CURRENT_NOW] = USB_CURR_NOW,
	[POWER_SUPPLY_PROP_CURRENT_MAX] = USB_CURR_MAX,
	[POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT] = USB_INPUT_CURR_LIMIT,
	[POWER_SUPPLY_PROP_USB_TYPE] = USB_TYPE,
};

static int qcom_battmgr_usb_sm8350_update(struct qcom_battmgr *battmgr,
					  enum power_supply_property psp)
{
	unsigned int prop;
	int ret;

	if (psp >= ARRAY_SIZE(sm8350_usb_prop_map))
		return -EINVAL;

	prop = sm8350_usb_prop_map[psp];

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET, prop, 0);
	mutex_unlock(&battmgr->lock);

	return ret;
}

static int qcom_battmgr_usb_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *val)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	int ret;

	if (!battmgr->service_up)
		return -EAGAIN;

	if (battmgr->variant == QCOM_BATTMGR_SC8280XP ||
	    battmgr->variant == QCOM_BATTMGR_X1E80100)
		ret = qcom_battmgr_bat_sc8280xp_update(battmgr, psp);
	else
		ret = qcom_battmgr_usb_sm8350_update(battmgr, psp);
	if (ret)
		return ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = battmgr->usb.online;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = battmgr->usb.voltage_now;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = battmgr->usb.voltage_max;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = battmgr->usb.current_now;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = battmgr->usb.current_max;
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		val->intval = battmgr->usb.current_limit;
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = battmgr->usb.usb_type;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const enum power_supply_property sc8280xp_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

static const struct power_supply_desc sc8280xp_usb_psy_desc = {
	.name = "qcom-battmgr-usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = sc8280xp_usb_props,
	.num_properties = ARRAY_SIZE(sc8280xp_usb_props),
	.get_property = qcom_battmgr_usb_get_property,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_ACA)     |
		     BIT(POWER_SUPPLY_USB_TYPE_C)       |
		     BIT(POWER_SUPPLY_USB_TYPE_PD)      |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_DRP)  |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_PPS)  |
		     BIT(POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID),
};

static const enum power_supply_property sm8350_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_USB_TYPE,
};

static const struct power_supply_desc sm8350_usb_psy_desc = {
	.name = "qcom-battmgr-usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = sm8350_usb_props,
	.num_properties = ARRAY_SIZE(sm8350_usb_props),
	.get_property = qcom_battmgr_usb_get_property,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_ACA)     |
		     BIT(POWER_SUPPLY_USB_TYPE_C)       |
		     BIT(POWER_SUPPLY_USB_TYPE_PD)      |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_DRP)  |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_PPS)  |
		     BIT(POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID),
};

static const u8 sm8350_wls_prop_map[] = {
	[POWER_SUPPLY_PROP_ONLINE] = WLS_ONLINE,
	[POWER_SUPPLY_PROP_VOLTAGE_NOW] = WLS_VOLT_NOW,
	[POWER_SUPPLY_PROP_VOLTAGE_MAX] = WLS_VOLT_MAX,
	[POWER_SUPPLY_PROP_CURRENT_NOW] = WLS_CURR_NOW,
	[POWER_SUPPLY_PROP_CURRENT_MAX] = WLS_CURR_MAX,
};

static int qcom_battmgr_wls_sm8350_update(struct qcom_battmgr *battmgr,
					  enum power_supply_property psp)
{
	unsigned int prop;
	int ret;

	if (psp >= ARRAY_SIZE(sm8350_wls_prop_map))
		return -EINVAL;

	prop = sm8350_wls_prop_map[psp];

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_WLS_PROPERTY_GET, prop, 0);
	mutex_unlock(&battmgr->lock);

	return ret;
}

static int qcom_battmgr_wls_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *val)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	int ret;

	if (!battmgr->service_up)
		return -EAGAIN;

	if (battmgr->variant == QCOM_BATTMGR_SC8280XP ||
	    battmgr->variant == QCOM_BATTMGR_X1E80100)
		ret = qcom_battmgr_bat_sc8280xp_update(battmgr, psp);
	else
		ret = qcom_battmgr_wls_sm8350_update(battmgr, psp);
	if (ret < 0)
		return ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = battmgr->wireless.online;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = battmgr->wireless.voltage_now;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = battmgr->wireless.voltage_max;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = battmgr->wireless.current_now;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = battmgr->wireless.current_max;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const enum power_supply_property sc8280xp_wls_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

static const struct power_supply_desc sc8280xp_wls_psy_desc = {
	.name = "qcom-battmgr-wls",
	.type = POWER_SUPPLY_TYPE_WIRELESS,
	.properties = sc8280xp_wls_props,
	.num_properties = ARRAY_SIZE(sc8280xp_wls_props),
	.get_property = qcom_battmgr_wls_get_property,
};

static const enum power_supply_property sm8350_wls_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static const struct power_supply_desc sm8350_wls_psy_desc = {
	.name = "qcom-battmgr-wls",
	.type = POWER_SUPPLY_TYPE_WIRELESS,
	.properties = sm8350_wls_props,
	.num_properties = ARRAY_SIZE(sm8350_wls_props),
	.get_property = qcom_battmgr_wls_get_property,
};

/*
 * Oplus (OnePlus 13) read-only extensions: decode the extra notifications,
 * answer the OEM/PPS read-buffer messages and expose the charger, PD and
 * VOOC state in debugfs. Nothing here writes to the firmware.
 */
static int qcom_battmgr_oplus_get(struct qcom_battmgr *battmgr, int opcode,
				  int property, u32 *val)
{
	int ret;

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, opcode, property, 0);
	if (!ret)
		*val = battmgr->oplus_val;
	mutex_unlock(&battmgr->lock);

	return ret;
}

static int qcom_battmgr_oplus_read_buf(struct qcom_battmgr *battmgr, u32 opcode,
				       u32 *out, unsigned int words)
{
	struct qcom_battmgr_oplus_buf_request req = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(opcode),
		.data_size = cpu_to_le32(sizeof(battmgr->oplus_buf)),
	};
	unsigned int n;
	int ret;

	mutex_lock(&battmgr->lock);
	battmgr->oplus_buf_len = 0;
	ret = qcom_battmgr_request(battmgr, &req, sizeof(req));
	if (!ret && !battmgr->oplus_buf_len)
		ret = -ENODATA;
	if (!ret) {
		n = min_t(unsigned int, words, battmgr->oplus_buf_len / sizeof(u32));
		memcpy(out, battmgr->oplus_buf, n * sizeof(u32));
		memset(out + n, 0, (words - n) * sizeof(u32));
	}
	mutex_unlock(&battmgr->lock);

	return ret;
}

static void qcom_battmgr_oplus_callback(struct qcom_battmgr *battmgr,
					const void *data, size_t len)
{
	const struct qcom_battmgr_oplus_buf_resp *resp = data;
	unsigned int opcode = le32_to_cpu(resp->hdr.opcode);
	u32 size;
	int i;

	switch (opcode) {
	case OPLUS_OPCODE_OEM_READ_BUFFER:
	case OPLUS_OPCODE_PPS_READ_BUFFER:
		if (len != sizeof(*resp)) {
			dev_warn(battmgr->dev, "invalid length %zu for %#x\n", len, opcode);
			battmgr->error = -ENODATA;
			complete(&battmgr->ack);
			return;
		}
		size = le32_to_cpu(resp->data_size);
		if (!size || size > sizeof(battmgr->oplus_buf)) {
			dev_warn(battmgr->dev, "invalid buffer size %u for %#x\n", size, opcode);
			battmgr->error = -ENODATA;
			complete(&battmgr->ack);
			return;
		}
		for (i = 0; i < OPLUS_OEM_BUF_WORDS; i++)
			battmgr->oplus_buf[i] = le32_to_cpu(resp->data_buffer[i]);
		battmgr->oplus_buf_len = size;
		battmgr->error = 0;
		complete(&battmgr->ack);
		break;
	case OPLUS_OPCODE_PD_INFO_BUFFER:
		/* Unsolicited PD information from the firmware */
		dev_dbg(battmgr->dev, "oplus: PD info buffer (%zu bytes)\n", len);
		break;
	default:
		dev_dbg(battmgr->dev, "oplus: unhandled message %#x (%zu bytes)\n",
			opcode, len);
		break;
	}
}

/*
 * Optional Oplus writes. Everything below is inert unless a module parameter
 * enables it at runtime; each enable step is re-checked every few seconds and
 * any read/write error, out-of-range measurement or unplug undoes the
 * request. After an error the writes stay off until a parameter is written
 * again.
 *
 * Limits follow the stock OnePlus 13 wired charging spec
 * (oplus-chg-23821.dtsi, oplus,wired): pd-iclmax-ma = 2000, the PD fcc tables
 * per batt-them-thr region, fcc-gear-thr-mv = 4180,
 * vbatt_pdqc_to_9v_thr = 5000 / to_5v_thr = 5100. The 9 V window is limited
 * to the stock 12.0..45.0 degC regions; stock allows 9 V in every region
 * with lower currents.
 */
static bool oplus_pd9v;
static atomic_t oplus_param_gen = ATOMIC_INIT(0);
static DEFINE_MUTEX(oplus_global_lock);
static struct qcom_battmgr *oplus_global;

static int oplus_param_set(const char *val, const struct kernel_param *kp)
{
	int ret;

	ret = param_set_bool(val, kp);
	if (ret)
		return ret;

	atomic_inc(&oplus_param_gen);
	mutex_lock(&oplus_global_lock);
	if (oplus_global)
		mod_delayed_work(system_dfl_wq, &oplus_global->oplus_ctl_work, 0);
	mutex_unlock(&oplus_global_lock);

	return 0;
}

static const struct kernel_param_ops oplus_param_ops = {
	.set = oplus_param_set,
	.get = param_get_bool,
};

module_param_cb(oplus_pd9v, &oplus_param_ops, &oplus_pd9v, 0644);
MODULE_PARM_DESC(oplus_pd9v, "OnePlus 13: request a 9 V fixed PDO from USB PD chargers (default off)");

static bool oplus_svooc;
module_param_cb(oplus_svooc, &oplus_param_ops, &oplus_svooc, 0644);
MODULE_PARM_DESC(oplus_svooc, "OnePlus 13: enable the ADSP voocphy for SuperVOOC chargers (default off)");

static unsigned int oplus_vooc_max_ma = 2000;
module_param(oplus_vooc_max_ma, uint, 0644);
MODULE_PARM_DESC(oplus_vooc_max_ma, "OnePlus 13: VOOC current cap in mA, 1200..3000 (default 2000)");

/*
 * SuperVOOC is far more aggressive than PD. Stock keeps the VOOC current
 * policy (curves, temperature ranges, cool down) on the AP; that policy is
 * not ported. Instead the current is pinned with BATT_SET_COOL_DOWN to one of
 * the stock cool_down_vooc_curr_ma tiers (1200..3000 mA), the battery
 * temperature and SOC are fed to the voocphy like stock does, and the window
 * is a subset of the stock adsp-voocphy one (vooc_normal_high_temp 44.0
 * degC, vooc_high_soc 95, the lowest stock normal-high cutoff 4465 mV).
 */
static const u16 oplus_vooc_cool_down_ma[] = { 1200, 1500, 2000, 2500, 3000, 3000 };
#define OPLUS_VOOC_ENTER_TMIN		160
#define OPLUS_VOOC_ENTER_TMAX		430
#define OPLUS_VOOC_EXIT_TMIN		120
#define OPLUS_VOOC_EXIT_TMAX		440
#define OPLUS_VOOC_ENTER_SOC		90
#define OPLUS_VOOC_EXIT_SOC		95
#define OPLUS_VOOC_ENTER_VBAT_MV	4400
#define OPLUS_VOOC_EXIT_VBAT_MV		4465
#define OPLUS_VOOC_VBUS_MAX_MV		11000
#define OPLUS_VOOC_IBAT_MAX_MA		12000
#define OPLUS_VOOC_HANDSHAKE		(15 * HZ)
#define OPLUS_VOOC_PERIOD		(2 * HZ)

/* oplus_spec,batt-them-thr, 0.1 degC; regions 0..8 */
static const int oplus_batt_temp_thr[] = { -100, 0, 50, 120, 160, 350, 450, 530 };
/* oplus_spec,fccmax-ma-lv / -hv, OPLUS_WIRED_CHG_MODE_PD row */
static const u16 oplus_pd_fcc_lv_ma[] = { 0, 732, 1220, 1951, 2200, 2200, 2200, 1491, 0 };
static const u16 oplus_pd_fcc_hv_ma[] = { 0, 244, 488, 1220, 1220, 2200, 2200, 1491, 0 };
#define OPLUS_FCC_GEAR_THR_MV		4180
#define OPLUS_PD_ICLMAX_MA		2000
#define OPLUS_PD_VBATT_TO_9V_MV		5000
#define OPLUS_PD_VBATT_TO_5V_MV		5100
#define OPLUS_PD9V_ENTER_TMIN		120
#define OPLUS_PD9V_ENTER_TMAX		440
#define OPLUS_PD9V_EXIT_TMIN		100
#define OPLUS_PD9V_EXIT_TMAX		450
#define OPLUS_PD9V_VBUS_OK_MV		8000
#define OPLUS_PD9V_VBUS_COLLAPSE_MV	7600
#define OPLUS_PD9V_VBUS_MAX_MV		10000
#define OPLUS_PD_ICL_START_MA		500
#define OPLUS_PD_ICL_STEP_MA		500
#define OPLUS_CTL_PERIOD		(5 * HZ)

struct qcom_battmgr_oplus_sample {
	bool online;
	u32 adap_type;
	int vbus_mv;
	int ibus_ma;
	int tbat_dc;
	int vbat_mv;
	int ibat_ma;
	int soc;
};

static int qcom_battmgr_oplus_try_set(struct qcom_battmgr *battmgr, int opcode,
				      int property, u32 val)
{
	int ret;

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, opcode, property, val);
	mutex_unlock(&battmgr->lock);

	return ret;
}

static int qcom_battmgr_oplus_set(struct qcom_battmgr *battmgr, int opcode,
				  int property, u32 val)
{
	int ret;

	ret = qcom_battmgr_oplus_try_set(battmgr, opcode, property, val);
	if (ret)
		dev_err(battmgr->dev, "oplus: set %#x/%d = %u failed: %d\n",
			opcode, property, val, ret);

	return ret;
}

static int qcom_battmgr_oplus_sample(struct qcom_battmgr *battmgr,
				     struct qcom_battmgr_oplus_sample *s)
{
	u32 buf[OPLUS_OEM_DUMP_WORDS];
	u32 val;
	int temp;
	int ret;

	ret = qcom_battmgr_oplus_get(battmgr, BATTMGR_USB_PROPERTY_GET, USB_ONLINE, &val);
	if (ret)
		return ret;
	s->online = !!val;
	if (!s->online)
		return 0;

	ret = qcom_battmgr_oplus_get(battmgr, BATTMGR_USB_PROPERTY_GET, USB_ADAP_TYPE,
				     &s->adap_type);
	if (ret)
		return ret;

	ret = qcom_battmgr_oplus_get(battmgr, BATTMGR_USB_PROPERTY_GET, USB_VOLT_NOW, &val);
	if (ret)
		return ret;
	s->vbus_mv = val / 1000;

	ret = qcom_battmgr_oplus_get(battmgr, BATTMGR_USB_PROPERTY_GET, USB_CURR_NOW, &val);
	if (ret)
		return ret;
	s->ibus_ma = (s32)val / 1000;

	ret = qcom_battmgr_oplus_read_buf(battmgr, OPLUS_OPCODE_OEM_READ_BUFFER,
					  buf, ARRAY_SIZE(buf));
	if (ret)
		return ret;

	s->tbat_dc = (s32)buf[OPLUS_OEM_TBAT];
	s->ibat_ma = (s32)buf[OPLUS_OEM_IBAT] / 1000;
	s->vbat_mv = buf[OPLUS_OEM_VBAT] / 1000;
	s->soc = buf[OPLUS_OEM_SOC] / 100;
	if (s->tbat_dc < -400 || s->tbat_dc > 1000 ||
	    s->vbat_mv < 2500 || s->vbat_mv > 5000 || s->soc > 100)
		return -ERANGE;

	/* Cross-check with the battery temperature property, use the hotter one */
	ret = qcom_battmgr_oplus_get(battmgr, BATTMGR_BAT_PROPERTY_GET, BATT_TEMP, &val);
	if (ret)
		return ret;
	temp = DIV_ROUND_CLOSEST((s32)val, 10);
	if (temp >= -400 && temp <= 1000)
		s->tbat_dc = max(s->tbat_dc, temp);

	return 0;
}

static int qcom_battmgr_oplus_temp_region(int tbat_dc)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(oplus_batt_temp_thr); i++)
		if (tbat_dc < oplus_batt_temp_thr[i])
			return i;

	return ARRAY_SIZE(oplus_batt_temp_thr);
}

static unsigned int qcom_battmgr_oplus_pd_fcc_ma(struct qcom_battmgr *battmgr,
						 const struct qcom_battmgr_oplus_sample *s)
{
	int region = qcom_battmgr_oplus_temp_region(s->tbat_dc);
	unsigned int fcc;

	if (s->vbat_mv < OPLUS_FCC_GEAR_THR_MV)
		fcc = oplus_pd_fcc_lv_ma[region];
	else
		fcc = oplus_pd_fcc_hv_ma[region];

	/* Never raise the limit the firmware had before (0: not reported) */
	if (battmgr->oplus_saved_fcc)
		fcc = min_t(unsigned int, fcc, battmgr->oplus_saved_fcc / 1000);

	return fcc;
}

static bool qcom_battmgr_oplus_pd9v_window(const struct qcom_battmgr_oplus_sample *s,
					   bool active)
{
	if (active)
		return s->tbat_dc >= OPLUS_PD9V_EXIT_TMIN &&
		       s->tbat_dc <= OPLUS_PD9V_EXIT_TMAX &&
		       s->vbat_mv < OPLUS_PD_VBATT_TO_5V_MV;

	return s->tbat_dc >= OPLUS_PD9V_ENTER_TMIN &&
	       s->tbat_dc <= OPLUS_PD9V_ENTER_TMAX &&
	       s->vbat_mv < OPLUS_PD_VBATT_TO_9V_MV;
}

/*
 * BATT_CHG_CTRL_LIM reads back a fixed 6.5 A on this firmware (also while our
 * lower limit is active), so it is not the previous setpoint. Stock restores
 * "no limit" by writing BATT_CHG_CTRL_LIM_MAX, and the firmware rejects values
 * above its limit (result 514), so try that first and only then the read-back.
 */
static void qcom_battmgr_oplus_restore_fcc(struct qcom_battmgr *battmgr)
{
	u32 cand[2] = { battmgr->oplus_saved_fcc_max, battmgr->oplus_saved_fcc };
	int i, ret = -EINVAL;

	for (i = 0; i < ARRAY_SIZE(cand); i++) {
		if (!cand[i] || (i && cand[i] == cand[0]))
			continue;
		ret = qcom_battmgr_oplus_try_set(battmgr, BATTMGR_BAT_PROPERTY_SET,
						 BATT_CHG_CTRL_LIM, cand[i]);
		if (!ret)
			return;
	}

	dev_warn(battmgr->dev, "oplus: could not restore the charge current limit (%d), firmware keeps %u mA\n",
		 ret, battmgr->oplus_pd_fcc_ma);
}

static void qcom_battmgr_oplus_pd_exit(struct qcom_battmgr *battmgr, const char *reason)
{
	int ret;

	if (battmgr->oplus_pd9v_on) {
		ret = qcom_battmgr_oplus_set(battmgr, BATTMGR_BAT_PROPERTY_SET,
					     OPLUS_BATT_SET_PDO, 5000);
		if (ret)
			battmgr->oplus_fault = true;
		dev_info(battmgr->dev, "oplus: back to 5 V (%s)\n", reason);
	}

	if (battmgr->oplus_saved_valid) {
		qcom_battmgr_oplus_set(battmgr, BATTMGR_USB_PROPERTY_SET,
				       USB_INPUT_CURR_LIMIT, battmgr->oplus_saved_icl);
		qcom_battmgr_oplus_restore_fcc(battmgr);
	}

	battmgr->oplus_pd9v_on = false;
	battmgr->oplus_saved_valid = false;
	battmgr->oplus_pd_low_vbus = 0;
	battmgr->oplus_pd_over_ibus = 0;
}

static void qcom_battmgr_oplus_vooc_exit(struct qcom_battmgr *battmgr, const char *reason);

static void qcom_battmgr_oplus_abort(struct qcom_battmgr *battmgr, const char *reason)
{
	dev_err(battmgr->dev, "oplus: %s, undoing; writes stay off until a parameter is set again\n",
		reason);
	qcom_battmgr_oplus_vooc_exit(battmgr, reason);
	qcom_battmgr_oplus_pd_exit(battmgr, reason);
	battmgr->oplus_fault = true;
}

static int qcom_battmgr_oplus_read_vbus(struct qcom_battmgr *battmgr, int *vbus_mv)
{
	u32 val;
	int ret;

	ret = qcom_battmgr_oplus_get(battmgr, BATTMGR_USB_PROPERTY_GET, USB_VOLT_NOW, &val);
	if (!ret)
		*vbus_mv = val / 1000;

	return ret;
}

static int qcom_battmgr_oplus_pd_enter(struct qcom_battmgr *battmgr,
				       const struct qcom_battmgr_oplus_sample *s)
{
	u32 buf[OPLUS_PPS_PDO_MAX + 2];
	unsigned int pdo_ma = 0, icl_ma, cur_ma, tgt_ma;
	int vbus_mv = 0;
	int i, ret;

	ret = qcom_battmgr_oplus_read_buf(battmgr, OPLUS_OPCODE_PPS_READ_BUFFER,
					  buf, ARRAY_SIZE(buf));
	if (ret)
		return ret;

	for (i = 0; i < OPLUS_PPS_PDO_MAX; i++) {
		u32 pdo = buf[i + 2];

		if (pdo && PD_PDO_TYPE(pdo) == PD_PDO_TYPE_FIXED &&
		    PD_PDO_FIXED_MV(pdo) == 9000)
			pdo_ma = PD_PDO_FIXED_MA(pdo);
	}

	icl_ma = min_t(unsigned int, pdo_ma, OPLUS_PD_ICLMAX_MA);
	if (icl_ma < OPLUS_PD_ICL_START_MA) {
		dev_info(battmgr->dev, "oplus: charger has no usable 9 V fixed PDO (%u mA)\n",
			 pdo_ma);
		battmgr->oplus_pd9v_unsupported = true;
		return 0;
	}

	ret = qcom_battmgr_oplus_get(battmgr, BATTMGR_USB_PROPERTY_GET,
				     USB_INPUT_CURR_LIMIT, &battmgr->oplus_saved_icl);
	if (ret)
		return ret;
	ret = qcom_battmgr_oplus_get(battmgr, BATTMGR_BAT_PROPERTY_GET,
				     BATT_CHG_CTRL_LIM, &battmgr->oplus_saved_fcc);
	if (ret)
		return ret;
	/* Optional: the "no limit" value stock restores; 0 when not reported */
	if (qcom_battmgr_oplus_get(battmgr, BATTMGR_BAT_PROPERTY_GET,
				   BATT_CHG_CTRL_LIM_MAX, &battmgr->oplus_saved_fcc_max))
		battmgr->oplus_saved_fcc_max = 0;
	battmgr->oplus_saved_valid = true;

	battmgr->oplus_pd_fcc_ma = qcom_battmgr_oplus_pd_fcc_ma(battmgr, s);
	ret = qcom_battmgr_oplus_set(battmgr, BATTMGR_BAT_PROPERTY_SET, BATT_CHG_CTRL_LIM,
				     battmgr->oplus_pd_fcc_ma * 1000);
	if (ret)
		return ret;

	cur_ma = OPLUS_PD_ICL_START_MA;
	ret = qcom_battmgr_oplus_set(battmgr, BATTMGR_USB_PROPERTY_SET, USB_INPUT_CURR_LIMIT,
				     cur_ma * 1000);
	if (ret)
		return ret;

	dev_info(battmgr->dev, "oplus: requesting 9 V (PDO %u mA, ICL cap %u mA, FCC %u mA, %d.%d degC)\n",
		 pdo_ma, icl_ma, battmgr->oplus_pd_fcc_ma, s->tbat_dc / 10, abs(s->tbat_dc % 10));
	battmgr->oplus_pd9v_on = true;
	ret = qcom_battmgr_oplus_set(battmgr, BATTMGR_BAT_PROPERTY_SET, OPLUS_BATT_SET_PDO, 9000);
	if (ret)
		return ret;

	for (i = 0; i < 30; i++) {
		msleep(100);
		ret = qcom_battmgr_oplus_read_vbus(battmgr, &vbus_mv);
		if (ret)
			return ret;
		if (vbus_mv >= OPLUS_PD9V_VBUS_OK_MV)
			break;
	}
	if (vbus_mv > OPLUS_PD9V_VBUS_MAX_MV)
		return -ERANGE;
	if (vbus_mv < OPLUS_PD9V_VBUS_OK_MV) {
		qcom_battmgr_oplus_pd_exit(battmgr, "source stayed at 5 V");
		battmgr->oplus_pd9v_unsupported = true;
		return 0;
	}

	/* Ramp the input current like the stock AICL, backing off on collapse */
	for (tgt_ma = cur_ma + OPLUS_PD_ICL_STEP_MA; cur_ma < icl_ma;
	     tgt_ma += OPLUS_PD_ICL_STEP_MA) {
		tgt_ma = min(tgt_ma, icl_ma);
		ret = qcom_battmgr_oplus_set(battmgr, BATTMGR_USB_PROPERTY_SET,
					     USB_INPUT_CURR_LIMIT, tgt_ma * 1000);
		if (ret)
			return ret;
		msleep(100);
		ret = qcom_battmgr_oplus_read_vbus(battmgr, &vbus_mv);
		if (ret)
			return ret;
		if (vbus_mv < OPLUS_PD9V_VBUS_COLLAPSE_MV) {
			dev_warn(battmgr->dev, "oplus: VBUS %d mV at %u mA, holding %u mA\n",
				 vbus_mv, tgt_ma, cur_ma);
			ret = qcom_battmgr_oplus_set(battmgr, BATTMGR_USB_PROPERTY_SET,
						     USB_INPUT_CURR_LIMIT, cur_ma * 1000);
			if (ret)
				return ret;
			break;
		}
		cur_ma = tgt_ma;
	}

	battmgr->oplus_pd_icl_ma = cur_ma;
	dev_info(battmgr->dev, "oplus: 9 V active, VBUS %d mV, ICL %u mA\n", vbus_mv, cur_ma);

	return 0;
}

static void qcom_battmgr_oplus_pd_monitor(struct qcom_battmgr *battmgr,
					  const struct qcom_battmgr_oplus_sample *s)
{
	unsigned int fcc;

	if (s->vbus_mv > OPLUS_PD9V_VBUS_MAX_MV) {
		qcom_battmgr_oplus_abort(battmgr, "VBUS above 10 V");
		return;
	}

	if (s->ibus_ma > battmgr->oplus_pd_icl_ma + battmgr->oplus_pd_icl_ma / 10 + 100) {
		if (++battmgr->oplus_pd_over_ibus >= 2) {
			qcom_battmgr_oplus_abort(battmgr, "input current above the ICL");
			return;
		}
	} else {
		battmgr->oplus_pd_over_ibus = 0;
	}

	if (s->vbus_mv < OPLUS_PD9V_VBUS_COLLAPSE_MV) {
		if (++battmgr->oplus_pd_low_vbus >= 2) {
			qcom_battmgr_oplus_pd_exit(battmgr, "VBUS dropped");
			battmgr->oplus_pd9v_unsupported = true;
			return;
		}
	} else {
		battmgr->oplus_pd_low_vbus = 0;
	}

	if (!qcom_battmgr_oplus_pd9v_window(s, true)) {
		qcom_battmgr_oplus_pd_exit(battmgr, "outside the temperature/voltage window");
		return;
	}

	fcc = qcom_battmgr_oplus_pd_fcc_ma(battmgr, s);
	if (fcc != battmgr->oplus_pd_fcc_ma) {
		if (qcom_battmgr_oplus_set(battmgr, BATTMGR_BAT_PROPERTY_SET,
					   BATT_CHG_CTRL_LIM, fcc * 1000)) {
			qcom_battmgr_oplus_abort(battmgr, "FCC update failed");
			return;
		}
		dev_info(battmgr->dev, "oplus: FCC %u -> %u mA (%d.%d degC)\n",
			 battmgr->oplus_pd_fcc_ma, fcc, s->tbat_dc / 10, abs(s->tbat_dc % 10));
		battmgr->oplus_pd_fcc_ma = fcc;
	}
}

static void qcom_battmgr_oplus_vooc_exit(struct qcom_battmgr *battmgr, const char *reason)
{
	int ret;

	if (!battmgr->oplus_vooc_on)
		return;

	ret = qcom_battmgr_oplus_set(battmgr, BATTMGR_USB_PROPERTY_SET,
				     OPLUS_USB_VOOCPHY_ENABLE, 0);
	ret |= qcom_battmgr_oplus_set(battmgr, BATTMGR_BAT_PROPERTY_SET,
				      OPLUS_BATT_AP_FASTCHG_ALLOW, 0);
	if (ret)
		battmgr->oplus_fault = true;

	battmgr->oplus_vooc_on = false;
	battmgr->oplus_vooc_over_ibus = 0;
	dev_info(battmgr->dev, "oplus: voocphy disabled (%s)\n", reason);
}

static bool qcom_battmgr_oplus_vooc_window(const struct qcom_battmgr_oplus_sample *s,
					   bool active)
{
	if (active)
		return s->tbat_dc >= OPLUS_VOOC_EXIT_TMIN &&
		       s->tbat_dc <= OPLUS_VOOC_EXIT_TMAX &&
		       s->soc < OPLUS_VOOC_EXIT_SOC &&
		       s->vbat_mv < OPLUS_VOOC_EXIT_VBAT_MV;

	return s->tbat_dc >= OPLUS_VOOC_ENTER_TMIN &&
	       s->tbat_dc <= OPLUS_VOOC_ENTER_TMAX &&
	       s->soc < OPLUS_VOOC_ENTER_SOC &&
	       s->vbat_mv < OPLUS_VOOC_ENTER_VBAT_MV;
}

/* Feed temperature, SOC and the current cap to the voocphy */
static int qcom_battmgr_oplus_vooc_feed(struct qcom_battmgr *battmgr,
					const struct qcom_battmgr_oplus_sample *s)
{
	unsigned int level = 0;
	int i, ret;
	u32 val;

	for (i = 0; i < ARRAY_SIZE(oplus_vooc_cool_down_ma); i++)
		if (oplus_vooc_cool_down_ma[i] <= battmgr->oplus_vooc_cap_ma)
			level = i + 1;

	ret = qcom_battmgr_oplus_set(battmgr, BATTMGR_BAT_PROPERTY_SET,
				     OPLUS_BATT_SET_MATCH_TEMP, s->tbat_dc);
	if (ret)
		return ret;
	ret = qcom_battmgr_oplus_set(battmgr, BATTMGR_BAT_PROPERTY_SET,
				     OPLUS_BATT_UI_SOC, s->soc);
	if (ret)
		return ret;

	val = (level & 0xff) | ((battmgr->oplus_vooc_cap_ma & 0xffff) << 16);

	return qcom_battmgr_oplus_set(battmgr, BATTMGR_BAT_PROPERTY_SET,
				      OPLUS_BATT_SET_COOL_DOWN, val);
}

static int qcom_battmgr_oplus_vooc_enter(struct qcom_battmgr *battmgr,
					 const struct qcom_battmgr_oplus_sample *s)
{
	int ret;

	battmgr->oplus_vooc_cap_ma = clamp(READ_ONCE(oplus_vooc_max_ma), 1200U, 3000U);

	ret = qcom_battmgr_oplus_vooc_feed(battmgr, s);
	if (ret)
		return ret;

	dev_info(battmgr->dev, "oplus: enabling voocphy (cap %u mA, %d.%d degC, %d %%, %d mV, %s)\n",
		 battmgr->oplus_vooc_cap_ma, s->tbat_dc / 10, abs(s->tbat_dc % 10), s->soc,
		 s->vbat_mv, battmgr->oplus_pd_svooc ? "PD SVOOC" : "DCP");

	battmgr->oplus_vooc_on = true;
	battmgr->oplus_vooc_seen = false;
	battmgr->oplus_vooc_since = jiffies;
	ret = qcom_battmgr_oplus_set(battmgr, BATTMGR_BAT_PROPERTY_SET,
				     OPLUS_BATT_AP_FASTCHG_ALLOW, 1);
	if (ret)
		return ret;

	return qcom_battmgr_oplus_set(battmgr, BATTMGR_USB_PROPERTY_SET,
				      OPLUS_USB_VOOCPHY_ENABLE, 1);
}

static void qcom_battmgr_oplus_vooc_monitor(struct qcom_battmgr *battmgr,
					    const struct qcom_battmgr_oplus_sample *s)
{
	if (s->vbus_mv > OPLUS_VOOC_VBUS_MAX_MV) {
		qcom_battmgr_oplus_abort(battmgr, "VBUS above 11 V in VOOC");
		return;
	}

	if (abs(s->ibat_ma) > OPLUS_VOOC_IBAT_MAX_MA) {
		qcom_battmgr_oplus_abort(battmgr, "battery current above 12 A in VOOC");
		return;
	}

	if (s->ibus_ma > battmgr->oplus_vooc_cap_ma + 500) {
		if (++battmgr->oplus_vooc_over_ibus >= 2) {
			qcom_battmgr_oplus_abort(battmgr, "input current above the VOOC cap");
			return;
		}
	} else {
		battmgr->oplus_vooc_over_ibus = 0;
	}

	if (!qcom_battmgr_oplus_vooc_window(s, true)) {
		qcom_battmgr_oplus_vooc_exit(battmgr, "outside the temperature/SOC/voltage window");
		return;
	}

	if (!battmgr->oplus_vooc_seen &&
	    time_after(jiffies, battmgr->oplus_vooc_since + OPLUS_VOOC_HANDSHAKE)) {
		qcom_battmgr_oplus_vooc_exit(battmgr, "no VOOC handshake");
		battmgr->oplus_vooc_unsupported = true;
		return;
	}

	if (qcom_battmgr_oplus_vooc_feed(battmgr, s))
		qcom_battmgr_oplus_abort(battmgr, "voocphy update failed");
}

static void qcom_battmgr_oplus_vooc_event(struct qcom_battmgr *battmgr, u32 status)
{
	mutex_lock(&battmgr->oplus_ctl_lock);
	if (!battmgr->oplus_vooc_on)
		goto out_unlock;

	switch (status & 0xff) {
	case 0:	/* FAST_NOTIFY_UNKNOW */
		break;
	case OPLUS_VPHY_PRESENT:
	case OPLUS_VPHY_ONGOING:
	case OPLUS_VPHY_DUMMY_START:
	case OPLUS_VPHY_SWITCH_TEMP_RANGE:
		battmgr->oplus_vooc_seen = true;
		break;
	case OPLUS_VPHY_FULL:
		qcom_battmgr_oplus_vooc_exit(battmgr, "full");
		break;
	case OPLUS_VPHY_ABSENT:
		qcom_battmgr_oplus_vooc_exit(battmgr, "adapter not VOOC");
		battmgr->oplus_vooc_unsupported = true;
		break;
	case OPLUS_VPHY_BAD_CONNECTED:
	case OPLUS_VPHY_BATT_TEMP_OVER:
	case OPLUS_VPHY_BTB_TEMP_OVER:
	case OPLUS_VPHY_ADAPTER_COPYCAT:
	case OPLUS_VPHY_ERR_COMMU:
	case OPLUS_VPHY_COMMU_TIME_OUT:
	case OPLUS_VPHY_COMMU_CLK_ERR:
	case OPLUS_VPHY_COMMU_SEND_ERR:
	case OPLUS_VPHY_HW_VBATT_HIGH:
	case OPLUS_VPHY_HW_TBATT_HIGH:
	case OPLUS_VPHY_CRASH:
	default:
		dev_err(battmgr->dev, "oplus: voocphy event %u\n", status & 0xff);
		qcom_battmgr_oplus_abort(battmgr, "voocphy error event");
		break;
	}

out_unlock:
	mutex_unlock(&battmgr->oplus_ctl_lock);
}

static void qcom_battmgr_oplus_ctl_worker(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(to_delayed_work(work),
						    struct qcom_battmgr, oplus_ctl_work);
	struct qcom_battmgr_oplus_sample s = {};
	int gen = atomic_read(&oplus_param_gen);
	bool want_pd, want_vooc;
	int ret;

	mutex_lock(&battmgr->oplus_ctl_lock);

	if (gen != battmgr->oplus_gen) {
		battmgr->oplus_gen = gen;
		if (battmgr->oplus_fault)
			dev_info(battmgr->dev, "oplus: writes re-armed\n");
		battmgr->oplus_fault = false;
		battmgr->oplus_pd9v_unsupported = false;
		battmgr->oplus_vooc_unsupported = false;
	}

	want_pd = READ_ONCE(oplus_pd9v) && !battmgr->oplus_fault;
	want_vooc = READ_ONCE(oplus_svooc) && !battmgr->oplus_fault;

	if (!battmgr->service_up) {
		/* The firmware restarted and dropped our requests */
		battmgr->oplus_pd9v_on = false;
		battmgr->oplus_saved_valid = false;
		battmgr->oplus_vooc_on = false;
		goto out_resched;
	}

	if (!want_pd && !want_vooc && !battmgr->oplus_pd9v_on &&
	    !battmgr->oplus_saved_valid && !battmgr->oplus_vooc_on)
		goto out_unlock;

	ret = qcom_battmgr_oplus_sample(battmgr, &s);
	if (ret) {
		dev_warn(battmgr->dev, "oplus: state read failed: %d\n", ret);
		qcom_battmgr_oplus_abort(battmgr, "state read failed");
		goto out_unlock;
	}

	if (!s.online) {
		qcom_battmgr_oplus_vooc_exit(battmgr, "unplugged");
		if (battmgr->oplus_pd9v_on || battmgr->oplus_saved_valid)
			qcom_battmgr_oplus_pd_exit(battmgr, "unplugged");
		battmgr->oplus_pd9v_unsupported = false;
		battmgr->oplus_vooc_unsupported = false;
		battmgr->oplus_pd_svooc = false;
		goto out_resched;
	}

	if (battmgr->oplus_vooc_on) {
		if (!want_vooc)
			qcom_battmgr_oplus_vooc_exit(battmgr, "disabled");
		else
			qcom_battmgr_oplus_vooc_monitor(battmgr, &s);
		goto out_resched;
	}

	if (want_vooc && !battmgr->oplus_pd9v_on && !battmgr->oplus_vooc_unsupported &&
	    (battmgr->oplus_pd_svooc || s.adap_type == POWER_SUPPLY_USB_TYPE_DCP) &&
	    qcom_battmgr_oplus_vooc_window(&s, false)) {
		ret = qcom_battmgr_oplus_vooc_enter(battmgr, &s);
		if (ret) {
			dev_warn(battmgr->dev, "oplus: voocphy enable failed: %d\n", ret);
			qcom_battmgr_oplus_abort(battmgr, "voocphy enable failed");
		}
		goto out_resched;
	}

	/* An Oplus PD-SVOOC adapter is left to VOOC when that is enabled */
	if (want_vooc && battmgr->oplus_pd_svooc && !battmgr->oplus_vooc_unsupported)
		want_pd = false;

	if (battmgr->oplus_pd9v_on) {
		if (!want_pd)
			qcom_battmgr_oplus_pd_exit(battmgr, "disabled");
		else
			qcom_battmgr_oplus_pd_monitor(battmgr, &s);
	} else if (want_pd && !battmgr->oplus_pd9v_unsupported &&
		   (s.adap_type == POWER_SUPPLY_USB_TYPE_PD ||
		    s.adap_type == POWER_SUPPLY_USB_TYPE_PD_PPS) &&
		   qcom_battmgr_oplus_pd9v_window(&s, false)) {
		ret = qcom_battmgr_oplus_pd_enter(battmgr, &s);
		if (ret) {
			dev_warn(battmgr->dev, "oplus: 9 V request failed: %d\n", ret);
			qcom_battmgr_oplus_abort(battmgr, "9 V request failed");
		}
	} else if (battmgr->oplus_saved_valid) {
		qcom_battmgr_oplus_pd_exit(battmgr, "idle");
	}

out_resched:
	if (battmgr->oplus_vooc_on)
		queue_delayed_work(system_dfl_wq, &battmgr->oplus_ctl_work, OPLUS_VOOC_PERIOD);
	else if (((READ_ONCE(oplus_pd9v) || READ_ONCE(oplus_svooc)) && !battmgr->oplus_fault) ||
		 battmgr->oplus_pd9v_on)
		queue_delayed_work(system_dfl_wq, &battmgr->oplus_ctl_work, OPLUS_CTL_PERIOD);
out_unlock:
	mutex_unlock(&battmgr->oplus_ctl_lock);
}

static void qcom_battmgr_oplus_teardown(void *data)
{
	struct qcom_battmgr *battmgr = data;

	mutex_lock(&oplus_global_lock);
	oplus_global = NULL;
	mutex_unlock(&oplus_global_lock);

	cancel_delayed_work_sync(&battmgr->oplus_ctl_work);

	mutex_lock(&battmgr->oplus_ctl_lock);
	if (battmgr->service_up) {
		qcom_battmgr_oplus_vooc_exit(battmgr, "driver unbind");
		qcom_battmgr_oplus_pd_exit(battmgr, "driver unbind");
	}
	mutex_unlock(&battmgr->oplus_ctl_lock);
}

static void qcom_battmgr_oplus_vooc_worker(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(work, struct qcom_battmgr,
						    oplus_vooc_work);
	u32 status;
	int ret;

	if (!battmgr->service_up)
		return;

	ret = qcom_battmgr_oplus_get(battmgr, BATTMGR_USB_PROPERTY_GET,
				     OPLUS_USB_VOOCPHY_STATUS, &status);
	if (ret) {
		dev_warn_ratelimited(battmgr->dev, "oplus: voocphy status read failed: %d\n", ret);
		return;
	}

	WRITE_ONCE(battmgr->oplus_vooc_status, status);
	dev_info_ratelimited(battmgr->dev, "oplus: voocphy status %#x (event %u, adapter %#x)\n",
			     status, status & 0xff, (status >> 8) & 0x7f);

	qcom_battmgr_oplus_vooc_event(battmgr, status);
}

static void qcom_battmgr_oplus_notification(struct qcom_battmgr *battmgr,
					    unsigned int notification)
{
	WRITE_ONCE(battmgr->oplus_last_notif, notification);
	battmgr->oplus_notif_count++;

	dev_dbg(battmgr->dev, "oplus: notification %#x\n", notification);

	if (notification == OPLUS_NOTIF_VOOC_STATUS) {
		battmgr->oplus_vooc_notif_count++;
		schedule_work(&battmgr->oplus_vooc_work);
	}

	if (notification == OPLUS_NOTIF_PD_SVOOC) {
		WRITE_ONCE(battmgr->oplus_pd_svooc, true);
		dev_info(battmgr->dev, "oplus: PD SVOOC adapter\n");
		if (READ_ONCE(oplus_svooc))
			mod_delayed_work(system_dfl_wq, &battmgr->oplus_ctl_work, 0);
	}

	power_supply_changed(battmgr->usb_psy);
}

static void qcom_battmgr_oplus_show_prop(struct seq_file *s, struct qcom_battmgr *battmgr,
					 int opcode, int property, const char *name)
{
	u32 val;
	int ret;

	ret = qcom_battmgr_oplus_get(battmgr, opcode, property, &val);
	if (ret)
		seq_printf(s, "%-22s error %d\n", name, ret);
	else
		seq_printf(s, "%-22s %u (%#x)\n", name, val, val);
}

static int qcom_battmgr_oplus_state_show(struct seq_file *s, void *unused)
{
	struct qcom_battmgr *battmgr = s->private;
	u32 buf[OPLUS_OEM_BUF_WORDS];
	int i, ret;

	if (!battmgr->service_up) {
		seq_puts(s, "service down\n");
		return 0;
	}

#define USBP(p, n) qcom_battmgr_oplus_show_prop(s, battmgr, BATTMGR_USB_PROPERTY_GET, p, n)
#define BATP(p, n) qcom_battmgr_oplus_show_prop(s, battmgr, BATTMGR_BAT_PROPERTY_GET, p, n)
	USBP(USB_ONLINE, "usb_online");
	USBP(USB_VOLT_NOW, "usb_volt_now_uv");
	USBP(USB_CURR_NOW, "usb_curr_now_ua");
	USBP(USB_INPUT_CURR_LIMIT, "usb_icl_ua");
	USBP(USB_TYPE, "usb_type");
	USBP(USB_ADAP_TYPE, "usb_adap_type");
	USBP(OPLUS_USB_REAL_TYPE, "usb_real_type");
	USBP(OPLUS_USB_ADAP_SUBTYPE, "usb_adap_subtype");
	USBP(OPLUS_USB_IN_STATUS, "usb_in_status");
	USBP(OPLUS_USB_CID_STATUS, "usb_cid_status");
	USBP(OPLUS_USB_TEMP, "usb_temp");
	USBP(OPLUS_USB_ADAPTER_SVID, "usb_adapter_svid");
	USBP(OPLUS_USB_GET_PPS_TYPE, "usb_pps_type");
	USBP(OPLUS_USB_VOOCPHY_STATUS, "voocphy_status");
	USBP(OPLUS_USB_VOOCPHY_ENABLE, "voocphy_enable");
	USBP(OPLUS_USB_VOOC_FAST_CHG_TYPE, "vooc_fast_chg_type");
	BATP(BATT_CAPACITY, "bat_capacity");
	BATP(BATT_VOLT_NOW, "bat_volt_now");
	BATP(BATT_CURR_NOW, "bat_curr_now");
	BATP(BATT_TEMP, "bat_temp_raw");
	BATP(BATT_CHG_CTRL_LIM, "bat_fcc_ua");
#undef USBP
#undef BATP

	ret = qcom_battmgr_oplus_read_buf(battmgr, OPLUS_OPCODE_OEM_READ_BUFFER,
					  buf, OPLUS_OEM_BUF_WORDS);
	if (ret) {
		seq_printf(s, "oem_buffer             error %d\n", ret);
	} else {
		seq_printf(s, "oem_tbat_dc            %d\n", (s32)buf[OPLUS_OEM_TBAT]);
		seq_printf(s, "oem_ibat_ua            %d\n", (s32)buf[OPLUS_OEM_IBAT]);
		seq_printf(s, "oem_vbat_uv            %u\n", buf[OPLUS_OEM_VBAT]);
		seq_printf(s, "oem_soc_x100           %u\n", buf[OPLUS_OEM_SOC]);
		seq_printf(s, "oem_valid              %u\n", buf[OPLUS_OEM_VALID]);
		seq_puts(s, "oem_words             ");
		for (i = 0; i < OPLUS_OEM_DUMP_WORDS; i++)
			seq_printf(s, " %d", (s32)buf[i]);
		seq_putc(s, '\n');
	}

	ret = qcom_battmgr_oplus_read_buf(battmgr, OPLUS_OPCODE_PPS_READ_BUFFER,
					  buf, OPLUS_OEM_BUF_WORDS);
	if (ret) {
		seq_printf(s, "pps_buffer             error %d\n", ret);
	} else {
		seq_printf(s, "pps_imax               %u\n", buf[0]);
		seq_printf(s, "pps_vmax               %u\n", buf[1]);
		for (i = 0; i < OPLUS_PPS_PDO_MAX; i++) {
			u32 pdo = buf[i + 2];

			if (!pdo)
				continue;
			if (PD_PDO_TYPE(pdo) == PD_PDO_TYPE_FIXED)
				seq_printf(s, "pdo%d                   %#010x fixed %u mV %u mA\n",
					   i, pdo, PD_PDO_FIXED_MV(pdo), PD_PDO_FIXED_MA(pdo));
			else if (PD_PDO_TYPE(pdo) == PD_PDO_TYPE_AUGMENTED)
				seq_printf(s, "pdo%d                   %#010x pps %u-%u mV %u mA\n",
					   i, pdo, PD_PDO_PPS_MIN_MV(pdo),
					   PD_PDO_PPS_MAX_MV(pdo), PD_PDO_PPS_MA(pdo));
			else
				seq_printf(s, "pdo%d                   %#010x type %u\n",
					   i, pdo, PD_PDO_TYPE(pdo));
		}
	}

	seq_printf(s, "notif_last             %#x\n", READ_ONCE(battmgr->oplus_last_notif));
	seq_printf(s, "notif_count            %u\n", READ_ONCE(battmgr->oplus_notif_count));
	seq_printf(s, "vooc_notif_count       %u\n", READ_ONCE(battmgr->oplus_vooc_notif_count));
	seq_printf(s, "vooc_status_last       %#x\n", READ_ONCE(battmgr->oplus_vooc_status));
	seq_printf(s, "ctl_fault              %d\n", READ_ONCE(battmgr->oplus_fault));
	seq_printf(s, "ctl_pd9v_on            %d\n", READ_ONCE(battmgr->oplus_pd9v_on));
	seq_printf(s, "ctl_pd9v_unsupported   %d\n", READ_ONCE(battmgr->oplus_pd9v_unsupported));
	seq_printf(s, "ctl_pd_icl_ma          %u\n", READ_ONCE(battmgr->oplus_pd_icl_ma));
	seq_printf(s, "ctl_pd_fcc_ma          %u\n", READ_ONCE(battmgr->oplus_pd_fcc_ma));
	seq_printf(s, "ctl_pd_svooc           %d\n", READ_ONCE(battmgr->oplus_pd_svooc));
	seq_printf(s, "ctl_vooc_on            %d\n", READ_ONCE(battmgr->oplus_vooc_on));
	seq_printf(s, "ctl_vooc_seen          %d\n", READ_ONCE(battmgr->oplus_vooc_seen));
	seq_printf(s, "ctl_vooc_unsupported   %d\n", READ_ONCE(battmgr->oplus_vooc_unsupported));
	seq_printf(s, "ctl_vooc_cap_ma        %u\n", READ_ONCE(battmgr->oplus_vooc_cap_ma));

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(qcom_battmgr_oplus_state);

static void qcom_battmgr_oplus_debugfs_remove(void *data)
{
	struct qcom_battmgr *battmgr = data;

	debugfs_remove_recursive(battmgr->oplus_debugfs);
}

static int qcom_battmgr_oplus_init(struct qcom_battmgr *battmgr)
{
	int ret;

	ret = devm_work_autocancel(battmgr->dev, &battmgr->oplus_vooc_work,
				   qcom_battmgr_oplus_vooc_worker);
	if (ret)
		return ret;

	mutex_init(&battmgr->oplus_ctl_lock);
	battmgr->oplus_gen = atomic_read(&oplus_param_gen);
	ret = devm_delayed_work_autocancel(battmgr->dev, &battmgr->oplus_ctl_work,
					   qcom_battmgr_oplus_ctl_worker);
	if (ret)
		return ret;

	battmgr->oplus_debugfs = debugfs_create_dir("qcom_battmgr_oplus", NULL);
	debugfs_create_file("state", 0400, battmgr->oplus_debugfs, battmgr,
			    &qcom_battmgr_oplus_state_fops);

	return devm_add_action_or_reset(battmgr->dev, qcom_battmgr_oplus_debugfs_remove,
					battmgr);
}

static void qcom_battmgr_notification(struct qcom_battmgr *battmgr,
				      const struct qcom_battmgr_message *msg,
				      int len)
{
	size_t payload_len = len - sizeof(struct pmic_glink_hdr);
	unsigned int notification;

	if (payload_len != sizeof(msg->notification)) {
		dev_warn(battmgr->dev, "ignoring notification with invalid length\n");
		return;
	}

	notification = le32_to_cpu(msg->notification);
	notification &= 0xff;
	switch (notification) {
	case NOTIF_BAT_INFO:
		battmgr->info.valid = false;
		fallthrough;
	case NOTIF_BAT_STATUS:
	case NOTIF_BAT_PROPERTY:
	case NOTIF_BAT_CHARGING_STATE:
		power_supply_changed(battmgr->bat_psy);
		break;
	case NOTIF_USB_PROPERTY:
		power_supply_changed(battmgr->usb_psy);
		break;
	case NOTIF_WLS_PROPERTY:
		power_supply_changed(battmgr->wls_psy);
		break;
	default:
		if (battmgr->oplus && notification >= OPLUS_NOTIF_FIRST &&
		    notification <= OPLUS_NOTIF_LAST) {
			qcom_battmgr_oplus_notification(battmgr, notification);
			break;
		}
		dev_err(battmgr->dev, "unknown notification: %#x\n", notification);
		break;
	}
}

static void qcom_battmgr_sc8280xp_strcpy(char *dest, const char *src)
{
	size_t len = src[0];

	/* Some firmware versions return Pascal-style strings */
	if (len < BATTMGR_STRING_LEN && len == strnlen(src + 1, BATTMGR_STRING_LEN - 1)) {
		memcpy(dest, src + 1, len);
		dest[len] = '\0';
	} else {
		strscpy(dest, src, BATTMGR_STRING_LEN);
	}
}

static unsigned int qcom_battmgr_sc8280xp_parse_technology(const char *chemistry)
{
	if ((!strncmp(chemistry, "LIO", 3)) ||
	    (!strncmp(chemistry, "OOI", 3)))
		return POWER_SUPPLY_TECHNOLOGY_LION;
	if (!strncmp(chemistry, "LIP", 3) ||
	    !strncmp(chemistry, "LiP", 3))
		return POWER_SUPPLY_TECHNOLOGY_LIPO;

	pr_err("Unknown battery technology '%s'\n", chemistry);
	return POWER_SUPPLY_TECHNOLOGY_UNKNOWN;
}

static unsigned int qcom_battmgr_sc8280xp_convert_temp(unsigned int temperature)
{
	return DIV_ROUND_CLOSEST(temperature, 10);
}

static void qcom_battmgr_sc8280xp_callback(struct qcom_battmgr *battmgr,
					   const struct qcom_battmgr_message *resp,
					   size_t len)
{
	unsigned int opcode = le32_to_cpu(resp->hdr.opcode);
	unsigned int source;
	unsigned int state;
	size_t payload_len = len - sizeof(struct pmic_glink_hdr);

	if (payload_len < sizeof(__le32)) {
		dev_warn(battmgr->dev, "invalid payload length for %#x: %zd\n",
			 opcode, len);
		return;
	}

	switch (opcode) {
	case BATTMGR_REQUEST_NOTIFICATION:
		battmgr->error = 0;
		break;
	case BATTMGR_BAT_INFO:
		/* some firmware versions report an extra __le32 at the end of the payload */
		if (payload_len != sizeof(resp->info) &&
		    payload_len != (sizeof(resp->info) + sizeof(__le32))) {
			dev_warn(battmgr->dev,
				 "invalid payload length for battery information request: %zd\n",
				 payload_len);
			battmgr->error = -ENODATA;
			return;
		}

		battmgr->unit = le32_to_cpu(resp->info.power_unit);

		battmgr->info.present = true;
		battmgr->info.design_capacity = le32_to_cpu(resp->info.design_capacity) * 1000;
		battmgr->info.last_full_capacity = le32_to_cpu(resp->info.last_full_capacity) * 1000;
		battmgr->info.voltage_max_design = le32_to_cpu(resp->info.design_voltage) * 1000;
		battmgr->info.capacity_low = le32_to_cpu(resp->info.capacity_low) * 1000;
		battmgr->info.cycle_count = le32_to_cpu(resp->info.cycle_count);
		qcom_battmgr_sc8280xp_strcpy(battmgr->info.model_number, resp->info.model_number);
		qcom_battmgr_sc8280xp_strcpy(battmgr->info.serial_number, resp->info.serial_number);
		battmgr->info.technology = qcom_battmgr_sc8280xp_parse_technology(resp->info.battery_chemistry);
		qcom_battmgr_sc8280xp_strcpy(battmgr->info.oem_info, resp->info.oem_info);
		battmgr->info.day = resp->info.day;
		battmgr->info.month = resp->info.month;
		battmgr->info.year = le16_to_cpu(resp->info.year);
		break;
	case BATTMGR_BAT_STATUS:
		if (payload_len != sizeof(resp->status)) {
			dev_warn(battmgr->dev,
				 "invalid payload length for battery status request: %zd\n",
				 payload_len);
			battmgr->error = -ENODATA;
			return;
		}

		state = le32_to_cpu(resp->status.battery_state);
		if (state & BIT(0))
			battmgr->status.status = POWER_SUPPLY_STATUS_DISCHARGING;
		else if (state & BIT(1))
			battmgr->status.status = POWER_SUPPLY_STATUS_CHARGING;
		else
			battmgr->status.status = POWER_SUPPLY_STATUS_NOT_CHARGING;

		battmgr->status.capacity = le32_to_cpu(resp->status.capacity) * 1000;
		battmgr->status.power_now = le32_to_cpu(resp->status.rate) * 1000;
		battmgr->status.voltage_now = le32_to_cpu(resp->status.battery_voltage) * 1000;
		battmgr->status.temperature = qcom_battmgr_sc8280xp_convert_temp(le32_to_cpu(resp->status.temperature));

		source = le32_to_cpu(resp->status.charging_source);
		battmgr->ac.online = source == BATTMGR_CHARGING_SOURCE_AC;
		battmgr->usb.online = source == BATTMGR_CHARGING_SOURCE_USB;
		battmgr->wireless.online = source == BATTMGR_CHARGING_SOURCE_WIRELESS;
		if (battmgr->info.last_full_capacity != 0) {
			/*
			 * 100 * battmgr->status.capacity can overflow a 32bit
			 * unsigned integer. FW readings are in m{W/A}h, which
			 * are multiplied by 1000 converting them to u{W/A}h,
			 * the format the power_supply API expects.
			 * To avoid overflow use the original value for dividend
			 * and convert the divider back to m{W/A}h, which can be
			 * done without any loss of precision.
			 */
			battmgr->status.percent =
				(100 * le32_to_cpu(resp->status.capacity)) /
				(battmgr->info.last_full_capacity / 1000);
		} else {
			/*
			 * Let the sysfs handler know no data is available at
			 * this time.
			 */
			battmgr->status.percent = (unsigned int)-1;
		}
		break;
	case BATTMGR_BAT_DISCHARGE_TIME:
		battmgr->status.discharge_time = le32_to_cpu(resp->time);
		break;
	case BATTMGR_BAT_CHARGE_TIME:
		battmgr->status.charge_time = le32_to_cpu(resp->time);
		break;
	case BATTMGR_CHG_CTRL_LIMIT_EN:
		battmgr->error = 0;
		break;
	default:
		dev_warn(battmgr->dev, "unknown message %#x\n", opcode);
		break;
	}

	complete(&battmgr->ack);
}

static void qcom_battmgr_sm8350_callback(struct qcom_battmgr *battmgr,
					 const struct qcom_battmgr_message *resp,
					 size_t len)
{
	unsigned int property;
	unsigned int opcode = le32_to_cpu(resp->hdr.opcode);
	size_t payload_len = len - sizeof(struct pmic_glink_hdr);
	unsigned int val;

	if (payload_len < sizeof(__le32)) {
		dev_warn(battmgr->dev, "invalid payload length for %#x: %zd\n",
			 opcode, len);
		return;
	}

	switch (opcode) {
	case BATTMGR_BAT_PROPERTY_GET:
		property = le32_to_cpu(resp->intval.property);
		if (property == BATT_MODEL_NAME) {
			if (payload_len != sizeof(resp->strval)) {
				dev_warn(battmgr->dev,
					 "invalid payload length for BATT_MODEL_NAME request: %zd\n",
					 payload_len);
				battmgr->error = -ENODATA;
				return;
			}
		} else {
			if (payload_len != sizeof(resp->intval)) {
				dev_warn(battmgr->dev,
					 "invalid payload length for %#x request: %zd\n",
					 property, payload_len);
				battmgr->error = -ENODATA;
				return;
			}

			battmgr->error = le32_to_cpu(resp->intval.result);
			if (battmgr->error)
				goto out_complete;
			battmgr->oplus_val = le32_to_cpu(resp->intval.value);
		}

		switch (property) {
		case BATT_STATUS:
			battmgr->status.status = le32_to_cpu(resp->intval.value);
			break;
		case BATT_HEALTH:
			battmgr->status.health = le32_to_cpu(resp->intval.value);
			break;
		case BATT_PRESENT:
			battmgr->info.present = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_TYPE:
			battmgr->info.charge_type = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CAPACITY:
			battmgr->status.percent = le32_to_cpu(resp->intval.value) / 100;
			break;
		case BATT_SOH:
			battmgr->status.soh_percent = le32_to_cpu(resp->intval.value);
			break;
		case BATT_VOLT_OCV:
			battmgr->status.voltage_ocv = le32_to_cpu(resp->intval.value);
			break;
		case BATT_VOLT_NOW:
			battmgr->status.voltage_now = le32_to_cpu(resp->intval.value);
			break;
		case BATT_VOLT_MAX:
			battmgr->info.voltage_max = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CURR_NOW:
			battmgr->status.current_now = le32_to_cpu(resp->intval.value);
			break;
		case BATT_TEMP:
			val = le32_to_cpu(resp->intval.value);
			battmgr->status.temperature = DIV_ROUND_CLOSEST(val, 10);
			break;
		case BATT_TECHNOLOGY:
			battmgr->info.technology = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_COUNTER:
			battmgr->info.charge_count = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CYCLE_COUNT:
			battmgr->info.cycle_count = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_FULL_DESIGN:
			battmgr->info.design_capacity = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_FULL:
			battmgr->info.last_full_capacity = le32_to_cpu(resp->intval.value);
			break;
		case BATT_MODEL_NAME:
			strscpy(battmgr->info.model_number, resp->strval.model, BATTMGR_STRING_LEN);
			break;
		case BATT_TTF_AVG:
			battmgr->status.charge_time = le32_to_cpu(resp->intval.value);
			break;
		case BATT_TTE_AVG:
			battmgr->status.discharge_time = le32_to_cpu(resp->intval.value);
			break;
		case BATT_RESISTANCE:
			battmgr->status.resistance = le32_to_cpu(resp->intval.value);
			break;
		case BATT_POWER_NOW:
			battmgr->status.power_now = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_CTRL_START_THR:
			battmgr->info.charge_ctrl_start = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_CTRL_END_THR:
			battmgr->info.charge_ctrl_end = le32_to_cpu(resp->intval.value);
			break;
		default:
			if (!battmgr->oplus)
				dev_warn(battmgr->dev, "unknown property %#x\n", property);
			break;
		}
		break;
	case BATTMGR_USB_PROPERTY_GET:
		property = le32_to_cpu(resp->intval.property);
		if (payload_len != sizeof(resp->intval)) {
			dev_warn(battmgr->dev,
				 "invalid payload length for %#x request: %zd\n",
				 property, payload_len);
			battmgr->error = -ENODATA;
			return;
		}

		battmgr->error = le32_to_cpu(resp->intval.result);
		if (battmgr->error)
			goto out_complete;
		battmgr->oplus_val = le32_to_cpu(resp->intval.value);

		switch (property) {
		case USB_ONLINE:
			battmgr->usb.online = le32_to_cpu(resp->intval.value);
			break;
		case USB_VOLT_NOW:
			battmgr->usb.voltage_now = le32_to_cpu(resp->intval.value);
			break;
		case USB_VOLT_MAX:
			battmgr->usb.voltage_max = le32_to_cpu(resp->intval.value);
			break;
		case USB_CURR_NOW:
			battmgr->usb.current_now = le32_to_cpu(resp->intval.value);
			break;
		case USB_CURR_MAX:
			battmgr->usb.current_max = le32_to_cpu(resp->intval.value);
			break;
		case USB_INPUT_CURR_LIMIT:
			battmgr->usb.current_limit = le32_to_cpu(resp->intval.value);
			break;
		case USB_TYPE:
			battmgr->usb.usb_type = le32_to_cpu(resp->intval.value);
			break;
		default:
			if (!battmgr->oplus)
				dev_warn(battmgr->dev, "unknown property %#x\n", property);
			break;
		}
		break;
	case BATTMGR_WLS_PROPERTY_GET:
		property = le32_to_cpu(resp->intval.property);
		if (payload_len != sizeof(resp->intval)) {
			dev_warn(battmgr->dev,
				 "invalid payload length for %#x request: %zd\n",
				 property, payload_len);
			battmgr->error = -ENODATA;
			return;
		}

		battmgr->error = le32_to_cpu(resp->intval.result);
		if (battmgr->error)
			goto out_complete;

		switch (property) {
		case WLS_ONLINE:
			battmgr->wireless.online = le32_to_cpu(resp->intval.value);
			break;
		case WLS_VOLT_NOW:
			battmgr->wireless.voltage_now = le32_to_cpu(resp->intval.value);
			break;
		case WLS_VOLT_MAX:
			battmgr->wireless.voltage_max = le32_to_cpu(resp->intval.value);
			break;
		case WLS_CURR_NOW:
			battmgr->wireless.current_now = le32_to_cpu(resp->intval.value);
			break;
		case WLS_CURR_MAX:
			battmgr->wireless.current_max = le32_to_cpu(resp->intval.value);
			break;
		default:
			dev_warn(battmgr->dev, "unknown property %#x\n", property);
			break;
		}
		break;
	case BATTMGR_BAT_PROPERTY_SET:
	case BATTMGR_USB_PROPERTY_SET:
		if (payload_len != sizeof(resp->intval)) {
			battmgr->error = -ENODATA;
			break;
		}
		battmgr->error = le32_to_cpu(resp->intval.result);
		break;
	case BATTMGR_REQUEST_NOTIFICATION:
	case BATTMGR_CHG_CTRL_LIMIT_EN:
		battmgr->error = 0;
		break;
	default:
		dev_warn(battmgr->dev, "unknown message %#x\n", opcode);
		break;
	}

out_complete:
	complete(&battmgr->ack);
}

static void qcom_battmgr_callback(const void *data, size_t len, void *priv)
{
	const struct pmic_glink_hdr *hdr = data;
	struct qcom_battmgr *battmgr = priv;
	unsigned int opcode = le32_to_cpu(hdr->opcode);

	if (opcode == BATTMGR_NOTIFICATION)
		qcom_battmgr_notification(battmgr, data, len);
	else if (battmgr->oplus && opcode >= OPLUS_OPCODE_OEM_READ_BUFFER)
		qcom_battmgr_oplus_callback(battmgr, data, len);
	else if (battmgr->variant == QCOM_BATTMGR_SC8280XP ||
		 battmgr->variant == QCOM_BATTMGR_X1E80100)
		qcom_battmgr_sc8280xp_callback(battmgr, data, len);
	else
		qcom_battmgr_sm8350_callback(battmgr, data, len);
}

static void qcom_battmgr_enable_worker(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(work, struct qcom_battmgr, enable_work);
	struct qcom_battmgr_enable_request req = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_NOTIFY),
		.hdr.opcode = cpu_to_le32(BATTMGR_REQUEST_NOTIFICATION),
	};
	int ret;

	ret = qcom_battmgr_request(battmgr, &req, sizeof(req));
	if (ret)
		dev_err(battmgr->dev, "failed to request power notifications\n");
}

static void qcom_battmgr_pdr_notify(void *priv, int state)
{
	struct qcom_battmgr *battmgr = priv;

	if (state == SERVREG_SERVICE_STATE_UP) {
		battmgr->service_up = true;
		schedule_work(&battmgr->enable_work);
		if (battmgr->oplus)
			mod_delayed_work(system_dfl_wq, &battmgr->oplus_ctl_work, 10 * HZ);
	} else {
		battmgr->service_up = false;
	}
}

static const struct of_device_id qcom_battmgr_of_variants[] = {
	{ .compatible = "qcom,glymur-pmic-glink", .data = (void *)QCOM_BATTMGR_X1E80100 },
	{ .compatible = "qcom,kaanapali-pmic-glink", .data = (void *)QCOM_BATTMGR_SM8550 },
	{ .compatible = "qcom,sc8180x-pmic-glink", .data = (void *)QCOM_BATTMGR_SC8280XP },
	{ .compatible = "qcom,sc8280xp-pmic-glink", .data = (void *)QCOM_BATTMGR_SC8280XP },
	{ .compatible = "qcom,sm8550-pmic-glink", .data = (void *)QCOM_BATTMGR_SM8550 },
	{ .compatible = "qcom,x1e80100-pmic-glink", .data = (void *)QCOM_BATTMGR_X1E80100 },
	/* Unmatched devices falls back to QCOM_BATTMGR_SM8350 */
	{}
};

static char *qcom_battmgr_battery[] = { "battery" };

static int qcom_battmgr_probe(struct auxiliary_device *adev,
			      const struct auxiliary_device_id *id)
{
	const struct power_supply_desc *psy_desc;
	struct power_supply_config psy_cfg_supply = {};
	struct power_supply_config psy_cfg = {};
	const struct of_device_id *match;
	struct qcom_battmgr *battmgr;
	struct device *dev = &adev->dev;
	int ret;

	battmgr = devm_kzalloc(dev, sizeof(*battmgr), GFP_KERNEL);
	if (!battmgr)
		return -ENOMEM;

	battmgr->dev = dev;

	psy_cfg.drv_data = battmgr;
	psy_cfg.fwnode = dev_fwnode(&adev->dev);

	psy_cfg_supply.drv_data = battmgr;
	psy_cfg_supply.fwnode = dev_fwnode(&adev->dev);
	psy_cfg_supply.supplied_to = qcom_battmgr_battery;
	psy_cfg_supply.num_supplicants = 1;

	mutex_init(&battmgr->lock);
	init_completion(&battmgr->ack);

	match = of_match_device(qcom_battmgr_of_variants, dev->parent);
	if (match)
		battmgr->variant = (unsigned long)match->data;
	else
		battmgr->variant = QCOM_BATTMGR_SM8350;

	if (battmgr->variant == QCOM_BATTMGR_SM8550 &&
	    of_machine_is_compatible("oneplus,dodge")) {
		battmgr->oplus = true;
		dev_info(dev, "using Oplus ADSP charger extensions\n");
	}

	ret = qcom_battmgr_charge_control_thresholds_init(battmgr);
	if (ret < 0)
		return dev_err_probe(dev, ret,
				     "failed to init battery charge control thresholds\n");

	if (battmgr->variant == QCOM_BATTMGR_SC8280XP ||
	    battmgr->variant == QCOM_BATTMGR_X1E80100) {
		if (battmgr->variant == QCOM_BATTMGR_X1E80100)
			psy_desc = &x1e80100_bat_psy_desc;
		else
			psy_desc = &sc8280xp_bat_psy_desc;

		battmgr->bat_psy = devm_power_supply_register(dev, psy_desc, &psy_cfg);
		if (IS_ERR(battmgr->bat_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->bat_psy),
					     "failed to register battery power supply\n");

		battmgr->ac_psy = devm_power_supply_register(dev, &sc8280xp_ac_psy_desc, &psy_cfg_supply);
		if (IS_ERR(battmgr->ac_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->ac_psy),
					     "failed to register AC power supply\n");

		battmgr->usb_psy = devm_power_supply_register(dev, &sc8280xp_usb_psy_desc, &psy_cfg_supply);
		if (IS_ERR(battmgr->usb_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->usb_psy),
					     "failed to register USB power supply\n");

		battmgr->wls_psy = devm_power_supply_register(dev, &sc8280xp_wls_psy_desc, &psy_cfg_supply);
		if (IS_ERR(battmgr->wls_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->wls_psy),
					     "failed to register wireless charing power supply\n");
	} else {
		if (battmgr->oplus)
			psy_desc = &sm8550_oplus_bat_psy_desc;
		else if (battmgr->variant == QCOM_BATTMGR_SM8550)
			psy_desc = &sm8550_bat_psy_desc;
		else
			psy_desc = &sm8350_bat_psy_desc;

		battmgr->bat_psy = devm_power_supply_register(dev, psy_desc, &psy_cfg);
		if (IS_ERR(battmgr->bat_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->bat_psy),
					     "failed to register battery power supply\n");

		battmgr->usb_psy = devm_power_supply_register(dev, &sm8350_usb_psy_desc, &psy_cfg_supply);
		if (IS_ERR(battmgr->usb_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->usb_psy),
					     "failed to register USB power supply\n");

		battmgr->wls_psy = devm_power_supply_register(dev, &sm8350_wls_psy_desc, &psy_cfg_supply);
		if (IS_ERR(battmgr->wls_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->wls_psy),
					     "failed to register wireless charing power supply\n");
	}

	ret = devm_work_autocancel(dev, &battmgr->enable_work,
				   qcom_battmgr_enable_worker);
	if (ret)
		return ret;

	if (battmgr->oplus) {
		ret = qcom_battmgr_oplus_init(battmgr);
		if (ret)
			return ret;
	}

	battmgr->client = devm_pmic_glink_client_alloc(dev, PMIC_GLINK_OWNER_BATTMGR,
						       qcom_battmgr_callback,
						       qcom_battmgr_pdr_notify,
						       battmgr);
	if (IS_ERR(battmgr->client))
		return PTR_ERR(battmgr->client);

	if (battmgr->oplus) {
		/* Runs before the client is released, so the undo can still be sent */
		ret = devm_add_action_or_reset(dev, qcom_battmgr_oplus_teardown, battmgr);
		if (ret)
			return ret;

		mutex_lock(&oplus_global_lock);
		oplus_global = battmgr;
		mutex_unlock(&oplus_global_lock);
	}

	pmic_glink_client_register(battmgr->client);

	return 0;
}

static const struct auxiliary_device_id qcom_battmgr_id_table[] = {
	{ .name = "pmic_glink.power-supply", },
	{},
};
MODULE_DEVICE_TABLE(auxiliary, qcom_battmgr_id_table);

static struct auxiliary_driver qcom_battmgr_driver = {
	.name = "pmic_glink_power_supply",
	.probe = qcom_battmgr_probe,
	.id_table = qcom_battmgr_id_table,
};

module_auxiliary_driver(qcom_battmgr_driver);

MODULE_DESCRIPTION("Qualcomm PMIC GLINK battery manager driver");
MODULE_LICENSE("GPL");
