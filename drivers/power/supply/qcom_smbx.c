// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2016-2019 The Linux Foundation. All rights reserved.
 * Copyright (c) 2023, Linaro Ltd.
 * Author: Casey Connolly <casey.connolly@linaro.org>
 *
 * This driver is for the switch-mode battery charger and boost
 * hardware found in pmi8998 and related PMICs.
 */

#include <linux/bits.h>
#include <linux/devm-helpers.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/types.h>
#include <linux/workqueue.h>

/* clang-format off */
#define BATTERY_CHARGER_STATUS_1			0x06
#define BVR_INITIAL_RAMP_BIT				BIT(7)
#define CC_SOFT_TERMINATE_BIT				BIT(6)
#define STEP_CHARGING_STATUS_SHIFT			3
#define STEP_CHARGING_STATUS_MASK			GENMASK(5, 3)
#define BATTERY_CHARGER_STATUS_MASK			GENMASK(2, 0)

#define BATTERY_CHARGER_STATUS_2			0x07
#define INPUT_CURRENT_LIMITED_BIT			BIT(7)
#define CHARGER_ERROR_STATUS_SFT_EXPIRE_BIT		BIT(6)
#define CHARGER_ERROR_STATUS_BAT_OV_BIT			BIT(5)
#define CHARGER_ERROR_STATUS_BAT_TERM_MISSING_BIT	BIT(4)
#define BAT_TEMP_STATUS_MASK				GENMASK(3, 0)
#define BAT_TEMP_STATUS_SOFT_LIMIT_MASK			GENMASK(3, 2)
#define BAT_TEMP_STATUS_HOT_SOFT_LIMIT_BIT		BIT(3)
#define BAT_TEMP_STATUS_COLD_SOFT_LIMIT_BIT		BIT(2)
#define BAT_TEMP_STATUS_TOO_HOT_BIT			BIT(1)
#define BAT_TEMP_STATUS_TOO_COLD_BIT			BIT(0)

#define BATTERY_CHARGER_STATUS_4			0x0A
#define CHARGE_CURRENT_POST_JEITA_MASK			GENMASK(7, 0)

#define BATTERY_CHARGER_STATUS_7			0x0D
#define ENABLE_TRICKLE_BIT				BIT(7)
#define ENABLE_PRE_CHARGING_BIT				BIT(6)
#define ENABLE_FAST_CHARGING_BIT			BIT(5)
#define ENABLE_FULLON_MODE_BIT				BIT(4)
#define TOO_COLD_ADC_BIT				BIT(3)
#define TOO_HOT_ADC_BIT					BIT(2)
#define HOT_SL_ADC_BIT					BIT(1)
#define COLD_SL_ADC_BIT					BIT(0)

#define CHARGING_ENABLE_CMD				0x42
#define CHARGING_ENABLE_CMD_BIT				BIT(0)

#define CHGR_CFG2					0x51
#define CHG_EN_SRC_BIT					BIT(7)
#define CHG_EN_POLARITY_BIT				BIT(6)
#define PRETOFAST_TRANSITION_CFG_BIT			BIT(5)
#define BAT_OV_ECC_BIT					BIT(4)
#define I_TERM_BIT					BIT(3)
#define AUTO_RECHG_BIT					BIT(2)
#define EN_ANALOG_DROP_IN_VBATT_BIT			BIT(1)
#define CHARGER_INHIBIT_BIT				BIT(0)

#define PRE_CHARGE_CURRENT_CFG				0x60
#define PRE_CHARGE_CURRENT_SETTING_MASK			GENMASK(5, 0)

#define FAST_CHARGE_CURRENT_CFG				0x61
#define FAST_CHARGE_CURRENT_SETTING_MASK		GENMASK(7, 0)

#define FLOAT_VOLTAGE_CFG				0x70
#define FLOAT_VOLTAGE_SETTING_MASK			GENMASK(7, 0)

#define FG_UPDATE_CFG_2_SEL				0x7D
#define SOC_LT_OTG_THRESH_SEL_BIT			BIT(3)
#define SOC_LT_CHG_RECHARGE_THRESH_SEL_BIT		BIT(2)
#define VBT_LT_CHG_RECHARGE_THRESH_SEL_BIT		BIT(1)
#define IBT_LT_CHG_TERM_THRESH_SEL_BIT			BIT(0)

#define JEITA_EN_CFG					0x90
#define JEITA_EN_HARDLIMIT_BIT				BIT(4)
#define JEITA_EN_HOT_SL_FCV_BIT				BIT(3)
#define JEITA_EN_COLD_SL_FCV_BIT			BIT(2)
#define JEITA_EN_HOT_SL_CCC_BIT				BIT(1)
#define JEITA_EN_COLD_SL_CCC_BIT			BIT(0)

#define INT_RT_STS					0x310
#define TYPE_C_CHANGE_RT_STS_BIT			BIT(7)
#define USBIN_ICL_CHANGE_RT_STS_BIT			BIT(6)
#define USBIN_SOURCE_CHANGE_RT_STS_BIT			BIT(5)
#define USBIN_PLUGIN_RT_STS_BIT				BIT(4)
#define USBIN_OV_RT_STS_BIT				BIT(3)
#define USBIN_UV_RT_STS_BIT				BIT(2)
#define USBIN_LT_3P6V_RT_STS_BIT			BIT(1)
#define USBIN_COLLAPSE_RT_STS_BIT			BIT(0)

#define OTG_CFG						0x153
#define OTG_RESERVED_MASK				GENMASK(7, 6)
#define DIS_OTG_ON_TLIM_BIT				BIT(5)
#define QUICKSTART_OTG_FASTROLESWAP_BIT			BIT(4)
#define INCREASE_DFP_TIME_BIT				BIT(3)
#define ENABLE_OTG_IN_DEBUG_MODE_BIT			BIT(2)
#define OTG_EN_SRC_CFG_BIT				BIT(1)
#define CONCURRENT_MODE_CFG_BIT				BIT(0)

#define OTG_ENG_OTG_CFG					0x1C0
#define ENG_BUCKBOOST_HALT1_8_MODE_BIT			BIT(0)

#define APSD_STATUS					0x307
#define APSD_STATUS_7_BIT				BIT(7)
#define HVDCP_CHECK_TIMEOUT_BIT				BIT(6)
#define SLOW_PLUGIN_TIMEOUT_BIT				BIT(5)
#define ENUMERATION_DONE_BIT				BIT(4)
#define VADP_CHANGE_DONE_AFTER_AUTH_BIT			BIT(3)
#define QC_AUTH_DONE_STATUS_BIT				BIT(2)
#define QC_CHARGER_BIT					BIT(1)
#define APSD_DTC_STATUS_DONE_BIT			BIT(0)

#define APSD_RESULT_STATUS				0x308
#define ICL_OVERRIDE_LATCH_BIT				BIT(7)
#define APSD_RESULT_STATUS_MASK				GENMASK(6, 0)
#define QC_3P0_BIT					BIT(6)
#define QC_2P0_BIT					BIT(5)
#define FLOAT_CHARGER_BIT				BIT(4)
#define DCP_CHARGER_BIT					BIT(3)
#define CDP_CHARGER_BIT					BIT(2)
#define OCP_CHARGER_BIT					BIT(1)
#define SDP_CHARGER_BIT					BIT(0)

#define USBIN_CMD_IL					0x340
#define USBIN_SUSPEND_BIT				BIT(0)

#define CMD_HVDCP_2					0x343
#define RESTART_AICL_BIT				BIT(7)
#define FORCE_9V_BIT					BIT(4)
#define FORCE_5V_BIT					BIT(3)
#define SINGLE_INCREMENT_BIT				BIT(0)

#define TYPE_C_STATUS_1					0x30B
#define UFP_TYPEC_MASK					GENMASK(7, 5)
#define UFP_TYPEC_RDSTD_BIT				BIT(7)
#define UFP_TYPEC_RD1P5_BIT				BIT(6)
#define UFP_TYPEC_RD3P0_BIT				BIT(5)
#define UFP_TYPEC_FMB_255K_BIT				BIT(4)
#define UFP_TYPEC_FMB_301K_BIT				BIT(3)
#define UFP_TYPEC_FMB_523K_BIT				BIT(2)
#define UFP_TYPEC_FMB_619K_BIT				BIT(1)
#define UFP_TYPEC_OPEN_OPEN_BIT				BIT(0)

#define TYPE_C_STATUS_2					0x30C
#define DFP_RA_OPEN_BIT					BIT(7)
#define TIMER_STAGE_BIT					BIT(6)
#define EXIT_UFP_MODE_BIT				BIT(5)
#define EXIT_DFP_MODE_BIT				BIT(4)
#define DFP_TYPEC_MASK					GENMASK(3, 0)
#define DFP_RD_OPEN_BIT					BIT(3)
#define DFP_RD_RA_VCONN_BIT				BIT(2)
#define DFP_RD_RD_BIT					BIT(1)
#define DFP_RA_RA_BIT					BIT(0)

#define TYPE_C_STATUS_3					0x30D
#define ENABLE_BANDGAP_BIT				BIT(7)
#define U_USB_GND_NOVBUS_BIT				BIT(6)
#define U_USB_FLOAT_NOVBUS_BIT				BIT(5)
#define U_USB_GND_BIT					BIT(4)
#define U_USB_FMB1_BIT					BIT(3)
#define U_USB_FLOAT1_BIT				BIT(2)
#define U_USB_FMB2_BIT					BIT(1)
#define U_USB_FLOAT2_BIT				BIT(0)

#define TYPE_C_STATUS_4					0x30E
#define UFP_DFP_MODE_STATUS_BIT				BIT(7)
#define TYPEC_VBUS_STATUS_BIT				BIT(6)
#define TYPEC_VBUS_ERROR_STATUS_BIT			BIT(5)
#define TYPEC_DEBOUNCE_DONE_STATUS_BIT			BIT(4)
#define TYPEC_UFP_AUDIO_ADAPT_STATUS_BIT		BIT(3)
#define TYPEC_VCONN_OVERCURR_STATUS_BIT			BIT(2)
#define CC_ORIENTATION_BIT				BIT(1)
#define CC_ATTACHED_BIT					BIT(0)

#define TYPE_C_STATUS_5					0x30F
#define TRY_SOURCE_FAILED_BIT				BIT(6)
#define TRY_SINK_FAILED_BIT				BIT(5)
#define TIMER_STAGE_2_BIT				BIT(4)
#define TYPEC_LEGACY_CABLE_STATUS_BIT			BIT(3)
#define TYPEC_NONCOMP_LEGACY_CABLE_STATUS_BIT		BIT(2)
#define TYPEC_TRYSOURCE_DETECT_STATUS_BIT		BIT(1)
#define TYPEC_TRYSINK_DETECT_STATUS_BIT			BIT(0)

#define CMD_APSD					0x341
#define ICL_OVERRIDE_BIT				BIT(1)
#define APSD_RERUN_BIT					BIT(0)

#define TYPE_C_CFG					0x358
#define APSD_START_ON_CC_BIT				BIT(7)
#define WAIT_FOR_APSD_BIT				BIT(6)
#define FACTORY_MODE_DETECTION_EN_BIT			BIT(5)
#define FACTORY_MODE_ICL_3A_4A_BIT			BIT(4)
#define FACTORY_MODE_DIS_CHGING_CFG_BIT			BIT(3)
#define SUSPEND_NON_COMPLIANT_CFG_BIT			BIT(2)
#define VCONN_OC_CFG_BIT				BIT(1)
#define TYPE_C_OR_U_USB_BIT				BIT(0)

#define TYPE_C_CFG_2					0x359
#define TYPE_C_DFP_CURRSRC_MODE_BIT			BIT(7)
#define DFP_CC_1P4V_OR_1P6V_BIT				BIT(6)
#define VCONN_SOFTSTART_CFG_MASK			GENMASK(5, 4)
#define EN_TRY_SOURCE_MODE_BIT				BIT(3)
#define USB_FACTORY_MODE_ENABLE_BIT			BIT(2)
#define TYPE_C_UFP_MODE_BIT				BIT(1)
#define EN_80UA_180UA_CUR_SOURCE_BIT			BIT(0)

#define TYPE_C_CFG_3					0x35A
#define TVBUS_DEBOUNCE_BIT				BIT(7)
#define TYPEC_LEGACY_CABLE_INT_EN_BIT			BIT(6)
#define TYPEC_NONCOMPLIANT_LEGACY_CABLE_INT_EN_B	BIT(5)
#define TYPEC_TRYSOURCE_DETECT_INT_EN_BIT		BIT(4)
#define TYPEC_TRYSINK_DETECT_INT_EN_BIT			BIT(3)
#define EN_TRYSINK_MODE_BIT				BIT(2)
#define EN_LEGACY_CABLE_DETECTION_BIT			BIT(1)
#define ALLOW_PD_DRING_UFP_TCCDB_BIT			BIT(0)

#define USBIN_ADAPTER_ALLOW_CFG				0x360
#define USBIN_ADAPTER_ALLOW_MASK			GENMASK(3, 0)
#define USBIN_ADAPTER_ALLOW_5V_OR_9V			3
#define USBIN_ADAPTER_ALLOW_5V_TO_9V			8

#define USBIN_OPTIONS_1_CFG				0x362
#define CABLE_R_SEL_BIT					BIT(7)
#define HVDCP_AUTH_ALG_EN_CFG_BIT			BIT(6)
#define HVDCP_AUTONOMOUS_MODE_EN_CFG_BIT		BIT(5)
#define INPUT_PRIORITY_BIT				BIT(4)
#define AUTO_SRC_DETECT_BIT				BIT(3)
#define HVDCP_EN_BIT					BIT(2)
#define VADP_INCREMENT_VOLTAGE_LIMIT_BIT		BIT(1)
#define VADP_TAPER_TIMER_EN_BIT				BIT(0)

#define USBIN_OPTIONS_2_CFG				0x363
#define WIPWR_RST_EUD_CFG_BIT				BIT(7)
#define SWITCHER_START_CFG_BIT				BIT(6)
#define DCD_TIMEOUT_SEL_BIT				BIT(5)
#define OCD_CURRENT_SEL_BIT				BIT(4)
#define SLOW_PLUGIN_TIMER_EN_CFG_BIT			BIT(3)
#define FLOAT_OPTIONS_MASK				GENMASK(2, 0)
#define FLOAT_DIS_CHGING_CFG_BIT			BIT(2)
#define SUSPEND_FLOAT_CFG_BIT				BIT(1)
#define FORCE_FLOAT_SDP_CFG_BIT				BIT(0)

#define TAPER_TIMER_SEL_CFG				0x364
#define TYPEC_SPARE_CFG_BIT				BIT(7)
#define TYPEC_DRP_DFP_TIME_CFG_BIT			BIT(5)
#define TAPER_TIMER_SEL_MASK				GENMASK(1, 0)

#define USBIN_LOAD_CFG					0x365
#define USBIN_OV_CH_LOAD_OPTION_BIT			BIT(7)
#define ICL_OVERRIDE_AFTER_APSD_BIT			BIT(4)

#define USBIN_ICL_OPTIONS				0x366
#define CFG_USB3P0_SEL_BIT				BIT(2)
#define USB51_MODE_BIT					BIT(1)
#define USBIN_MODE_CHG_BIT				BIT(0)

#define TYPE_C_INTRPT_ENB_SOFTWARE_CTRL			0x368
#define EXIT_SNK_BASED_ON_CC_BIT			BIT(7)
#define VCONN_EN_ORIENTATION_BIT			BIT(6)
#define TYPEC_VCONN_OVERCURR_INT_EN_BIT			BIT(5)
#define VCONN_EN_SRC_BIT				BIT(4)
#define VCONN_EN_VALUE_BIT				BIT(3)
#define TYPEC_POWER_ROLE_CMD_MASK			GENMASK(2, 0)
#define UFP_EN_CMD_BIT					BIT(2)
#define DFP_EN_CMD_BIT					BIT(1)
#define TYPEC_DISABLE_CMD_BIT				BIT(0)

#define USBIN_CURRENT_LIMIT_CFG				0x370
#define USBIN_CURRENT_LIMIT_MASK			GENMASK(7, 0)

#define USBIN_AICL_OPTIONS_CFG				0x380
#define SUSPEND_ON_COLLAPSE_USBIN_BIT			BIT(7)
#define USBIN_AICL_HDC_EN_BIT				BIT(6)
#define USBIN_AICL_START_AT_MAX_BIT			BIT(5)
#define USBIN_AICL_RERUN_EN_BIT				BIT(4)
#define USBIN_AICL_ADC_EN_BIT				BIT(3)
#define USBIN_AICL_EN_BIT				BIT(2)
#define USBIN_HV_COLLAPSE_RESPONSE_BIT			BIT(1)
#define USBIN_LV_COLLAPSE_RESPONSE_BIT			BIT(0)

#define USBIN_5V_AICL_THRESHOLD_CFG			0x381
#define USBIN_5V_AICL_THRESHOLD_CFG_MASK		GENMASK(2, 0)

#define USBIN_CONT_AICL_THRESHOLD_CFG			0x384
#define USBIN_CONT_AICL_THRESHOLD_CFG_MASK		GENMASK(5, 0)

#define DC_ENG_SSUPPLY_CFG2				0x4C1
#define ENG_SSUPPLY_IVREF_OTG_SS_MASK			GENMASK(2, 0)
#define OTG_SS_SLOW					0x3

#define DCIN_AICL_REF_SEL_CFG				0x481
#define DCIN_CONT_AICL_THRESHOLD_CFG_MASK		GENMASK(5, 0)

#define WI_PWR_OPTIONS					0x495
#define CHG_OK_BIT					BIT(7)
#define WIPWR_UVLO_IRQ_OPT_BIT				BIT(6)
#define BUCK_HOLDOFF_ENABLE_BIT				BIT(5)
#define CHG_OK_HW_SW_SELECT_BIT				BIT(4)
#define WIPWR_RST_ENABLE_BIT				BIT(3)
#define DCIN_WIPWR_IRQ_SELECT_BIT			BIT(2)
#define AICL_SWITCH_ENABLE_BIT				BIT(1)
#define ZIN_ICL_ENABLE_BIT				BIT(0)

#define ICL_STATUS					0x607
#define INPUT_CURRENT_LIMIT_MASK			GENMASK(7, 0)

#define POWER_PATH_STATUS				0x60B
#define P_PATH_INPUT_SS_DONE_BIT			BIT(7)
#define P_PATH_USBIN_SUSPEND_STS_BIT			BIT(6)
#define P_PATH_DCIN_SUSPEND_STS_BIT			BIT(5)
#define P_PATH_USE_USBIN_BIT				BIT(4)
#define P_PATH_USE_DCIN_BIT				BIT(3)
#define P_PATH_POWER_PATH_MASK				GENMASK(2, 1)
#define P_PATH_VALID_INPUT_POWER_SOURCE_STS_BIT		BIT(0)

#define BARK_BITE_WDOG_PET				0x643
#define BARK_BITE_WDOG_PET_BIT				BIT(0)

#define WD_CFG						0x651
#define WATCHDOG_TRIGGER_AFP_EN_BIT			BIT(7)
#define BARK_WDOG_INT_EN_BIT				BIT(6)
#define BITE_WDOG_INT_EN_BIT				BIT(5)
#define SFT_AFTER_WDOG_IRQ_MASK				GENMASK(4, 3)
#define WDOG_IRQ_SFT_BIT				BIT(2)
#define WDOG_TIMER_EN_ON_PLUGIN_BIT			BIT(1)
#define WDOG_TIMER_EN_BIT				BIT(0)

#define SNARL_BARK_BITE_WD_CFG				0x653
#define BITE_WDOG_DISABLE_CHARGING_CFG_BIT		BIT(7)
#define SNARL_WDOG_TIMEOUT_MASK				GENMASK(6, 4)
#define BARK_WDOG_TIMEOUT_MASK				GENMASK(3, 2)
#define BITE_WDOG_TIMEOUT_MASK				GENMASK(1, 0)

#define AICL_RERUN_TIME_CFG				0x661
#define AICL_RERUN_TIME_MASK				GENMASK(1, 0)

#define STAT_CFG					0x690
#define STAT_SW_OVERRIDE_VALUE_BIT			BIT(7)
#define STAT_SW_OVERRIDE_CFG_BIT			BIT(6)
#define STAT_PARALLEL_OFF_DG_CFG_MASK			GENMASK(5, 4)
#define STAT_POLARITY_CFG_BIT				BIT(3)
#define STAT_PARALLEL_CFG_BIT				BIT(2)
#define STAT_FUNCTION_CFG_BIT				BIT(1)
#define STAT_IRQ_PULSING_EN_BIT				BIT(0)

#define SDP_CURRENT_UA					500000
#define CDP_CURRENT_UA					1500000
#define DCP_CURRENT_UA					1500000
#define CURRENT_MAX_UA					DCP_CURRENT_UA

/* pmi8998 registers represent current in increments of 1/40th of an amp */
#define CURRENT_SCALE_FACTOR				25000
#define SMB2_FLOAT_VOLTAGE_MIN_UV			3487500
#define SMB2_FLOAT_VOLTAGE_MAX_UV			4920000
#define SMB2_FLOAT_VOLTAGE_STEP_UV			7500
/* clang-format on */

enum charger_status {
	TRICKLE_CHARGE = 0,
	PRE_CHARGE,
	FAST_CHARGE,
	FULLON_CHARGE,
	TAPER_CHARGE,
	TERMINATE_CHARGE,
	INHIBIT_CHARGE,
	DISABLE_CHARGE,
};

/*
 * Quick Charge (HVDCP) on a DCP: after the BC1.2 check the charger keeps
 * D+ at 0.6 V; a Quick Charge adapter answers by opening its D+/D- short,
 * and the charger's authentication then tells QC 2.0 from QC 3.0. The
 * adapter stays at 5 V until the charger sets a voltage on D+/D-, and goes
 * back to 5 V by itself when D+ falls (unplug, BC1.2 rerun).
 */
enum smb_qc_mode {
	QC_MODE_OFF,		/* checks off, 5 V (the old behaviour) */
	QC_MODE_DETECT,		/* check and authenticate, stay at 5 V */
	QC_MODE_9V,		/* ask a Quick Charge adapter for 9 V */
};

enum smb_qc_state {
	QC_IDLE,		/* no input, not a DCP, or checks off */
	QC_DETECT,		/* waiting for the check and authentication */
	QC_NONE,		/* the adapter did not answer */
	QC_5V,			/* Quick Charge adapter at 5 V */
	QC_RAMP,		/* 9 V asked for, waiting for it */
	QC_9V,			/* at 9 V, input voltage watched */
	QC_FAILED,		/* back at 5 V after a problem, until a replug */
};

struct smb_init_register {
	u16 addr;
	u8 mask;
	u8 val;
};

/**
 * struct smb_chip - smb chip structure
 * @dev:		Device reference for power_supply
 * @name:		The platform device name
 * @base:		Base address for smb registers
 * @regmap:		Register map
 * @batt_info:		Battery data from DT
 * @initial_charge_enable: Charging enable state before hardware setup
 * @status_change_work: Worker to handle plug/unplug events
 * @aicl_check_work:	Worker checking the result of an AICL rerun
 * @aicl_recheck_work:	Worker rerunning AICL when the input is limited
 * @restart_aicl:	AICL can be restarted from the minimum (PM660)
 * @aicl_before:	ICL_STATUS before the last AICL rerun
 * @aicl_retried:	The last AICL rerun has been retried
 * @aicl_rerun_time:	Time of the last AICL rerun, in jiffies
 * @aicl_limited_count:	Consecutive checks that found the input limited
 * @qc_work:		Worker following Quick Charge detection and the 9 V input
 * @qc_lock:		Protects the Quick Charge fields below
 * @qc_mode:		Quick Charge mode (enum smb_qc_mode)
 * @qc_state:		Quick Charge state (enum smb_qc_state)
 * @qc_polls:		Polls in the current Quick Charge state
 * @qc_bad:		Consecutive 9 V checks out of range
 * @qc_steps:		QC 3.0 voltage steps asked for
 * @qc_adapter:		QC_2P0_BIT or QC_3P0_BIT from the authentication
 * @qc_vbus_uv:		Last input voltage read by the Quick Charge worker
 * @qc_reason:		Why the input went back to 5 V
 * @qc_5v_icl_ua:	Input current limit for a DCP at 5 V
 * @cable_irq:		USB plugin IRQ
 * @wakeup_enabled:	If the cable IRQ will cause a wakeup
 * @usb_in_i_chan:	USB_IN current measurement channel
 * @usb_in_v_chan:	USB_IN voltage measurement channel
 * @chg_psy:		Charger power supply instance
 */
struct smb_chip {
	struct device *dev;
	const char *name;
	unsigned int base;
	struct regmap *regmap;
	struct power_supply_battery_info *batt_info;
	u8 initial_charge_enable;

	struct delayed_work status_change_work;
	struct delayed_work aicl_check_work;
	struct delayed_work aicl_recheck_work;
	bool restart_aicl;
	unsigned int aicl_before;
	bool aicl_retried;
	unsigned long aicl_rerun_time;
	unsigned int aicl_limited_count;
	struct delayed_work qc_work;
	struct mutex qc_lock; /* protects the qc_ fields below */
	enum smb_qc_mode qc_mode;
	enum smb_qc_state qc_state;
	unsigned int qc_polls;
	unsigned int qc_bad;
	unsigned int qc_steps;
	unsigned int qc_adapter;
	int qc_vbus_uv;
	const char *qc_reason;
	unsigned int qc_5v_icl_ua;
	int cable_irq;
	bool wakeup_enabled;

	struct iio_channel *usb_in_i_chan;
	struct iio_channel *usb_in_v_chan;

	struct power_supply *chg_psy;
};

static enum power_supply_property smb_properties[] = {
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
};

static int smb_get_prop_usb_online(struct smb_chip *chip, int *val)
{
	unsigned int stat;
	int rc;

	rc = regmap_read(chip->regmap, chip->base + POWER_PATH_STATUS, &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read power path status: %d\n", rc);
		return rc;
	}

	*val = (stat & P_PATH_USE_USBIN_BIT) &&
	       (stat & P_PATH_VALID_INPUT_POWER_SOURCE_STS_BIT);
	return 0;
}

static int smb_get_prop_charge_behaviour(struct smb_chip *chip, int *val)
{
	unsigned int chg_en, usb_susp;
	int rc;

	rc = regmap_read(chip->regmap, chip->base + USBIN_CMD_IL, &usb_susp);
	if (rc < 0)
		return rc;

	if (usb_susp & USBIN_SUSPEND_BIT) {
		*val = POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE;
		return 0;
	}

	rc = regmap_read(chip->regmap, chip->base + CHARGING_ENABLE_CMD,
			 &chg_en);
	if (rc < 0)
		return rc;

	*val = (chg_en & CHARGING_ENABLE_CMD_BIT) ?
		POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO :
		POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;

	return 0;
}

/*
 * Qualcomm "automatic power source detection" aka APSD
 * tells us what type of charger we're connected to.
 */
static int smb_apsd_get_charger_type(struct smb_chip *chip, int *val)
{
	unsigned int apsd_stat, stat;
	int usb_online = 0;
	int rc;

	rc = smb_get_prop_usb_online(chip, &usb_online);
	if (!usb_online) {
		*val = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		return rc;
	}

	rc = regmap_read(chip->regmap, chip->base + APSD_STATUS, &apsd_stat);
	if (rc < 0) {
		dev_err(chip->dev, "Failed to read apsd status, rc = %d", rc);
		return rc;
	}
	if (!(apsd_stat & APSD_DTC_STATUS_DONE_BIT)) {
		dev_dbg(chip->dev, "Apsd not ready");
		return -EAGAIN;
	}

	rc = regmap_read(chip->regmap, chip->base + APSD_RESULT_STATUS, &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Failed to read apsd result, rc = %d", rc);
		return rc;
	}

	stat &= APSD_RESULT_STATUS_MASK;

	if (stat & CDP_CHARGER_BIT)
		*val = POWER_SUPPLY_USB_TYPE_CDP;
	else if (stat & (DCP_CHARGER_BIT | OCP_CHARGER_BIT))
		*val = POWER_SUPPLY_USB_TYPE_DCP;
	else if (stat & FLOAT_CHARGER_BIT)
		/*
		 * Floating data lines: a charger without a BC1.2 signature,
		 * or a USB-C adapter that passes the data lines to a device
		 * plugged into it. The type is not known, and it is no Quick
		 * Charge adapter.
		 */
		*val = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	else /* SDP_CHARGER_BIT (or others) */
		*val = POWER_SUPPLY_USB_TYPE_SDP;

	return 0;
}

static int smb_get_prop_status(struct smb_chip *chip, int *val)
{
	unsigned char stat[2];
	int usb_online = 0;
	int rc;

	rc = smb_get_prop_usb_online(chip, &usb_online);
	if (!usb_online) {
		*val = POWER_SUPPLY_STATUS_DISCHARGING;
		return rc;
	}

	rc = regmap_bulk_read(chip->regmap,
			      chip->base + BATTERY_CHARGER_STATUS_1, &stat, 2);
	if (rc < 0) {
		dev_err(chip->dev, "Failed to read charging status ret=%d\n",
			rc);
		return rc;
	}

	if (stat[1] & CHARGER_ERROR_STATUS_BAT_OV_BIT) {
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	}

	stat[0] = stat[0] & BATTERY_CHARGER_STATUS_MASK;

	switch (stat[0]) {
	case TRICKLE_CHARGE:
	case PRE_CHARGE:
	case FAST_CHARGE:
	case FULLON_CHARGE:
	case TAPER_CHARGE:
		*val = POWER_SUPPLY_STATUS_CHARGING;
		return rc;
	case DISABLE_CHARGE:
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return rc;
	case TERMINATE_CHARGE:
	case INHIBIT_CHARGE:
		*val = POWER_SUPPLY_STATUS_FULL;
		return rc;
	default:
		*val = POWER_SUPPLY_STATUS_UNKNOWN;
		return rc;
	}
}

static inline int smb_get_current_limit(struct smb_chip *chip,
					 unsigned int *val)
{
	int rc = regmap_read(chip->regmap, chip->base + ICL_STATUS, val);

	if (rc >= 0)
		*val *= CURRENT_SCALE_FACTOR;
	return rc;
}

static int smb_set_current_limit(struct smb_chip *chip, unsigned int val)
{
	unsigned char val_raw;

	if (val > 4800000) {
		dev_err(chip->dev,
			"Can't set current limit higher than 4800000uA");
		return -EINVAL;
	}
	val_raw = val / CURRENT_SCALE_FACTOR;

	return regmap_write(chip->regmap, chip->base + USBIN_CURRENT_LIMIT_CFG,
			    val_raw);
}

#define AICL_CHECK_DELAY_MS	3000
#define AICL_RECHECK_PERIOD_MS	(10 * 60 * 1000)
#define AICL_RECHECK_HOLDOFF_MS	(60 * 1000)
#define AICL_LIMITED_CHECKS	3
#define AICL_LIMITED_INTERVAL_MS	1000

/*
 * Once settled, the AICL result only follows the load down (taper,
 * termination, charging disabled) and is not raised again when the load
 * comes back, so it has to be rerun. PM660 can restart a complete AICL run
 * from the minimum (downstream does this rather than trigger AICL, which
 * starts from the last settled value). On PMI8998 step the limit just
 * below the settled value and restore it, AICL then ramps up from there.
 */
static int smb_restart_aicl(struct smb_chip *chip, unsigned int settled)
{
	unsigned int limit;
	int rc;

	if (chip->restart_aicl)
		return regmap_update_bits(chip->regmap,
					  chip->base + CMD_HVDCP_2,
					  RESTART_AICL_BIT, RESTART_AICL_BIT);

	rc = regmap_read(chip->regmap, chip->base + USBIN_CURRENT_LIMIT_CFG,
			 &limit);
	if (rc < 0)
		return rc;

	rc = regmap_write(chip->regmap, chip->base + USBIN_CURRENT_LIMIT_CFG,
			  max(settled, 2U) - 1);
	if (rc < 0)
		return rc;

	return regmap_write(chip->regmap, chip->base + USBIN_CURRENT_LIMIT_CFG,
			    limit);
}

static int smb_rerun_aicl(struct smb_chip *chip)
{
	unsigned int settled;
	int rc;

	rc = regmap_read(chip->regmap, chip->base + ICL_STATUS, &settled);
	if (rc < 0)
		return rc;
	/* Input suspended or not powered */
	if (!settled)
		return 0;

	rc = smb_restart_aicl(chip, settled);
	if (rc < 0)
		return rc;

	chip->aicl_before = settled;
	chip->aicl_retried = false;
	chip->aicl_rerun_time = jiffies;
	mod_delayed_work(system_percpu_wq, &chip->aicl_check_work,
			 msecs_to_jiffies(AICL_CHECK_DELAY_MS));
	return 0;
}

/*
 * A rerun can leave AICL where it was: seen right after boot, stuck at
 * 475 mA with the input limited and VBUS at 4.7 V, while later reruns
 * reached the adapter's 800+ mA. Retry once if the input is still limited
 * and the limit did not rise.
 */
static void smb_aicl_check_work(struct work_struct *work)
{
	struct smb_chip *chip = container_of(work, struct smb_chip,
					     aicl_check_work.work);
	unsigned int settled, stat;

	if (regmap_read(chip->regmap, chip->base + ICL_STATUS, &settled) < 0 ||
	    regmap_read(chip->regmap, chip->base + BATTERY_CHARGER_STATUS_2,
			&stat) < 0)
		return;

	dev_info(chip->dev, "AICL %s: %u -> %u mA%s\n",
		 chip->aicl_retried ? "retry" : "rerun",
		 chip->aicl_before * CURRENT_SCALE_FACTOR / 1000,
		 settled * CURRENT_SCALE_FACTOR / 1000,
		 stat & INPUT_CURRENT_LIMITED_BIT ? ", input limited" : "");

	if (chip->aicl_retried || !settled || settled > chip->aicl_before ||
	    !(stat & INPUT_CURRENT_LIMITED_BIT))
		return;

	if (smb_restart_aicl(chip, settled) < 0)
		return;

	chip->aicl_retried = true;
	mod_delayed_work(system_percpu_wq, &chip->aicl_check_work,
			 msecs_to_jiffies(AICL_CHECK_DELAY_MS));
}

/*
 * Once a run is done, continuous AICL lowers the limit each time the input
 * voltage dips under its threshold and does not raise it again. With little
 * margin (a weak adapter, a resistive cable or contact) load steps can bring
 * it below the load, and the battery then covers the rest with the charger
 * connected. Check periodically, and soon after the charger changes state (a
 * recharge starts from the limit settled while idle), and rerun AICL when
 * the input is limited below the configured limit and no rerun happened in
 * the last minute. The input is also limited for a moment by short load
 * bursts; a rerun then starts from the minimum after the burst and stops
 * there, so only rerun when the input stays limited for a few checks in a
 * row.
 */
static void smb_aicl_recheck_work(struct work_struct *work)
{
	struct smb_chip *chip = container_of(work, struct smb_chip,
					     aicl_recheck_work.work);
	unsigned int settled, limit, stat;

	/* ICL_STATUS is 0 while the input is unpowered or suspended */
	if (!regmap_read(chip->regmap, chip->base + ICL_STATUS, &settled) &&
	    !regmap_read(chip->regmap, chip->base + USBIN_CURRENT_LIMIT_CFG,
			 &limit) &&
	    !regmap_read(chip->regmap, chip->base + BATTERY_CHARGER_STATUS_2,
			 &stat) &&
	    settled && settled < limit && (stat & INPUT_CURRENT_LIMITED_BIT) &&
	    time_after(jiffies, chip->aicl_rerun_time +
		       msecs_to_jiffies(AICL_RECHECK_HOLDOFF_MS))) {
		if (++chip->aicl_limited_count < AICL_LIMITED_CHECKS) {
			mod_delayed_work(system_percpu_wq,
					 &chip->aicl_recheck_work,
					 msecs_to_jiffies(AICL_LIMITED_INTERVAL_MS));
			return;
		}
		smb_rerun_aicl(chip);
	}

	chip->aicl_limited_count = 0;
	mod_delayed_work(system_percpu_wq, &chip->aicl_recheck_work,
			 msecs_to_jiffies(AICL_RECHECK_PERIOD_MS));
}

static int qc_mode_param = QC_MODE_OFF;
module_param_named(qc_mode, qc_mode_param, int, 0444);
MODULE_PARM_DESC(qc_mode,
		 "Quick Charge at probe: 0 off, 1 detect only (5 V), 2 ask for 9 V");

static unsigned int qc_icl_ua = 700000;
module_param(qc_icl_ua, uint, 0644);
MODULE_PARM_DESC(qc_icl_ua, "Input current limit at 9 V, uA (300000-1000000)");

#define QC_DETECT_POLL_MS	250
#define QC_DETECT_POLLS		32	/* BC1.2 ~1.3 s, check ~1.8 s, auth */
#define QC_RAMP_POLL_MS		100
#define QC_RAMP_POLLS		30
#define QC3_STEP_MS		100
#define QC3_STEPS_9V		20	/* 0.2 V each; also the limit in 0x135B */
#define QC_GUARD_MS		1000
#define QC_GUARD_BAD		2
#define QC_FAILED_POLLS		3
#define QC_RAMP_ICL_UA		1000000U
#define QC_ICL_MIN_UA		300000U
#define QC_5V_MAX_UV		6000000
#define QC_9V_MIN_UV		7000000
#define QC_9V_REACHED_UV	8000000
#define QC_9V_MAX_UV		10000000

static const char * const smb_qc_state_names[] = {
	[QC_IDLE] = "idle",
	[QC_DETECT] = "detect",
	[QC_NONE] = "none",
	[QC_5V] = "5v",
	[QC_RAMP] = "ramp",
	[QC_9V] = "9v",
	[QC_FAILED] = "failed",
};

/* VBUS present, also while the input is suspended */
static bool smb_usbin_present(struct smb_chip *chip)
{
	unsigned int stat;

	return !regmap_read(chip->regmap, chip->base + INT_RT_STS, &stat) &&
	       (stat & USBIN_PLUGIN_RT_STS_BIT);
}

static unsigned int smb_qc_icl(void)
{
	return clamp_t(unsigned int, READ_ONCE(qc_icl_ua), QC_ICL_MIN_UA,
		       QC_RAMP_ICL_UA);
}

/* Autonomous mode would change the voltage by itself: keep it off */
static int smb_qc_configure(struct smb_chip *chip)
{
	return regmap_update_bits(chip->regmap,
				  chip->base + USBIN_OPTIONS_1_CFG,
				  HVDCP_EN_BIT | HVDCP_AUTH_ALG_EN_CFG_BIT |
				  HVDCP_AUTONOMOUS_MODE_EN_CFG_BIT,
				  chip->qc_mode == QC_MODE_OFF ? 0 :
				  HVDCP_EN_BIT | HVDCP_AUTH_ALG_EN_CFG_BIT);
}

/*
 * With qc_lock held: leave 9 V, or the way there, for 5 V. FORCE_5V is
 * enough for QC 2.0 but may be ignored like FORCE_9V on a QC 3.0 adapter,
 * so also rerun BC1.2 with the check off: D+ falls, and any Quick Charge
 * adapter goes back to 5 V and shorts D+/D- again. The check is turned
 * back on at the next unplug. Takes no workers: also used on unbind.
 */
static void smb_qc_to_5v(struct smb_chip *chip, enum smb_qc_state next,
			 const char *why)
{
	if (chip->qc_state == QC_RAMP || chip->qc_state == QC_9V) {
		regmap_write(chip->regmap, chip->base + CMD_HVDCP_2,
			     FORCE_5V_BIT);
		regmap_update_bits(chip->regmap,
				   chip->base + USBIN_OPTIONS_1_CFG,
				   HVDCP_EN_BIT | HVDCP_AUTH_ALG_EN_CFG_BIT, 0);
		regmap_update_bits(chip->regmap, chip->base + CMD_APSD,
				   APSD_RERUN_BIT, APSD_RERUN_BIT);
		smb_set_current_limit(chip, chip->qc_5v_icl_ua);
		chip->qc_reason = why;
		dev_warn(chip->dev, "Quick Charge: back to 5 V: %s\n", why);
	}
	chip->qc_state = next;
	chip->qc_polls = 0;
	chip->qc_bad = 0;
}

/* With qc_lock held; returns the delay to the next check in ms, or 0 */
static unsigned int smb_qc_request_9v(struct smb_chip *chip)
{
	unsigned int allow;
	int rc;

	if (!(chip->qc_adapter & (QC_2P0_BIT | QC_3P0_BIT))) {
		dev_warn(chip->dev, "Quick Charge: adapter not authenticated, staying at 5 V\n");
		return 0;
	}

	rc = regmap_read(chip->regmap, chip->base + USBIN_ADAPTER_ALLOW_CFG,
			 &allow);
	allow &= USBIN_ADAPTER_ALLOW_MASK;
	if (rc || (allow != USBIN_ADAPTER_ALLOW_5V_OR_9V &&
		   allow != USBIN_ADAPTER_ALLOW_5V_TO_9V)) {
		dev_warn(chip->dev, "Quick Charge: adapter allowance %#x, staying at 5 V\n",
			 allow);
		return 0;
	}

	/* Like downstream: limit the input to 1 A before asking for more */
	smb_set_current_limit(chip, QC_RAMP_ICL_UA);
	chip->qc_state = QC_RAMP;
	chip->qc_polls = 0;
	chip->qc_steps = 0;

	/* QC 3.0 ignores FORCE_9V (seen 2026-12-06): step up, see the worker */
	if (chip->qc_adapter & QC_3P0_BIT)
		return QC3_STEP_MS;

	rc = regmap_write(chip->regmap, chip->base + CMD_HVDCP_2, FORCE_9V_BIT);
	if (rc) {
		smb_set_current_limit(chip, chip->qc_5v_icl_ua);
		chip->qc_state = QC_5V;
		return 0;
	}
	return QC_RAMP_POLL_MS;
}

/* With qc_lock held */
static unsigned int smb_qc_detect(struct smb_chip *chip)
{
	unsigned int apsd, result;

	if (regmap_read(chip->regmap, chip->base + APSD_STATUS, &apsd) ||
	    regmap_read(chip->regmap, chip->base + APSD_RESULT_STATUS, &result))
		return QC_DETECT_POLL_MS;

	if ((apsd & QC_CHARGER_BIT) && (apsd & QC_AUTH_DONE_STATUS_BIT)) {
		chip->qc_adapter = result & (QC_2P0_BIT | QC_3P0_BIT);
		chip->qc_state = QC_5V;
		dev_info(chip->dev, "Quick Charge %s adapter (APSD %#04x %#04x)\n",
			 result & QC_3P0_BIT ? "3.0" : "2.0", apsd, result);
		return chip->qc_mode == QC_MODE_9V ? smb_qc_request_9v(chip) : 0;
	}

	if (!(apsd & QC_CHARGER_BIT) && (apsd & HVDCP_CHECK_TIMEOUT_BIT)) {
		chip->qc_state = QC_NONE;
		dev_info(chip->dev, "Quick Charge: no answer from the adapter\n");
		return 0;
	}

	if (++chip->qc_polls < QC_DETECT_POLLS)
		return QC_DETECT_POLL_MS;

	/* No authentication, or no check at all (D+ pulled up?) */
	chip->qc_state = QC_NONE;
	dev_info(chip->dev, "Quick Charge: check not finished (APSD %#04x %#04x)\n",
		 apsd, result);
	return 0;
}

static void smb_qc_work(struct work_struct *work)
{
	struct smb_chip *chip = container_of(work, struct smb_chip,
					     qc_work.work);
	unsigned int delay = 0, stat;
	int uv = 0, rc;

	mutex_lock(&chip->qc_lock);

	if (!smb_usbin_present(chip)) {
		/* Unplugged: the adapter is back at 5 V; check the next one */
		if (chip->qc_state != QC_IDLE)
			smb_qc_configure(chip);
		chip->qc_state = QC_IDLE;
		goto out;
	}

	switch (chip->qc_state) {
	case QC_DETECT:
		delay = smb_qc_detect(chip);
		break;
	case QC_RAMP:
		rc = iio_read_channel_processed(chip->usb_in_v_chan, &uv);
		if ((chip->qc_adapter & QC_3P0_BIT) &&
		    chip->qc_steps < QC3_STEPS_9V &&
		    (rc || uv <= QC_9V_MAX_UV)) {
			/* QC 3.0: one 0.2 V step at a time */
			regmap_write(chip->regmap, chip->base + CMD_HVDCP_2,
				     SINGLE_INCREMENT_BIT);
			chip->qc_steps++;
			delay = QC3_STEP_MS;
			break;
		}
		if (!rc && uv >= QC_9V_REACHED_UV && uv <= QC_9V_MAX_UV) {
			smb_set_current_limit(chip, smb_qc_icl());
			smb_rerun_aicl(chip);
			chip->qc_state = QC_9V;
			chip->qc_bad = 0;
			chip->qc_reason = NULL;
			dev_info(chip->dev, "Quick Charge: input at %d mV after %u steps, limit %u mA\n",
				 uv / 1000, chip->qc_steps, smb_qc_icl() / 1000);
		} else if (!rc && uv > QC_9V_MAX_UV) {
			smb_qc_to_5v(chip, QC_FAILED, "over 10 V");
		} else if (++chip->qc_polls >= QC_RAMP_POLLS) {
			smb_qc_to_5v(chip, QC_FAILED, "9 V not reached");
		} else {
			delay = QC_RAMP_POLL_MS;
			break;
		}
		delay = QC_GUARD_MS;
		break;
	case QC_9V:
		rc = iio_read_channel_processed(chip->usb_in_v_chan, &uv);
		if (!regmap_read(chip->regmap, chip->base + INT_RT_STS, &stat) &&
		    (stat & USBIN_OV_RT_STS_BIT))
			smb_qc_to_5v(chip, QC_FAILED, "input over-voltage");
		else if (!rc && uv >= QC_9V_MIN_UV && uv <= QC_9V_MAX_UV)
			chip->qc_bad = 0;
		else if (++chip->qc_bad >= QC_GUARD_BAD)
			smb_qc_to_5v(chip, QC_FAILED,
				     rc ? "input voltage unreadable" :
				     uv > QC_9V_MAX_UV ? "over 10 V" :
				     "under 7 V");
		delay = QC_GUARD_MS;
		break;
	case QC_FAILED:
		/* Make sure the adapter did go back to 5 V */
		rc = iio_read_channel_processed(chip->usb_in_v_chan, &uv);
		chip->qc_polls++;
		if (!rc && uv < QC_5V_MAX_UV) {
			/* BC1.2 takes ~1.3 s; then let AICL find the limit */
			if (chip->qc_polls < 2) {
				delay = QC_GUARD_MS;
				break;
			}
			if (chip->qc_polls > QC_FAILED_POLLS) {
				regmap_update_bits(chip->regmap,
						   chip->base + USBIN_CMD_IL,
						   USBIN_SUSPEND_BIT, 0);
				dev_info(chip->dev, "Quick Charge: input back at %d mV\n",
					 uv / 1000);
			}
			smb_set_current_limit(chip, chip->qc_5v_icl_ua);
			smb_rerun_aicl(chip);
			break;
		}
		/*
		 * The adapter stays up: keep the power as at 9 V and suspend
		 * the input. Userspace may resume it; keep watching.
		 */
		if (chip->qc_polls == QC_FAILED_POLLS) {
			smb_set_current_limit(chip, smb_qc_icl());
			regmap_update_bits(chip->regmap,
					   chip->base + USBIN_CMD_IL,
					   USBIN_SUSPEND_BIT, USBIN_SUSPEND_BIT);
			dev_err(chip->dev, "Quick Charge: input still at %d mV, suspended\n",
				uv / 1000);
		}
		delay = QC_GUARD_MS;
		break;
	default:
		break;
	}
	if (uv)
		chip->qc_vbus_uv = uv;
out:
	if (delay)
		mod_delayed_work(system_percpu_wq, &chip->qc_work,
				 msecs_to_jiffies(delay));
	mutex_unlock(&chip->qc_lock);
}

/* A DCP is connected: check it for Quick Charge */
static void smb_qc_start(struct smb_chip *chip)
{
	mutex_lock(&chip->qc_lock);
	if (chip->qc_mode != QC_MODE_OFF && chip->qc_state == QC_IDLE) {
		chip->qc_state = QC_DETECT;
		chip->qc_polls = 0;
		chip->qc_adapter = 0;
		mod_delayed_work(system_percpu_wq, &chip->qc_work, 0);
	}
	mutex_unlock(&chip->qc_lock);
}

static void smb_qc_stop(struct smb_chip *chip, const char *why)
{
	mutex_lock(&chip->qc_lock);
	smb_qc_to_5v(chip, QC_IDLE, why);
	chip->qc_mode = QC_MODE_OFF;
	smb_qc_configure(chip);
	mutex_unlock(&chip->qc_lock);
}

static void smb_qc_release(void *data)
{
	smb_qc_stop(data, "driver removed");
}

static ssize_t qc_mode_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct smb_chip *chip = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(chip->qc_mode));
}

static ssize_t qc_mode_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct smb_chip *chip = dev_get_drvdata(dev);
	unsigned int mode;
	int rc;

	rc = kstrtouint(buf, 0, &mode);
	if (rc)
		return rc;
	if (mode > QC_MODE_9V)
		return -EINVAL;

	mutex_lock(&chip->qc_lock);
	smb_qc_to_5v(chip, QC_IDLE, "mode changed");
	chip->qc_mode = mode;
	rc = smb_qc_configure(chip);
	/* Rerun BC1.2: D+ falls, so the adapter leaves Quick Charge mode */
	if (!rc && smb_usbin_present(chip)) {
		rc = regmap_update_bits(chip->regmap, chip->base + CMD_APSD,
					APSD_RERUN_BIT, APSD_RERUN_BIT);
		mod_delayed_work(system_percpu_wq, &chip->status_change_work,
				 msecs_to_jiffies(1500));
	}
	mutex_unlock(&chip->qc_lock);

	return rc ? rc : count;
}
static DEVICE_ATTR_RW(qc_mode);

static ssize_t qc_state_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct smb_chip *chip = dev_get_drvdata(dev);
	ssize_t len;

	mutex_lock(&chip->qc_lock);
	len = sysfs_emit(buf, "%s %s %d %s\n",
			 smb_qc_state_names[chip->qc_state],
			 chip->qc_adapter & QC_3P0_BIT ? "qc3" :
			 chip->qc_adapter & QC_2P0_BIT ? "qc2" : "-",
			 chip->qc_vbus_uv / 1000,
			 chip->qc_reason ?: "-");
	mutex_unlock(&chip->qc_lock);

	return len;
}
static DEVICE_ATTR_RO(qc_state);

static struct attribute *smb_attrs[] = {
	&dev_attr_qc_mode.attr,
	&dev_attr_qc_state.attr,
	NULL
};
ATTRIBUTE_GROUPS(smb);

static void smb_status_change_work(struct work_struct *work)
{
	unsigned int charger_type, current_ua;
	int usb_online = 0;
	int count, rc;
	struct smb_chip *chip;

	chip = container_of(work, struct smb_chip, status_change_work.work);

	smb_get_prop_usb_online(chip, &usb_online);
	if (!usb_online)
		return;

	for (count = 0; count < 3; count++) {
		dev_dbg(chip->dev, "get charger type retry %d\n", count);
		rc = smb_apsd_get_charger_type(chip, &charger_type);
		if (rc != -EAGAIN)
			break;
		msleep(100);
	}

	if (rc < 0 && rc != -EAGAIN) {
		dev_err(chip->dev, "get charger type failed: %d\n", rc);
		return;
	}

	if (rc < 0) {
		rc = regmap_update_bits(chip->regmap, chip->base + CMD_APSD,
					APSD_RERUN_BIT, APSD_RERUN_BIT);
		schedule_delayed_work(&chip->status_change_work,
				      msecs_to_jiffies(1000));
		dev_dbg(chip->dev, "get charger type failed, rerun apsd\n");
		return;
	}

	switch (charger_type) {
	case POWER_SUPPLY_USB_TYPE_CDP:
		current_ua = CDP_CURRENT_UA;
		break;
	case POWER_SUPPLY_USB_TYPE_DCP:
	case POWER_SUPPLY_USB_TYPE_UNKNOWN:	/* float, see above */
		current_ua = chip->batt_info->constant_charge_current_max_ua;
		break;
	case POWER_SUPPLY_USB_TYPE_SDP:
	default:
		current_ua = SDP_CURRENT_UA;
		break;
	}

	/*
	 * USBIN_CURRENT_LIMIT_CFG is only used in HC mode; in USB 2.0/3.0
	 * mode the limit is 100/150/500/900 mA from the USB51/USB3P0 bits.
	 * Keep SDP in USB 2.0 mode, select HC mode for everything else.
	 */
	mutex_lock(&chip->qc_lock);
	if (chip->qc_state == QC_RAMP)
		current_ua = min(current_ua, QC_RAMP_ICL_UA);
	else if (chip->qc_state == QC_9V)
		current_ua = smb_qc_icl();
	regmap_update_bits(chip->regmap, chip->base + USBIN_ICL_OPTIONS,
			   USBIN_MODE_CHG_BIT,
			   charger_type == POWER_SUPPLY_USB_TYPE_SDP ?
			   0 : USBIN_MODE_CHG_BIT);
	smb_set_current_limit(chip, current_ua);
	mutex_unlock(&chip->qc_lock);
	/* The input may have been powered, and AICL settled, before probe */
	smb_rerun_aicl(chip);
	power_supply_changed(chip->chg_psy);

	if (charger_type == POWER_SUPPLY_USB_TYPE_DCP)
		smb_qc_start(chip);
}

static int smb_get_iio_chan(struct smb_chip *chip, struct iio_channel *chan,
			     int *val)
{
	int rc, status;

	rc = smb_get_prop_status(chip, &status);
	if (rc < 0 || status != POWER_SUPPLY_STATUS_CHARGING) {
		*val = 0;
		return 0;
	}

	if (IS_ERR(chan)) {
		dev_err(chip->dev, "Failed to chan, err = %li", PTR_ERR(chan));
		return PTR_ERR(chan);
	}

	return iio_read_channel_processed(chan, val);
}

static int smb_get_prop_health(struct smb_chip *chip, int *val)
{
	int rc;
	unsigned int stat;

	rc = regmap_read(chip->regmap, chip->base + BATTERY_CHARGER_STATUS_2,
			 &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read charger status rc=%d\n", rc);
		return rc;
	}

	if (stat & CHARGER_ERROR_STATUS_BAT_OV_BIT)
		*val = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	else if (stat & BAT_TEMP_STATUS_TOO_COLD_BIT)
		*val = POWER_SUPPLY_HEALTH_COLD;
	else if (stat & BAT_TEMP_STATUS_TOO_HOT_BIT)
		*val = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if (stat & BAT_TEMP_STATUS_COLD_SOFT_LIMIT_BIT)
		*val = POWER_SUPPLY_HEALTH_COOL;
	else if (stat & BAT_TEMP_STATUS_HOT_SOFT_LIMIT_BIT)
		*val = POWER_SUPPLY_HEALTH_WARM;
	else
		*val = POWER_SUPPLY_HEALTH_GOOD;

	return 0;
}

static int smb_get_property(struct power_supply *psy,
			     enum power_supply_property psp,
			     union power_supply_propval *val)
{
	struct smb_chip *chip = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "Qualcomm";
		return 0;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = chip->name;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		return smb_get_current_limit(chip, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return smb_get_iio_chan(chip, chip->usb_in_i_chan,
					 &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return smb_get_iio_chan(chip, chip->usb_in_v_chan,
					 &val->intval);
	case POWER_SUPPLY_PROP_ONLINE:
		return smb_get_prop_usb_online(chip, &val->intval);
	case POWER_SUPPLY_PROP_STATUS:
		return smb_get_prop_status(chip, &val->intval);
	case POWER_SUPPLY_PROP_HEALTH:
		return smb_get_prop_health(chip, &val->intval);
	case POWER_SUPPLY_PROP_USB_TYPE:
		return smb_apsd_get_charger_type(chip, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return smb_get_prop_charge_behaviour(chip, &val->intval);
	default:
		dev_err(chip->dev, "invalid property: %d\n", psp);
		return -EINVAL;
	}
}

/*
 * The charge behaviour is controlled by two bits:
 *
 *   CHARGING_ENABLE_CMD_BIT - when clear, the battery is not charged.
 *   USBIN_SUSPEND_BIT       - when set, the USB input is suspended, forcing
 *                             the system to run from the battery.
 *
 * AUTO            - normal firmware-controlled charging (input active,
 *                   charging enabled).
 * INHIBIT_CHARGE  - stop charging but keep the USB input active, so the
 *                   system keeps running from the charger (battery idle).
 * FORCE_DISCHARGE - suspend the USB input so the system drains the battery
 *                   even while a charger is connected.
 */
static int smb_set_charge_behaviour(struct smb_chip *chip, int behaviour)
{
	unsigned int chg_en, usb_susp;
	int rc;

	switch (behaviour) {
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
		chg_en = CHARGING_ENABLE_CMD_BIT;
		usb_susp = 0;
		break;
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
		chg_en = 0;
		usb_susp = 0;
		break;
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE:
		chg_en = 0;
		usb_susp = USBIN_SUSPEND_BIT;
		break;
	default:
		return -EINVAL;
	}

	rc = regmap_update_bits(chip->regmap,
				chip->base + CHARGING_ENABLE_CMD,
				CHARGING_ENABLE_CMD_BIT, chg_en);
	if (rc < 0)
		return rc;

	rc = regmap_update_bits(chip->regmap, chip->base + USBIN_CMD_IL,
				USBIN_SUSPEND_BIT, usb_susp);
	if (rc < 0 || behaviour != POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO)
		return rc;

	/* AICL settled at the idle load while charging was off */
	return smb_rerun_aicl(chip);
}

static int smb_set_property(struct power_supply *psy,
			     enum power_supply_property psp,
			     const union power_supply_propval *val)
{
	struct smb_chip *chip = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		return regmap_update_bits(chip->regmap, chip->base + USBIN_CMD_IL,
					  USBIN_SUSPEND_BIT, !val->intval);
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		return smb_set_current_limit(chip, val->intval);
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return smb_set_charge_behaviour(chip, val->intval);
	default:
		dev_err(chip->dev, "No setter for property: %d\n", psp);
		return -EINVAL;
	}
}

static int smb_property_is_writable(struct power_supply *psy,
				     enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
	case POWER_SUPPLY_PROP_CURRENT_MAX:
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return 1;
	default:
		return 0;
	}
}

static irqreturn_t smb_handle_batt_overvoltage(int irq, void *data)
{
	struct smb_chip *chip = data;
	unsigned int status;
	int rc;

	rc = regmap_read(chip->regmap,
			 chip->base + BATTERY_CHARGER_STATUS_2, &status);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read charger status: %d\n", rc);
		return IRQ_HANDLED;
	}

	if (status & CHARGER_ERROR_STATUS_BAT_OV_BIT) {
		/* The hardware stops charging automatically */
		dev_err(chip->dev, "battery overvoltage detected\n");
	}

	power_supply_changed(chip->chg_psy);

	return IRQ_HANDLED;
}

static irqreturn_t smb_handle_usb_plugin(int irq, void *data)
{
	struct smb_chip *chip = data;

	power_supply_changed(chip->chg_psy);
	/* Forget the Quick Charge state on unplug */
	mod_delayed_work(system_percpu_wq, &chip->qc_work, 0);

	schedule_delayed_work(&chip->status_change_work,
			      msecs_to_jiffies(1500));

	return IRQ_HANDLED;
}

static irqreturn_t smb_handle_usb_icl_change(int irq, void *data)
{
	struct smb_chip *chip = data;

	power_supply_changed(chip->chg_psy);

	return IRQ_HANDLED;
}

static irqreturn_t smb_handle_chg_state_change(int irq, void *data)
{
	struct smb_chip *chip = data;
	unsigned long delay = msecs_to_jiffies(AICL_CHECK_DELAY_MS);

	power_supply_changed(chip->chg_psy);
	/*
	 * Give a recharge time to draw current, AICL only ramps up then. The
	 * state can change several times a second (charging stopping and
	 * restarting at a lowered float voltage), so bring the check forward
	 * but never postpone one that is due sooner.
	 */
	if (!delayed_work_pending(&chip->aicl_recheck_work) ||
	    time_after(READ_ONCE(chip->aicl_recheck_work.timer.expires),
		       jiffies + delay))
		mod_delayed_work(system_percpu_wq, &chip->aicl_recheck_work,
				 delay);

	return IRQ_HANDLED;
}

static irqreturn_t smb_handle_wdog_bark(int irq, void *data)
{
	struct smb_chip *chip = data;
	int rc;

	power_supply_changed(chip->chg_psy);

	rc = regmap_write(chip->regmap, chip->base + BARK_BITE_WDOG_PET,
			  BARK_BITE_WDOG_PET_BIT);
	if (rc < 0)
		dev_err(chip->dev, "Couldn't pet the dog rc=%d\n", rc);

	return IRQ_HANDLED;
}

static const struct power_supply_desc smb_psy_desc = {
	.name = "pmi8998_charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE),
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN),
	.properties = smb_properties,
	.num_properties = ARRAY_SIZE(smb_properties),
	.get_property = smb_get_property,
	.set_property = smb_set_property,
	.property_is_writeable = smb_property_is_writable,
};

/* Init sequence derived from vendor downstream driver */
static const struct smb_init_register smb_init_seq[] = {
	{ .addr = AICL_RERUN_TIME_CFG, .mask = AICL_RERUN_TIME_MASK, .val = 0 },
	/*
	 * By default configure us as an upstream facing port.
	 * Skipped when the Type-C port driver handles it, see smb_init_hw().
	 */
	{ .addr = TYPE_C_INTRPT_ENB_SOFTWARE_CTRL,
	  .mask = TYPEC_POWER_ROLE_CMD_MASK | VCONN_EN_SRC_BIT |
		  VCONN_EN_VALUE_BIT,
	  .val = VCONN_EN_SRC_BIT },
	/*
	 * Disable Type-C factory mode and stay in Attached.SRC state when VCONN
	 * over-current happens
	 */
	{ .addr = TYPE_C_CFG,
	  .mask = FACTORY_MODE_DETECTION_EN_BIT | VCONN_OC_CFG_BIT,
	  .val = 0 },
	/* Configure VBUS for software control */
	{ .addr = OTG_CFG, .mask = OTG_EN_SRC_CFG_BIT, .val = 0 },
	/*
	 * Use VBAT to determine the recharge threshold when battery is full
	 * rather than the state of charge.
	 */
	{ .addr = FG_UPDATE_CFG_2_SEL,
	  .mask = SOC_LT_CHG_RECHARGE_THRESH_SEL_BIT |
		  VBT_LT_CHG_RECHARGE_THRESH_SEL_BIT,
	  .val = VBT_LT_CHG_RECHARGE_THRESH_SEL_BIT },
	{ .addr = USBIN_OPTIONS_1_CFG, .mask = HVDCP_EN_BIT, .val = 0 },
	/*
	 * Match downstream defaults
	 * CHG_EN_SRC_BIT - charger enable is controlled by software
	 * CHG_EN_POLARITY_BIT - polarity of charge enable pin when in HW control
	 *                       pulled low on OnePlus 6 and SHIFT6mq
	 * PRETOFAST_TRANSITION_CFG_BIT -
	 * BAT_OV_ECC_BIT -
	 * I_TERM_BIT - Current termination ?? 0 = enabled
	 * AUTO_RECHG_BIT - Enable automatic recharge when battery is full
	 *                  0 = enabled
	 * EN_ANALOG_DROP_IN_VBATT_BIT
	 * CHARGER_INHIBIT_BIT - Inhibit charging based on battery voltage
	 *                       instead of ??
	 */
	{ .addr = CHGR_CFG2,
	  .mask = CHG_EN_SRC_BIT | CHG_EN_POLARITY_BIT |
		  PRETOFAST_TRANSITION_CFG_BIT | BAT_OV_ECC_BIT | I_TERM_BIT |
		  AUTO_RECHG_BIT | EN_ANALOG_DROP_IN_VBATT_BIT |
		  CHARGER_INHIBIT_BIT,
	  .val = CHARGER_INHIBIT_BIT },
	/*
	 * Set the enable command only once CHGR_CFG2 has selected software
	 * control, or a charger its watchdog has disabled stays disabled.
	 */
	{ .addr = CHARGING_ENABLE_CMD,
	  .mask = CHARGING_ENABLE_CMD_BIT,
	  .val = CHARGING_ENABLE_CMD_BIT },
	/* STAT pin software override, match downstream. Parallel charging? */
	{ .addr = STAT_CFG,
	  .mask = STAT_SW_OVERRIDE_CFG_BIT,
	  .val = STAT_SW_OVERRIDE_CFG_BIT },
	/* Set the default SDP charger type to a 500ma USB 2.0 port */
	{ .addr = USBIN_ICL_OPTIONS,
	  .mask = USB51_MODE_BIT | USBIN_MODE_CHG_BIT,
	  .val = USB51_MODE_BIT },
	/* Disable watchdog */
	{ .addr = SNARL_BARK_BITE_WD_CFG, .mask = 0xff, .val = 0 },
	{ .addr = WD_CFG,
	  .mask = WATCHDOG_TRIGGER_AFP_EN_BIT | WDOG_TIMER_EN_ON_PLUGIN_BIT |
		  BARK_WDOG_INT_EN_BIT,
	  .val = 0 },
	/* These bits aren't documented anywhere */
	{ .addr = USBIN_5V_AICL_THRESHOLD_CFG,
	  .mask = USBIN_5V_AICL_THRESHOLD_CFG_MASK,
	  .val = 0x3 },
	{ .addr = USBIN_CONT_AICL_THRESHOLD_CFG,
	  .mask = USBIN_CONT_AICL_THRESHOLD_CFG_MASK,
	  .val = 0x3 },
	/*
	 * Enable Automatic Input Current Limit, this will slowly ramp up the current
	 * When connected to a wall charger, and automatically stop when it detects
	 * the charger current limit (voltage drop?) or it reaches the programmed limit.
	 */
	{ .addr = USBIN_AICL_OPTIONS_CFG,
	  .mask = USBIN_AICL_START_AT_MAX_BIT | USBIN_AICL_ADC_EN_BIT |
		  USBIN_AICL_EN_BIT | SUSPEND_ON_COLLAPSE_USBIN_BIT |
		  USBIN_HV_COLLAPSE_RESPONSE_BIT |
		  USBIN_LV_COLLAPSE_RESPONSE_BIT,
	  .val = USBIN_HV_COLLAPSE_RESPONSE_BIT |
		 USBIN_LV_COLLAPSE_RESPONSE_BIT | USBIN_AICL_EN_BIT },
	/*
	 * Set pre charge current to default, the OnePlus 6 bootloader
	 * sets this very conservatively.
	 */
	{ .addr = PRE_CHARGE_CURRENT_CFG,
	  .mask = PRE_CHARGE_CURRENT_SETTING_MASK,
	  .val = 500000 / CURRENT_SCALE_FACTOR },
	/*
	 * Keep the hardware JEITA hard limits and the reduced charge current
	 * below the cold soft limit, and turn off the rest of the soft limit
	 * compensation (downstream turns all of it off for software JEITA).
	 * With the float voltage compensation on, a cool battery charges to a
	 * lower float voltage, and once it gets there charging stops and
	 * restarts several times a second.
	 */
	{ .addr = JEITA_EN_CFG,
	  .mask = JEITA_EN_HARDLIMIT_BIT | JEITA_EN_HOT_SL_FCV_BIT |
		  JEITA_EN_COLD_SL_FCV_BIT | JEITA_EN_HOT_SL_CCC_BIT |
		  JEITA_EN_COLD_SL_CCC_BIT,
	  .val = JEITA_EN_HARDLIMIT_BIT | JEITA_EN_COLD_SL_CCC_BIT },
};

/*
 * The Type-C port driver (qcom_pmic_tcpm) owns the power role and VCONN
 * controls when the PMIC's Type-C port is enabled in the device tree.
 */
static bool smb_typec_port_enabled(struct smb_chip *chip)
{
	for_each_available_child_of_node_scoped(chip->dev->parent->of_node, np)
		if (of_device_is_compatible(np, "qcom,pm660-typec") ||
		    of_device_is_compatible(np, "qcom,pmi8998-typec"))
			return true;

	return false;
}

static int smb_init_hw(struct smb_chip *chip)
{
	bool typec_port = smb_typec_port_enabled(chip);
	int rc, i;

	for (i = 0; i < ARRAY_SIZE(smb_init_seq); i++) {
		if (typec_port &&
		    smb_init_seq[i].addr == TYPE_C_INTRPT_ENB_SOFTWARE_CTRL)
			continue;
		dev_dbg(chip->dev, "%d: Writing 0x%02x to 0x%02x\n", i,
			smb_init_seq[i].val, smb_init_seq[i].addr);
		rc = regmap_update_bits(chip->regmap,
					chip->base + smb_init_seq[i].addr,
					smb_init_seq[i].mask,
					smb_init_seq[i].val);
		if (rc < 0)
			return dev_err_probe(chip->dev, rc,
					     "%s: init command %d failed\n",
					     __func__, i);
	}

	return 0;
}

static void smb_restore_charge_enable(void *data)
{
	struct smb_chip *chip = data;
	int rc;

	rc = regmap_update_bits(chip->regmap,
				chip->base + CHARGING_ENABLE_CMD,
				CHARGING_ENABLE_CMD_BIT,
				chip->initial_charge_enable);
	if (rc < 0)
		dev_err(chip->dev, "Couldn't restore charging state: %d\n", rc);
}

static int smb_init_irq(struct smb_chip *chip, int *irq, const char *name,
			 irqreturn_t (*handler)(int irq, void *data))
{
	int irqnum;
	int rc;

	irqnum = platform_get_irq_byname(to_platform_device(chip->dev), name);
	if (irqnum < 0)
		return irqnum;

	rc = devm_request_threaded_irq(chip->dev, irqnum, NULL, handler,
				       IRQF_ONESHOT, name, chip);
	if (rc < 0)
		return rc;

	if (irq)
		*irq = irqnum;

	return 0;
}

static int smb_probe(struct platform_device *pdev)
{
	struct power_supply_config supply_config = {};
	struct power_supply_desc *desc;
	struct smb_chip *chip;
	unsigned int charge_enable;
	unsigned int float_voltage_sel;
	int float_voltage_uv;
	int rc, irq, uv;

	chip = devm_kzalloc(&pdev->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = &pdev->dev;
	chip->name = pdev->name;

	chip->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!chip->regmap)
		return dev_err_probe(chip->dev, -ENODEV,
				     "failed to locate the regmap\n");

	rc = device_property_read_u32(chip->dev, "reg", &chip->base);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't read base address\n");

	chip->usb_in_v_chan = devm_iio_channel_get(chip->dev, "usbin_v");
	if (IS_ERR(chip->usb_in_v_chan))
		return dev_err_probe(chip->dev, PTR_ERR(chip->usb_in_v_chan),
				     "Couldn't get usbin_v IIO channel\n");

	chip->usb_in_i_chan = devm_iio_channel_get(chip->dev, "usbin_i");
	if (IS_ERR(chip->usb_in_i_chan)) {
		return dev_err_probe(chip->dev, PTR_ERR(chip->usb_in_i_chan),
				     "Couldn't get usbin_i IIO channel\n");
	}

	rc = regmap_read(chip->regmap, chip->base + CHARGING_ENABLE_CMD,
			 &charge_enable);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't read charging state\n");

	chip->initial_charge_enable = charge_enable & CHARGING_ENABLE_CMD_BIT;
	rc = devm_add_action_or_reset(chip->dev, smb_restore_charge_enable, chip);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't register charging state rollback\n");

	/*
	 * An adapter left above 5 V (a crash, or an earlier instance of the
	 * driver): the Quick Charge status can't tell, it shows continuous
	 * mode at 5 V too. FORCE_5V for QC 2.0; for QC 3.0 an APSD rerun with
	 * HVDCP off lowers D+, which puts any Quick Charge adapter back to 5 V.
	 */
	if (!iio_read_channel_processed(chip->usb_in_v_chan, &uv) &&
	    uv > QC_5V_MAX_UV) {
		dev_warn(chip->dev, "input at %d mV, asking the adapter for 5 V\n",
			 uv / 1000);
		regmap_write(chip->regmap, chip->base + CMD_HVDCP_2,
			     FORCE_5V_BIT);
		regmap_update_bits(chip->regmap,
				   chip->base + USBIN_OPTIONS_1_CFG,
				   HVDCP_EN_BIT | HVDCP_AUTH_ALG_EN_CFG_BIT, 0);
		regmap_update_bits(chip->regmap, chip->base + CMD_APSD,
				   APSD_RERUN_BIT, APSD_RERUN_BIT);
	}

	rc = smb_init_hw(chip);
	if (rc < 0)
		return rc;

	/* Before the power supply: charge_behaviour writes schedule it */
	rc = devm_delayed_work_autocancel(chip->dev, &chip->aicl_check_work,
					  smb_aicl_check_work);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Failed to init AICL check work\n");
	rc = devm_delayed_work_autocancel(chip->dev, &chip->aicl_recheck_work,
					  smb_aicl_recheck_work);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Failed to init AICL recheck work\n");
	chip->restart_aicl = device_is_compatible(chip->dev,
						  "qcom,pm660-charger");

	rc = devm_mutex_init(chip->dev, &chip->qc_lock);
	if (rc)
		return rc;
	/* Added before the worker, so it runs once the worker is cancelled */
	rc = devm_add_action_or_reset(chip->dev, smb_qc_release, chip);
	if (rc)
		return rc;
	rc = devm_delayed_work_autocancel(chip->dev, &chip->qc_work,
					  smb_qc_work);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Failed to init Quick Charge work\n");
	if (qc_mode_param >= QC_MODE_OFF && qc_mode_param <= QC_MODE_9V)
		chip->qc_mode = qc_mode_param;
	else
		dev_warn(chip->dev, "qc_mode %d unknown, Quick Charge off\n",
			 qc_mode_param);
	rc = smb_qc_configure(chip);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't configure Quick Charge\n");

	supply_config.drv_data = chip;
	supply_config.fwnode = dev_fwnode(&pdev->dev);

	desc = devm_kzalloc(chip->dev, sizeof(smb_psy_desc), GFP_KERNEL);
	if (!desc)
		return -ENOMEM;
	memcpy(desc, &smb_psy_desc, sizeof(smb_psy_desc));
	desc->name =
		devm_kasprintf(chip->dev, GFP_KERNEL, "%s-charger",
			       (const char *)device_get_match_data(chip->dev));
	if (!desc->name)
		return -ENOMEM;

	chip->chg_psy =
		devm_power_supply_register(chip->dev, desc, &supply_config);
	if (IS_ERR(chip->chg_psy))
		return dev_err_probe(chip->dev, PTR_ERR(chip->chg_psy),
				     "failed to register power supply\n");

	rc = power_supply_get_battery_info(chip->chg_psy, &chip->batt_info);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Failed to get battery info\n");
	if (chip->batt_info->constant_charge_current_max_ua == -EINVAL)
		chip->batt_info->constant_charge_current_max_ua = DCP_CURRENT_UA;
	chip->qc_5v_icl_ua = chip->batt_info->constant_charge_current_max_ua;

	rc = devm_delayed_work_autocancel(chip->dev, &chip->status_change_work,
					  smb_status_change_work);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Failed to init status change work\n");

	if (power_supply_battery_info_has_prop(chip->batt_info,
					       POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX)) {
		float_voltage_uv =
			chip->batt_info->constant_charge_voltage_max_uv;
	} else if (power_supply_battery_info_has_prop(chip->batt_info,
					      POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN)) {
		float_voltage_uv = chip->batt_info->voltage_max_design_uv;
	} else {
		dev_warn(chip->dev, "No battery float voltage; preserving hardware setting\n");
		goto skip_float_voltage;
	}

	if (float_voltage_uv < SMB2_FLOAT_VOLTAGE_MIN_UV ||
	    float_voltage_uv > SMB2_FLOAT_VOLTAGE_MAX_UV)
		return dev_err_probe(chip->dev, -EINVAL,
				     "float voltage %d uV outside %d-%d uV\n",
				     float_voltage_uv,
				     SMB2_FLOAT_VOLTAGE_MIN_UV,
				     SMB2_FLOAT_VOLTAGE_MAX_UV);

	float_voltage_sel =
		(float_voltage_uv - SMB2_FLOAT_VOLTAGE_MIN_UV) /
		SMB2_FLOAT_VOLTAGE_STEP_UV;
	rc = regmap_update_bits(chip->regmap, chip->base + FLOAT_VOLTAGE_CFG,
				FLOAT_VOLTAGE_SETTING_MASK, float_voltage_sel);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc, "Couldn't set vbat max\n");

skip_float_voltage:
	rc = smb_init_irq(chip, &irq, "bat-ov", smb_handle_batt_overvoltage);
	if (rc < 0)
		return rc;

	rc = smb_init_irq(chip, &chip->cable_irq, "usb-plugin",
			   smb_handle_usb_plugin);
	if (rc < 0)
		return rc;

	rc = smb_init_irq(chip, &irq, "usbin-icl-change",
			   smb_handle_usb_icl_change);
	if (rc < 0)
		return rc;
	rc = smb_init_irq(chip, &irq, "wdog-bark", smb_handle_wdog_bark);
	if (rc < 0)
		return rc;

	/* Optional: not every device tree lists it */
	irq = platform_get_irq_byname_optional(pdev, "chg-state-change");
	if (irq > 0) {
		rc = devm_request_threaded_irq(chip->dev, irq, NULL,
					       smb_handle_chg_state_change,
					       IRQF_ONESHOT, "chg-state-change",
					       chip);
		if (rc < 0)
			return dev_err_probe(chip->dev, rc,
					     "Couldn't request irq chg-state-change\n");
	} else if (irq != -ENXIO) {
		return dev_err_probe(chip->dev, irq,
				     "Couldn't get irq chg-state-change\n");
	}

	devm_device_init_wakeup(chip->dev);

	rc = devm_pm_set_wake_irq(chip->dev, chip->cable_irq);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc, "Couldn't set wake irq\n");

	devm_remove_action(chip->dev, smb_restore_charge_enable, chip);

	platform_set_drvdata(pdev, chip);

	/*
	 * This overrides all of the other current limits and is expected
	 * to be used for setting limits based on temperature. We set some
	 * relatively safe default value while still allowing a comfortably
	 * fast charging rate. Once temperature monitoring is hooked up we
	 * would expect this to be changed dynamically based on temperature
	 * reporting.
	 */
	rc = regmap_write(chip->regmap, chip->base + FAST_CHARGE_CURRENT_CFG,
			  1950000 / CURRENT_SCALE_FACTOR);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't write fast charge current cfg");

	/*
	 * Initialise charger state. Like on plug-in, give the charger time to
	 * start drawing current: AICL only ramps up while the input is
	 * limited, so a rerun before that would settle at the idle load.
	 * BC1.2 ran before probe, without the Quick Charge check: rerun it.
	 */
	if (chip->qc_mode != QC_MODE_OFF && smb_usbin_present(chip))
		regmap_update_bits(chip->regmap, chip->base + CMD_APSD,
				   APSD_RERUN_BIT, APSD_RERUN_BIT);
	schedule_delayed_work(&chip->status_change_work,
			      msecs_to_jiffies(1500));
	queue_delayed_work(system_percpu_wq, &chip->aicl_recheck_work,
			   msecs_to_jiffies(AICL_RECHECK_PERIOD_MS));

	return 0;
}

/* Leave the adapter at 5 V across a reboot */
static void smb_shutdown(struct platform_device *pdev)
{
	struct smb_chip *chip = platform_get_drvdata(pdev);

	if (!chip)
		return;

	cancel_delayed_work_sync(&chip->qc_work);
	smb_qc_stop(chip, "shutdown");
}

static const struct of_device_id smb_match_id_table[] = {
	{ .compatible = "qcom,pmi8998-charger", .data = "pmi8998" },
	{ .compatible = "qcom,pm660-charger", .data = "pm660" },
	{ /* sentinal */ }
};
MODULE_DEVICE_TABLE(of, smb_match_id_table);

static struct platform_driver qcom_spmi_smb = {
	.probe = smb_probe,
	.shutdown = smb_shutdown,
	.driver = {
		.name = "qcom-smbx-charger",
		.of_match_table = smb_match_id_table,
		.dev_groups = smb_groups,
		},
};

module_platform_driver(qcom_spmi_smb);

MODULE_AUTHOR("Casey Connolly <casey.connolly@linaro.org>");
MODULE_DESCRIPTION("Qualcomm SMB2 Charger Driver");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
