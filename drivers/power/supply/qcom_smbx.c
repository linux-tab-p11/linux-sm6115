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
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/thermal.h>
#include <linux/types.h>
#include <linux/workqueue.h>

enum smb_generation {
	SMB2,
	SMB5,
};

#define SMB_REG_OFFSET(smb) ((smb)->gen == SMB2 ? 0x600 : 0x100)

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
#define SMB2_CHARGER_ERROR_STATUS_BAT_OV_BIT		BIT(5)
#define CHARGER_ERROR_STATUS_BAT_TERM_MISSING_BIT	BIT(4)
#define BAT_TEMP_STATUS_MASK				GENMASK(3, 0)
#define BAT_TEMP_STATUS_SOFT_LIMIT_MASK			GENMASK(3, 2)
#define SMB2_BAT_TEMP_STATUS_HOT_SOFT_LIMIT_BIT		BIT(3)
#define SMB2_BAT_TEMP_STATUS_COLD_SOFT_LIMIT_BIT	BIT(2)
#define SMB2_BAT_TEMP_STATUS_TOO_HOT_BIT			BIT(1)
#define SMB2_BAT_TEMP_STATUS_TOO_COLD_BIT		BIT(0)

#define SMB5_CHARGER_ERROR_STATUS_BAT_OV_BIT		BIT(1)
#define SMB5_BAT_TEMP_STATUS_HOT_SOFT_BIT		BIT(5)
#define SMB5_BAT_TEMP_STATUS_COLD_SOFT_BIT		BIT(4)
#define SMB5_BAT_TEMP_STATUS_TOO_HOT_BIT			BIT(3)
#define SMB5_BAT_TEMP_STATUS_TOO_COLD_BIT		BIT(2)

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

#define SMB2_FG_UPDATE_CFG_2_SEL			0x7D
#define SOC_LT_OTG_THRESH_SEL_BIT			BIT(3)
#define SMB2_SOC_LT_CHG_RECHARGE_THRESH_SEL_BIT		BIT(2)
#define SMB2_VBT_LT_CHG_RECHARGE_THRESH_SEL_BIT		BIT(1)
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

#define SMB2_OTG_CFG					0x153
#define OTG_RESERVED_MASK				GENMASK(7, 6)
#define DIS_OTG_ON_TLIM_BIT				BIT(5)
#define QUICKSTART_OTG_FASTROLESWAP_BIT			BIT(4)
#define INCREASE_DFP_TIME_BIT				BIT(3)
#define ENABLE_OTG_IN_DEBUG_MODE_BIT			BIT(2)
#define SMB2_OTG_EN_SRC_CFG_BIT				BIT(1)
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
#define APSD_RERUN_BIT					BIT(0)

#define CMD_ICL_OVERRIDE				0x342
#define ICL_OVERRIDE_BIT				BIT(0)

#define USBIN_TYPE_C_CFG				0x358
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
#define SMB2_VCONN_EN_SRC_BIT				BIT(4)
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
#define USBIN_AICL_PERIODIC_RERUN_EN_BIT		BIT(4)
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

#define INPUT_CURRENT_LIMIT_MASK			GENMASK(7, 0)

#define SMB2_ICL_STATUS					0x607
#define SMB5_ICL_STATUS					0x107
#define SMB5_AICL_ICL_STATUS				0x108

#define POWER_PATH_STATUS(smb)				(SMB_REG_OFFSET(smb) + 0x0B)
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
#define AICL_RERUN_TIME_3_SECS				0
#define AICL_RERUN_TIME_12_SECS				1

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

/* PMI8998 registers represent current in increments of 1/40th of an amp. */
#define SMB2_CURRENT_STEP_UA				25000
/* clang-format on */

enum smb2_charger_status {
	SMB2_TRICKLE_CHARGE = 0,
	SMB2_PRE_CHARGE,
	SMB2_FAST_CHARGE,
	SMB2_FULLON_CHARGE,
	SMB2_TAPER_CHARGE,
	SMB2_TERMINATE_CHARGE,
	SMB2_INHIBIT_CHARGE,
	SMB2_DISABLE_CHARGE,
};

enum smb5_charger_status {
	SMB5_INHIBIT_CHARGE = 0,
	SMB5_TRICKLE_CHARGE,
	SMB5_PRE_CHARGE,
	SMB5_FULLON_CHARGE,
	SMB5_TAPER_CHARGE,
	SMB5_TERMINATE_CHARGE,
	SMB5_PAUSE_CHARGE,
	SMB5_DISABLE_CHARGE,
};

struct smb_init_register {
	u16 addr;
	u8 mask;
	u8 val;
};

struct smb_match_data;

/**
 * struct smb_chip - smb chip structure
 * @dev:		Device reference for power_supply
 * @name:		The platform device name
 * @base:		Base address for smb registers
 * @regmap:		Register map
 * @match_data:		Per-PMIC hardware parameters
 * @gen:		Charger hardware generation
 * @icl_max_ua:		Maximum programmable USB input current
 * @icl_step_ua:	USB input current register step
 * @icl_status:		Effective input current status register offset
 * @usbin_current_scale: USB input current-sense scale
 * @usbin_current_div:	USB input current-sense scale divider
 * @initial_usb_suspend:	USB input suspend state before SMB5 setup
 * @initial_charge_enable: Charging enable state before hardware setup
 * @status_change_work: Worker to handle plug/unplug events
 * @typec_current_ua:	Input current advertised by the Type-C supplier, 0 if none
 * @status_work_ready:	Set once @status_change_work can be queued
 * @jeita_work:		Worker following the battery temperature
 * @jeita_enabled:	If the battery info has temperature limits
 * @temp_zone:		Current battery temperature zone
 * @fcc_ua:		Nominal fast charge current
 * @fv_uv:		Nominal float voltage, 0 if left to the firmware
 * @temp_min:		Minimum battery temperature for charging, in Celsius
 * @temp_max:		Maximum battery temperature for charging, in Celsius
 * @temp_alert_min:	Temperature below which the low limits apply
 * @temp_alert_max:	Temperature above which the high limits apply
 * @alert_low_fcc_ua:	Fast charge current below @temp_alert_min, if > 0
 * @alert_low_fv_uv:	Float voltage below @temp_alert_min, if > 0
 * @alert_high_fcc_ua:	Fast charge current above @temp_alert_max, if > 0
 * @alert_high_fv_uv:	Float voltage above @temp_alert_max, if > 0
 * @limits_lock:	Serializes applying the temperature and cooling limits
 * @thermal_fcc_ua:	Fast charge current of each cooling state from 1, 0 to
 *			stop charging
 * @thermal_levels:	Number of entries in @thermal_fcc_ua
 * @thermal_state:	Current cooling state, 0 for no limit
 * @charge_inhibit:	Charging stopped from userspace (charge_behaviour), the
 *			input still powers the device
 * @limit_work:		Worker following the battery level for the thresholds
 * @limit_batt:		Battery with the charge threshold extension, NULL until
 *			it is found
 * @limit_tries:	Attempts left to find the battery
 * @start_threshold:	Battery level below which charging resumes, 0 for 5%
 *			below @end_threshold
 * @end_threshold:	Battery level at which charging stops, 100 for no limit
 * @limit_inhibit:	Charging stopped by @end_threshold, the input still
 *			powers the device
 * @cable_irq:		USB plugin IRQ
 * @wakeup_enabled:	If the cable IRQ will cause a wakeup
 * @usb_in_i_chan:	USB_IN current measurement channel
 * @usb_in_v_chan:	USB_IN voltage measurement channel
 * @chg_psy:		Charger power supply instance
 */
/* Battery temperature zones, from the coldest to the hottest */
enum smb_temp_zone {
	SMB_TEMP_COLD,		/* below the operating range: no charging */
	SMB_TEMP_COOL,		/* below the low alert temperature */
	SMB_TEMP_NORMAL,
	SMB_TEMP_WARM,		/* above the high alert temperature */
	SMB_TEMP_HOT,		/* above the operating range: no charging */
	SMB_TEMP_UNKNOWN,	/* temperature unavailable: lowest limits */
};

/* How often the battery temperature is checked, and the hysteresis */
#define SMB_JEITA_POLL_MS			30000
#define SMB_JEITA_HYST_DECIDEG			10

struct smb_chip {
	struct device *dev;
	const char *name;
	unsigned int base;
	struct regmap *regmap;
	const struct smb_match_data *match_data;
	enum smb_generation gen;
	unsigned int icl_max_ua;
	unsigned int icl_step_ua;
	u16 icl_status;
	unsigned int usbin_current_scale;
	unsigned int usbin_current_div;
	u8 initial_usb_suspend;
	u8 initial_charge_enable;

	struct delayed_work status_change_work;
	unsigned int typec_current_ua;
	bool status_work_ready;

	struct delayed_work jeita_work;
	bool jeita_enabled;
	enum smb_temp_zone temp_zone;
	int fcc_ua;
	int fv_uv;
	int temp_min;
	int temp_max;
	int temp_alert_min;
	int temp_alert_max;
	int alert_low_fcc_ua;
	int alert_low_fv_uv;
	int alert_high_fcc_ua;
	int alert_high_fv_uv;
	struct mutex limits_lock;
	u32 *thermal_fcc_ua;
	unsigned int thermal_levels;
	unsigned long thermal_state;
	bool charge_inhibit;
	struct delayed_work limit_work;
	struct power_supply *limit_batt;
	unsigned int limit_tries;
	int start_threshold;
	int end_threshold;
	bool limit_inhibit;
	int cable_irq;
	bool wakeup_enabled;

	struct iio_channel *usb_in_i_chan;
	struct iio_channel *usb_in_v_chan;

	struct power_supply *chg_psy;
};

struct smb_match_data {
	const char *name;
	enum smb_generation gen;
	size_t init_seq_len;
	unsigned int fv_min_uv;
	unsigned int fv_max_uv;
	unsigned int fv_step_uv;
	unsigned int fcc_max_ua;
	unsigned int fcc_step_ua;
	unsigned int icl_max_ua;
	unsigned int icl_step_ua;
	u16 icl_status;
	unsigned int usbin_current_scale;
	unsigned int usbin_current_div;
	const struct smb_init_register *init_seq;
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

	rc = regmap_read(chip->regmap, chip->base + POWER_PATH_STATUS(chip), &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read power path status: %d\n", rc);
		return rc;
	}

	*val = (stat & P_PATH_USE_USBIN_BIT) &&
	       (stat & P_PATH_VALID_INPUT_POWER_SOURCE_STS_BIT);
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
	else if (stat & (DCP_CHARGER_BIT | OCP_CHARGER_BIT | FLOAT_CHARGER_BIT))
		*val = POWER_SUPPLY_USB_TYPE_DCP;
	else /* SDP_CHARGER_BIT (or others) */
		*val = POWER_SUPPLY_USB_TYPE_SDP;

	return 0;
}

/* Return 1 when in overvoltage state, else 0 or -errno */
static int smb_get_batt_prop(struct smb_chip *chip,
			     enum power_supply_property psp, int *val);

/*
 * On SMB5 the overvoltage comparator trips with a full battery resting at
 * the float voltage: take it for an overvoltage only from 40 mV above the
 * float voltage, when a fuel gauge tells.
 */
#define SMB5_BAT_OV_MARGIN_UV	40000

static bool smb5_ov_is_real(struct smb_chip *chip, int *vbat_uv)
{
	const struct smb_match_data *match_data = chip->match_data;
	unsigned int sel;
	int fv_uv;

	if (smb_get_batt_prop(chip, POWER_SUPPLY_PROP_VOLTAGE_NOW, vbat_uv)) {
		*vbat_uv = -1;
		return true;
	}
	if (regmap_read(chip->regmap, chip->base + FLOAT_VOLTAGE_CFG, &sel))
		return true;

	fv_uv = match_data->fv_min_uv +
		(sel & FLOAT_VOLTAGE_SETTING_MASK) * match_data->fv_step_uv;

	return *vbat_uv >= fv_uv + SMB5_BAT_OV_MARGIN_UV;
}

/* @vbat_uv: the battery voltage the status was checked against, -1 if none */
static int smbx_ov_status(struct smb_chip *chip, int *vbat_uv)
{
	u8 mask;
	int rc;
	u32 val;

	switch (chip->gen) {
	case SMB2:
		mask = SMB2_CHARGER_ERROR_STATUS_BAT_OV_BIT;
		break;
	case SMB5:
		mask = SMB5_CHARGER_ERROR_STATUS_BAT_OV_BIT;
		break;
	default:
		return -EINVAL;
	}

	rc = regmap_read(chip->regmap,
			 chip->base + BATTERY_CHARGER_STATUS_2, &val);
	if (rc)
		return rc;

	*vbat_uv = -1;
	if (!(val & mask))
		return 0;

	return chip->gen != SMB5 || smb5_ov_is_real(chip, vbat_uv);
}

static int smb_map_charge_status(struct smb_chip *chip, u32 stat, int *val)
{
	switch (chip->gen) {
	case SMB2:
		switch (stat) {
		case SMB2_TRICKLE_CHARGE:
		case SMB2_PRE_CHARGE:
		case SMB2_FAST_CHARGE:
		case SMB2_FULLON_CHARGE:
		case SMB2_TAPER_CHARGE:
			*val = POWER_SUPPLY_STATUS_CHARGING;
			return 0;
		case SMB2_TERMINATE_CHARGE:
		case SMB2_INHIBIT_CHARGE:
			*val = POWER_SUPPLY_STATUS_FULL;
			return 0;
		case SMB2_DISABLE_CHARGE:
			*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
			return 0;
		}
		break;
	case SMB5:
		switch (stat) {
		case SMB5_TRICKLE_CHARGE:
		case SMB5_PRE_CHARGE:
		case SMB5_FULLON_CHARGE:
		case SMB5_TAPER_CHARGE:
			*val = POWER_SUPPLY_STATUS_CHARGING;
			return 0;
		case SMB5_TERMINATE_CHARGE:
		case SMB5_INHIBIT_CHARGE:
			*val = POWER_SUPPLY_STATUS_FULL;
			return 0;
		case SMB5_PAUSE_CHARGE:
		case SMB5_DISABLE_CHARGE:
			*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
			return 0;
		}
		break;
	}

	*val = POWER_SUPPLY_STATUS_UNKNOWN;
	return 0;
}

static int smb_get_prop_status(struct smb_chip *chip, int *val)
{
	u32 stat;
	int usb_online = 0;
	int rc, vbat_uv;

	rc = smb_get_prop_usb_online(chip, &usb_online);
	if (!usb_online) {
		*val = POWER_SUPPLY_STATUS_DISCHARGING;
		return rc;
	}

	rc = regmap_read(chip->regmap,
			 chip->base + BATTERY_CHARGER_STATUS_1, &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Failed to read charging status ret=%d\n",
			rc);
		return rc;
	}

	rc = smbx_ov_status(chip, &vbat_uv);
	if (rc < 0)
		return rc;

	/* In overvoltage state */
	if (rc == 1) {
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	}

	stat &= BATTERY_CHARGER_STATUS_MASK;

	return smb_map_charge_status(chip, stat, val);
}

static inline int smb_get_current_limit(struct smb_chip *chip,
					 unsigned int *val)
{
	int rc = regmap_read(chip->regmap, chip->base + chip->icl_status, val);

	if (rc >= 0)
		*val *= chip->icl_step_ua;
	return rc;
}

static int smb_set_current_limit(struct smb_chip *chip, unsigned int val)
{
	unsigned char val_raw;

	if (val > chip->icl_max_ua) {
		dev_err(chip->dev,
			"Can't set current limit higher than %uuA",
			chip->icl_max_ua);
		return -EINVAL;
	}
	val_raw = val / chip->icl_step_ua;

	return regmap_write(chip->regmap, chip->base + USBIN_CURRENT_LIMIT_CFG,
			    val_raw);
}

/*
 * On SMB5 chips the hardware picks the input current limit from the APSD
 * result unless told otherwise, and keeps an SDP limit (500 mA) even for a
 * Type-C source that offers more: the PMI632 of the Lenovo Tab P11 drew
 * 500 mA from a 3 A power delivery charger. Use
 * the programmed limit after APSD (high current mode) whenever it is above
 * what an SDP may draw, and go back to the hardware limit otherwise and on
 * unplug, so that a USB port never starts with a previous charger's limit.
 */
static void smb_set_icl_override(struct smb_chip *chip, bool override)
{
	if (chip->gen != SMB5)
		return;

	regmap_update_bits(chip->regmap, chip->base + USBIN_LOAD_CFG,
			   ICL_OVERRIDE_AFTER_APSD_BIT,
			   override ? ICL_OVERRIDE_AFTER_APSD_BIT : 0);
}

static void smb_status_change_work(struct work_struct *work)
{
	unsigned int charger_type, current_ua;
	int usb_online = 0;
	int count, rc;
	struct smb_chip *chip;

	chip = container_of(work, struct smb_chip, status_change_work.work);

	smb_get_prop_usb_online(chip, &usb_online);
	if (!usb_online) {
		smb_set_icl_override(chip, false);
		return;
	}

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

	/*
	 * A Type-C source that advertises its current needs no BC1.2 result,
	 * which may never come: on the USB-C port of a laptop with Power
	 * Delivery the detection never finished, and the charger stayed at
	 * the 500 mA of the hardware.
	 */
	if (rc < 0 && READ_ONCE(chip->typec_current_ua)) {
		charger_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	} else if (rc < 0) {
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
		current_ua = DCP_CURRENT_UA;
		break;
	case POWER_SUPPLY_USB_TYPE_SDP:
	default:
		current_ua = SDP_CURRENT_UA;
		break;
	}

	/* A Type-C source can provide more than its BC1.2 type tells */
	current_ua = max(current_ua, READ_ONCE(chip->typec_current_ua));
	current_ua = min(current_ua, chip->icl_max_ua);

	smb_set_current_limit(chip, current_ua);
	smb_set_icl_override(chip, current_ua > SDP_CURRENT_UA);
	power_supply_changed(chip->chg_psy);
}

/*
 * Follow the input current advertised by the Type-C port controller, when
 * it is the supplier of the charger ("power-supplies" in the device tree).
 * Without a Type-C current, the BC1.2 detection result is used.
 */
static void smb_external_power_changed(struct power_supply *psy)
{
	struct smb_chip *chip = power_supply_get_drvdata(psy);
	union power_supply_propval val;
	unsigned int current_ua = 0;

	if (!power_supply_get_property_from_supplier(psy,
						     POWER_SUPPLY_PROP_CURRENT_MAX,
						     &val) && val.intval > 0)
		current_ua = val.intval;

	if (current_ua == READ_ONCE(chip->typec_current_ua))
		return;

	dev_dbg(chip->dev, "Type-C input current: %u uA\n", current_ua);
	WRITE_ONCE(chip->typec_current_ua, current_ua);

	/* Before the work is set up, the next status change picks it up */
	if (smp_load_acquire(&chip->status_work_ready))
		mod_delayed_work(system_wq, &chip->status_change_work, 0);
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

static int smb_get_prop_current_now(struct smb_chip *chip, int *val)
{
	s64 current_ua;
	int rc;

	rc = smb_get_iio_chan(chip, chip->usb_in_i_chan, val);
	if (rc < 0)
		return rc;

	current_ua = div_s64((s64)*val * chip->usbin_current_scale,
			     chip->usbin_current_div);
	if (current_ua < INT_MIN || current_ua > INT_MAX)
		return -ERANGE;

	*val = (int)current_ua;
	return 0;
}

static int smb5_get_prop_health(struct smb_chip *chip, int *val)
{
	int rc, vbat_uv;
	unsigned int stat;

	rc = smbx_ov_status(chip, &vbat_uv);
	if (rc < 0) {
		dev_err(chip->dev,
			"Couldn't determine overvoltage status: %d\n", rc);
		return rc;
	}
	if (rc) {
		*val = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		return 0;
	}

	rc = regmap_read(chip->regmap, chip->base + BATTERY_CHARGER_STATUS_7,
			 &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read charger status 7 rc=%d\n", rc);
		return rc;
	}

	if (stat & SMB5_BAT_TEMP_STATUS_TOO_COLD_BIT)
		*val = POWER_SUPPLY_HEALTH_COLD;
	else if (stat & SMB5_BAT_TEMP_STATUS_TOO_HOT_BIT)
		*val = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if (stat & SMB5_BAT_TEMP_STATUS_COLD_SOFT_BIT)
		*val = POWER_SUPPLY_HEALTH_COOL;
	else if (stat & SMB5_BAT_TEMP_STATUS_HOT_SOFT_BIT)
		*val = POWER_SUPPLY_HEALTH_WARM;
	else
		*val = POWER_SUPPLY_HEALTH_GOOD;

	return 0;
}

static int smb2_get_prop_health(struct smb_chip *chip, int *val)
{
	int rc;
	unsigned int stat;

	rc = regmap_read(chip->regmap, chip->base + BATTERY_CHARGER_STATUS_2,
			 &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read charger status rc=%d\n", rc);
		return rc;
	}

	if (stat & SMB2_CHARGER_ERROR_STATUS_BAT_OV_BIT)
		*val = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	else if (stat & SMB2_BAT_TEMP_STATUS_TOO_COLD_BIT)
		*val = POWER_SUPPLY_HEALTH_COLD;
	else if (stat & SMB2_BAT_TEMP_STATUS_TOO_HOT_BIT)
		*val = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if (stat & SMB2_BAT_TEMP_STATUS_COLD_SOFT_LIMIT_BIT)
		*val = POWER_SUPPLY_HEALTH_COOL;
	else if (stat & SMB2_BAT_TEMP_STATUS_HOT_SOFT_LIMIT_BIT)
		*val = POWER_SUPPLY_HEALTH_WARM;
	else
		*val = POWER_SUPPLY_HEALTH_GOOD;

	return 0;
}

static int smb_get_prop_health(struct smb_chip *chip, int *val)
{
	switch (chip->gen) {
	case SMB2:
		return smb2_get_prop_health(chip, val);
	case SMB5:
	{
		switch (chip->temp_zone) {
		case SMB_TEMP_COLD:
			*val = POWER_SUPPLY_HEALTH_COLD;
			return 0;
		case SMB_TEMP_HOT:
			*val = POWER_SUPPLY_HEALTH_OVERHEAT;
			return 0;
		default:
			break;
		}
		return smb5_get_prop_health(chip, val);
	}
	default:
		dev_err(chip->dev, "unsupported SMB chip generation\n");
		return -EINVAL;
	}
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
		return smb_get_prop_current_now(chip, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return smb_get_iio_chan(chip, chip->usb_in_v_chan,
					 &val->intval);
	case POWER_SUPPLY_PROP_ONLINE:
		return smb_get_prop_usb_online(chip, &val->intval);
	case POWER_SUPPLY_PROP_STATUS:
		return smb_get_prop_status(chip, &val->intval);
	case POWER_SUPPLY_PROP_HEALTH:
		return smb_get_prop_health(chip, &val->intval);
	case POWER_SUPPLY_PROP_USB_TYPE: {
		int rc = smb_apsd_get_charger_type(chip, &val->intval);

		/* No detection result: behind a Type-C source it may never come */
		if (rc == -EAGAIN) {
			val->intval = POWER_SUPPLY_USB_TYPE_UNKNOWN;
			return 0;
		}
		return rc;
	}
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		val->intval = READ_ONCE(chip->charge_inhibit) ?
			POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE :
			POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
		return 0;
	default:
		/* The power supply core asks every supply for its scope */
		return -EINVAL;
	}
}

static int smb_apply_temp_zone(struct smb_chip *chip, enum smb_temp_zone zone);

/*
 * Stop or resume charging, keeping the input on: the device runs from the
 * charger and the battery stays where it is. Applied with the temperature and
 * cooling limits, which can also stop charging.
 */
static int smb_set_charge_behaviour(struct smb_chip *chip, int behaviour)
{
	bool inhibit, prev;
	int rc = 0;

	switch (behaviour) {
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
		inhibit = false;
		break;
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
		inhibit = true;
		break;
	default:
		return -EINVAL;
	}

	mutex_lock(&chip->limits_lock);
	prev = chip->charge_inhibit;
	if (inhibit != prev) {
		WRITE_ONCE(chip->charge_inhibit, inhibit);
		rc = smb_apply_temp_zone(chip, chip->temp_zone);
		if (rc < 0)
			WRITE_ONCE(chip->charge_inhibit, prev);
	}
	mutex_unlock(&chip->limits_lock);

	if (rc < 0)
		return rc;
	if (inhibit != prev)
		power_supply_changed(chip->chg_psy);
	return 0;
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
	int rc, vbat_uv;

	rc = smbx_ov_status(chip, &vbat_uv);
	if (rc < 0) {
		dev_err(chip->dev, "could not read overvoltage status: %d\n", rc);
		return IRQ_HANDLED;
	}

	if (rc) {
		/*
		 * The hardware stops charging automatically. On SMB5 the
		 * status alone tells little: before the fuel gauge is there,
		 * as when probing with a full battery, keep quiet.
		 */
		if (vbat_uv >= 0)
			dev_err(chip->dev,
				"battery overvoltage detected (%d uV)\n",
				vbat_uv);
		else if (chip->gen != SMB5)
			dev_err(chip->dev, "battery overvoltage detected\n");
	}

	power_supply_changed(chip->chg_psy);

	return IRQ_HANDLED;
}

static irqreturn_t smb_handle_usb_plugin(int irq, void *data)
{
	struct smb_chip *chip = data;

	power_supply_changed(chip->chg_psy);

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

static bool smb_batt_info_has_prop(struct power_supply_battery_info *batt_info,
				   enum power_supply_property prop)
{
	return power_supply_battery_info_has_prop(batt_info, prop);
}

/*
 * Software JEITA: follow the temperature of the battery this charger
 * supplies (a battery power supply listing it in "power-supplies"), and
 * apply the temperature limits of the battery info.
 */
static void smb_jeita_init(struct smb_chip *chip,
			   struct power_supply_battery_info *batt_info,
			   int fcc_ua, int fv_uv)
{
	chip->fcc_ua = fcc_ua;
	chip->fv_uv = fv_uv;
	chip->temp_min = batt_info->temp_min;
	chip->temp_max = batt_info->temp_max;
	chip->temp_alert_min = batt_info->temp_alert_min;
	chip->temp_alert_max = batt_info->temp_alert_max;
	chip->alert_low_fcc_ua = batt_info->alert_low_temp_charge_current_ua;
	chip->alert_low_fv_uv = batt_info->alert_low_temp_charge_voltage_uv;
	chip->alert_high_fcc_ua = batt_info->alert_high_temp_charge_current_ua;
	chip->alert_high_fv_uv = batt_info->alert_high_temp_charge_voltage_uv;
	chip->temp_zone = SMB_TEMP_NORMAL;
	chip->jeita_enabled = chip->temp_min != INT_MIN ||
			      chip->temp_max != INT_MAX ||
			      chip->temp_alert_min != INT_MIN ||
			      chip->temp_alert_max != INT_MAX;
}

static int smb_match_battery(struct power_supply *psy, void *data)
{
	struct power_supply **batt = data;
	const char *chg_name = (*batt)->desc->name;
	int i;

	if (psy->desc->type != POWER_SUPPLY_TYPE_BATTERY)
		return 0;

	for (i = 0; i < psy->num_supplies; i++) {
		if (!strcmp(psy->supplied_from[i], chg_name)) {
			get_device(&psy->dev);
			*batt = psy;
			return 1;
		}
	}

	return 0;
}

/* A property of the battery this charger supplies, from its fuel gauge */
static int smb_get_batt_prop(struct smb_chip *chip,
			     enum power_supply_property psp, int *val)
{
	struct power_supply *batt = chip->chg_psy;
	union power_supply_propval pval;
	int rc;

	if (!batt || power_supply_for_each_psy(&batt, smb_match_battery) <= 0)
		return -ENODEV;

	rc = power_supply_get_property(batt, psp, &pval);
	put_device(&batt->dev);
	if (!rc)
		*val = pval.intval;

	return rc;
}

/* Battery temperature, in tenths of a degree Celsius */
static int smb_get_batt_temp(struct smb_chip *chip, int *temp)
{
	return smb_get_batt_prop(chip, POWER_SUPPLY_PROP_TEMP, temp);
}

/*
 * Zone of a temperature, with each threshold moved by @hyst towards the
 * normal zone: leaving a zone takes @hyst more than entering it.
 */
static enum smb_temp_zone smb_temp_zone_of(struct smb_chip *chip, int temp,
					   int hyst)
{
	if (chip->temp_min != INT_MIN && temp < chip->temp_min * 10 + hyst)
		return SMB_TEMP_COLD;
	if (chip->temp_max != INT_MAX && temp > chip->temp_max * 10 - hyst)
		return SMB_TEMP_HOT;
	if (chip->temp_alert_min != INT_MIN &&
	    temp < chip->temp_alert_min * 10 + hyst)
		return SMB_TEMP_COOL;
	if (chip->temp_alert_max != INT_MAX &&
	    temp > chip->temp_alert_max * 10 - hyst)
		return SMB_TEMP_WARM;
	return SMB_TEMP_NORMAL;
}

static int smb_temp_zone_severity(enum smb_temp_zone zone)
{
	switch (zone) {
	case SMB_TEMP_NORMAL:
		return 0;
	case SMB_TEMP_COOL:
	case SMB_TEMP_WARM:
	case SMB_TEMP_UNKNOWN:
		return 1;
	default:
		return 2;
	}
}

static int smb_apply_temp_zone(struct smb_chip *chip, enum smb_temp_zone zone)
{
	const struct smb_match_data *match_data = chip->match_data;
	int fcc_ua = chip->fcc_ua, fv_uv = chip->fv_uv;
	bool cool = zone == SMB_TEMP_COOL || zone == SMB_TEMP_UNKNOWN;
	bool warm = zone == SMB_TEMP_WARM || zone == SMB_TEMP_UNKNOWN;
	bool enable = zone != SMB_TEMP_COLD && zone != SMB_TEMP_HOT &&
		      !chip->charge_inhibit && !chip->limit_inhibit;
	int rc;

	if (cool && chip->alert_low_fcc_ua > 0)
		fcc_ua = min(fcc_ua, chip->alert_low_fcc_ua);
	if (cool && chip->alert_low_fv_uv > 0 && fv_uv)
		fv_uv = min(fv_uv, chip->alert_low_fv_uv);
	if (warm && chip->alert_high_fcc_ua > 0)
		fcc_ua = min(fcc_ua, chip->alert_high_fcc_ua);
	if (warm && chip->alert_high_fv_uv > 0 && fv_uv)
		fv_uv = min(fv_uv, chip->alert_high_fv_uv);

	/* A thermal zone can lower the current further, or stop charging */
	if (chip->thermal_state) {
		int limit_ua = chip->thermal_fcc_ua[chip->thermal_state - 1];

		if (limit_ua)
			fcc_ua = min(fcc_ua, limit_ua);
		else
			enable = false;
	}

	/* Stop charging before lowering the limits, restart it after */
	if (!enable) {
		rc = regmap_update_bits(chip->regmap,
					chip->base + CHARGING_ENABLE_CMD,
					CHARGING_ENABLE_CMD_BIT, 0);
		if (rc < 0)
			return rc;
	}

	rc = regmap_update_bits(chip->regmap,
				chip->base + FAST_CHARGE_CURRENT_CFG,
				FAST_CHARGE_CURRENT_SETTING_MASK,
				fcc_ua / match_data->fcc_step_ua);
	if (rc < 0)
		return rc;

	if (fv_uv >= (int)match_data->fv_min_uv) {
		rc = regmap_update_bits(chip->regmap,
					chip->base + FLOAT_VOLTAGE_CFG,
					FLOAT_VOLTAGE_SETTING_MASK,
					(fv_uv - match_data->fv_min_uv) /
					match_data->fv_step_uv);
		if (rc < 0)
			return rc;
	}

	if (enable)
		rc = regmap_update_bits(chip->regmap,
					chip->base + CHARGING_ENABLE_CMD,
					CHARGING_ENABLE_CMD_BIT,
					CHARGING_ENABLE_CMD_BIT);

	return rc;
}

static void smb_jeita_work(struct work_struct *work)
{
	static const char * const zone_names[] = {
		[SMB_TEMP_COLD] = "cold, charging stopped",
		[SMB_TEMP_COOL] = "cool",
		[SMB_TEMP_NORMAL] = "normal",
		[SMB_TEMP_WARM] = "warm",
		[SMB_TEMP_HOT] = "hot, charging stopped",
		[SMB_TEMP_UNKNOWN] = "unknown",
	};
	struct smb_chip *chip = container_of(to_delayed_work(work),
					     struct smb_chip, jeita_work);
	enum smb_temp_zone zone, prev = chip->temp_zone;
	int temp, rc;

	rc = smb_get_batt_temp(chip, &temp);
	if (rc < 0) {
		zone = SMB_TEMP_UNKNOWN;
	} else {
		zone = smb_temp_zone_of(chip, temp, 0);
		if (prev != SMB_TEMP_UNKNOWN &&
		    smb_temp_zone_severity(zone) < smb_temp_zone_severity(prev))
			zone = smb_temp_zone_of(chip, temp,
						SMB_JEITA_HYST_DECIDEG);
	}

	mutex_lock(&chip->limits_lock);
	if (zone != prev) {
		rc = smb_apply_temp_zone(chip, zone);
		if (rc < 0) {
			dev_err(chip->dev, "Couldn't apply temperature limits: %d\n",
				rc);
		} else {
			if (zone == SMB_TEMP_UNKNOWN)
				dev_warn(chip->dev,
					 "battery temperature unavailable, lowest limits\n");
			else
				dev_info(chip->dev, "battery at %d.%d C: %s\n",
					 temp / 10, abs(temp % 10),
					 zone_names[zone]);
			chip->temp_zone = zone;
			power_supply_changed(chip->chg_psy);
		}
	}
	mutex_unlock(&chip->limits_lock);

	queue_delayed_work(system_freezable_wq, &chip->jeita_work,
			   msecs_to_jiffies(SMB_JEITA_POLL_MS));
}

/*
 * Charge thresholds: stop charging when the battery reaches the end threshold
 * and resume below the start threshold, keeping the input on (as with
 * charge_behaviour). They are properties of the battery this charger supplies
 * (charge_control_start_threshold and charge_control_end_threshold, through a
 * power supply extension), where desktops look for them.
 */
#define SMB_LIMIT_POLL_MS			60000
#define SMB_LIMIT_FIND_MS			2000
#define SMB_LIMIT_FIND_TRIES			30
#define SMB_LIMIT_DEFAULT_HYST			5

static const struct power_supply_ext smb_batt_ext;

/* The fuel gauge may probe after the charger: look for the battery a while */
static bool smb_limit_find_battery(struct smb_chip *chip)
{
	struct power_supply *batt = chip->chg_psy;
	int rc;

	if (power_supply_for_each_psy(&batt, smb_match_battery) <= 0) {
		if (chip->limit_tries) {
			chip->limit_tries--;
			queue_delayed_work(system_freezable_wq,
					   &chip->limit_work,
					   msecs_to_jiffies(SMB_LIMIT_FIND_MS));
		} else {
			dev_info(chip->dev,
				 "no battery found, no charge thresholds\n");
		}
		return false;
	}

	rc = power_supply_register_extension(batt, &smb_batt_ext, chip->dev,
					     chip);
	if (rc < 0) {
		dev_warn(chip->dev, "Couldn't add charge thresholds to %s: %d\n",
			 batt->desc->name, rc);
		put_device(&batt->dev);
		return false;
	}

	chip->limit_batt = batt;
	return true;
}

static void smb_limit_work(struct work_struct *work)
{
	struct smb_chip *chip = container_of(to_delayed_work(work),
					     struct smb_chip, limit_work);
	int end = READ_ONCE(chip->end_threshold);
	int start = READ_ONCE(chip->start_threshold);
	bool inhibit = chip->limit_inhibit;
	int capacity = -1, rc;

	if (!chip->limit_batt && !smb_limit_find_battery(chip))
		return;

	if (end >= 100) {
		inhibit = false;
	} else if (!smb_get_batt_prop(chip, POWER_SUPPLY_PROP_CAPACITY,
				      &capacity)) {
		start = start ? min(start, end) : end - SMB_LIMIT_DEFAULT_HYST;
		if (capacity >= end)
			inhibit = true;
		else if (capacity < start)
			inhibit = false;
	}

	if (inhibit != chip->limit_inhibit) {
		mutex_lock(&chip->limits_lock);
		chip->limit_inhibit = inhibit;
		rc = smb_apply_temp_zone(chip, chip->temp_zone);
		if (rc < 0)
			chip->limit_inhibit = !inhibit;
		mutex_unlock(&chip->limits_lock);

		if (rc < 0) {
			dev_err(chip->dev, "Couldn't apply charge threshold: %d\n",
				rc);
		} else {
			if (capacity < 0)
				dev_info(chip->dev,
					 "no charge threshold: charging resumed\n");
			else
				dev_info(chip->dev, "battery at %d%%: charging %s\n",
					 capacity, inhibit ? "stopped" : "resumed");
			power_supply_changed(chip->chg_psy);
		}
	}

	if (end < 100)
		queue_delayed_work(system_freezable_wq, &chip->limit_work,
				   msecs_to_jiffies(SMB_LIMIT_POLL_MS));
}

static const enum power_supply_property smb_batt_ext_props[] = {
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static int smb_batt_ext_get_property(struct power_supply *psy,
				     const struct power_supply_ext *ext,
				     void *data, enum power_supply_property psp,
				     union power_supply_propval *val)
{
	struct smb_chip *chip = data;

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		val->intval = READ_ONCE(chip->start_threshold);
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		val->intval = READ_ONCE(chip->end_threshold);
		return 0;
	default:
		return -EINVAL;
	}
}

static int smb_batt_ext_set_property(struct power_supply *psy,
				     const struct power_supply_ext *ext,
				     void *data, enum power_supply_property psp,
				     const union power_supply_propval *val)
{
	struct smb_chip *chip = data;

	if (val->intval < 0 || val->intval > 100)
		return -EINVAL;

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		WRITE_ONCE(chip->start_threshold, val->intval);
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		WRITE_ONCE(chip->end_threshold, val->intval);
		break;
	default:
		return -EINVAL;
	}

	mod_delayed_work(system_freezable_wq, &chip->limit_work, 0);
	return 0;
}

static int smb_batt_ext_property_is_writeable(struct power_supply *psy,
					      const struct power_supply_ext *ext,
					      void *data,
					      enum power_supply_property psp)
{
	return true;
}

static const struct power_supply_ext smb_batt_ext = {
	.name = "qcom-smbx-charge-control",
	.properties = smb_batt_ext_props,
	.num_properties = ARRAY_SIZE(smb_batt_ext_props),
	.get_property = smb_batt_ext_get_property,
	.set_property = smb_batt_ext_set_property,
	.property_is_writeable = smb_batt_ext_property_is_writeable,
};

static void smb_limit_remove(void *data)
{
	struct smb_chip *chip = data;

	cancel_delayed_work_sync(&chip->limit_work);
	if (chip->limit_batt) {
		power_supply_unregister_extension(chip->limit_batt,
						  &smb_batt_ext);
		/* A threshold written meanwhile queued the work again */
		cancel_delayed_work_sync(&chip->limit_work);
		put_device(&chip->limit_batt->dev);
	}
}

static int smb_limit_init(struct smb_chip *chip)
{
	chip->start_threshold = 0;
	chip->end_threshold = 100;
	chip->limit_tries = SMB_LIMIT_FIND_TRIES;
	INIT_DELAYED_WORK(&chip->limit_work, smb_limit_work);
	queue_delayed_work(system_freezable_wq, &chip->limit_work, 0);

	return devm_add_action_or_reset(chip->dev, smb_limit_remove, chip);
}

static int smb_get_max_state(struct thermal_cooling_device *cdev,
			     unsigned long *state)
{
	struct smb_chip *chip = cdev->devdata;

	*state = chip->thermal_levels;
	return 0;
}

static int smb_get_cur_state(struct thermal_cooling_device *cdev,
			     unsigned long *state)
{
	struct smb_chip *chip = cdev->devdata;

	*state = READ_ONCE(chip->thermal_state);
	return 0;
}

static int smb_set_cur_state(struct thermal_cooling_device *cdev,
			     unsigned long state)
{
	struct smb_chip *chip = cdev->devdata;
	unsigned long prev;
	int rc = 0;

	if (state > chip->thermal_levels)
		return -EINVAL;

	mutex_lock(&chip->limits_lock);
	prev = chip->thermal_state;
	if (state != prev) {
		WRITE_ONCE(chip->thermal_state, state);
		rc = smb_apply_temp_zone(chip, chip->temp_zone);
		if (rc < 0)
			WRITE_ONCE(chip->thermal_state, prev);
	}
	mutex_unlock(&chip->limits_lock);

	if (rc < 0) {
		dev_err(chip->dev, "Couldn't apply cooling state %lu: %d\n",
			state, rc);
		return rc;
	}

	if (state == prev)
		return 0;

	if (!state)
		dev_info(chip->dev, "thermal limit removed\n");
	else if (!chip->thermal_fcc_ua[state - 1])
		dev_info(chip->dev, "thermal limit: charging stopped\n");
	else
		dev_info(chip->dev, "thermal limit: %u uA\n",
			 chip->thermal_fcc_ua[state - 1]);
	power_supply_changed(chip->chg_psy);

	return 0;
}

static const struct thermal_cooling_device_ops smb_cooling_ops = {
	.get_max_state = smb_get_max_state,
	.get_cur_state = smb_get_cur_state,
	.set_cur_state = smb_set_cur_state,
};

/*
 * Register as a cooling device when the device tree gives the fast charge
 * current of each cooling state, so that thermal zones can limit charging.
 */
static int smb_thermal_init(struct smb_chip *chip)
{
	static const char *prop = "qcom,thermal-mitigation-microamp";
	struct thermal_cooling_device *cdev;
	int count, i, rc;

	if (!device_property_present(chip->dev, prop))
		return 0;

	if (chip->gen != SMB5)
		return dev_err_probe(chip->dev, -EINVAL,
				     "%s is only supported on SMB5\n", prop);

	count = device_property_count_u32(chip->dev, prop);
	if (count <= 0)
		return dev_err_probe(chip->dev, count ? count : -EINVAL,
				     "invalid %s\n", prop);

	chip->thermal_fcc_ua = devm_kcalloc(chip->dev, count,
					    sizeof(*chip->thermal_fcc_ua),
					    GFP_KERNEL);
	if (!chip->thermal_fcc_ua)
		return -ENOMEM;

	rc = device_property_read_u32_array(chip->dev, prop,
					    chip->thermal_fcc_ua, count);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc, "couldn't read %s\n", prop);

	for (i = 0; i < count; i++)
		if (chip->thermal_fcc_ua[i] > chip->match_data->fcc_max_ua)
			return dev_err_probe(chip->dev, -EINVAL,
					     "%s: %u uA exceeds %u uA\n", prop,
					     chip->thermal_fcc_ua[i],
					     chip->match_data->fcc_max_ua);

	chip->thermal_levels = count;

	cdev = devm_thermal_of_cooling_device_register(chip->dev, 0,
						       chip->chg_psy->desc->name,
						       chip, &smb_cooling_ops);
	if (IS_ERR(cdev))
		return dev_err_probe(chip->dev, PTR_ERR(cdev),
				     "Failed to register cooling device\n");

	return 0;
}

static int smb_power_supply_init(struct power_supply *psy)
{
	struct smb_chip *chip = power_supply_get_drvdata(psy);
	const struct smb_match_data *match_data = chip->match_data;
	struct power_supply_battery_info *batt_info;
	unsigned int fast_charge_current_sel;
	unsigned int float_voltage_sel;
	bool program_float_voltage = true;
	int fast_charge_current_ua;
	int float_voltage_uv;
	int rc;

	rc = power_supply_get_battery_info(psy, &batt_info);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Failed to get battery info\n");

	if (smb_batt_info_has_prop(batt_info,
				   POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX)) {
		float_voltage_uv = batt_info->constant_charge_voltage_max_uv;
	} else if (smb_batt_info_has_prop(batt_info,
					  POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN)) {
		float_voltage_uv = batt_info->voltage_max_design_uv;
	} else {
		dev_warn(chip->dev,
			 "No battery float voltage; preserving hardware setting\n");
		program_float_voltage = false;
	}

	if (program_float_voltage) {
		if (float_voltage_uv < match_data->fv_min_uv ||
		    float_voltage_uv > match_data->fv_max_uv) {
			rc = dev_err_probe(chip->dev, -EINVAL,
					   "float voltage %d uV outside %u-%u uV\n",
					   float_voltage_uv,
					   match_data->fv_min_uv,
					   match_data->fv_max_uv);
			goto out_put_batt_info;
		}

		float_voltage_sel =
			(float_voltage_uv - match_data->fv_min_uv) /
			match_data->fv_step_uv;
		rc = regmap_update_bits(chip->regmap,
					chip->base + FLOAT_VOLTAGE_CFG,
					FLOAT_VOLTAGE_SETTING_MASK,
					float_voltage_sel);
		if (rc < 0) {
			rc = dev_err_probe(chip->dev, rc,
					   "could not set float voltage\n");
			goto out_put_batt_info;
		}
	}

	if (chip->gen == SMB5) {
		if (smb_batt_info_has_prop(batt_info,
					   POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX))
			fast_charge_current_ua =
				batt_info->constant_charge_current_max_ua;
		else
			fast_charge_current_ua = DCP_CURRENT_UA;

		if (fast_charge_current_ua > match_data->fcc_max_ua) {
			rc = dev_err_probe(chip->dev, -EINVAL,
					   "fast charge current %d uA exceeds %u uA\n",
					   fast_charge_current_ua,
					   match_data->fcc_max_ua);
			goto out_put_batt_info;
		}

		fast_charge_current_sel = fast_charge_current_ua /
			match_data->fcc_step_ua;
		rc = regmap_update_bits(chip->regmap,
					chip->base + FAST_CHARGE_CURRENT_CFG,
					FAST_CHARGE_CURRENT_SETTING_MASK,
					fast_charge_current_sel);
		if (rc < 0) {
			rc = dev_err_probe(chip->dev, rc,
					   "could not set fast charge current\n");
			goto out_put_batt_info;
		}

		rc = smb_set_current_limit(chip, SDP_CURRENT_UA);
		if (rc < 0) {
			rc = dev_err_probe(chip->dev, rc,
					   "could not set USB input current\n");
			goto out_put_batt_info;
		}

		if (program_float_voltage)
			dev_info(chip->dev,
				 "charge limits: float=%u uV fast=%u uA input=%u uA\n",
				 match_data->fv_min_uv +
				 float_voltage_sel * match_data->fv_step_uv,
				 fast_charge_current_sel * match_data->fcc_step_ua,
				 SDP_CURRENT_UA);
		else
			dev_info(chip->dev,
				 "charge limits: float=firmware fast=%u uA input=%u uA\n",
				 fast_charge_current_sel * match_data->fcc_step_ua,
				 SDP_CURRENT_UA);

		smb_jeita_init(chip, batt_info,
			       fast_charge_current_sel * match_data->fcc_step_ua,
			       program_float_voltage ? float_voltage_uv : 0);
	}

	rc = 0;

out_put_batt_info:
	power_supply_put_battery_info(psy, batt_info);

	if (rc)
		return rc;

	if (chip->gen != SMB5)
		return 0;

	rc = regmap_update_bits(chip->regmap,
				chip->base + CHARGING_ENABLE_CMD,
				CHARGING_ENABLE_CMD_BIT,
				CHARGING_ENABLE_CMD_BIT);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "could not enable charging\n");

	rc = regmap_update_bits(chip->regmap,
				chip->base + USBIN_CMD_IL,
				USBIN_SUSPEND_BIT, 0);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "could not enable USB input\n");

	return 0;
}

static const struct power_supply_desc smb_psy_desc = {
	.name = "pmi8998_charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN),
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
	.properties = smb_properties,
	.num_properties = ARRAY_SIZE(smb_properties),
	.get_property = smb_get_property,
	.set_property = smb_set_property,
	.property_is_writeable = smb_property_is_writable,
	.external_power_changed = smb_external_power_changed,
	.init = smb_power_supply_init,
};

/* Init sequence derived from vendor downstream driver */
static const struct smb_init_register smb5_init_seq[] = {
	/*
	 * TCPM owns the separate Type-C peripheral. This register only
	 * controls how the charger's USBIN peripheral starts BC1.2 detection.
	 */
	{ .addr = USBIN_TYPE_C_CFG,
	  .mask = APSD_START_ON_CC_BIT,
	  .val = 0 },
	/* Enable BC1.2 source detection without unsupported HVDCP negotiation. */
	{ .addr = USBIN_OPTIONS_1_CFG,
	  .mask = HVDCP_AUTH_ALG_EN_CFG_BIT |
		  HVDCP_AUTONOMOUS_MODE_EN_CFG_BIT | AUTO_SRC_DETECT_BIT |
		  HVDCP_EN_BIT,
	  .val = AUTO_SRC_DETECT_BIT },
	/* Set the default SDP charger type to a 500ma USB 2.0 port */
	{ .addr = USBIN_ICL_OPTIONS,
	  .mask = USBIN_MODE_CHG_BIT,
	  .val = USBIN_MODE_CHG_BIT },
	{ .addr = CMD_ICL_OVERRIDE,
	  .mask = ICL_OVERRIDE_BIT,
	  .val = 0 },
	{ .addr = USBIN_LOAD_CFG,
	  .mask = ICL_OVERRIDE_AFTER_APSD_BIT,
	  .val = 0 },
	/* Disable watchdog */
	{ .addr = SNARL_BARK_BITE_WD_CFG, .mask = 0xff, .val = 0 },
	{ .addr = WD_CFG,
	  .mask = WATCHDOG_TRIGGER_AFP_EN_BIT | WDOG_TIMER_EN_ON_PLUGIN_BIT |
		  BARK_WDOG_INT_EN_BIT,
	  .val = 0 },
	/*
	 * Enable Automatic Input Current Limit, this will slowly ramp up the current
	 * When connected to a wall charger, and automatically stop when it detects
	 * the charger current limit (voltage drop?) or it reaches the programmed limit.
	 */
	{ .addr = USBIN_AICL_OPTIONS_CFG,
	  .mask = USBIN_AICL_PERIODIC_RERUN_EN_BIT | USBIN_AICL_ADC_EN_BIT
			| USBIN_AICL_EN_BIT | SUSPEND_ON_COLLAPSE_USBIN_BIT,
	  .val = USBIN_AICL_PERIODIC_RERUN_EN_BIT | USBIN_AICL_EN_BIT |
		 SUSPEND_ON_COLLAPSE_USBIN_BIT },
	{ .addr = AICL_RERUN_TIME_CFG,
	  .mask = AICL_RERUN_TIME_MASK,
	  .val = AICL_RERUN_TIME_12_SECS },
};

/* Init sequence derived from vendor downstream driver */
static const struct smb_init_register smb2_init_seq[] = {
	{ .addr = AICL_RERUN_TIME_CFG,
	  .mask = AICL_RERUN_TIME_MASK,
	  .val = AICL_RERUN_TIME_3_SECS },
	/*
	 * By default configure us as an upstream facing port
	 * FIXME: This will be handled by the type-c driver
	 */
	{ .addr = TYPE_C_INTRPT_ENB_SOFTWARE_CTRL,
	  .mask = TYPEC_POWER_ROLE_CMD_MASK | SMB2_VCONN_EN_SRC_BIT |
		  VCONN_EN_VALUE_BIT,
	  .val = SMB2_VCONN_EN_SRC_BIT },
	/*
	 * Disable Type-C factory mode and stay in Attached.SRC state when VCONN
	 * over-current happens
	 */
	{ .addr = USBIN_TYPE_C_CFG,
	  .mask = FACTORY_MODE_DETECTION_EN_BIT | VCONN_OC_CFG_BIT,
	  .val = 0 },
	/* Configure VBUS for software control */
	{ .addr = SMB2_OTG_CFG, .mask = SMB2_OTG_EN_SRC_CFG_BIT, .val = 0 },
	/*
	 * Use VBAT to determine the recharge threshold when battery is full
	 * rather than the state of charge.
	 */
	{ .addr = SMB2_FG_UPDATE_CFG_2_SEL,
	  .mask = SMB2_SOC_LT_CHG_RECHARGE_THRESH_SEL_BIT |
		  SMB2_VBT_LT_CHG_RECHARGE_THRESH_SEL_BIT,
	  .val = SMB2_VBT_LT_CHG_RECHARGE_THRESH_SEL_BIT },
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
	  .val = 500000 / SMB2_CURRENT_STEP_UA },
	/*
	 * This overrides all of the current limit options exposed to userspace
	 * and prevents the device from pulling more than ~1A. This is done
	 * to minimise potential fire hazard risks.
	 */
	{ .addr = FAST_CHARGE_CURRENT_CFG,
	  .mask = FAST_CHARGE_CURRENT_SETTING_MASK,
	  .val = 1000000 / SMB2_CURRENT_STEP_UA },
};

static const struct smb_match_data pmi8998_match_data = {
	.init_seq = smb2_init_seq,
	.init_seq_len = ARRAY_SIZE(smb2_init_seq),
	.name = "pmi8998",
	.gen = SMB2,
	.fv_min_uv = 3487500,
	.fv_max_uv = 4920000,
	.fv_step_uv = 7500,
	.fcc_max_ua = 4500000,
	.fcc_step_ua = 25000,
	.icl_max_ua = 4800000,
	.icl_step_ua = 25000,
	.icl_status = SMB2_ICL_STATUS,
	.usbin_current_scale = 1,
	.usbin_current_div = 1,
};

static const struct smb_match_data pm660_match_data = {
	.init_seq = smb2_init_seq,
	.init_seq_len = ARRAY_SIZE(smb2_init_seq),
	.name = "pm660",
	.gen = SMB2,
	.fv_min_uv = 3487500,
	.fv_max_uv = 4920000,
	.fv_step_uv = 7500,
	.fcc_max_ua = 4500000,
	.fcc_step_ua = 25000,
	.icl_max_ua = 4800000,
	.icl_step_ua = 25000,
	.icl_status = SMB2_ICL_STATUS,
	.usbin_current_scale = 1,
	.usbin_current_div = 1,
};

static const struct smb_match_data pm8150b_match_data = {
	.init_seq = smb5_init_seq,
	.init_seq_len = ARRAY_SIZE(smb5_init_seq),
	.name = "pm8150b",
	.gen = SMB5,
	.fv_min_uv = 3600000,
	.fv_max_uv = 4790000,
	.fv_step_uv = 10000,
	.fcc_max_ua = 8000000,
	.fcc_step_ua = 50000,
	.icl_max_ua = 5000000,
	.icl_step_ua = 50000,
	.icl_status = SMB5_AICL_ICL_STATUS,
	.usbin_current_scale = 5,
	.usbin_current_div = 1,
};

/*
 * PMI632: an SMB5 charger with lower limits, and no AICL status register:
 * the effective input current limit is in the ICL status register. Its
 * USB current sense is 0.4 V/A in buck mode.
 */
static const struct smb_match_data pmi632_match_data = {
	.init_seq = smb5_init_seq,
	.init_seq_len = ARRAY_SIZE(smb5_init_seq),
	.name = "pmi632",
	.gen = SMB5,
	.fv_min_uv = 3600000,
	.fv_max_uv = 4800000,
	.fv_step_uv = 10000,
	.fcc_max_ua = 3000000,
	.fcc_step_ua = 50000,
	.icl_max_ua = 3000000,
	.icl_step_ua = 50000,
	.icl_status = SMB5_ICL_STATUS,
	.usbin_current_scale = 5,
	.usbin_current_div = 2,
};

static int smb_init_hw(struct smb_chip *chip,
		       const struct smb_init_register *init_seq, size_t len)
{
	int rc, i;

	for (i = 0; i < len; i++) {
		dev_dbg(chip->dev, "%d: Writing 0x%02x to 0x%02x\n", i,
			init_seq[i].val, init_seq[i].addr);
		rc = regmap_update_bits(chip->regmap,
					chip->base + init_seq[i].addr,
					init_seq[i].mask,
					init_seq[i].val);
		if (rc < 0)
			return dev_err_probe(chip->dev, rc,
					     "%s: init command %d failed\n",
					     __func__, i);
	}

	return 0;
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

static void smb_restore_charge_state(void *data)
{
	struct smb_chip *chip = data;
	int rc;

	rc = regmap_update_bits(chip->regmap,
				chip->base + CHARGING_ENABLE_CMD,
				CHARGING_ENABLE_CMD_BIT,
				chip->initial_charge_enable);
	if (rc < 0) {
		dev_err(chip->dev, "could not restore charging state: %d\n", rc);
		return;
	}

	if (chip->gen == SMB5) {
		rc = regmap_update_bits(chip->regmap,
					chip->base + USBIN_CMD_IL,
					USBIN_SUSPEND_BIT,
					chip->initial_usb_suspend);
		if (rc < 0)
			dev_err(chip->dev,
				"could not restore USB input state: %d\n", rc);
	}
}

static int smb_probe(struct platform_device *pdev)
{
	struct power_supply_config supply_config = {};
	struct power_supply_desc *desc;
	struct smb_chip *chip;
	const struct smb_match_data *match_data;
	unsigned int reg;
	int rc, irq;

	chip = devm_kzalloc(&pdev->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->temp_zone = SMB_TEMP_NORMAL;

	chip->dev = &pdev->dev;
	rc = devm_mutex_init(chip->dev, &chip->limits_lock);
	if (rc)
		return rc;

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

	match_data = device_get_match_data(chip->dev);
	if (!match_data)
		return dev_err_probe(chip->dev, -ENODEV,
				     "missing match data\n");

	chip->gen = match_data->gen;
	chip->match_data = match_data;
	chip->icl_max_ua = match_data->icl_max_ua;
	chip->icl_step_ua = match_data->icl_step_ua;
	chip->icl_status = match_data->icl_status;
	chip->usbin_current_scale = match_data->usbin_current_scale;
	chip->usbin_current_div = match_data->usbin_current_div;

	dev_info(chip->dev, "Generation %s\n", chip->gen == SMB2 ? "SMB2" : "SMB5");
	if (chip->gen == SMB5) {
		rc = regmap_read(chip->regmap, chip->base + USBIN_CMD_IL, &reg);
		if (rc < 0)
			return dev_err_probe(chip->dev, rc,
					     "could not read USB input state\n");
		chip->initial_usb_suspend = reg & USBIN_SUSPEND_BIT;
	}

	rc = regmap_read(chip->regmap,
			 chip->base + CHARGING_ENABLE_CMD, &reg);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "could not read charging state\n");
	chip->initial_charge_enable = reg & CHARGING_ENABLE_CMD_BIT;

	rc = devm_add_action_or_reset(chip->dev,
				      smb_restore_charge_state, chip);
	if (rc < 0)
		return rc;

	if (chip->gen == SMB5) {
		/* Do not use bootloader charge limits while configuring SMB5. */
		rc = regmap_update_bits(chip->regmap,
					chip->base + USBIN_CMD_IL,
					USBIN_SUSPEND_BIT, USBIN_SUSPEND_BIT);
		if (rc < 0)
			return dev_err_probe(chip->dev, rc,
					     "could not suspend USB input\n");

		rc = regmap_update_bits(chip->regmap,
					chip->base + CHARGING_ENABLE_CMD,
					CHARGING_ENABLE_CMD_BIT, 0);
		if (rc < 0)
			return dev_err_probe(chip->dev, rc,
					     "could not disable charging\n");
	}

	rc = smb_init_hw(chip, match_data->init_seq, match_data->init_seq_len);
	if (rc < 0)
		return rc;

	supply_config.drv_data = chip;
	supply_config.fwnode = dev_fwnode(&pdev->dev);

	desc = devm_kzalloc(chip->dev, sizeof(smb_psy_desc), GFP_KERNEL);
	if (!desc)
		return -ENOMEM;
	memcpy(desc, &smb_psy_desc, sizeof(smb_psy_desc));
	desc->name =
		devm_kasprintf(chip->dev, GFP_KERNEL, "%s-charger",
			       match_data->name);
	if (!desc->name)
		return -ENOMEM;

	chip->chg_psy =
		devm_power_supply_register(chip->dev, desc, &supply_config);
	if (IS_ERR(chip->chg_psy))
		return dev_err_probe(chip->dev, PTR_ERR(chip->chg_psy),
				     "failed to register power supply\n");

	rc = devm_delayed_work_autocancel(chip->dev,
					  &chip->status_change_work,
					  smb_status_change_work);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Failed to init status change work\n");
	smp_store_release(&chip->status_work_ready, true);

	rc = smb_thermal_init(chip);
	if (rc)
		return rc;

	if (chip->jeita_enabled) {
		rc = devm_delayed_work_autocancel(chip->dev, &chip->jeita_work,
						  smb_jeita_work);
		if (rc)
			return dev_err_probe(chip->dev, rc,
					     "Failed to init JEITA work\n");
		queue_delayed_work(system_freezable_wq, &chip->jeita_work, 0);
	}
	rc = smb_limit_init(chip);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Failed to init charge thresholds\n");

	/* Pick up a Type-C current that arrived before */
	if (READ_ONCE(chip->typec_current_ua))
		schedule_delayed_work(&chip->status_change_work, 0);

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

	devm_device_init_wakeup(chip->dev);

	rc = devm_pm_set_wake_irq(chip->dev, chip->cable_irq);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc, "Couldn't set wake irq\n");

	devm_remove_action(chip->dev, smb_restore_charge_state, chip);

	platform_set_drvdata(pdev, chip);

	/* Initialise charger state */
	schedule_delayed_work(&chip->status_change_work, 0);

	return 0;
}

static const struct of_device_id smb_match_id_table[] = {
	{ .compatible = "qcom,pmi8998-charger", .data = &pmi8998_match_data },
	{ .compatible = "qcom,pm660-charger", .data = &pm660_match_data },
	{ .compatible = "qcom,pm8150b-charger", .data = &pm8150b_match_data },
	{ .compatible = "qcom,pmi632-charger", .data = &pmi632_match_data },
	{ /* sentinal */ }
};
MODULE_DEVICE_TABLE(of, smb_match_id_table);

static struct platform_driver qcom_spmi_smb = {
	.probe = smb_probe,
	.driver = {
		.name = "qcom-smbx-charger",
		.of_match_table = smb_match_id_table,
		},
};

module_platform_driver(qcom_spmi_smb);

MODULE_AUTHOR("Casey Connolly <casey.connolly@linaro.org>");
MODULE_DESCRIPTION("Qualcomm SMB2 and SMB5 Charger Driver");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
